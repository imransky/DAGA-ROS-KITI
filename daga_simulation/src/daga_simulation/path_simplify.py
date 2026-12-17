"""
path_simplify.py - turn an executed GPS track into a minimal waypoint mission.

Purpose: a recorded EXECUTED path (rover GPS, executed_path.csv) becomes a short list of
waypoints (EXECUTED WAYPOINTS) that can be sent back to the rover to repeat the route:
few points on straights (5-10 m apart), more points at corners for smooth turning.

Steps (all in a local ENU frame around the first good fix):
  1. keep good fixes only: finite, fix ok (fix_status >= 0 / fix_type >= 3 when known),
     horizontal accuracy <= max_hacc_m when known; drop points that did not move
     (< 5 cm from the last kept point), so standing still adds nothing.
  2. light smoothing: moving average over +-smooth_m/2 of path length (default 1 m).
  3. Douglas-Peucker with tolerance tol (default 0.3 m) -> shape points.
  4. corners: a shape point whose heading change > corner_deg (default 20 deg) is kept as
     'corner'; when the turn is sharper than dense_corner_deg (default 45 deg) two extra
     points are added on the track corner_pad_m (default 1.5 m) before and after it
     ('corner_in' / 'corner_out') for smooth turning.
  5. merge: a non-corner point closer than min_spacing to a neighbour is removed (closest
     first) if the waypoint line still stays within merge_tol (default 0.5 m = WP radius)
     of the track and the new gap is <= max_spacing.
  6. fill: no gap longer than max_spacing (default 10 m): points are inserted on the
     track ('straight').
  Start (first good fix) and goal (last good fix) are always kept.

Pure python (no numpy); matplotlib only for the optional PNG.
"""
import csv
import json
import math
import os

R_EARTH = 6378137.0
FIX_NAMES = {0: 'NO_GPS', 1: 'NO_FIX', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK_FLOAT', 6: 'RTK_FIXED'}


# ---------------------------------------------------------------- geometry
def to_enu(lat0, lon0, lat, lon):
    return (math.radians(lon - lon0) * R_EARTH * math.cos(math.radians(lat0)),
            math.radians(lat - lat0) * R_EARTH)


def to_ll(lat0, lon0, e, n):
    return (lat0 + math.degrees(n / R_EARTH),
            lon0 + math.degrees(e / (R_EARTH * math.cos(math.radians(lat0)))))


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def poly_dist(p, poly):
    return min(seg_dist(p, a, b) for a, b in zip(poly[:-1], poly[1:])) if len(poly) > 1 else \
        math.hypot(p[0] - poly[0][0], p[1] - poly[0][1])


def heading(a, b):
    return math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])) % 360.0   # 0 = north, cw


def turn(h1, h2):
    return abs((h2 - h1 + 180.0) % 360.0 - 180.0)


def arclen(pts):
    s = [0.0]
    for a, b in zip(pts[:-1], pts[1:]):
        s.append(s[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return s


def point_at(pts, s, d):
    """Point on polyline pts (cumulative length s) at path length d."""
    d = max(0.0, min(s[-1], d))
    lo, hi = 0, len(s) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if s[mid] <= d:
            lo = mid
        else:
            hi = mid
    L = s[hi] - s[lo]
    t = 0.0 if L == 0 else (d - s[lo]) / L
    return (pts[lo][0] + t * (pts[hi][0] - pts[lo][0]), pts[lo][1] + t * (pts[hi][1] - pts[lo][1]))


def douglas_peucker(pts, tol):
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        best, k = -1.0, None
        for m in range(i + 1, j):
            d = seg_dist(pts[m], pts[i], pts[j])
            if d > best:
                best, k = d, m
        if k is not None and best > tol:
            keep[k] = True
            stack += [(i, k), (k, j)]
    return [i for i, f in enumerate(keep) if f]


def smooth(pts, s, window):
    if window <= 0 or len(pts) < 3:
        return list(pts)
    out, lo, hi, half = [], 0, 0, window / 2.0
    n = len(pts)
    for i in range(n):
        if i == 0 or i == n - 1:
            out.append(pts[i])
            continue
        while s[i] - s[lo] > half:
            lo += 1
        while hi + 1 < n and s[hi + 1] - s[i] <= half:
            hi += 1
        h = min(i - lo, hi - i)            # symmetric window -> no shortcut at the ends
        seg = pts[i - h:i + h + 1]
        out.append((sum(p[0] for p in seg) / len(seg), sum(p[1] for p in seg) / len(seg)))
    return out


# ---------------------------------------------------------------- input
def _f(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def read_executed_path(path):
    rows = []
    with open(path) as fp:
        for r in csv.DictReader(fp):
            lat, lon = _f(r.get('lat')), _f(r.get('lon'))
            if lat is None or lon is None:
                continue
            rows.append(dict(t=_f(r.get('ros_time')), lat=lat, lon=lon,
                             fix_status=_f(r.get('fix_status')), h_acc=_f(r.get('h_acc_m')),
                             gps_h_acc=_f(r.get('gps_h_acc_m')), fix_type=_f(r.get('fix_type')),
                             speed=_f(r.get('ground_speed_mps')), mode=r.get('mode', '')))
    return rows


def good_fixes(rows, max_hacc=0.5, min_move=0.05, keep=None):
    """Filter -> (kept rows, counts of each reason). keep: optional predicate(row) applied first
    (e.g. RTK fixed only); rows failing it count as 'quality'."""
    out, why = [], dict(bad_fix=0, low_accuracy=0, not_moving=0, quality=0)
    last = None
    for r in rows:
        if keep is not None and not keep(r):
            why['quality'] += 1
            continue
        if (r['fix_status'] is not None and r['fix_status'] < 0) or \
                (r['fix_type'] is not None and r['fix_type'] < 3):
            why['bad_fix'] += 1
            continue
        acc = r['gps_h_acc'] if r['gps_h_acc'] is not None else r['h_acc']
        if acc is not None and acc > max_hacc and not (r['fix_type'] or 0) >= 5:
            why['low_accuracy'] += 1
            continue
        if last is not None:
            e, n = to_enu(last['lat'], last['lon'], r['lat'], r['lon'])
            if math.hypot(e, n) < min_move:
                why['not_moving'] += 1
                continue
        out.append(r)
        last = r
    return out, why


# ---------------------------------------------------------------- core
def simplify(track_en, min_spacing=5.0, max_spacing=10.0, tol=0.3, smooth_m=1.0,
             corner_deg=20.0, dense_corner_deg=45.0, corner_pad_m=1.5, merge_tol=0.5, keep_idx=(), dedupe_m=1.0):
    """track_en: list of (e, n); keep_idx: track indices that must become waypoints
    ('mark', e.g. manual marks). Returns list of dict(e, n, s, reason)."""
    if len(track_en) < 2:
        return [dict(e=p[0], n=p[1], s=0.0, reason='start') for p in track_en[:1]]
    s0 = arclen(track_en)
    sm = smooth(track_en, s0, smooth_m)
    s = arclen(sm)
    idx = douglas_peucker(sm, tol)

    def deviation_ok(i_a, i_b):
        a, b = sm[i_a], sm[i_b]
        return all(seg_dist(sm[m], a, b) <= tol for m in range(i_a + 1, i_b))

    def turn_at(k, ids):
        i0, i1, i2 = ids[k - 1], ids[k], ids[k + 1]
        return turn(heading(sm[i0], sm[i1]), heading(sm[i1], sm[i2]))

    wps = [dict(e=sm[0][0], n=sm[0][1], s=0.0, reason='start')]
    for k in range(1, len(idx) - 1):
        i = idx[k]
        t = turn_at(k, idx)
        if t > dense_corner_deg:
            d_prev = s[i] - s[idx[k - 1]]
            d_next = s[idx[k + 1]] - s[i]
            pad_in, pad_out = min(corner_pad_m, d_prev / 2.0), min(corner_pad_m, d_next / 2.0)
            if pad_in >= 1.0:
                p = point_at(sm, s, s[i] - pad_in)
                wps.append(dict(e=p[0], n=p[1], s=s[i] - pad_in, reason='corner_in'))
            wps.append(dict(e=sm[i][0], n=sm[i][1], s=s[i], reason='corner'))
            if pad_out >= 1.0:
                p = point_at(sm, s, s[i] + pad_out)
                wps.append(dict(e=p[0], n=p[1], s=s[i] + pad_out, reason='corner_out'))
        else:
            wps.append(dict(e=sm[i][0], n=sm[i][1], s=s[i], reason='corner' if t > corner_deg else 'shape'))
    wps.append(dict(e=sm[-1][0], n=sm[-1][1], s=s[-1], reason='goal'))
    for i in sorted(set(keep_idx)):
        if 0 < i < len(track_en) - 1:
            wps = [w for w in wps if not (w['reason'] in ('shape', 'corner_in', 'corner_out') and
                                          abs(w['s'] - s[i]) < 1.0)]
            wps.append(dict(e=track_en[i][0], n=track_en[i][1], s=s[i], reason='mark'))
    wps.sort(key=lambda w: w['s'])

    # de-duplicate: two consecutive points closer than dedupe_m in space (e.g. a manual mark
    # on top of a corner, or a pivot turn in place) -> keep only the more important one,
    # otherwise the FCU gets a ~0 m leg with a sudden 90-180 deg heading jump
    rank = dict(start=5, goal=5, mark=4, corner=3, corner_in=2, corner_out=2, shape=1, straight=1)
    k = 1
    while k < len(wps):
        a, b = wps[k - 1], wps[k]
        if math.hypot(a['e'] - b['e'], a['n'] - b['n']) < dedupe_m:
            drop = k if rank.get(b['reason'], 1) < rank.get(a['reason'], 1) else k - 1
            if wps[drop]['reason'] in ('start', 'goal'):
                drop = k - 1 if drop == k else k
            if wps[drop]['reason'] not in ('start', 'goal'):
                del wps[drop]
                continue
        k += 1

    # merge: remove non-corner points closer than min_spacing (closest first) while the
    # line stays within merge_tol of the track and the gap stays <= max_spacing
    import bisect

    def dev_between(a, b):
        A, B = (a['e'], a['n']), (b['e'], b['n'])
        lo, hi = bisect.bisect_left(s, a['s']), bisect.bisect_right(s, b['s'])
        return max([seg_dist(sm[m], A, B) for m in range(lo, hi)] or [0.0])

    while True:
        best = None
        for k in range(1, len(wps) - 1):
            if wps[k]['reason'] != 'shape':
                continue
            gap = min(wps[k]['s'] - wps[k - 1]['s'], wps[k + 1]['s'] - wps[k]['s'])
            if gap >= min_spacing or wps[k + 1]['s'] - wps[k - 1]['s'] > max_spacing:
                continue
            if best is None or gap < best[0]:
                if dev_between(wps[k - 1], wps[k + 1]) <= merge_tol:
                    best = (gap, k)
        if best is None:
            break
        del wps[best[1]]

    # fill gaps longer than max_spacing with points on the (smoothed) track
    out = [wps[0]]
    for w in wps[1:]:
        gap = w['s'] - out[-1]['s']
        if gap > max_spacing:
            k = int(math.ceil(gap / max_spacing))
            for j in range(1, k):
                d = out[-1]['s'] + gap / k
                p = point_at(sm, s, d)
                out.append(dict(e=p[0], n=p[1], s=d, reason='straight'))
        out.append(w)
    return out


def stats(wps, track_en):
    poly = [(w['e'], w['n']) for w in wps]
    sp = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(poly[:-1], poly[1:])]
    dev = [poly_dist(p, poly) for p in track_en] if len(poly) > 1 else []
    return dict(waypoints=len(wps),
                spacing_min_m=round(min(sp), 2) if sp else None,
                spacing_mean_m=round(sum(sp) / len(sp), 2) if sp else None,
                spacing_max_m=round(max(sp), 2) if sp else None,
                deviation_max_m=round(max(dev), 3) if dev else None,
                deviation_mean_m=round(sum(dev) / len(dev), 3) if dev else None,
                length_m=round(sum(sp), 2))


# ---------------------------------------------------------------- mission folder
def make_from_rows(outdir, rows, prefix='executed_waypoints', summary_key='executed_waypoints',
                   min_spacing=5.0, max_spacing=10.0, tol=0.3, max_hacc=0.5, acceptance_m=0.5,
                   png=True, merge_tol=0.5, keep=None, mark_times=(), title=None):
    """Generic: rows (dicts with lat, lon, t, fix_status, h_acc, gps_h_acc, fix_type) ->
    <prefix>.{csv,waypoints,gpx,png} in outdir + summary.json[summary_key].
    mark_times: times of manual marks; the nearest good fix becomes a forced waypoint."""
    good, why = good_fixes(rows, max_hacc=max_hacc, keep=keep)
    if len(good) < 2:
        st = dict(raw_fixes=len(rows), good_fixes=len(good), waypoints=0, note='too few good fixes', filtered=why)
        _update_summary(outdir, st, summary_key)
        return st
    lat0, lon0 = good[0]['lat'], good[0]['lon']
    en = [to_enu(lat0, lon0, r['lat'], r['lon']) for r in good]
    keep_idx = []
    for mt in mark_times:
        if good[0].get('t') is not None:
            keep_idx.append(min(range(len(good)), key=lambda i: abs((good[i]['t'] or 0) - mt)))
    wps = simplify(en, min_spacing, max_spacing, tol, merge_tol=merge_tol, keep_idx=keep_idx)
    st = dict(raw_fixes=len(rows), good_fixes=len(good), filtered=why, manual_marks=len(keep_idx),
              params=dict(min_spacing_m=min_spacing, max_spacing_m=max_spacing, tolerance_m=tol,
                          merge_tolerance_m=merge_tol, max_hacc_m=max_hacc),
              track_length_m=round(arclen(en)[-1], 2), **stats(wps, en))
    for w in wps:
        w['lat'], w['lon'] = to_ll(lat0, lon0, w['e'], w['n'])
    _write_csv(outdir, wps, prefix)
    _write_qgc(outdir, wps, acceptance_m, prefix)
    _write_gpx(outdir, wps, prefix)
    if png:
        try:
            _write_png(outdir, wps, en, lat0, lon0, st, prefix, title)
        except Exception as e:  # plotting is optional
            st['png_error'] = str(e)
    _update_summary(outdir, st, summary_key)
    return st


def make_for_mission(mdir, min_spacing=5.0, max_spacing=10.0, tol=0.3, max_hacc=0.5,
                     acceptance_m=0.5, png=True, merge_tol=0.5):
    """Read <mdir>/executed_path.csv, write executed_waypoints.{csv,waypoints,gpx,png} and
    add 'executed_waypoints' to summary.json. Returns the stats dict (or None)."""
    src = os.path.join(mdir, 'executed_path.csv')
    if not os.path.exists(src):
        return None
    return make_from_rows(mdir, read_executed_path(src), 'executed_waypoints', 'executed_waypoints',
                          min_spacing, max_spacing, tol, max_hacc, acceptance_m, png, merge_tol)


def make_for_field_route(rdir, min_spacing=5.0, max_spacing=10.0, tol=0.3, acceptance_m=0.5,
                         png=True, merge_tol=0.5):
    """Recompute field_waypoints.* of a field route folder from raw_gps.csv (used=1 rows, marks kept)."""
    src = os.path.join(rdir, 'raw_gps.csv')
    if not os.path.exists(src):
        return None
    rows, marks = [], []
    with open(src) as fp:
        for r in csv.DictReader(fp):
            if r.get('used') != '1':
                continue
            lat, lon, t = _f(r.get('lat')), _f(r.get('lon')), _f(r.get('ros_time'))
            if lat is None or lon is None:
                continue
            rows.append(dict(t=t, lat=lat, lon=lon, fix_status=_f(r.get('fix_status')), h_acc=None,
                             gps_h_acc=None, fix_type=None, speed=None))
            if r.get('mark'):
                marks.append(t)
    return make_from_rows(rdir, rows, 'field_waypoints', 'field_waypoints', min_spacing, max_spacing, tol,
                          1e9, acceptance_m, png, merge_tol, mark_times=marks)


def _write_csv(mdir, wps, prefix='executed_waypoints'):
    with open(os.path.join(mdir, prefix + '.csv'), 'w', newline='') as fp:
        w = csv.writer(fp)
        w.writerow(['wp', 'lat', 'lon', 'spacing_from_prev_m', 'heading_change_deg', 'reason'])
        for i, p in enumerate(wps):
            sp = '' if i == 0 else '%.2f' % math.hypot(p['e'] - wps[i - 1]['e'], p['n'] - wps[i - 1]['n'])
            tc = ''
            if 0 < i < len(wps) - 1:
                tc = '%.1f' % turn(heading((wps[i - 1]['e'], wps[i - 1]['n']), (p['e'], p['n'])),
                                   heading((p['e'], p['n']), (wps[i + 1]['e'], wps[i + 1]['n'])))
            w.writerow([i + 1, '%.9f' % p['lat'], '%.9f' % p['lon'], sp, tc, p['reason']])


def _write_qgc(mdir, wps, acceptance_m, prefix='executed_waypoints'):
    """QGC WPL 110 (Mission Planner / QGroundControl). Row 0 = home (start), then
    NAV_WAYPOINT (16) items, frame 3 (relative alt), param2 = acceptance radius."""
    L = ['QGC WPL 110']
    h = wps[0]
    L.append('0\t1\t0\t16\t0\t0\t0\t0\t%.9f\t%.9f\t0.000000\t1' % (h['lat'], h['lon']))
    for i, p in enumerate(wps[1:], 1):
        L.append('%d\t0\t3\t16\t0\t%.2f\t0\t0\t%.9f\t%.9f\t0.000000\t1' % (i, acceptance_m, p['lat'], p['lon']))
    with open(os.path.join(mdir, prefix + '.waypoints'), 'w') as fp:
        fp.write('\n'.join(L) + '\n')


def _write_gpx(mdir, wps, prefix='executed_waypoints'):
    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           '<gpx version="1.1" creator="daga_simulation path_simplify" xmlns="http://www.topografix.com/GPX/1/1">']
    for i, p in enumerate(wps, 1):
        out.append('<wpt lat="%.9f" lon="%.9f"><name>WP%d</name><type>%s</type></wpt>' % (p['lat'], p['lon'], i, p['reason']))
    out.append('<rte><name>%s</name>' % prefix)
    out += ['<rtept lat="%.9f" lon="%.9f"><name>WP%d</name></rtept>' % (p['lat'], p['lon'], i)
            for i, p in enumerate(wps, 1)]
    out.append('</rte></gpx>')
    with open(os.path.join(mdir, prefix + '.gpx'), 'w') as fp:
        fp.write('\n'.join(out) + '\n')


def _write_png(mdir, wps, en, lat0, lon0, st, prefix='executed_waypoints', title=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 8), dpi=110)
    pl = os.path.join(mdir, 'planned_path_all.csv')
    if os.path.exists(pl):
        groups = {}
        with open(pl) as fp:
            for r in csv.DictReader(fp):
                groups.setdefault(r['source'], []).append(to_enu(lat0, lon0, float(r['lat']), float(r['lon'])))
        for k, (src, pts) in enumerate(groups.items()):
            ax.plot([p[0] for p in pts], [p[1] for p in pts], '--', lw=1.2,
                    color='#2196f3' if src == 'initial' else '#ff9800', label='planned %s (MATLAB)' % src)
    what = 'field' if prefix.startswith('field') else 'executed'
    ax.plot([p[0] for p in en], [p[1] for p in en], '-', lw=1, color='#9e9e9e', label='%s GPS track (%d fixes)' % (what, len(en)))
    ax.plot([w['e'] for w in wps], [w['n'] for w in wps], '-', lw=1.8, color='#00a152', label='%s waypoints (%d)' % (what, len(wps)))
    col = dict(start='#2962ff', goal='#d50000', corner='#ff6d00', corner_in='#ffab40', corner_out='#ffab40',
               shape='#00a152', straight='#00a152', mark='#aa00ff')
    for i, w in enumerate(wps, 1):
        ax.plot(w['e'], w['n'], 'o', ms=6, color=col.get(w['reason'], '#000'), mec='k', mew=0.5)
        ax.annotate(str(i), (w['e'], w['n']), textcoords='offset points', xytext=(4, 4), fontsize=7)
    ax.set_aspect('equal')
    ax.grid(alpha=.3)
    ax.set_xlabel('east [m]')
    ax.set_ylabel('north [m]')
    ax.set_title('%s\n%d fixes -> %d waypoints, spacing %s-%s m (mean %s), max dev %s m'
                 % (title or os.path.basename(mdir), st['good_fixes'], st['waypoints'], st['spacing_min_m'],
                    st['spacing_max_m'], st['spacing_mean_m'], st['deviation_max_m']), fontsize=9)
    ax.legend(fontsize=7, loc='best')
    fig.tight_layout()
    fig.savefig(os.path.join(mdir, prefix + '.png'))
    plt.close(fig)


def _update_summary(mdir, st, key='executed_waypoints'):
    p = os.path.join(mdir, 'summary.json')
    try:
        d = json.load(open(p)) if os.path.exists(p) else {}
    except ValueError:
        d = {}
    d[key] = st
    with open(p, 'w') as fp:
        json.dump(d, fp, indent=2)
