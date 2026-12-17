#!/usr/bin/env python3
"""
field_route_recorder.py - record a route by DRIVING the rover manually (real KITI on the
Jetson, or SITL) and turn the RTK GPS track into a waypoint mission.

SAFE FOR THE REAL ROBOT: only subscribes to MAVROS topics. It never changes mode, never
arms/disarms and never uploads anything.

Output: <~out_dir>/<YYYYmmdd_HHMMSS>_<~route_name>/
   raw_gps.csv           every GPS fix (/mavros/global_position/raw/fix = the receiver, not the
                         EKF): ros_time, utc_time, lat, lon, alt, fix_status, fix_type,
                         fix_type_name, quality (RTK_FIXED/RTK_FLOAT/3D/... or *_est when it is
                         estimated from the accuracy), satellites, hdop, vdop, h_acc_m,
                         gps_h_acc_m, v_acc_m, heading_deg, ground_speed_mps, mode, armed,
                         used (1 = good enough for waypoints), mark
   marks.csv             manual marks (time, lat, lon, source)
   field_waypoints.csv / .waypoints (QGC WPL 110, Mission Planner) / .gpx / .png
                         the route as few waypoints: 5-10 m on straights, denser at corners,
                         start, end and manual marks always kept (path_simplify.py)
   summary.json

Fix quality:
   * fix_type from /mavros/gpsstatus/gps1/raw (mavros_extras gps_status plugin) when it is
     published: 6 = RTK fixed, 5 = RTK float, 4 = DGPS, 3 = 3D.
   * otherwise it is ESTIMATED from the horizontal accuracy of raw/fix:
     h_acc <= ~rtk_fixed_hacc_m (0.05) -> RTK_FIXED_est, <= ~rtk_float_hacc_m (0.5) -> RTK_FLOAT_est.
   ~quality: rtk_fixed (default) | rtk_float | 3d  = worst quality used for waypoints.
   Fixes below it are still written to raw_gps.csv (used=0) and a warning is printed.

Control:
   rosservice call /field_recorder/start   (std_srvs/Trigger)  new route folder
   rosservice call /field_recorder/stop                         stop + compute waypoints
   rosservice call /field_recorder/mark                         force a waypoint here
   ~autostart (true): start at launch.  Ctrl+C = stop and save.
   ~mark_rc_channel (0 = off, e.g. 7): an RC switch going above ~mark_rc_pwm (1700) marks.
"""
import csv
import datetime
import json
import math
import os
import threading

import rospy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import GPSRAW, RCIn, State
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, Float64MultiArray, UInt32
from std_srvs.srv import Trigger, TriggerResponse

from daga_simulation import path_simplify as ps

FIX_NAMES = {0: 'NO_GPS', 1: 'NO_FIX', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK_FLOAT', 6: 'RTK_FIXED',
             7: 'STATIC', 8: 'PPP'}
RANK = {'RTK_FIXED': 3, 'RTK_FLOAT': 2, 'DGPS': 1, '3D': 1}
NEED = {'rtk_fixed': 3, 'rtk_float': 2, '3d': 1}


def iso(t):
    return datetime.datetime.fromtimestamp(t).isoformat(timespec='milliseconds')


class FieldRecorder(object):
    def __init__(self):
        rospy.init_node('field_route_recorder')
        default = os.path.expanduser('~/field_routes')
        try:
            import rospkg
            default = os.path.join(rospkg.RosPack().get_path('daga_simulation'), 'results', 'field_routes')
        except Exception:
            pass
        P = rospy.get_param
        self.root = os.path.expanduser(P('~out_dir', default))
        self.name = str(P('~route_name', 'route'))
        self.min_sp = float(P('~min_spacing_m', 5.0))
        self.max_sp = float(P('~max_spacing_m', 10.0))
        self.tol = float(P('~tolerance_m', 0.3))
        self.merge_tol = float(P('~merge_tolerance_m', 0.5))
        self.accept = float(P('~acceptance_m', 0.5))
        self.quality = str(P('~quality', 'rtk_fixed')).lower()
        if self.quality not in NEED:
            rospy.logwarn('unknown ~quality %s -> rtk_fixed', self.quality)
            self.quality = 'rtk_fixed'
        self.fixed_hacc = float(P('~rtk_fixed_hacc_m', 0.05))
        self.float_hacc = float(P('~rtk_float_hacc_m', 0.5))
        self.status_s = float(P('~status_period_s', 3.0))
        self.mark_ch = int(P('~mark_rc_channel', 0))
        self.mark_pwm = int(P('~mark_rc_pwm', 1700))
        self.lock = threading.RLock()
        self.rec = None
        self.gpsraw, self.gpsraw_t = None, 0.0
        self.sats = None
        self.hdg = None
        self.speed = None
        self.state = None
        self.rc_high = False
        self.last_warn = 0.0
        S = rospy.Subscriber
        S('/mavros/global_position/raw/fix', NavSatFix, self.fix_cb, queue_size=50)
        S('/mavros/gpsstatus/gps1/raw', GPSRAW, self.gpsraw_cb, queue_size=1)
        S('/mavros/global_position/raw/satellites', UInt32, lambda m: setattr(self, 'sats', m.data), queue_size=1)
        S('/mavros/global_position/compass_hdg', Float64, lambda m: setattr(self, 'hdg', m.data), queue_size=1)
        S('/mavros/global_position/raw/gps_vel', TwistStamped,
          lambda m: setattr(self, 'speed', math.hypot(m.twist.linear.x, m.twist.linear.y)), queue_size=1)
        S('/mavros/state', State, lambda m: setattr(self, 'state', m), queue_size=1)
        if self.mark_ch > 0:
            S('/mavros/rc/in', RCIn, self.rc_cb, queue_size=5)
        # provisional waypoints for the live map: [0, N, lat1, lon1, ...] (latched)
        self.wp_pub = rospy.Publisher('/field_recorder/waypoints', Float64MultiArray, queue_size=1, latch=True)
        rospy.Timer(rospy.Duration(float(P('~provisional_period_s', 5.0))), self.provisional_tick)
        rospy.Service('/field_recorder/start', Trigger, self.srv_start)
        rospy.Service('/field_recorder/stop', Trigger, self.srv_stop)
        rospy.Service('/field_recorder/mark', Trigger, self.srv_mark)
        rospy.Timer(rospy.Duration(self.status_s), self.status_tick)
        rospy.on_shutdown(self.shutdown)
        rospy.logwarn('[field_recorder] READ-ONLY (never arms, never changes mode, never uploads). '
                      'quality >= %s, waypoints %.0f-%.0f m, output %s', self.quality.upper(),
                      self.min_sp, self.max_sp, self.root)
        if bool(P('~autostart', True)):
            self.start()

    def gpsraw_cb(self, m):
        self.gpsraw, self.gpsraw_t = m, rospy.get_time()

    # ------------------------------------------------------------------ quality
    def classify(self, m):
        """-> (fix_type or '', quality name, rank, h_acc)"""
        cov = m.position_covariance[0]
        hacc = math.sqrt(cov) if cov > 0 else None
        g = self.gpsraw
        if g is not None and rospy.get_time() - self.gpsraw_t < 2.0:
            name = FIX_NAMES.get(g.fix_type, str(g.fix_type))
            gh = g.h_acc / 1000.0 if g.h_acc else None
            return g.fix_type, name, RANK.get(name, 0), gh if gh is not None else hacc
        if m.status.status < 0:
            return '', 'NO_FIX', 0, hacc
        if hacc is None:
            return '', '3D_est', 1, None
        if hacc <= self.fixed_hacc:
            return '', 'RTK_FIXED_est', 3, hacc
        if hacc <= self.float_hacc:
            return '', 'RTK_FLOAT_est', 2, hacc
        return '', '3D_est', 1, hacc

    # ------------------------------------------------------------------ recording
    def start(self):
        with self.lock:
            if self.rec:
                return False, 'already recording into %s' % self.rec['dir']
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            d = os.path.join(self.root, '%s_%s' % (stamp, self.name))
            os.makedirs(d, exist_ok=True)
            f = open(os.path.join(d, 'raw_gps.csv'), 'w', newline='')
            w = csv.writer(f)
            w.writerow(['ros_time', 'utc_time', 'lat', 'lon', 'alt', 'fix_status', 'fix_type', 'fix_type_name',
                        'quality', 'satellites', 'hdop', 'vdop', 'h_acc_m', 'gps_h_acc_m', 'v_acc_m',
                        'heading_deg', 'ground_speed_mps', 'mode', 'armed', 'used', 'mark'])
            self.rec = dict(dir=d, f=f, w=w, rows=[], marks=[], t0=rospy.get_time(), n=0, n_used=0,
                            n_bad=0, dist=0.0, last_used=None, last_cand=None, cand=0, qual='', pending_mark=None,
                            cands=[])
        rospy.logwarn('[field_recorder] RECORDING -> %s', d)
        return True, d

    def fix_cb(self, m):
        if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)):
            return
        with self.lock:
            r = self.rec
            if not r:
                return
            t = rospy.get_time()
            ft, q, rank, hacc = self.classify(m)
            used = rank >= NEED[self.quality]
            r['n'] += 1
            r['qual'] = q
            mark = ''
            if r['pending_mark']:
                if used:
                    mark = r['pending_mark']
                    r['marks'].append(dict(t=t, lat=m.latitude, lon=m.longitude, source=mark))
                    r['pending_mark'] = None
                    rospy.logwarn('[field_recorder] MARK %d at %.8f, %.8f (%s)', len(r['marks']),
                                  m.latitude, m.longitude, mark)
            if used:
                r['n_used'] += 1
                if r['last_used']:
                    e, n = ps.to_enu(r['last_used'][0], r['last_used'][1], m.latitude, m.longitude)
                    r['dist'] += math.hypot(e, n)
                r['last_used'] = (m.latitude, m.longitude)
                if r['last_cand'] is None or math.hypot(*ps.to_enu(r['last_cand'][0], r['last_cand'][1],
                                                                   m.latitude, m.longitude)) >= 1.0:
                    r['last_cand'] = (m.latitude, m.longitude)
                    r['cand'] += 1
                    r['cands'].append((t, m.latitude, m.longitude))
            else:
                r['n_bad'] += 1
                if t - self.last_warn > 2.0:
                    self.last_warn = t
                    rospy.logwarn('[field_recorder] !!! GPS quality %s < %s: fix NOT used for waypoints !!!',
                                  q, self.quality.upper())
            g = self.gpsraw
            vcov = m.position_covariance[8]
            st = self.state
            row = ['%.3f' % t, iso(t), '%.9f' % m.latitude, '%.9f' % m.longitude, '%.3f' % m.altitude,
                   m.status.status, ft, FIX_NAMES.get(ft, '') if ft != '' else '', q,
                   (g.satellites_visible if g is not None else (self.sats if self.sats is not None else '')),
                   ('%.2f' % (g.eph / 100.0) if g is not None and g.eph != 65535 else ''),
                   ('%.2f' % (g.epv / 100.0) if g is not None and g.epv != 65535 else ''),
                   '%.3f' % math.sqrt(m.position_covariance[0]) if m.position_covariance[0] > 0 else '',
                   ('%.3f' % (g.h_acc / 1000.0) if g is not None and g.h_acc else ''),
                   '%.3f' % math.sqrt(vcov) if vcov > 0 else '',
                   '' if self.hdg is None else '%.1f' % self.hdg,
                   '' if self.speed is None else '%.3f' % self.speed,
                   st.mode if st else '', int(st.armed) if st else '', int(used), mark]
            r['w'].writerow(row)
            r['rows'].append(dict(t=t, lat=m.latitude, lon=m.longitude, fix_status=m.status.status,
                                  h_acc=None, gps_h_acc=None, fix_type=None, speed=self.speed, used=used))
            if r['n'] % 20 == 0:
                r['f'].flush()

    def publish_wps(self, latlon):
        self.wp_pub.publish(Float64MultiArray(data=[0.0, float(len(latlon))] + [v for p in latlon for v in p]))

    def provisional_tick(self, _):
        """Waypoints so far, from the 1 m candidates (cheap), for the live map."""
        with self.lock:
            r = self.rec
            if not r or len(r['cands']) < 2:
                return
            c = list(r['cands'])
            marks = [k['t'] for k in r['marks']]
        lat0, lon0 = c[0][1], c[0][2]
        en = [ps.to_enu(lat0, lon0, la, lo) for _, la, lo in c]
        keep = [min(range(len(c)), key=lambda i: abs(c[i][0] - mt)) for mt in marks]
        try:
            wps = ps.simplify(en, self.min_sp, self.max_sp, self.tol, smooth_m=0.0,
                              merge_tol=self.merge_tol, keep_idx=keep)
        except Exception:
            return
        self.publish_wps([ps.to_ll(lat0, lon0, w['e'], w['n']) for w in wps])
        with self.lock:
            if self.rec is r:
                r['provisional'] = len(wps)

    def mark(self, source):
        with self.lock:
            if not self.rec:
                return False, 'not recording'
            self.rec['pending_mark'] = source
        return True, 'mark set at the next good fix'

    def rc_cb(self, m):
        ch = self.mark_ch - 1
        if ch < len(m.channels):
            high = m.channels[ch] >= self.mark_pwm
            if high and not self.rc_high:
                self.mark('rc_ch%d' % self.mark_ch)
            self.rc_high = high

    def stop(self):
        with self.lock:
            r = self.rec
            if not r:
                return False, 'not recording'
            self.rec = None
        r['f'].close()
        with open(os.path.join(r['dir'], 'marks.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['mark', 'time', 'lat', 'lon', 'source'])
            for i, k in enumerate(r['marks'], 1):
                w.writerow([i, iso(k['t']), '%.9f' % k['lat'], '%.9f' % k['lon'], k['source']])
        good_rows = [x for x in r['rows'] if x['used']]
        summ = dict(route_name=self.name, folder=r['dir'], start_time=iso(r['t0']), end_time=iso(rospy.get_time()),
                    duration_s=round(rospy.get_time() - r['t0'], 1), quality_required=self.quality.upper(),
                    raw_fixes=r['n'], fixes_below_quality=r['n_bad'],
                    fixes_used=len(good_rows), driven_distance_m=round(r['dist'], 2), manual_marks=len(r['marks']),
                    readonly='never armed, never changed mode, never uploaded')
        with open(os.path.join(r['dir'], 'summary.json'), 'w') as f:
            json.dump(summ, f, indent=2)
        st = ps.make_from_rows(r['dir'], good_rows, prefix='field_waypoints', summary_key='field_waypoints',
                               min_spacing=self.min_sp, max_spacing=self.max_sp, tol=self.tol,
                               max_hacc=1e9, acceptance_m=self.accept, merge_tol=self.merge_tol,
                               mark_times=[k['t'] for k in r['marks']],
                               title='%s (%s)' % (os.path.basename(r['dir']), self.quality.upper()))
        msg = ('%d fixes (%d used) -> %s waypoints, spacing %s-%s m, max dev %s m: %s' %
               (r['n'], len(good_rows), st.get('waypoints'), st.get('spacing_min_m'), st.get('spacing_max_m'),
                st.get('deviation_max_m'), r['dir']))
        rospy.logwarn('[field_recorder] STOPPED. %s', msg)
        try:
            with open(os.path.join(r['dir'], 'field_waypoints.csv')) as fp:
                self.publish_wps([(float(x['lat']), float(x['lon'])) for x in csv.DictReader(fp)])
        except Exception:
            pass
        return True, msg

    def status_tick(self, _):
        with self.lock:
            r = self.rec
            if not r:
                return
            g = self.gpsraw
            sats = g.satellites_visible if g is not None else self.sats
            since = 0.0
            if r['last_cand'] and r['last_used']:
                since = math.hypot(*ps.to_enu(r['last_cand'][0], r['last_cand'][1], *r['last_used']))
            rospy.loginfo('[field_recorder] %s sats=%s | fixes %d (used %d, below quality %d) | driven %.1f m | '
                          'waypoints so far ~%s | marks %d | mode %s',
                          r['qual'] or '-', sats if sats is not None else '-', r['n'], r['n_used'], r['n_bad'],
                          r['dist'], r.get('provisional', '-'), len(r['marks']), self.state.mode if self.state else '-')

    def srv_start(self, _):
        ok, msg = self.start()
        return TriggerResponse(success=ok, message=msg)

    def srv_stop(self, _):
        ok, msg = self.stop()
        return TriggerResponse(success=ok, message=msg)

    def srv_mark(self, _):
        ok, msg = self.mark('service')
        return TriggerResponse(success=ok, message=msg)

    def shutdown(self):
        if self.rec:
            self.stop()


if __name__ == '__main__':
    FieldRecorder()
    rospy.spin()
