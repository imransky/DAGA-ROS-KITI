#!/usr/bin/env python3
"""
make_executed_waypoints.py - EXECUTED WAYPOINTS from a recorded mission's executed path.

usage: make_executed_waypoints.py <mission_dir> [<mission_dir> ...]
                                  [--min 5] [--max 10] [--tol 0.3] [--merge-tol 0.5]
                                  [--max-hacc 0.5] [--accept 0.5]

  <mission_dir> = results/missions/<time>_mission<id>/ (needs executed_path.csv), or a field
  route folder results/field_routes/<time>_<name>/ (raw_gps.csv -> field_waypoints.*).
  A directory that holds mission folders (e.g. results/missions) is expanded.
Writes executed_waypoints.csv / .waypoints (QGC WPL 110, Mission Planner) / .gpx / .png
into the mission folder and adds 'executed_waypoints' to summary.json.
mission_recorder.py does the same automatically when a mission closes.
"""
import argparse
import os
import sys

try:
    from daga_simulation import path_simplify as ps
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
    from daga_simulation import path_simplify as ps


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dirs', nargs='+')
    ap.add_argument('--min', type=float, default=5.0, help='min spacing on straights [m]')
    ap.add_argument('--max', type=float, default=10.0, help='max spacing [m]')
    ap.add_argument('--tol', type=float, default=0.3, help='max deviation from the track [m]')
    ap.add_argument('--merge-tol', type=float, default=0.5,
                    help='max deviation allowed when merging short gaps [m] (= WP radius)')
    ap.add_argument('--max-hacc', type=float, default=0.5, help='drop fixes with worse h_acc [m]')
    ap.add_argument('--accept', type=float, default=0.5, help='acceptance radius in .waypoints [m]')
    ap.add_argument('--no-png', action='store_true')
    a = ap.parse_args()
    dirs = []
    for d in a.dirs:
        if any(os.path.exists(os.path.join(d, f)) for f in ('executed_path.csv', 'raw_gps.csv')):
            dirs.append(d)
        elif os.path.isdir(d):
            dirs += sorted(os.path.join(d, x) for x in os.listdir(d)
                           if any(os.path.exists(os.path.join(d, x, f)) for f in ('executed_path.csv', 'raw_gps.csv')))
    print('%-34s %6s %6s %4s %22s %16s' % ('mission', 'fixes', 'good', 'wps', 'spacing min/mean/max',
                                            'dev max/mean'))
    for d in dirs:
        if os.path.exists(os.path.join(d, 'raw_gps.csv')):      # field route folder
            st = ps.make_for_field_route(d, a.min, a.max, a.tol, a.accept, png=not a.no_png, merge_tol=a.merge_tol)
        else:
            st = ps.make_for_mission(d, a.min, a.max, a.tol, a.max_hacc, a.accept, png=not a.no_png,
                                     merge_tol=a.merge_tol)
        if not st or not st.get('waypoints'):
            print('%-34s %6s %6s %4s   (%s)' % (os.path.basename(d.rstrip('/')), st and st['raw_fixes'],
                                                st and st['good_fixes'], 0, st and st.get('note')))
            continue
        print('%-34s %6d %6d %4d %7s/%6s/%6s m %7s/%6s m' % (
            os.path.basename(d.rstrip('/')), st['raw_fixes'], st['good_fixes'], st['waypoints'],
            st['spacing_min_m'], st['spacing_mean_m'], st['spacing_max_m'],
            st['deviation_max_m'], st['deviation_mean_m']))


if __name__ == '__main__':
    main()
