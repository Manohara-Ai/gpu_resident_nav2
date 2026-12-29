#!/usr/bin/env python3
"""Print one table comparing saved benchmark runs (results/*.json)."""
import argparse
import glob
import json
import os

from nav2_controller_benchmark import report as rp


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('dir', nargs='?', default='results')
    ap.add_argument('--prefix', default='', help='only runs whose label starts with this')
    ap.add_argument('--no-color', action='store_true')
    args = ap.parse_args()
    if args.no_color:
        rp.set_color(False)

    runs = []
    for path in glob.glob(os.path.join(args.dir, '*.json')):
        with open(path) as fh:
            r = json.load(fh)
        if r['label'].startswith(args.prefix):
            runs.append(r)
    if not runs:
        print(f'No matching JSON files in {args.dir}')
        return

    def num_or_big(v):
        try:
            return int(v)
        except (TypeError, ValueError):
            return 10 ** 12

    def sort_key(r):
        return (r['label'].split('_')[0], num_or_big(r.get('batch_size')),
                num_or_big(r.get('time_steps')), num_or_big(r.get('iteration_count')),
                r.get('timestamp', ''))

    runs.sort(key=sort_key)
    print(rp.compare_table(runs))


if __name__ == '__main__':
    main()
