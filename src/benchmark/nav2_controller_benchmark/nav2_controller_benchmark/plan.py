#!/usr/bin/env python3
"""Expand --set / --sweep options into one Nav2 params file per run.

Prints one tab-separated line per run:  <label> <TAB> <params_path>
Used by scripts/run_benchmark.sh; can also be run on its own:

    python3 -m nav2_controller_benchmark.plan --base nav2_params.yaml --outdir /tmp/p \\
        --label mppi --sweep FollowPath.batch_size=2000,10000 --repeat 2

Parameter keys are dotted paths. Without a node prefix they are looked up under
controller_server; a leading top-level node name selects another node:

    FollowPath.batch_size                    -> controller_server: FollowPath.batch_size
    local_costmap.local_costmap.resolution   -> local_costmap/local_costmap: resolution
"""
import argparse
import itertools
import os
import sys

import yaml


def _split_kv(text, what):
    if '=' not in text:
        sys.exit(f'{what} expects KEY=VALUE, got "{text}"')
    k, v = text.split('=', 1)
    return k.strip(), v.strip()


_warned = set()


def set_param(cfg, key, value):
    """Set a dotted parameter in a Nav2 params dict. Warns once if the key is new."""
    parts = key.split('.')
    if parts[0] not in cfg:                    # no node prefix -> controller_server
        parts.insert(0, 'controller_server')
    d = cfg
    while 'ros__parameters' not in d:          # nodes may be nested (local_costmap/local_costmap)
        if not parts or parts[0] not in d:
            sys.exit(f'cannot resolve parameter "{key}": no such node in the params file')
        d = d[parts.pop(0)]
    d = d['ros__parameters']
    for p in parts[:-1]:
        d = d.setdefault(p, {})
    if parts[-1] not in d and key not in _warned:
        _warned.add(key)
        print(f'warning: "{key}" is not in the base params file, adding it '
              f'(check for typos)', file=sys.stderr)
    d[parts[-1]] = value


def short(key):
    return key.split('.')[-1]


def build_runs(label, sweeps, repeat):
    """Cartesian product of all sweeps -> [(run_label, {key: value})]."""
    keys = [k for k, _ in sweeps]
    combos = list(itertools.product(*[vals for _, vals in sweeps])) if sweeps else [()]
    runs = []
    for combo in combos:
        suffix = ''.join(f'_{short(k)}{v}' for k, v in zip(keys, combo))
        runs.append((label + suffix, dict(zip(keys, combo))))
    return [r for r in runs for _ in range(repeat)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--base', required=True, help='base Nav2 params YAML')
    ap.add_argument('--outdir', required=True, help='where to write the per-run params files')
    ap.add_argument('--label', required=True)
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE')
    ap.add_argument('--sweep', action='append', default=[], metavar='KEY=V1,V2,...')
    ap.add_argument('--repeat', type=int, default=1)
    args = ap.parse_args()

    with open(args.base) as f:
        base = yaml.safe_load(f)

    fixed = [(k, yaml.safe_load(v)) for k, v in (_split_kv(s, '--set') for s in args.set)]
    sweeps = []
    for s in args.sweep:
        k, v = _split_kv(s, '--sweep')
        sweeps.append((k, [yaml.safe_load(x) for x in v.split(',') if x.strip()]))

    os.makedirs(args.outdir, exist_ok=True)
    for i, (label, overrides) in enumerate(build_runs(args.label, sweeps, args.repeat), 1):
        cfg = yaml.safe_load(yaml.safe_dump(base))          # deep copy
        for k, v in fixed + list(overrides.items()):
            set_param(cfg, k, v)
        path = os.path.join(args.outdir, f'{i:02d}_{label}.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(cfg, f, sort_keys=False)
        print(f'{label}\t{path}')


if __name__ == '__main__':
    main()
