#!/usr/bin/env python3
"""Write an RViz config for the demo: Nav2's default view plus the MPPI sample displays.

    python3 make_demo_rviz.py cpu|gpu BASE.rviz OUT.rviz

  cpu : MarkerArray /trajectories                         (stock MPPI candidate rollouts)
  gpu : MarkerArray /controller_server/gpu_mppi/samples   (GpuMPPI sampled rollouts)
        Path        /controller_server/gpu_mppi/trajectory (GpuMPPI best trajectory)

Existing displays on the same topic are switched on instead of duplicated.
"""
import sys

import yaml


def topic_display(cls, name, topic, extra=None):
    d = {
        'Class': cls,
        'Enabled': True,
        'Name': name,
        'Topic': {
            'Depth': 5,
            'Durability Policy': 'Volatile',
            'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable',
            'Value': topic,
        },
        'Value': True,
    }
    d.update(extra or {})
    return d


def walk(displays):
    for d in displays:
        yield d
        if isinstance(d.get('Displays'), list):
            yield from walk(d['Displays'])


def main():
    if len(sys.argv) != 4 or sys.argv[1] not in ('cpu', 'gpu'):
        sys.exit(__doc__)
    mode, base, out = sys.argv[1:]
    with open(base) as f:
        cfg = yaml.safe_load(f)
    displays = cfg['Visualization Manager']['Displays']

    wanted = []
    if mode == 'cpu':
        wanted.append(topic_display('rviz_default_plugins/MarkerArray',
                                    'MPPI sampled rollouts (CPU)', '/trajectories',
                                    {'Namespaces': {}}))
    else:
        wanted.append(topic_display('rviz_default_plugins/MarkerArray',
                                    'MPPI sampled rollouts (GPU)',
                                    '/controller_server/gpu_mppi/samples',
                                    {'Namespaces': {}}))
        wanted.append(topic_display('rviz_default_plugins/Path', 'GPU MPPI best trajectory',
                                    '/controller_server/gpu_mppi/trajectory',
                                    {'Color': '255; 0; 255', 'Line Style': 'Billboards',
                                     'Line Width': 0.03, 'Alpha': 1}))

    for w in wanted:
        topic = w['Topic']['Value']
        existing = [d for d in walk(displays)
                    if isinstance(d.get('Topic'), dict) and d['Topic'].get('Value') == topic]
        if existing:
            for d in existing:
                d['Enabled'] = True
                d['Value'] = True
        else:
            displays.append(w)

    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False, default_flow_style=False)


if __name__ == '__main__':
    main()
