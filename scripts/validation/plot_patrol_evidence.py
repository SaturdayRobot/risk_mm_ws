#!/usr/bin/env python3
"""Plot a frozen patrol's measured trace, without changing its validation status."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--validation', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    session = json.loads(args.session.read_text())
    validation = json.loads(args.validation.read_text())
    folder = Path(session['report_dir']).resolve()
    if args.validation.resolve().parent != folder:
        raise ValueError('validation must belong to the selected session')
    trace_file = Path(validation['trace_file']).resolve()
    if trace_file.parent != folder:
        raise ValueError('trace must belong to the selected session')
    selected = session['selected_inputs']
    world = Path(selected['world_file'])
    metadata_file = Path(selected['world_metadata_file'])
    patrol_file = Path(selected['patrol_file'])
    metadata = json.loads(metadata_file.read_text())
    patrol = yaml.safe_load(patrol_file.read_text())
    if digest(world) != metadata['world_sha256'] or patrol['world_sha256'] != digest(world):
        raise ValueError('frozen world, metadata and task identity differ')
    mission_id = validation['mission_id']
    rows = [json.loads(line) for line in trace_file.read_text().splitlines()]
    rows = [r for r in rows if r['mission_id'] == mission_id]
    if len(rows) < 2:
        raise ValueError('at least two actual mission samples are required')
    times = np.array([r['ros_s'] for r in rows], dtype=float)
    states = np.array([r['state'] for r in rows], dtype=float)
    if states.shape != (len(rows), 9) or not np.isfinite(states).all() or not np.isfinite(times).all() or (np.diff(times) <= 0).any():
        raise ValueError('invalid measured state sequence or nonincreasing ROS time')
    args.report_dir.mkdir(parents=True, exist_ok=False)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    def scene(ax):
        for box in metadata['collision_boxes']:
            size = np.array(box['size'])
            low = np.array(box['center']) - size / 2.
            overhead = low[2] > .65
            ax.add_patch(Rectangle(low[:2], *size[:2],
                                  facecolor='#cc963c' if overhead else '#75909a',
                                  edgecolor='none', alpha=.48 if overhead else .62))
        ax.plot(states[:, 0], states[:, 1], color='#125ca4', linewidth=1., label='Measured base centre')
        ax.scatter(states[0, 0], states[0, 1], marker='s', c='#178546', s=40, zorder=4, label='Measured start')
        ax.scatter(states[-1, 0], states[-1, 1], marker='x', c='#bd2739', s=40, zorder=4, label='Last measured state')
        # Task locations identify intended visits; they are not route segments.
        goals = np.array([g['base'][:2] for g in patrol['goals']])
        ax.scatter(goals[:, 0], goals[:, 1], facecolors='none', edgecolors='#8d397e', s=15, linewidths=.7)
        ax.set_aspect('equal')
        ax.set(xlabel='World x (m)', ylabel='World y (m)')
        ax.grid(alpha=.15)

    status = validation['status']
    mission = validation.get('mission') or {}
    title = f"Actual COUPLED patrol: {status}; visited {mission.get('visited', '?')}/{len(patrol['goals'])}"
    fig, ax = plt.subplots(figsize=(14, 10))
    scene(ax)
    bounds = metadata['map_bounds']
    ax.set(xlim=bounds[:2], ylim=bounds[2:4], title=title)
    ax.legend(loc='upper left', fontsize=8)
    fig.text(.5, .015, 'Top view of equipment AABBs: blue-grey lower bodies; amber elevated geometry. Circles: intended task locations.', ha='center', fontsize=8)
    fig.tight_layout(rect=(0, .03, 1, 1))
    fig.savefig(args.report_dir/'measured_full_route.png', dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    regions = [('Lower service bay', (-8.5, 2., -14., -9.)),
               ('Duct service aisle', (10., 19., -6.2, -2.7)),
               ('Upper maintenance aisle', (-11., -3., 2.7, 6.))]
    for ax, (name, limits) in zip(axes, regions):
        scene(ax)
        ax.set(xlim=limits[:2], ylim=limits[2:], title=name)
    fig.suptitle(title + '\nMeasured base trace and projected equipment; projection is not a collision certificate', fontsize=11)
    fig.tight_layout()
    fig.savefig(args.report_dir/'measured_work_areas.png', dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(14, 8), sharex=True)
    for i, ax in enumerate(axes.flat):
        ax.plot(times-times[0], states[:, 3+i], linewidth=.8)
        ax.set(ylabel=f'q{i+1} (rad)')
        ax.grid(alpha=.2)
    for ax in axes[-1]:
        ax.set_xlabel('Elapsed ROS time (s)')
    fig.suptitle(title + '\nMeasured joint positions; no joint-speed acceptance inferred', fontsize=11)
    fig.tight_layout()
    fig.savefig(args.report_dir/'measured_arm_positions.png', dpi=160)
    plt.close(fig)
    evidence = {'status': 'generated', 'actual_validation_status': status,
                'scope': __doc__, 'mission_id': mission_id, 'samples': len(rows),
                'execution_completed': validation.get('execution_completed', False),
                'input_sha256': {str(p): digest(p) for p in
                                 [args.session, args.validation, trace_file, world, metadata_file, patrol_file]},
                'figures': ['measured_full_route.png', 'measured_work_areas.png', 'measured_arm_positions.png'],
                'continuous_safety_claim': False}
    (args.report_dir/'report.json').write_text(json.dumps(evidence, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({k: evidence[k] for k in ['status', 'actual_validation_status', 'samples']}))


if __name__ == '__main__':
    main()
