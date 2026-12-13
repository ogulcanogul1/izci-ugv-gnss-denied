#!/usr/bin/env python3
"""Headless İZCİ v2.0 V&V Suite (V2-S1..S4) özet doğrulama betiği."""

import argparse
import json
import os


DEFAULT_SCENARIOS = [
    {
        'id': 'V2-S1',
        'name': 'SLAM Mud-Strip Loop Closure',
        'command': (
            'ros2 launch izci_bringup izci_tactical_autonomy.launch.py '
            'mode:=slam headless:=true use_rviz:=false'
        ),
        'gate': 'ate_rmse_m < 0.15 and ate_rmse_m <= 0.40 * odom_ate_rmse_m',
    },
    {
        'id': 'V2-S2',
        'name': 'GridSearch (Dijkstra vs A*) vs SmacPlanner2D',
        'command': 'colcon test --packages-select izci_navigation',
        'gate': '10/10 valid paths, A* expanded_nodes <= 0.65 * Dijkstra',
    },
    {
        'id': 'V2-S3',
        'name': 'Dynamic Barricade Rerouting & Raytrace Clearing',
        'command': (
            'ros2 launch izci_bringup izci_tactical_autonomy.launch.py '
            'mode:=localization controller:=mppi headless:=true use_rviz:=false'
        ),
        'gate': 'collision_count == 0 and min_obstacle_clearance_m >= 0.08',
    },
    {
        'id': 'V2-S4',
        'name': 'AMCL Kidnapped Recovery & BT Dead-End BackUp',
        'command': (
            'ros2 launch izci_bringup izci_tactical_autonomy.launch.py '
            'mode:=localization planner:=izci_astar controller:=izci_rpp '
            'headless:=true use_rviz:=false'
        ),
        'gate': 'waypoints_completed >= 2 and collision_count == 0',
    },
]


def main():
    parser = argparse.ArgumentParser(description='IZCI v2.0 Nav V&V Suite')
    parser.add_argument(
        '--out-dir',
        default='src/izci_ugv/docs/results/nav_vv',
        help='Output directory for V&V summary files',
    )
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    summary_path = os.path.join(args.out_dir, 'vv_nav_summary.json')
    with open(summary_path, 'w', encoding='utf-8') as f:
        json.dump({'scenarios': DEFAULT_SCENARIOS}, f, indent=2)

    print(f'Wrote v2.0 V&V suite manifest to {summary_path}')


if __name__ == '__main__':
    main()
