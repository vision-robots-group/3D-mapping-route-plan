#!/usr/bin/env python3
import argparse
from pathlib import Path
import subprocess

import yaml


def main():
    parser = argparse.ArgumentParser(description='Replay the mapping bag or save the map.')
    parser.add_argument('action', choices=['replay', 'save'])
    parser.add_argument('--config', type=Path, default=Path('config.yaml'))
    args = parser.parse_args()
    config = args.config.expanduser().resolve()
    project = yaml.safe_load(config.read_text())
    settings = project['mapping']

    if args.action == 'replay':
        bag = settings['rosbag']
        slam = settings['slam_toolbox']
        path = config.parent / Path(bag['path']).expanduser()
        command = ['ros2', 'bag', 'play', '-s', bag['storage'], str(path),
                   '--rate', str(bag['rate']), '--read-ahead-queue-size', str(bag['read_ahead_queue_size']),
                   '--topics', slam['scan_topic'], '/tf', '/tf_static']
        if slam['use_sim_time']:
            command.append('--clock')
    else:
        save = settings['save']
        name = project['experiments']['exp_name']
        if not isinstance(name, str) or not name or Path(name).name != name or name in ('.', '..'):
            parser.error('experiments.exp_name must be a single folder name.')
        prefix = config.parent / 'maps' / '2D' / name / 'maze'
        prefix.parent.mkdir(parents=True, exist_ok=True)
        command = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-t', save['topic'],
                   '-f', str(prefix), '--fmt', save['image_format'], '--mode', save['mode'],
                   '--free', str(save['free_thresh']), '--occ', str(save['occupied_thresh'])]

    try:
        return subprocess.run(command).returncode
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
