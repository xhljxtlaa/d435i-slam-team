#!/usr/bin/env python3
"""Create a per-run VINS config with absolute paths resolved on this computer."""
import argparse
import re
import shutil
from pathlib import Path


def prepare(ws, run, source_config=None):
    ws = Path(ws).resolve()
    run = Path(run).resolve()
    run.mkdir(parents=True, exist_ok=True)
    (run / 'pose_graph').mkdir(exist_ok=True)
    source = Path(source_config).resolve() if source_config else ws / 'config/d435i/depth_imu.yaml'
    text = source.read_text()
    for key in ('cam0_calib', 'cam1_calib'):
        match = re.search(r'^' + key + r':\s*["\']?([^"\'\n#]+)', text, re.M)
        if match is None:
            raise ValueError('Missing ' + key)
        camera = source.parent / match.group(1).strip()
        name = key + '.yaml'
        shutil.copy2(camera, run / name)
        text = re.sub(r'^' + key + r':.*$', key + ': "' + name + '"', text, flags=re.M)
    for key, value in [('output_path', str(run) + '/'),
                       ('pose_graph_save_path', str(run / 'pose_graph') + '/')]:
        text, count = re.subn(r'^' + key + r':.*$', key + ': "' + value + '"', text, flags=re.M)
        if count != 1:
            raise ValueError('Expected exactly one ' + key)
    config = run / source.name
    config.write_text(text)
    return config


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True)
    parser.add_argument('--config', help='Source VINS configuration and its camera calibration files')
    args = parser.parse_args()
    print(prepare(Path(__file__).resolve().parents[1], args.run_dir, args.config))
