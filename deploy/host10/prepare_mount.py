#!/usr/bin/env python3
"""Convert Host_10's camera-pose mount into the IMU-body bridge convention."""
from pathlib import Path
import argparse
import json

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vins-config', required=True)
    parser.add_argument('--bridge-config', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    storage = cv2.FileStorage(args.vins_config, cv2.FILE_STORAGE_READ)
    imu_from_optical = storage.getNode('body_T_cam0').mat()
    storage.release()
    if imu_from_optical is None or imu_from_optical.shape != (4, 4):
        raise ValueError('Expected body_T_cam0 in the existing VINS calibration')
    config = yaml.safe_load(Path(args.bridge_config).read_text())
    params = config['/vins_px4_bridge']['ros__parameters']
    body_flu_from_link = np.eye(4)
    body_flu_from_link[:3, :3] = Rotation.from_euler('xyz', [
        params['mount_roll_deg'], params['mount_pitch_deg'], params['mount_yaw_deg']],
        degrees=True).as_matrix()
    body_flu_from_link[:3, 3] = [params['mount_x'], params['mount_y'], params['mount_z']]
    optical_from_link = np.eye(4)
    optical_from_link[:3, :3] = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]
    body_flu_from_frd = np.diag([1., -1., -1., 1.])
    imu_from_body_frd = (imu_from_optical @ optical_from_link @
                         np.linalg.inv(body_flu_from_link) @ body_flu_from_frd)
    rotation = imu_from_body_frd[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5):
        raise ValueError('Invalid calibrated rotation')
    bridge = {'vins_px4_bridge': {'ros__parameters': {
        'fcu_position_imu_m': imu_from_body_frd[:3, 3].tolist(),
        'fcu_to_imu_q_xyzw': Rotation.from_matrix(rotation).as_quat().tolist(),
        'world_yaw_offset_deg': 90.0,
        'position_variance_m2': [float(params['position_stddev']) ** 2] * 3,
        'orientation_variance_rad2': [float(params['orientation_stddev_rad']) ** 2] * 3,
        'max_sample_age_sec': 0.25,
        'send_to_px4': False,
    }}}
    output = Path(args.output)
    output.write_text(yaml.safe_dump(bridge, sort_keys=False))
    output.with_suffix('.provenance.json').write_text(json.dumps({
        'vins_config': args.vins_config,
        'original_bridge_config': args.bridge_config,
        'mount_parameters': {k: v for k, v in params.items() if k.startswith('mount_')},
        'camera_link_to_infra1_translation_assumption_m': [0., 0., 0.],
        'world_conversion': 'preserve original ENU to NED-style Rz(90) Rx(180)',
        'hardware_verification_pending': True,
    }, indent=2))
    print(output)


if __name__ == '__main__':
    main()
