# YAML helpers for joint poses, motions, and playlists (open_manipulator_raiyan)

from __future__ import annotations

import os
from typing import Any, Dict, List, Tuple

import yaml

ARM_JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT_NAME = 'gripper_left_joint'
FULL_JOINT_NAMES = ARM_JOINT_NAMES + [GRIPPER_JOINT_NAME]

YAML_VERSION = 1


def ensure_storage_layout(base_dir: str) -> Tuple[str, str, str]:
    poses = os.path.join(base_dir, 'poses')
    motions = os.path.join(base_dir, 'motions')
    playlists = os.path.join(base_dir, 'playlists')
    for d in (poses, motions, playlists):
        os.makedirs(d, exist_ok=True)
    return poses, motions, playlists


def pose_path(base_dir: str, slot: int) -> str:
    poses, _, _ = ensure_storage_layout(base_dir)
    return os.path.join(poses, f'pose_{int(slot)}.yaml')


def motion_path(base_dir: str, slot: int) -> str:
    _, motions, _ = ensure_storage_layout(base_dir)
    return os.path.join(motions, f'motion_{int(slot)}.yaml')


def playlist_path(base_dir: str, slot: int) -> str:
    _, _, playlists = ensure_storage_layout(base_dir)
    return os.path.join(playlists, f'playlist_{int(slot)}.yaml')


def save_pose(
    path: str,
    arm: List[float],
    gripper: float,
    slot: int,
) -> None:
    data: Dict[str, Any] = {
        'version': YAML_VERSION,
        'kind': 'pose',
        'slot': int(slot),
        'joint_names': list(FULL_JOINT_NAMES),
        'positions': list(arm) + [float(gripper)],
    }
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)


def load_pose(path: str) -> Tuple[List[float], float]:
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    pos = data['positions']
    if len(pos) != 5:
        raise ValueError('pose must have 5 positions')
    return pos[:4], float(pos[4])


def save_motion(
    path: str,
    waypoints: List[Dict[str, Any]],
    slot: int,
) -> None:
    data: Dict[str, Any] = {
        'version': YAML_VERSION,
        'kind': 'motion',
        'slot': int(slot),
        'arm_joint_names': list(ARM_JOINT_NAMES),
        'gripper_joint_name': GRIPPER_JOINT_NAME,
        'waypoints': waypoints,
    }
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)


def load_motion(path: str) -> List[Dict[str, Any]]:
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return list(data['waypoints'])


def save_playlist(path: str, items: List[Dict[str, Any]], slot: int) -> None:
    data: Dict[str, Any] = {
        'version': YAML_VERSION,
        'kind': 'playlist',
        'slot': int(slot),
        'pause_between_sec': 0.5,
        'items': items,
    }
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)


def load_playlist(path: str) -> Tuple[List[Dict[str, Any]], float]:
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    pause = float(data.get('pause_between_sec', 0.5))
    return list(data['items']), pause
