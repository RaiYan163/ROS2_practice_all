# YAML helpers for Cartesian EE pose sequences (open_manipulator_raiyan)

from __future__ import annotations

import os
from typing import Any, Dict, List, Tuple

import yaml

EE_YAML_VERSION = 1
EE_KIND = 'ee_pose_sequence'


def default_sequence_path() -> str:
    return os.path.join(
        os.path.expanduser('~'),
        '.ros',
        'open_manipulator_raiyan',
        'recordings',
        'ee_pose_sequence.yaml',
    )


def pose_dict(
    x: float, y: float, z: float,
    qx: float, qy: float, qz: float, qw: float,
) -> Dict[str, Any]:
    return {
        'position': {'x': float(x), 'y': float(y), 'z': float(z)},
        'orientation': {
            'x': float(qx),
            'y': float(qy),
            'z': float(qz),
            'w': float(qw),
        },
    }


def pose_from_dict(d: Dict[str, Any]) -> Tuple[float, float, float, float, float, float, float]:
    p = d['position']
    o = d['orientation']
    return (
        float(p['x']),
        float(p['y']),
        float(p['z']),
        float(o['x']),
        float(o['y']),
        float(o['z']),
        float(o['w']),
    )


def save_sequence(
    path: str,
    frame_id: str,
    initial: Dict[str, Any],
    targets: List[Dict[str, Any]],
) -> None:
    data: Dict[str, Any] = {
        'version': EE_YAML_VERSION,
        'kind': EE_KIND,
        'frame_id': frame_id,
        'initial': initial,
        'targets': list(targets),
    }
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=False)


def load_sequence(path: str) -> Tuple[str, Dict[str, Any], List[Dict[str, Any]]]:
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if data.get('kind') != EE_KIND:
        raise ValueError(f"Expected kind {EE_KIND!r}, got {data.get('kind')!r}")
    return str(data['frame_id']), dict(data['initial']), list(data.get('targets') or [])
