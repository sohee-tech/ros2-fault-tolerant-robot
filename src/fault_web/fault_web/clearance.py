"""Rear and in-place-rotation clearance from one LaserScan, for display only (no ROS).

The Safe Resume Gate checks only the forward corridor. Nav2 BackUp / Spin recovery behaviours check the costmap
themselves, but nothing independent looks behind the robot or around it. This module makes that visible on the
monitor; it does not stop the robot and does not change the gate's decision.
Geometry matches safe_resume.yaml: laser 0.032 m behind the centre, corridor half width 0.155 m.
"""
import math

import numpy as np

LASER_X = -0.032
HALF_WIDTH = 0.155
FOOTPRINT_RADIUS = 0.113      # TurtleBot3 Burger 0.138 x 0.178 m body: half diagonal
REAR_WARN = 0.30              # display reference only: backing at 0.1 m/s needs about this much
ROTATE_WARN = FOOTPRINT_RADIUS + 0.05


def clearance(ranges, angle_min, angle_inc, range_min, laser_x=LASER_X, half_width=HALF_WIDTH):
    """{'rear_m', 'rotate_m', 'invalid'}: distances from the robot centre; None = no return in range (free).

    invalid: fraction of NaN rays (unknown space is never reported as free: rear/rotate become None and
    'invalid' tells the page that the value cannot be trusted).
    """
    r = np.asarray(ranges, dtype=float)
    if r.size == 0:
        return {'rear_m': None, 'rotate_m': None, 'invalid': 1.0}
    a = angle_min + angle_inc * np.arange(r.size)
    invalid = float(np.isnan(r).mean())
    known = ~np.isnan(r) & ~np.isposinf(r)
    d = np.maximum(r[known], range_min)        # closer than range_min is an obstacle, not free space
    x = laser_x + d * np.cos(a[known])
    y = d * np.sin(a[known])
    rear = -x[(x < 0.0) & (np.abs(y) <= half_width)]
    rot = np.hypot(x, y)
    return {'rear_m': round(float(rear.min()), 3) if rear.size else None,
            'rotate_m': round(float(rot.min()), 3) if rot.size else None, 'invalid': round(invalid, 3)}


def assess(c):
    """Korean text for the page, or None when nothing is near."""
    if c is None:
        return {'level': 'unknown', 'text': '스캔 없음'}
    if c['invalid'] > 0.1:
        return {'level': 'unknown', 'text': f'무효 레이 {c["invalid"] * 100:.0f}%: 확인 불가'}
    warn = []
    if c['rear_m'] is not None and c['rear_m'] < REAR_WARN:
        warn.append(f'후방 {c["rear_m"]:.2f} m')
    if c['rotate_m'] is not None and c['rotate_m'] < ROTATE_WARN:
        warn.append(f'회전 반경 {c["rotate_m"]:.2f} m')
    fmt = lambda v: '여유' if v is None or not math.isfinite(v) else f'{v:.2f} m'
    text = f'후방 {fmt(c["rear_m"])} · 회전 {fmt(c["rotate_m"])}'
    return {'level': 'warning' if warn else 'ok', 'text': ('근접: ' + ', '.join(warn)) if warn else text}
