"""Rear / rotation clearance (display only). No ROS."""
import math

from fault_web.clearance import ROTATE_WARN, assess, clearance

N = 360
INC = 2 * math.pi / N


def scan(points=(), default=math.inf):
    """Ranges seen from the laser for obstacles at (angle_deg, range)."""
    r = [default] * N
    for deg, d in points:
        r[int(deg) % N] = d
    return r


def test_empty_world_is_free():
    c = clearance(scan(), 0.0, INC, 0.12)
    assert c == {'rear_m': None, 'rotate_m': None, 'invalid': 0.0}
    assert assess(c)['level'] == 'ok'


def test_obstacle_behind_is_rear_not_front():
    c = clearance(scan([(180, 0.30)]), 0.0, INC, 0.12)       # laser is 0.032 m behind the centre
    assert math.isclose(c['rear_m'], 0.332, abs_tol=1e-3)
    assert assess(c)['level'] == 'ok'
    c = clearance(scan([(180, 0.20)]), 0.0, INC, 0.12)
    assert assess(c)['level'] == 'warning' and '후방' in assess(c)['text']
    front = clearance(scan([(0, 0.20)]), 0.0, INC, 0.12)
    assert front['rear_m'] is None                          # forward obstacle is the gate's job


def test_side_obstacle_limits_rotation_only():
    c = clearance(scan([(60, 0.16)]), 0.0, INC, 0.12)        # beside the front half: x > 0
    assert c['rear_m'] is None and c['rotate_m'] < ROTATE_WARN
    assert '회전' in assess(c)['text']


def test_too_close_and_nan_are_never_free():
    c = clearance(scan([(180, 0.01)]), 0.0, INC, 0.12)       # below range_min = at least as close as range_min
    assert math.isclose(c['rear_m'], 0.152, abs_tol=1e-3)
    c = clearance(scan(default=float('nan')), 0.0, INC, 0.12)
    assert c['invalid'] == 1.0 and assess(c)['level'] == 'unknown'
    assert assess(None)['level'] == 'unknown'
