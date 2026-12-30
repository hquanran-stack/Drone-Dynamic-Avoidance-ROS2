"""Attitude-aware pursuit limits for the Office simulator, radians and m/s."""
from math import atan2, asin, hypot, radians


def angles(q):
    return (atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y)),
            asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x)))),
            atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))


def pursuit_limits(roll, pitch, yaw_rate, speed, desired_yaw_rate, max_speed, edge):
    # In a coordinated turn the horizontal acceleration is v * yaw_rate.
    # Preserve yaw authority for reacquisition at hover and brake before turning.
    yaw_cap = min(2.15, 2.15/max(1., speed))
    yaw_cmd = max(-yaw_cap, min(yaw_cap, desired_yaw_rate))
    turn_cap = 2.15/max(.1, abs(yaw_rate), abs(desired_yaw_rate))
    tilt_fraction = min(1., max(0., (hypot(roll,pitch)-radians(12))/radians(14)))
    edge_fraction = min(1., max(0., (edge-.65)/.30))
    cap = min(max_speed*(1.-.64*tilt_fraction), max_speed*(1.-.55*edge_fraction), turn_cap)
    return cap, yaw_cmd
