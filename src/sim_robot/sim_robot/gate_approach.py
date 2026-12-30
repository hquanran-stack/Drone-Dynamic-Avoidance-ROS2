"""Control in the measured gate's tangent/normal frame, in metres and radians."""
from math import atan2, cos, sin, sqrt


def approach(distance, side, altitude, reference, low, high, half_width, heading,
             side_speed, climb, speed_limit):
    # Leave a projected body radius and a margin at both posts. Account for
    # motion during controller response, not just the current center point.
    room = half_width - .37 - .13
    lateral = max(-.54, min(.54, -1.9*side - .32*side_speed))
    vertical = max(-.46, min(.46, 1.85*(reference-altitude) - .24*climb))
    error = atan2(sin(heading), cos(heading))
    turn = max(-1.45, min(1.45, 3.2*error))
    projected = side + .28*side_speed
    projected_z = altitude + .28*climb
    offset = max(abs(side),abs(projected))
    outside = offset > room or min(altitude, projected_z)<low or max(altitude, projected_z)>high
    # Approach while correcting. If the swept body would miss the aperture,
    # reserve room to stop before the frame, then translate to the center.
    runway = max(0.,distance-.60)
    forward = min(1.18,speed_limit)
    if abs(error) > .50 or room <= 0:
        forward = lateral = 0.
    elif offset > room and distance > .55 and distance < 1.05:
        # Do not try to slide across a post from a pinched corner. Recover
        # a short approach runway first. The controller checks the rear scan.
        forward = -min(.38, 1.2*(1.05-distance))
        lateral = 0. if distance < .85 else .52*lateral
    elif outside:
        correction_time = max(.35, offset/.48, abs(reference-altitude)/.38)
        forward = min(forward, runway/correction_time, sqrt(2.*1.25*runway))
    else:
        forward *= max(.45,1.-.8*abs(error)-.9*offset)
    return forward, lateral, vertical, turn
