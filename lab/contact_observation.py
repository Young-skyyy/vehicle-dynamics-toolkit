"""Optional left-limit estimate for paired replays with a held steering angle."""

import math

from vehicle_dynamics_toolkit.planar_contact import (
    patches,
    relaxation_time,
    rolling_fraction,
)
from vehicle_dynamics_toolkit.vehicle import calc_resistance


def constrained_ay(car, cfg, step):
    """Recover CG ay on the two-axle lateral constraint, or return None.

    The contact solve uses axes frozen at the substep start. A later change
    of basis can turn a zero lateral slip into a spurious support-force sign.
    Reconstruct only the output, never feed the constrained state back.
    """
    if cfg.rolling_cg_height or not step.contacts:
        return None
    last = step.contacts[-1]
    q = step.end.state
    if (
        q.vx <= 0
        or last.stopped
        or last.captured
        or last.pivot_offset is not None
        or last.time + last.duration < step.start_time + step.dt - 1e-12
    ):
        return None
    # Interior disk reactions with positive longitudinal motion certify the
    # longitudinal lower face and zero lateral slip in the solve frame.
    forces = last.forces
    turn = q.psi - last.initial.psi
    x = q.vx * math.cos(turn) - q.vy * math.sin(turn)
    y = q.vy * math.cos(turn) + q.vx * math.sin(turn)
    for patch, fx, fy in (
        (last.front, forces.front_x, forces.front_y),
        (last.rear, forces.rear_x, forces.rear_y),
    ):
        u, v = patch.velocity(x, y, q.r)
        if (
            u <= 0
            or math.hypot(fx, fy) >= patch.limit
            or abs(v) > 1e-10
            or abs(patch.c * fx + patch.s * fy - patch.lower) > 1e-8
        ):
            return None

    a, b, m, inertia = car.cg_to_front, car.cg_to_rear, car.mass, car.yaw_inertia
    length = a + b
    cmd = step.command
    k = math.tan(cmd.steer) / length
    rate = k * q.vx
    rolling_state = q._replace(vy=b * rate, r=rate)
    front, rear = patches(car, cfg, rolling_state, cmd)
    contact = 1 - rolling_fraction(relaxation_time(car, cfg, rolling_state, cmd), cfg)
    if contact <= 0:
        return None
    # With vy=b*r and r=k*vx, eliminate the unknown lateral reactions using
    # longitudinal, lateral and yaw balance. Rolling lateral demand is zero.
    drive = front.lower / front.c + rear.lower - calc_resistance(car, q.vx)
    dv = drive / (m + k * k * (inertia + m * b * b))
    ay = b * k * dv + rate * q.vx
    front_y = (inertia * k * dv + m * b * ay) / length
    rear_y = m * ay - front_y
    for patch, lateral in ((front, front_y), (rear, rear_y)):
        required = (lateral - patch.s * patch.lower) / (patch.c * contact)
        if math.hypot(patch.lower, required) > patch.limit:
            return None
    return ay
