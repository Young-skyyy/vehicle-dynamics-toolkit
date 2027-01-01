"""Forward-drive planar bicycle, SI, body x forward and y left.

The axle friction circles constrain forces before the rigid-body equations.
Low-speed motion uses constrained axle impulses, without a reverse gear.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Literal, NamedTuple

from .planar_contact import (
    Contact,
    contact_load,
    patches,
    pivot,
    relaxation_time,
    resolve,
    rolling_fraction,
)
from .vehicle import G, Vehicle, calc_resistance, calc_wheel_force

if TYPE_CHECKING:
    from .simulation import DriverInput


@dataclass(frozen=True)
class WheelForces:
    """Delivered axle longitudinal forces in wheel axes, N, before road loads."""

    front_fx_n: float
    rear_fx_n: float
    steer: float = 0.0

    def __post_init__(self) -> None:
        if not all(map(math.isfinite, (self.front_fx_n, self.rear_fx_n, self.steer))) or abs(self.steer) > 0.7:
            raise ValueError("finite wheel forces and steering within +/-0.7 rad required")


@dataclass(frozen=True)
class PlanarConfig:
    """Static loads by default, constant friction, front fractions of each request."""

    mu: float = 1.0
    front_drive: float = 0.5
    front_brake: float | Literal["load"] = 0.6
    max_step: float = 0.005
    contact_time: float = 0.005  # uncalibrated constitutive crossover, seconds
    rolling_cg_height: float = 0.0  # m, optional quasi-static axle load transfer

    def __post_init__(self) -> None:
        if not math.isfinite(self.rolling_cg_height) or self.rolling_cg_height < 0:
            raise ValueError("rolling_cg_height must be finite and non-negative")
        if not math.isfinite(self.mu) or self.mu < 0:
            raise ValueError("mu must be finite and non-negative")
        if not 0 <= self.front_drive <= 1:
            raise ValueError("front drive fraction must be in [0, 1]")
        if self.front_brake != "load" and (
            isinstance(self.front_brake, str) or not 0 <= self.front_brake <= 1
        ):
            raise ValueError("front_brake must be in [0, 1] or 'load'")
        if not math.isfinite(self.contact_time) or self.contact_time < 1e-5:
            raise ValueError("contact_time must be finite and at least 1e-5 seconds")
        if not 0.00001 <= self.max_step <= 0.01:
            raise ValueError("max_step must be in [1e-5, 0.01] seconds")

    def brake_fraction(self, normal: float, weight: float) -> float:
        """Front share of pedal demand, before combining drive and limiting."""
        return normal / weight if self.front_brake == "load" else self.front_brake


class Motion(NamedTuple):
    """World position and heading, body velocities and yaw rate."""

    x: float
    y: float
    psi: float
    vx: float
    vy: float
    r: float


@dataclass(frozen=True)
class Axle:
    """Wheel-frame demand and delivered forces, with body-frame projections."""

    slip: float
    normal: float
    limit: float
    requested_x: float
    requested_y: float
    scale: float
    fx: float
    fy: float
    body_x: float
    body_y: float


@dataclass(frozen=True)
class Evaluation:
    state: Motion
    derivative: Motion
    front: Axle
    rear: Axle
    resistance: float
    fx: float
    fy: float
    moment: float
    ax: float
    ay: float
    power: float

    def sensor(self, x: float = 0, y: float = 0) -> tuple[float, float]:
        """Ideal level body-aligned accelerometer at (x, y) from the CG."""
        alpha = self.derivative.r
        r2 = self.state.r**2
        return self.ax - alpha * y - r2 * x, self.ay + alpha * x - r2 * y


@dataclass(frozen=True)
class PlanarStep:
    """Last accepted zero-order hold. Linear impulse is in world coordinates."""

    start_time: float
    dt: float
    command: DriverInput | WheelForces
    start: Evaluation
    end: Evaluation
    substeps: int
    impulse_x: float
    impulse_y: float
    angular_impulse: float
    work: float
    min_scale: float
    contacts: tuple[Contact, ...] = ()
    # Positive wheel-axis braking only. Net wheel inputs do not identify brakes.
    brake_impulse_ns: float | None = None

    @staticmethod
    def mean_acceleration(steps: list[PlanarStep], mass: float, *,
                          heading: float = 0.0) -> tuple[float, float]:
        """CG impulse / (mass * window duration), in one fixed frame.

        Supply complete contiguous steps with boundaries at both sample times.
        heading=0 gives world axes. Pass the last heading for end-fixed axes.
        """
        if not steps or not math.isfinite(mass) or mass <= 0 or not math.isfinite(heading):
            raise ValueError("a nonempty window, positive mass and finite heading required")
        for a, b in itertools.pairwise(steps):
            if a.start_time + a.dt != b.start_time or a.end.state != b.start.state:
                raise ValueError("window requires contiguous steps from one trajectory")
        denominator = mass * math.fsum(s.dt for s in steps)
        x = math.fsum(s.impulse_x for s in steps) / denominator
        y = math.fsum(s.impulse_y for s in steps) / denominator
        c, s = math.cos(heading), math.sin(heading)
        return c * x + s * y, c * y - s * x

    @property
    def stop_time(self) -> float | None:
        """First transition to rest in this step, excluding pre-existing hold."""
        return next((c.time + c.moving for c in self.contacts if c.stopped and c.moving > 0), None)


class _Demand(NamedTuple):
    slip: float
    requested_x: float
    requested_y: float
    c: float
    s: float


def _demand(vx, vy, angle, stiffness, request) -> _Demand:
    c, s = math.cos(angle), math.sin(angle)
    forward = c * vx + s * vy
    slip = math.atan2(c * vy - s * vx, abs(forward))
    return _Demand(slip, request, -stiffness * slip, c, s)


def _axle(inputs, normal, mu) -> Axle:
    slip, request, lateral, c, s = inputs
    demand = math.hypot(request, lateral)
    limit = mu * normal
    scale = limit / demand if demand > limit else 1.0
    fx, fy = request * scale, lateral * scale
    return Axle(slip, normal, limit, request, lateral, scale, fx, fy,
                c * fx - s * fy, s * fx + c * fy)


def _prescribed_axle(demand, normal, mu):
    """Keep observed Fx fixed. Only modeled lateral demand can be limited."""
    slip, fx, lateral, c, s = demand
    limit = mu * normal
    if abs(fx) > limit:
        raise ValueError("delivered wheel force outside the configured friction circle")
    available = math.sqrt((limit - abs(fx)) * (limit + abs(fx)))
    scale = available / abs(lateral) if abs(lateral) > available else 1.0
    fy = lateral * scale
    return Axle(slip, normal, limit, fx, lateral, scale, fx, fy,
                c * fx - s * fy, s * fx + c * fy)


def _prescribed_load(weight, a, b, height, mu, front, rear):
    """Enumerate pitch equilibria with measured longitudinal forces held fixed.

    For z = |front Fy|, Nf = base + slope*z. The friction residual
    hypot(Fx,z) - mu*Nf is convex. Split at its minimum, since both
    crossings (even for small CG height) may be physically admissible.
    """
    fx, rx = front.requested_x, rear.requested_x
    demand = abs(front.requested_y)
    length = a + b
    base = (weight * b - height * (front.c * fx + rx)) / length
    slope = height * front.s * math.copysign(1.0, front.requested_y) / length
    k = mu * slope
    if not all(map(math.isfinite, (base, slope, k, demand))):
        raise ValueError("nonfinite prescribed-force pitch balance")

    def residual(z):
        return math.hypot(fx, z) - mu * (base + slope * z)

    cuts = [0.0, demand]
    if 0 < k < 1:
        minimum = abs(fx) * k / math.sqrt((1 - k) * (1 + k))
        if 0 < minimum < demand:
            cuts.insert(1, minimum)
    if fx == 0 and k == 1 and base == 0 and demand and abs(rx) < mu * weight:
        raise ValueError("non-unique prescribed-force pitch equilibrium")

    # Unsaturated demand and every saturated boundary are separate candidates.
    roots = {demand} if residual(demand) <= 0 else set()
    for lo, hi in itertools.pairwise(cuts):
        left, right = residual(lo), residual(hi)
        if left == 0:
            roots.add(lo)
        if right == 0:
            roots.add(hi)
        if not (left < 0 < right or right < 0 < left):
            continue
        for _ in range(80):
            mid = (lo + hi) / 2
            value = residual(mid)
            if mid == lo or mid == hi or value == 0:
                break
            if (value < 0) == (left < 0):
                lo = mid
            else:
                hi = mid
        roots.add(mid)

    feasible = []
    lift = max(base, base + slope * demand) <= 0 or min(base, base + slope * demand) >= weight
    for z in roots:
        n = base + slope * z
        if not 0 < n < weight:
            lift = True
            continue
        if abs(rx) > mu * (weight - n) or abs(fx) > mu * n:
            continue
        if z < demand and abs(residual(z)) > 1e-8:
            raise ArithmeticError("unresolved prescribed-force friction boundary")
        feasible.append(n)
    if not feasible:
        if lift:
            raise ValueError("axle lift: no two-axle pitch equilibrium")
        raise ValueError("no feasible prescribed-force pitch and friction equilibrium")
    if len(feasible) > 1:
        raise ValueError("non-unique prescribed-force pitch equilibrium")
    return feasible[0]


def _rolling_load(weight, a, b, height, mu, front, rear):
    """Solve pitch balance exactly on each affine force-limiting interval."""
    length = a + b
    fx = front.c * front.requested_x - front.s * front.requested_y
    rx = rear.requested_x
    f = math.hypot(front.requested_x, front.requested_y)
    r = math.hypot(rx, rear.requested_y)

    def residual(n):
        x = fx * min(1.0, mu * n / f) if f else 0.0
        x += rx * min(1.0, mu * (weight - n) / r) if r else 0.0
        return length * n - weight * b + height * x

    # mu*height < min(a,b) brackets the root and ensures positive
    # slope even if both force derivatives attain their worst signs.
    lo = 0.0
    left = residual(lo)
    for hi in sorted((min(weight, f / mu), max(0.0, weight - r / mu), weight)):
        right = residual(hi)
        if right >= 0:
            return lo + (hi - lo) * (-left / (right - left))
        lo, left = hi, right
    raise ArithmeticError("rolling load transfer has no two-axle equilibrium")


def _load_braking(car, config, front, rear, drive, front_brake, rear_brake):
    """One scalar pitch solve, with wheel demands rebuilt at each candidate."""
    weight = car.mass * G
    length = car.cg_to_front + car.cg_to_rear
    # Saturated force derivative has orthogonal radial and tangential parts.
    # This sufficient slope bound is conservative; never assume an affine law.
    slope = max(abs(front_brake), abs(rear_brake)) / weight
    if 2 * config.rolling_cg_height * math.hypot(config.mu, slope) >= length:
        raise ValueError("load braking outside guaranteed unique rolling pitch domain")

    def trial(n):
        share = config.brake_fraction(n, weight)
        f = front._replace(requested_x=config.front_drive * drive - share * front_brake)
        r = rear._replace(requested_x=(1 - config.front_drive) * drive - (1 - share) * rear_brake)
        axles = _axle(f, n, config.mu), _axle(r, weight - n, config.mu)
        return axles, axles[0].body_x + axles[1].body_x

    return contact_load(car, config, trial, branch="rolling")


def evaluate(car: Vehicle, config: PlanarConfig, q: Motion, u: DriverInput | WheelForces,
             *, _rolling_only: bool = False) -> Evaluation:
    """Compute all forces and derivatives at a single stage, without mutation."""
    if not all(map(math.isfinite, q)):
        raise ValueError("planar kernel requires finite state")
    a, b, m = car.cg_to_front, car.cg_to_rear, car.mass
    if isinstance(u, WheelForces):
        if relaxation_time(car, config, q, u) < config.contact_time:
            raise ValueError("wheel forces require forward rolling")
        fd = _demand(q.vx, q.vy + a * q.r, u.steer, car.cornering_stiffness_f, u.front_fx_n)
        rd = _demand(q.vx, q.vy - b * q.r, 0, car.cornering_stiffness_r, u.rear_fx_n)
        height = config.rolling_cg_height
        nf, nr = m * G * b / (a + b), m * G * a / (a + b)
        if height:
            nf = _prescribed_load(m * G, a, b, height, config.mu, fd, rd)
            nr = m * G - nf
        front = _prescribed_axle(fd, nf, config.mu)
        rear = _prescribed_axle(rd, nr, config.mu)
        if height and abs((a + b) * nf - m * G * b + height * (front.body_x + rear.body_x)) > 1e-7:
            raise ArithmeticError("unresolved prescribed-force pitch balance")
        return _balance(car, q, front, rear, calc_resistance(car, q.vx))
    # Zero throttle gives zero drive at every gear and rpm in this torque model.
    drive = 0.0 if u.throttle == 0 else calc_wheel_force(car, max(0.0, q.vx), u.throttle)
    brake = u.brake * m * G * 0.8
    front_v = q.vx * math.cos(u.steer) + (q.vy + a * q.r) * math.sin(u.steer)
    front_brake = math.copysign(brake, front_v) if front_v else 0.0
    rear_brake = math.copysign(brake, q.vx) if q.vx else 0.0
    nf, nr = m * G * b / (a + b), m * G * a / (a + b)
    share = config.brake_fraction(nf, m * G)
    fd = _demand(q.vx, q.vy + a * q.r, u.steer, car.cornering_stiffness_f,
                 config.front_drive * drive - share * front_brake)
    rd = _demand(q.vx, q.vy - b * q.r, 0, car.cornering_stiffness_r,
                 (1 - config.front_drive) * drive - (1 - share) * rear_brake)
    coupled = config.front_brake == "load" and brake > 0
    transfer = config.rolling_cg_height and config.mu
    if transfer and config.mu * config.rolling_cg_height >= min(a, b):
        raise ValueError("mu times rolling_cg_height must be below both CG offsets")
    rolling = transfer and (_rolling_only or relaxation_time(car, config, q, u) > config.contact_time / 2)
    if rolling and coupled:
        front, rear = _load_braking(car, config, fd, rd, drive, front_brake, rear_brake)
    else:
        if rolling:
            nf = _rolling_load(m * G, a, b, config.rolling_cg_height, config.mu, fd, rd)
            nr = m * G - nf
        front, rear = _axle(fd, nf, config.mu), _axle(rd, nr, config.mu)
    resistance = math.copysign(calc_resistance(car, abs(q.vx)), q.vx) if q.vx else 0.0
    mode = None
    if q.vx == 0 and q.r and not _rolling_only:
        mode = pivot(car, q, *patches(car, config, q, u))
    if mode is not None or q.vx == q.vy == q.r == 0:
        # At rest the static solution or incipient motion replaces slip angles.
        if mode is not None and transfer:
            def trial(n):
                fixed = pivot(car, q, *patches(car, config, q, u, n))
                reaction = fixed.endpoint(q.r, car.yaw_inertia)
                return reaction, reaction.front_x + reaction.rear_x

            forces = contact_load(car, config, trial)
        elif mode is not None:
            forces = mode.endpoint(q.r, car.yaw_inertia)
        else:
            _, contact, _, _ = resolve(car, config, q, u, 0.0, config.contact_time)
            forces = contact.forces
        if transfer:
            normal = (m * G * b - config.rolling_cg_height * (forces.front_x + forces.rear_x)) / (a + b)
            if coupled:
                share = config.brake_fraction(normal, m * G)
                fd = fd._replace(requested_x=config.front_drive * drive - share * front_brake)
                rd = rd._replace(requested_x=(1 - config.front_drive) * drive - (1 - share) * rear_brake)
            front, rear = _axle(fd, normal, config.mu), _axle(rd, m * G - normal, config.mu)
        c, s = math.cos(u.steer), math.sin(u.steer)
        x, y = forces.front_x, forces.front_y
        front = Axle(front.slip, front.normal, front.limit, front.requested_x, front.requested_y, front.scale,
                     c * x + s * y, c * y - s * x, x, y)
        x, y = forces.rear_x, forces.rear_y
        rear = Axle(rear.slip, rear.normal, rear.limit, rear.requested_x, rear.requested_y,
                    rear.scale, x, y, x, y)
        resistance = -forces.road_x
    elif not _rolling_only:
        # The generator of the split evolution is the sum of the weighted
        # operators. A finite-step implicit reaction is not an endpoint force.
        fraction = rolling_fraction(relaxation_time(car, config, q, u), config)
        if fraction < 1:
            def endpoint(axle, patch):
                x, y = patch.sliding_force(q.vx, q.vy, q.r)
                x = fraction * axle.fx + (1 - fraction) * x
                y = fraction * axle.fy + (1 - fraction) * y
                normal, limit = axle.normal, axle.limit
                if transfer:
                    limit = fraction * limit + (1 - fraction) * patch.limit
                    normal = limit / config.mu
                request = axle.requested_x
                if coupled and transfer:
                    ratio = normal / (m * G)
                    request = (config.front_drive * drive - ratio * front_brake if patch.offset > 0
                               else (1 - config.front_drive) * drive - ratio * rear_brake)
                return Axle(axle.slip, normal, limit, request, axle.requested_y,
                            axle.scale, x, y, patch.c * x - patch.s * y, patch.s * x + patch.c * y)

            if transfer:
                def sliding(n):
                    f, r = patches(car, config, q, u, n)
                    x, y = f.sliding_force(q.vx, q.vy, q.r)
                    rx, _ = r.sliding_force(q.vx, q.vy, q.r)
                    return (f, r), f.c * x - f.s * y + rx

                f, r = contact_load(car, config, sliding)
            else:
                f, r = patches(car, config, q, u)
            front, rear = endpoint(front, f), endpoint(rear, r)
    return _balance(car, q, front, rear, resistance)


def _balance(car, q, front, rear, resistance):
    a, b, m = car.cg_to_front, car.cg_to_rear, car.mass
    fx = front.body_x + rear.body_x - resistance
    fy = front.body_y + rear.body_y
    moment = a * front.body_y - b * rear.body_y
    ax, ay = fx / m, fy / m
    c, s = math.cos(q.psi), math.sin(q.psi)
    dq = Motion(c * q.vx - s * q.vy, s * q.vx + c * q.vy, q.r,
                ax + q.r * q.vy, ay - q.r * q.vx, moment / car.yaw_inertia)
    power = fx * q.vx + fy * q.vy + moment * q.r
    return Evaluation(q, dq, front, rear, resistance, fx, fy, moment, ax, ay, power)


def _offset(q: Motion, derivative: Motion, h: float) -> Motion:
    return Motion(*(x + h * dx for x, dx in zip(q, derivative, strict=True)))


def advance(car: Vehicle, config: PlanarConfig, q: Motion, command: DriverInput | WheelForces,
            start_time: float, dt: float) -> PlanarStep:
    """Advance by smooth RK4 or a constrained contact impulse on each interval."""
    if not 0 < dt <= 0.1 or not math.isfinite(start_time):
        raise ValueError("finite start time and 0 < dt <= 0.1 required")
    n = math.ceil(dt / config.max_step)
    interval = dt / n
    first = evaluate(car, config, q, command)
    jx = jy = angular = work = 0.0
    braking = not isinstance(command, WheelForces) and command.brake > 0
    delivered = None if isinstance(command, WheelForces) or (braking and command.throttle) else 0.0
    minimum = 1.0
    contacts = []
    for i in range(n):
        scale = relaxation_time(car, config, q, command)
        if isinstance(command, WheelForces) and scale < config.contact_time:
            raise ValueError("wheel forces cannot enter the contact solver")
        rolling = interval * rolling_fraction(scale, config)
        # Refine only the explicit operator for stability. Its total duration
        # and the contact weight are independent of the number of RK stages.
        count = math.ceil(rolling / scale) if rolling else 0
        for j in range(count):
            h = rolling / count
            k1 = (first if i == j == 0 and rolling == interval
                  else evaluate(car, config, q, command, _rolling_only=True))
            k2 = evaluate(car, config, _offset(q, k1.derivative, h / 2), command, _rolling_only=True)
            k3 = evaluate(car, config, _offset(q, k2.derivative, h / 2), command, _rolling_only=True)
            k4 = evaluate(car, config, _offset(q, k3.derivative, h), command, _rolling_only=True)
            rates = zip(k1.derivative, k2.derivative, k3.derivative, k4.derivative, strict=True)
            q = Motion(*(x + h * (a + 2 * b + 2 * c + d) / 6
                         for x, (a, b, c, d) in zip(q, rates, strict=True)))
            for stage, weight in ((k1, 1), (k2, 2), (k3, 2), (k4, 1)):
                c, s = math.cos(stage.state.psi), math.sin(stage.state.psi)
                w = h * weight / 6
                jx += w * (c * stage.fx - s * stage.fy)
                jy += w * (s * stage.fx + c * stage.fy)
                angular += w * stage.moment
                work += w * stage.power
                if braking and delivered is not None:
                    # The forward brake convention must hold throughout the hold.
                    front, rear = stage.front, stage.rear
                    share = config.brake_fraction(front.normal, car.mass * G)
                    if ((share > 0 and front.requested_x >= 0)
                            or (share < 1 and rear.requested_x >= 0)):
                        delivered = None
                    else:
                        delivered -= w * (front.fx + rear.fx)
                minimum = min(minimum, stage.front.scale, stage.rear.scale)
        remaining = interval - rolling
        time = start_time + i * interval + rolling
        allow_pivot = True
        while remaining > 0:
            if TYPE_CHECKING:
                # Wheel forces are rejected above for any non-rolling interval.
                assert not isinstance(command, WheelForces)
            q, contact, impulse, torque_impulse = resolve(
                car, config, q, command, time, remaining, allow_pivot=allow_pivot)
            # After the pivot hits a constraint or rest, integrate the
            # remainder once without re-entering the same boundary.
            remaining -= contact.duration
            time += contact.duration
            allow_pivot = contact.captured
            contacts.append(contact)
            jx += impulse.real
            jy += impulse.imag
            angular += torque_impulse
            work += contact.work
    end = evaluate(car, config, q, command)
    return PlanarStep(start_time, dt, command, first, end, n, jx, jy, angular, work,
                      min(minimum, first.front.scale, first.rear.scale, end.front.scale, end.rear.scale),
                      tuple(contacts), None if braking and contacts else delivered)
