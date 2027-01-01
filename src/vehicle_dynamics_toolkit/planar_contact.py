"""Low-speed planar contact in a frame frozen at the start of each substep."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

from .vehicle import G, Vehicle, calc_resistance, calc_wheel_force

if TYPE_CHECKING:
    from .planar import Motion, PlanarConfig, WheelForces
    from .simulation import DriverInput


@dataclass(frozen=True)
class Patch:
    """Admissible wheel forces: disk intersected with a longitudinal band."""

    offset: float
    c: float
    s: float
    limit: float
    lower: float
    upper: float

    def velocity(self, vx: float, vy: float, yaw_rate: float) -> tuple[float, float]:
        """Longitudinal and lateral velocity at this axle, in its wheel frame."""
        y = vy + self.offset * yaw_rate
        return self.c * vx + self.s * y, self.c * y - self.s * vx

    def sliding_force(self, vx: float, vy: float, yaw_rate: float) -> tuple[float, float]:
        """Instantaneous wheel-frame support force, min norm on tied faces."""
        u, v = self.velocity(vx, vy, yaw_rate)
        speed = math.hypot(u, v)
        x = -self.limit * (u / speed) if speed else 0.0
        if self.lower <= x <= self.upper:
            return x, -self.limit * (v / speed) if speed else 0.0
        x = min(self.upper, max(self.lower, x))
        y = math.sqrt(max(0.0, self.limit**2 - x**2))
        return x, -math.copysign(y, v) if v else 0.0

    def project(self, x: float, y: float) -> tuple[float, float]:
        """Nearest admissible force, input and output in frozen body axes."""
        u, v = self.c * x + self.s * y, self.c * y - self.s * x
        norm = math.hypot(u, v)
        ratio = self.limit / norm if norm > self.limit else 1.0
        fx = u * ratio
        if self.lower <= fx <= self.upper:
            return x * ratio, y * ratio
        fx = max(self.lower, min(self.upper, fx))
        radius = math.sqrt(max(0.0, self.limit**2 - fx**2))
        fy = max(-radius, min(radius, v))
        return self.c * fx - self.s * fy, self.s * fx + self.c * fy

    def longitudinal(self, y: float) -> tuple[float, float] | None:
        """Allowable body X at prescribed body Y. Steering stays below pi/2."""
        if abs(y) > self.limit:
            return None
        radius = math.sqrt(max(0.0, self.limit**2 - y**2))
        lo = max(-radius, (self.lower - self.s * y) / self.c)
        hi = min(radius, (self.upper - self.s * y) / self.c)
        return (lo, hi) if lo <= hi else None


@dataclass(frozen=True)
class Reactions:
    front_x: float
    front_y: float
    rear_x: float
    rear_y: float
    road_x: float


@dataclass(frozen=True)
class Contact:
    """Average reactions during the moving part, or holding reactions at rest."""

    time: float
    duration: float
    moving: float
    front: Patch
    rear: Patch
    forces: Reactions
    initial: Motion
    work: float
    stopped: bool
    iterations: int = 0
    last_change: float = 0.0
    pivot_offset: float | None = None
    captured: bool = False
    pivot_impulse: complex | None = None  # world axes, integral of rotating forces

    @property
    def used_dual(self) -> bool:
        return self.iterations == 128 and self.last_change > 1e-10


def patches(car: Vehicle, cfg: PlanarConfig, q: Motion, u: DriverInput, normal=None):
    a, b = car.cg_to_front, car.cg_to_rear
    drive = calc_wheel_force(car, max(0.0, q.vx), u.throttle)
    brake = u.brake * car.mass * G * 0.8
    share = cfg.brake_fraction(car.mass * G * b / (a + b) if normal is None else normal,
                               car.mass * G)

    def patch(offset, angle, load, traction, braking):
        limit = cfg.mu * car.mass * G * load / (a + b)
        if normal is not None:
            limit = cfg.mu * (normal if offset > 0 else car.mass * G - normal)
        low = min(limit, max(-limit, traction - braking))
        return Patch(offset, math.cos(angle), math.sin(angle), limit, low, min(limit, traction + braking))

    return (
        patch(a, u.steer, b, drive * cfg.front_drive, brake * share),
        patch(-b, 0, a, drive * (1 - cfg.front_drive), brake * (1 - share)),
    )


def balance(front: Patch, rear: Patch, road: float,
            x: float, y: float, moment: float) -> Reactions | None:
    """Exact three-equation feasibility test, without a speed tolerance."""
    fy = (moment - rear.offset * y) / (front.offset - rear.offset)
    ry = y - fy
    f, r = front.longitudinal(fy), rear.longitudinal(ry)
    if f is None or r is None or not f[0] + r[0] - road <= x <= f[1] + r[1] + road:
        return None
    fx = min(f[1], max(f[0], x - min(r[1], max(r[0], 0.0))))
    rx = min(r[1], max(r[0], x - fx))
    return Reactions(fx, fy, rx, ry, x - fx - rx)


def relaxation_time(car: Vehicle, cfg: PlanarConfig, q: Motion, u: DriverInput | WheelForces) -> float:
    """State scale for tire relaxation and stopping, independent of the grid."""
    a, b = car.cg_to_front, car.cg_to_rear
    forward = math.cos(u.steer) * q.vx + math.sin(u.steer) * (q.vy + a * q.r)
    front_rate = car.cornering_stiffness_f * (1 / car.mass + a * a / car.yaw_inertia)
    rear_rate = car.cornering_stiffness_r * (1 / car.mass + b * b / car.yaw_inertia)
    reach = cfg.mu * G + calc_resistance(car, abs(q.vx)) / car.mass + abs(q.r * q.vy)
    return min(q.vx, forward) / max(front_rate, rear_rate, reach)


def rolling_fraction(scale: float, cfg: PlanarConfig) -> float:
    """Operator weights are model parameters, not integration tolerances."""
    return min(1.0, max(0.0, 2 * scale / cfg.contact_time - 1))


def _response(p, price, bias, stiffness):
    """Minimize price*x + bias*y + stiffness*y?/2 on a disk with two cuts."""
    # The unrestricted disk optimum lies on the arc facing away from price.
    # Its y derivative is monotone. If it violates a cut, that cut is active.
    radius = p.limit
    if price == 0:
        y = max(-radius, min(radius, -bias / stiffness))
        x = 0.0
    else:
        # Solve in angle so the small x near a vertical tangent is
        # computed directly rather than by subtracting two squared radii.
        lo, hi = -math.pi / 2, math.pi / 2
        for _ in range(60):
            angle = (lo + hi) / 2
            sn, cs = math.sin(angle), math.cos(angle)
            slope = (bias + stiffness * radius * sn) * cs + abs(price) * sn
            if slope == 0 or angle in (lo, hi):
                break
            if slope < 0:
                lo = angle
            else:
                hi = angle
        y = radius * sn
        x = -math.copysign(radius * cs, price)
    u = p.c * x + p.s * y
    if p.lower <= u <= p.upper:
        return x, y
    u = min(p.upper, max(p.lower, u))
    width = math.sqrt(max(0.0, radius**2 - u**2))
    y = (price * p.s / p.c - bias) / stiffness
    v = min(width, max(-width, (y - p.s * u) / p.c))
    return p.c * u - p.s * v, p.s * u + p.c * v


def _dual(car, q, h, f, r, road):
    """Solve for the common terminal longitudinal velocity by dual bisection."""
    m, iz = car.mass, car.yaw_inertia
    kf = h * (1 / m + f.offset**2 / iz)
    kr = h * (1 / m + r.offset**2 / iz)
    cross = h * (1 / m + f.offset * r.offset / iz)
    bf, br = q.vy + f.offset * q.r, q.vy + r.offset * q.r
    bound = f.limit + r.limit + road
    span = h * bound / m
    # Away from zero solve for the longitudinal force increment directly.
    # Reconstructing it from two close velocities loses precision as h -> 0.
    force_root = abs(q.vx) > span
    lo, hi = (-bound, bound) if force_root else (q.vx - span, q.vx + span)
    root = fy = ry = 0.0
    for _ in range(80):
        price = q.vx + root * h / m if force_root else root
        for _sweep in range(64):
            old_f, old_r = fy, ry
            fx, fy = _response(f, price, bf + cross * ry, kf)
            rx, ry = _response(r, price, br + cross * fy, kr)
            if cross == 0 or max(abs(fy - old_f), abs(ry - old_r)) <= 1e-10:
                break
        else:
            raise ArithmeticError("contact lateral dual solve did not converge")
        if price == 0:
            # At zero price each axle admits an interval of longitudinal
            # reactions. Fill these before selecting the sign of the root.
            left, right = f.longitudinal(fy), r.longitudinal(ry)
            target = -q.vx * m / h
            # A rounded disk/chord corner may have no representable
            # interval. Its computed reaction is still a singleton.
            left = left or (fx, fx)
            right = right or (rx, rx)
            fx = min(left[1], max(left[0], target - right[0]))
            rx = min(right[1], max(right[0], target - fx))
            drag = min(road, max(-road, target - fx - rx))
        else:
            drag = -math.copysign(road, price)
        expected = root if force_root else (price - q.vx) * m / h
        residual = math.fsum((fx, rx, drag, -expected))
        if abs(residual) <= 1e-10:
            return Reactions(fx, fy, rx, ry, drag)
        if residual > 0:
            lo = root
        else:
            hi = root
        root = (lo + hi) / 2
    raise ArithmeticError("contact longitudinal dual solve did not converge")


def _slide(car, q, h, f, r, road):
    # Projected gradient on terminal kinetic energy. With body forces as
    # variables, the Hessian bound follows from the three velocity rows.
    m, iz = car.mass, car.yaw_inertia
    # Longitudinal and lateral blocks are orthogonal. Use the largest
    # eigenvalue rather than adding their bounds.
    a, b = 2 / m, (f.offset**2 + r.offset**2) / iz
    off = (f.offset + r.offset) / math.sqrt(m * iz)
    gain = 1 / (h * max(3 / m, (a + b + math.hypot(a - b, 2 * off)) / 2))
    fx, fy = f.project(0, 0)
    rx, ry = r.project(0, 0)
    drag = 0.0
    for iteration in range(1, 129):
        vx = q.vx + h * (fx + rx + drag) / m
        vy = q.vy + h * (fy + ry) / m
        yaw = q.r + h * (f.offset * fy + r.offset * ry) / iz
        x1, y1 = f.project(fx - gain * vx, fy - gain * (vy + f.offset * yaw))
        x2, y2 = r.project(rx - gain * vx, ry - gain * (vy + r.offset * yaw))
        x3 = min(road, max(-road, drag - gain * vx))
        change = max(abs(x1 - fx), abs(x2 - rx), abs(y1 - fy), abs(y2 - ry), abs(x3 - drag))
        fx, fy, rx, ry, drag = x1, y1, x2, y2, x3
        if change <= 1e-10:  # N, convergence of reactions only
            break
    else:
        return _dual(car, q, h, f, r, road), iteration, change
    return Reactions(fx, fy, rx, ry, drag), iteration, change


@dataclass(frozen=True)
class Pivot:
    """One axle at zero velocity, with the other sliding laterally."""

    fixed: Patch
    sliding: Patch
    sx: float
    sy: float
    alpha: float
    y: float
    road: float
    mass: float

    def interval(self, rate: float) -> tuple[float, float] | None:
        bounds = self.fixed.longitudinal(self.y)
        if bounds is None:
            return None
        target = self.mass * self.fixed.offset * rate**2 - self.sx
        lo, hi = max(bounds[0], target - self.road), min(bounds[1], target + self.road)
        return (lo, hi) if lo <= hi else None

    def reactions(self, x, y, drag):
        if self.fixed.offset > 0:
            return Reactions(x, y, self.sx, self.sy, drag)
        return Reactions(self.sx, self.sy, x, y, drag)

    def endpoint(self, rate: float, inertia: float) -> Reactions:
        target = self.mass * self.fixed.offset * rate**2 - self.sx
        bounds = self.interval(rate)
        if bounds is not None:
            x = min(bounds[1], max(bounds[0], target))
            return self.reactions(x, self.y, target - x)
        # Breakaway. Minimize the mass-metric distance to the required
        # acceleration over the disk/strip and the static road interval.
        # Eliminate the road variable by clipping the longitudinal residual.
        weight = 1 + self.mass * self.fixed.offset**2 / inertia
        x, y = self.fixed.project(target, self.y)
        for _ in range(128):
            drag = min(self.road, max(-self.road, target - x))
            nx, ny = self.fixed.project(x + (target - x - drag) / weight, self.y)
            if max(abs(nx - x), abs(ny - y)) <= 1e-10:
                return self.reactions(nx, ny, min(self.road, max(-self.road, target - nx)))
            x, y = nx, ny
        raise ArithmeticError("pivot breakaway reaction did not converge")


def pivot(car: Vehicle, q: Motion, front: Patch, rear: Patch) -> Pivot | None:
    if q.vx != 0 or q.r == 0:
        return None
    fixed, sliding = front, rear
    if q.vy != -front.offset * q.r:
        if q.vy != -rear.offset * q.r:
            return None
        fixed, sliding = rear, front
    u, v = sliding.sliding_force(q.vx, q.vy, q.r)
    sx, sy = sliding.c * u - sliding.s * v, sliding.s * u + sliding.c * v
    l_arm = fixed.offset
    alpha = (sliding.offset - l_arm) * sy / (car.yaw_inertia + car.mass * l_arm**2)
    y = -car.mass * l_arm * alpha - sy
    return Pivot(fixed, sliding, sx, sy, alpha, y, car.mass * G * car.rolling_coeff, car.mass)


def _pivot_step(car, q, f, r, time, h, mode):
    """Exact motion about a fixed world point, up to release or rest."""
    from .planar import Motion

    if mode.interval(q.r) is None:
        return None
    stop = -q.r / mode.alpha if q.r * mode.alpha < 0 else math.inf
    t = min(h, stop)
    rate = 0.0 if t == stop else q.r + t * mode.alpha
    if mode.interval(rate) is None:
        # Required longitudinal reaction is affine in r squared and monotone
        # until rest. Locate the first boundary before resuming slip.
        lo, hi = 0.0, t
        for _ in range(60):
            mid = (lo + hi) / 2
            if mode.interval(q.r + mid * mode.alpha) is None:
                hi = mid
            else:
                lo = mid
        if lo == 0:
            return None
        t, rate = lo, q.r + lo * mode.alpha
    arm = mode.fixed.offset
    turn = t * (q.r + rate) / 2
    rotation = complex(math.cos(q.psi), math.sin(q.psi))
    change = complex(-2 * math.sin(turn / 2)**2, math.sin(turn))
    delta = -arm * rotation * change
    end = Motion(q.x + delta.real, q.y + delta.imag, q.psi + turn, 0.0, -arm * rate, rate)
    impulse = -1j * car.mass * arm * rotation * (mode.alpha * t + rate * change)
    work = mode.sy * (mode.sliding.offset - arm) * turn
    mean_square = (q.r**2 + q.r * rate + rate**2) / 3
    target = car.mass * arm * mean_square - mode.sx
    lower, upper = mode.fixed.longitudinal(mode.y)
    x = min(upper, max(lower, target))
    forces = mode.reactions(x, mode.y, target - x)
    contact = Contact(time, t, t, f, r, forces, q, work, rate == 0, pivot_offset=arm, pivot_impulse=impulse)
    return end, contact, impulse, car.yaw_inertia * mode.alpha * t


def _capture(car, q, f, r, time, h, road):
    """Try a rotating end constraint when only one axle can arrest in h."""
    from .planar import Motion

    m, iz = car.mass, car.yaw_inertia
    accel = (f.limit + r.limit + road) / m
    angular = (f.offset * f.limit - r.offset * r.limit) / iz
    if abs(q.vx) > h * (accel + abs(q.r * q.vy)):
        return None
    candidates = []
    for axle in (f, r):
        speed = math.hypot(q.vx, q.vy + axle.offset * q.r)
        reach = accel + abs(axle.offset) * (angular + (abs(q.r) + h * angular)**2)
        if speed <= h * reach:
            candidates.append(axle)
    if len(candidates) != 1:
        return None
    fixed = candidates[0]
    arm = fixed.offset
    # Sliding support at the prospective pivot. Require persistent rotation.
    if h * angular >= abs(q.r) or abs(q.r) * h >= math.pi / 2:
        return None
    mode = pivot(car, q._replace(vx=0.0, vy=-arm * q.r), f, r)
    if mode is None or mode.interval(q.r) is None:
        return None

    def trial(t):
        # Frozen-frame angular momentum about the candidate support point.
        # The terminal CG velocity is R(turn) @ (0, -arm * rate).
        rhs = iz * q.r - m * arm * q.vy + t * (mode.sliding.offset - arm) * mode.sy
        rate = q.r
        for _ in range(12):
            turn = t * (q.r + rate) / 2
            updated = rhs / (iz + m * arm**2 * math.cos(turn))
            if updated == rate:
                break
            rate = updated
        else:
            return None
        if rate * q.r <= 0 or mode.interval(rate) is None:
            return None
        vx, vy = arm * rate * math.sin(turn), -arm * rate * math.cos(turn)
        x, y = m * (vx - q.vx) / t - mode.sx, m * (vy - q.vy) / t - mode.sy
        limits = fixed.longitudinal(y)
        if not limits or not limits[0] - road <= x <= limits[1] + road:
            return None
        fx = min(limits[1], max(limits[0], x))
        return rate, turn, vx, vy, mode.reactions(fx, y, x - fx)

    best = trial(h)
    if best is None:
        return None
    lo, t = 0.0, h
    for _ in range(52):
        mid = (lo + t) / 2
        result = trial(mid)
        if result is None:
            lo = mid
        else:
            t, best = mid, result
    rate, turn, vx, vy, forces = best
    rotation = complex(math.cos(q.psi), math.sin(q.psi))
    mean = complex(q.vx + vx, q.vy + vy) / 2
    delta = rotation * mean * t
    impulse = m * complex(vx - q.vx, vy - q.vy)
    jr = iz * (rate - q.r)
    work = (impulse * mean.conjugate()).real + jr * (q.r + rate) / 2
    if work > 0:
        return None
    end = Motion(q.x + delta.real, q.y + delta.imag, q.psi + turn, 0, -arm * rate, rate)
    record = Contact(time, t, t, f, r, forces, q, work, False, captured=True)
    return end, record, rotation * impulse, jr


def contact_load(car, cfg, trial, *, branch="contact"):
    """Close pitch balance on the selected force branch, excluding CG drag.

    trial(N) returns the result and its body-frame longitudinal tire force.
    Branch changes need not be continuous. Never accept a small bracket
    without verifying the actual moment residual.
    """
    weight = car.mass * G
    a, b = car.cg_to_front, car.cg_to_rear
    length = a + b
    height = cfg.rolling_cg_height
    if cfg.mu * height >= min(a, b):
        raise ValueError("mu times rolling_cg_height must be below both CG offsets")
    lo, hi = 0.0, weight
    n = weight * b / length
    previous = None
    for _ in range(64):
        result, x = trial(n)
        residual = length * n - weight * b + height * x
        if abs(residual) <= 1e-8:
            return result
        if residual > 0:
            hi = n
        else:
            lo = n
        candidate = n - residual / length
        if previous is not None:
            old, value = previous
            if residual != value:
                candidate = n - residual * (n - old) / (residual - value)
        previous = n, residual
        n = candidate if lo < candidate < hi else (lo + hi) / 2
        if n == lo or n == hi:
            break
    raise ArithmeticError(f"{branch} pitch balance not resolved on selected branch")


def resolve(car: Vehicle, cfg: PlanarConfig, q: Motion, u: DriverInput, time: float, h: float, *, allow_pivot: bool = True):
    if not cfg.rolling_cg_height or not cfg.mu:
        return _resolve(car, cfg, q, u, time, h, allow_pivot, None)

    def trial(n):
        result = _resolve(car, cfg, q, u, time, h, allow_pivot, n)
        forces = result[1].forces
        return result, forces.front_x + forces.rear_x

    return contact_load(car, cfg, trial)


def _resolve(car, cfg, q, u, time, h, allow_pivot, normal):
    """Resolve a moving interval, and any static remainder, by impulses."""
    from .planar import Motion

    f, r = patches(car, cfg, q, u, normal)
    mode = pivot(car, q, f, r)
    if allow_pivot and mode is not None:
        result = _pivot_step(car, q, f, r, time, h, mode)
        if result is not None:
            return result
    m, iz = car.mass, car.yaw_inertia
    rolling = car.rolling_coeff * m * G
    road = calc_resistance(car, abs(q.vx))
    if allow_pivot and mode is None and q.r and not u.throttle:
        result = _capture(car, q, f, r, time, h, road)
        if result is not None:
            return result
    hold = balance(f, r, rolling, 0, 0, 0)
    if hold is not None and q.vx == q.vy == q.r == 0:
        return q, Contact(time, h, 0, f, r, hold, q, 0, True), 0j, 0.0

    def stop(t):
        return balance(f, r, road, -m * q.vx / t, -m * q.vy / t, -iz * q.r / t)

    t = h
    iterations = 0
    change = 0.0
    # A stopped remainder must also be feasible at idle drive torque.
    if hold is not None and u.throttle and q.vx > 0:
        idle = patches(car, cfg, q._replace(vx=0.0), u)
        hold = balance(*idle, rolling, 0, 0, 0)
    forces = stop(h) if hold is not None else None
    stopped = forces is not None
    if forces is not None:
        lo = 0.0
        # Refine to adjacent representable times, even for microscopic travel.
        while math.nextafter(lo, t) < t:
            mid = (lo + t) / 2
            trial = stop(mid)
            if trial is None:
                lo = mid
            else:
                t, forces = mid, trial
    elif mode is not None:
        # The last feasible boundary point also starts the release segment.
        # A frozen slip solve there would omit the centripetal reaction.
        # At breakaway the zero-slip reaction opposes incipient acceleration.
        # Use it only while it dissipates energy and the slider cannot reverse.
        forces = mode.endpoint(q.r, iz)
        x = forces.front_x + forces.rear_x + forces.road_x
        y = forces.front_y + forces.rear_y
        torque = f.offset * forces.front_y + r.offset * forces.rear_y
        slope = (x*x + y*y) / m + torque**2 / iz
        slip = q.vy + mode.sliding.offset * q.r
        end_slip = slip + h * (y / m + mode.sliding.offset * torque / iz)
        if slip * end_slip <= 0 or y * q.vy + torque * q.r + h * slope / 2 > 0:
            forces, iterations, change = _slide(car, q, h, f, r, road)
    else:
        forces, iterations, change = _slide(car, q, h, f, r, road)
    jx = t * (forces.front_x + forces.rear_x + forces.road_x)
    jy = t * (forces.front_y + forces.rear_y)
    jr = t * (f.offset * forces.front_y + r.offset * forces.rear_y)
    vx, vy, yaw = q.vx + jx / m, q.vy + jy / m, q.r + jr / iz
    if stopped:
        # Only the feasible impulse above authorizes the exact sticking state.
        vx = vy = yaw = 0.0
    dx, dy = (q.vx + vx) / 2, (q.vy + vy) / 2
    rate = (q.r + yaw) / 2
    turn = t * rate
    rotation = complex(math.cos(q.psi), math.sin(q.psi))
    delta = t * complex(dx, dy) * rotation
    velocity = complex(vx, vy) * complex(math.cos(turn), -math.sin(turn))
    end = Motion(q.x + delta.real, q.y + delta.imag, q.psi + turn, velocity.real, velocity.imag, yaw)
    work = jx * dx + jy * dy + jr * rate
    contact = Contact(time, h, t, f, r, forces, q, work, stopped, iterations, change)
    return end, contact, complex(jx, jy) * rotation, jr
