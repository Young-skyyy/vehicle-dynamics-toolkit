"""R25 independent reference. Fixed RefSedan, static loads, forward rolling only."""

import math as m

import numpy as np
from scipy.integrate import solve_ivp

M, I, A, B = 1500.0, 2610.0, 1.2, 1.45
limits = np.array([1.45, 1.2]) * 1500 * 9.8 * 0.7 / 2.65
dt = 0.02


def axis(a):
    return complex(m.cos(a), m.sin(a))


def independent(z, u, new):
    # World velocities and world moments, no VDT force or integration calls.
    _X, _Y, p, U, V, r = z
    h = axis(p)
    v = complex(U, V)
    vx, vy = (v / h).real, (v / h).imag
    force = -(220.5 + 0.40425 * vx**2) * h
    torque = 0.0
    tires = []
    for j, (l, d, C, bias) in enumerate(
        ((A, u.steer, 80000, 0.6), (-B, 0.0, 70000, 0.4))
    ):
        arm = l * h
        wheel = axis(p + d)
        local = (v + 1j * r * arm) / wheel
        fx = -11760 * u.brake * bias
        if new:
            if local.real <= 0:
                raise ValueError("R25 requires forward rolling")
            demand = complex(fx, -C * m.atan2(local.imag, local.real))
            tire = demand / max(1.0, abs(demand) / limits[j])
            F = tire * wheel
        else:
            tire = complex(fx, C * (d - (vy + l * r) / vx))
            F = tire * h
        tires.extend((tire.real, tire.imag))
        torque += (arm.conjugate() * F).imag
        force += F
    # Legacy prescribes dvx/dt directly, so world acceleration loses r*vy.
    acc = force / M if new else force / M - h * r * vy
    return [U, V, r, acc.real, acc.imag, torque / I], tires


def reference(new, commands):
    z = [0.0, 0.0, 0.0, 25.0, 0.0, 0.0]
    rows = []
    for u in commands:
        sol = solve_ivp(
            lambda t, q, u=u: independent(q, u, new)[0],
            (0, dt),
            z,
            method="DOP853",
            rtol=1e-12,
            atol=1e-13,
            max_step=0.002,
        )
        if not sol.success:
            raise RuntimeError(sol.message)
        z = sol.y[:, -1]
        X, Y, p, U, V, r = z
        v = complex(U, V) / axis(p)
        rows.append(
            [X, Y, p, v.real, v.imag, r, abs(v) * 3.6, *independent(z, u, new)[1]]
        )
    return np.array(rows)
