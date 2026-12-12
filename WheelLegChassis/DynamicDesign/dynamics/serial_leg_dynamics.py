"""Fixed-shape eccentric-leg model; SI units, state [theta,dtheta,x,dx,phi,dphi].

Dynamics uses world +X forward and +Z upward. FK/VMC instead uses body-local
+x forward and +y downward; never substitute FK B.y for a world Z coordinate.

Single-side model: one wheel, one leg, half the body mass and inertia.
Ip is one leg's pitch inertia about its own center of mass. The mass matrix
includes the parallel-axis term. Use lqr.py to load one of the data profiles.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class Parameters:
    R: float
    Lt: float
    L: float
    y: float
    l: float  # Neutral body COM height above hip, signed.
    mw: float
    mp: float
    M: float
    Iw: float
    Ip: float
    IM: float
    g: float = 9.81
    body_x: float = 0.0  # Neutral body COM distance forward of hip, signed.


def body_offset(phi, p):
    """Return the body COM offset from the hip in world x/z coordinates."""
    cos_phi, sin_phi = np.cos(phi), np.sin(phi)
    return p.body_x * cos_phi - p.l * sin_phi, p.body_x * sin_phi + p.l * cos_phi


def components(state, p):
    t, wt, _, _, f, wf = state
    a = p.L * np.sin(t) + p.y * np.cos(t)
    b = p.L * np.cos(t) - p.y * np.sin(t)
    h, z = p.Lt * np.sin(t), p.Lt * np.cos(t)
    cx, cz = body_offset(f, p)
    hip_coupling = -p.M * (z * cz + h * cx)
    rate_coupling = p.M * (z * cx - h * cz)
    H = np.array([
        [p.Ip + p.mp * (p.L**2 + p.y**2) + p.M * p.Lt**2,
         p.mp * b + p.M * z, hip_coupling],
        [p.mp * b + p.M * z, p.mw + p.Iw / p.R**2 + p.mp + p.M, -p.M * cz],
        [hip_coupling, -p.M * cz, p.IM + p.M * (p.body_x**2 + p.l**2)]])
    r = np.array([
        p.g * (p.mp * a + p.M * h) + rate_coupling * wf**2,
        (p.mp * a + p.M * h) * wt**2 + p.M * cx * wf**2,
        -p.M * p.g * cx + rate_coupling * wt**2])
    D = np.array([[-1., 1.], [1 / p.R, 0.], [0., 1.]])
    return H, r, D


def dynamics(state, control, p):
    H, r, D = components(state, p)
    acc = np.linalg.solve(H, r+D@control)
    return np.array([state[1], acc[0], state[3], acc[1], state[5], acc[2]])


def equilibrium(p, phi=0.):
    c = p.mp * p.L + p.M * p.Lt
    d = p.mp * p.y
    cx, _ = body_offset(phi, p)
    arg = -p.M * cx / np.hypot(c, d)
    if abs(arg) > 1:
        raise ValueError('No static equilibrium for requested phi')
    theta = np.arcsin(arg) - np.arctan2(d, c)  # near-upright branch
    return np.array([theta, 0., 0., 0., phi, 0.]), np.array([0., p.M * p.g * cx])


def linearize(p, phi=0.):
    state, control = equilibrium(p, phi)
    H, _, D = components(state, p)
    t = state[0]
    b = p.L * np.cos(t) - p.y * np.sin(t)
    _, cz = body_offset(phi, p)
    S = np.diag([p.g * (p.mp * b + p.M * p.Lt * np.cos(t)), 0., p.M * p.g * cz])
    F, G = np.linalg.solve(H, S), np.linalg.solve(H, D)
    A, B = np.zeros((6, 6)), np.zeros((6, 2))
    A[0, 1] = A[2, 3] = A[4, 5] = 1
    A[np.ix_([1, 3, 5], [0, 2, 4])] = F
    B[[1, 3, 5], :] = G
    return state, control, A, B


def newton_euler_residual(state, control, p):
    """Independent substitution into the eight force/moment equations below."""
    t, wt, _, _, f, wf = state
    at, ax, af = dynamics(state, control, p)[[1, 3, 5]]
    T, Tp = control
    a = p.L*np.sin(t)+p.y*np.cos(t)
    b = p.L*np.cos(t)-p.y*np.sin(t)
    h, z = p.Lt*np.sin(t), p.Lt*np.cos(t)
    cx, cz = body_offset(f, p)
    body_ax = ax + z * at - h * wt**2 - cz * af - cx * wf**2
    body_az = -h * at - z * wt**2 + cx * af - cz * wf**2
    NM = p.M * body_ax
    PM = p.M * (p.g + body_az)
    N = NM+p.mp*(ax+b*at-a*wt**2)
    P = PM+p.mp*(p.g-a*at-b*wt**2)
    Nf = p.mw*ax+N
    return np.array([
        p.mw*ax-(Nf-N), p.Iw*ax/p.R-(T-Nf*p.R),
        N-NM-p.mp*(ax+b*at-a*wt**2),
        P-PM-p.mp*p.g-p.mp*(-a*at-b*wt**2),
        p.Ip*at-(P*a+PM*(h-a)-N*b-NM*(z-b)-T+Tp),
        NM - p.M * body_ax,
        PM - p.M * p.g - p.M * body_az,
        p.IM * af - (Tp + NM * cz - PM * cx)])


def check(p, phi_e=0.):
    rng = np.random.default_rng(20261010)
    worst_residual = 0.
    for _ in range(100):
        state = rng.uniform(-0.5, 0.5, 6)
        control = rng.uniform(-1., 1., 2)
        H, _, _ = components(state, p)
        assert np.linalg.eigvalsh(H).min() > 0
        worst_residual = max(worst_residual, np.max(np.abs(newton_euler_residual(state, control, p))))
    worst_jacobian = 0.
    for phi in (phi_e, phi_e + 0.12):
        state, control, A, B = linearize(p, phi)
        assert np.max(np.abs(dynamics(state, control, p))) < 1e-12
        eps = 1e-6
        An = np.column_stack([(dynamics(state+eps*e, control, p)-dynamics(state-eps*e, control, p))/(2*eps) for e in np.eye(6)])
        Bn = np.column_stack([(dynamics(state, control+eps*e, p)-dynamics(state, control-eps*e, p))/(2*eps) for e in np.eye(2)])
        worst_jacobian = max(worst_jacobian, np.max(np.abs(A-An)), np.max(np.abs(B-Bn)))
    assert worst_residual < 1e-10
    assert worst_jacobian < 1e-6
    return {'newton_euler_max_abs_residual': float(worst_residual),
            'finite_difference_max_abs_error': float(worst_jacobian)}
