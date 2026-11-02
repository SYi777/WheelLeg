"""Offline sensitivity audit, NOT a variable-length robot model or firmware K.

Run: python DynamicDesign/startup_gain_audit.py
Only NumPy is required. All three geometry laws below are assumptions.
The nonlinear examples HOLD length constant; they do not simulate standing up.
"""
from dataclasses import asdict, replace
from pathlib import Path
import json
import re
import numpy as np
from serial_leg_dynamics import Parameters, linearize, dynamics, check
from continuous_lqr_cli import continuous_lqr

ROOT = Path(__file__).resolve().parents[1]
P0 = Parameters(y=-0.065042)  # User's CLI input; default model differs by 0.02 mm.
Q = np.array([10., 1., 50., 10., 800., 1.])
R = np.array([20., 1.])


def firmware_k():
    # Read ASCII declaration without rewriting the GBK/UTF-8 source file.
    source = (ROOT / 'Algorithm/balance.c').read_bytes().decode('latin1')
    match = re.search(r'K\[2\]\[6\]\s*=\s*\{(.*?)\};', source, re.S)
    if match is None:
        raise ValueError('Current firmware K declaration not found')
    values = re.findall(r'[-+]?\d+\.\d+f', match.group(1))
    return np.array([float(v[:-1]) for v in values]).reshape(2, 6)


def assumed_parameters(length, family):
    s = length / P0.Lt
    if family == 'only_Lt':
        return replace(P0, Lt=length)
    if family == 'L_proportional':
        return replace(P0, Lt=length, L=P0.L*s)
    return replace(P0, Lt=length, L=P0.L*s, y=P0.y*s, Ip=P0.Ip*s*s)


def fixed_length_response(p, k, duration=5., dt=.001):
    """3 degree pitch perturbation, correct local equilibrium, ideal actuation.

    Hold torque between samples, RK4 integrate nonlinear fixed-shape dynamics.
    Wheel/virtual hip saturation is 5/13 Nm; no joint allocation or slip model.
    """
    xe, ue, _, _ = linearize(p)
    state = xe.copy()
    state[4] += np.deg2rad(3.)
    peak_x = peak_v = 0.
    peak_u = np.zeros(2)
    for _ in range(round(duration/dt)):
        u = np.clip(ue-k@(state-xe), [-5., -13.], [5., 13.])
        a = dynamics(state, u, p)
        b = dynamics(state+dt*a/2, u, p)
        c = dynamics(state+dt*b/2, u, p)
        d = dynamics(state+dt*c, u, p)
        state += dt*(a+2*b+2*c+d)/6
        if not np.all(np.isfinite(state)):
            raise ValueError('Non-finite trajectory')
        peak_x = max(peak_x, abs(state[2]))
        peak_v = max(peak_v, abs(state[3]))
        peak_u = np.maximum(peak_u, abs(u))
    return dict(peak_abs_x_m=peak_x, peak_abs_v_m_s=peak_v,
                peak_abs_u_Nm=peak_u.tolist(), final_error=(state-xe).tolist())


def main():
    k = firmware_k()
    _, _, a0, b0 = linearize(P0)
    k0, _, residual, _ = continuous_lqr(a0, b0, Q, R)
    result = dict(scope='ASSUMPTIONS ONLY; fixed-length models, not a rise simulation',
                  parameters=asdict(P0), Q=Q.tolist(), R=R.tolist(),
                  firmware_K=k.tolist(), recalculated_K=k0.tolist(),
                  nominal_K_max_abs_difference=float(abs(k-k0).max()),
                  care_relative_residual=float(residual), model_checks=check(P0), families={})
    for family in ['only_Lt', 'L_proportional', 'all_scaled']:
        rows = []
        for length in sorted(set(np.arange(170, 221).tolist()+[212.48])):
            p = assumed_parameters(length/1000, family)
            xe, _, a, b = linearize(p)
            kl, _, res, _ = continuous_lqr(a, b, Q, R)
            rows.append(dict(Lt_mm=length, theta_e_deg=float(np.rad2deg(xe[0])),
                             fixed_K_max_pole_real=float(np.linalg.eigvals(a-b@k).real.max()),
                             recalculated_K=kl.tolist(), care_residual=float(res)))
        p = assumed_parameters(.170, family)
        _, _, a, b = linearize(p)
        kl, _, _, _ = continuous_lqr(a, b, Q, R)
        result['families'][family] = dict(scan=rows,
            fixed_length_170mm_original_K=fixed_length_response(p, k),
            fixed_length_170mm_reoptimized_K=fixed_length_response(p, kl))
        print(family, 'worst pole real:', max(r['fixed_K_max_pole_real'] for r in rows))
        for label in ['fixed_length_170mm_original_K', 'fixed_length_170mm_reoptimized_K']:
            print(label, result['families'][family][label])
    result['position_reset_example'] = dict(x_before_m=.3,
        delta_model_u_Nm=(k[:, 2]*.3).tolist())
    result['initial_force_example_N'] = 15*(212.48-170)+70
    out = Path(__file__).with_name('startup_gain_audit_result.json')
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('Nominal K difference:', result['nominal_K_max_abs_difference'])
    print('Saved:', out)


if __name__ == '__main__':
    main()
