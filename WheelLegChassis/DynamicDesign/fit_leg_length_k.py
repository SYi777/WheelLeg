"""Fit an exploratory fixed-length LQR gain schedule; never edits firmware.

Run: python DynamicDesign/fit_leg_length_k.py
The only measured COM/inertia data are at Lt=212.48 mm. This schedule changes
only Lt, matching the current firmware's 153 mm K calculation. L, y, Ip and all
other parameters are held fixed. This is not a verified variable-shape model.
"""

from dataclasses import replace

import numpy as np

from continuous_lqr_cli import continuous_lqr
from serial_leg_dynamics import Parameters, linearize


P0 = Parameters(y=-0.065042)
Q = np.array([10., 1., 50., 10., 800., 1.])
R = np.array([20., 1.])
MIN_MM, MAX_MM = 150., 325.
ANCHOR_MM = 153.
SCALE_MM = MAX_MM - ANCHOR_MM
SAMPLE_MM = np.linspace(MIN_MM, MAX_MM, 19)
POWERS = np.arange(1, 6)
K_153 = np.array([
    [-8.60197, -1.19550, -1.38274, -1.70608, 5.21923, 0.91107],
    [13.54527, 2.08208, 3.42935, 3.90445, 24.80724, 2.06992],
])


def calculate(mm):
    state_e, _, a, b = linearize(replace(P0, Lt=mm / 1000.))
    k, _, residual, _ = continuous_lqr(a, b, Q, R)
    return state_e[0], a, b, k, residual


def main():
    samples = np.array([calculate(mm)[3] for mm in SAMPLE_MM])
    s = (SAMPLE_MM - ANCHOR_MM) / SCALE_MM
    exact_anchor = calculate(ANCHOR_MM)[3]
    # Fit only the difference from K(153); the firmware keeps its original rounded anchor.
    coeff = np.linalg.lstsq(s[:, None] ** POWERS,
                            (samples - exact_anchor).reshape(len(s), 12), rcond=None)[0]
    coeff = np.round(coeff.reshape(5, 2, 6), 9)

    max_fit_error = 0.
    max_real_pole = -np.inf
    max_care_residual = 0.
    for mm in np.linspace(MIN_MM, MAX_MM, 351):
        _, a, b, exact, residual = calculate(mm)
        si = (mm - ANCHOR_MM) / SCALE_MM
        fitted = K_153 + np.einsum('i,ijk->jk', si ** POWERS, coeff)
        max_fit_error = max(max_fit_error, float(np.max(abs(fitted - exact))))
        max_real_pole = max(max_real_pole, float(np.max(np.linalg.eigvals(a - b @ fitted).real)))
        max_care_residual = max(max_care_residual, residual)
    if max_real_pole >= 0.:
        raise ValueError('Fitted schedule has an unstable frozen-length model')

    np.set_printoptions(precision=6, suppress=True, linewidth=150)
    print('Assumption: only Lt varies; L, y, Ip and all other parameters fixed.')
    print('Q diag:', Q, 'R diag:', R)
    print('State: theta, theta_dot, x, x_dot, phi, phi_dot')
    print('Input rows: wheel T, hip Tp; model sign, before firmware sign conversion.')
    print('Lt_mm   theta_e_rad   K wheel row / K hip row')
    for mm in SAMPLE_MM:
        theta, _, _, k, _ = calculate(mm)
        print(f'{mm:7.3f}  {theta:11.7f}  {k[0]} / {k[1]}')
    print('s = (clamp(Lt_mm, 150, 325) - 153) / 172')
    print('K(s) = K_153 + C1*s + C2*s^2 + C3*s^3 + C4*s^4 + C5*s^5')
    print('Max absolute gain error over 351 fixed-length models:', max_fit_error)
    print('Worst continuous closed-loop pole real part:', max_real_pole)
    print('Worst CARE relative residual for exact gains:', max_care_residual)
    print('static const float K_C[5][2][6] = {')
    for matrix in coeff:
        print('    {')
        for row in matrix:
            values = ', '.join(f'{v: .9f}f' for v in row)
            print(f'        {{{values}}},')
        print('    },')
    print('};')


if __name__ == '__main__':
    main()
