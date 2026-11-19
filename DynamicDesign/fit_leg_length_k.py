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
MIN_MM, MAX_MM = 150., 220.
CENTER_MM, SCALE_MM = 185., 35.
SAMPLE_MM = np.linspace(MIN_MM, MAX_MM, 10)
K_153 = np.array([
    [-8.60197, -1.19550, -1.38274, -1.70608, 5.21923, 0.91107],
    [13.54527, 2.08208, 3.42935, 3.90445, 24.80724, 2.06992],
])


def calculate(mm):
    state_e, _, a, b = linearize(replace(P0, Lt=mm / 1000.))
    k, _, residual, _ = continuous_lqr(a, b, Q, R)
    return state_e[0], a, b, k, residual


def main():
    samples = np.array([calculate(mm)[3].reshape(12) for mm in SAMPLE_MM])
    s = (SAMPLE_MM - CENTER_MM) / SCALE_MM
    # Coefficients are in ascending powers: K(s)=C0+C1*s+C2*s^2+C3*s^3.
    coeff = np.polynomial.polynomial.polyfit(s, samples, 3).reshape(4, 2, 6)

    max_fit_error = 0.
    max_anchored_error = 0.
    max_real_pole = -np.inf
    max_care_residual = 0.
    for mm in np.linspace(MIN_MM, MAX_MM, 281):
        _, a, b, exact, residual = calculate(mm)
        si = (mm - CENTER_MM) / SCALE_MM
        fitted = np.polynomial.polynomial.polyval(si, coeff.reshape(4, 12)).reshape(2, 6)
        s0 = (153. - CENTER_MM) / SCALE_MM
        powers = np.array([si**i - s0**i for i in range(1, 4)])
        anchored = K_153 + np.einsum('i,ijk->jk', powers, coeff[1:])
        max_fit_error = max(max_fit_error, float(np.max(abs(fitted - exact))))
        max_anchored_error = max(max_anchored_error, float(np.max(abs(anchored - exact))))
        max_real_pole = max(max_real_pole, float(np.max(np.linalg.eigvals(a - b @ anchored).real)))
        max_care_residual = max(max_care_residual, residual)

    np.set_printoptions(precision=6, suppress=True, linewidth=150)
    print('Assumption: only Lt varies; L, y, Ip and all other parameters fixed.')
    print('Q diag:', Q, 'R diag:', R)
    print('State: theta, theta_dot, x, x_dot, phi, phi_dot')
    print('Input rows: wheel T, hip Tp; model sign, before firmware sign conversion.')
    print('Lt_mm   theta_e_rad   K wheel row / K hip row')
    for mm in SAMPLE_MM:
        theta, _, _, k, _ = calculate(mm)
        print(f'{mm:7.3f}  {theta:11.7f}  {k[0]} / {k[1]}')
    print('s = clamp((Lt_mm - 185)/35, -1, 1)')
    for power, matrix in enumerate(coeff):
        print(f'C{power} =\n{matrix}')
    print('K(s) = C0 + C1*s + C2*s*s + C3*s*s*s')
    print('Max absolute coefficient fit error over 281 fixed-length models:', max_fit_error)
    print('Firmware implementation anchors K(153 mm) to the old fixed K:')
    print('K(s) = K_153 + C1*(s-s0) + C2*(s^2-s0^2) + C3*(s^3-s0^3)')
    print('s0 = (153-185)/35; K_153 =\n', K_153)
    print('Max anchored coefficient error over 281 fixed-length models:', max_anchored_error)
    print('Worst continuous closed-loop pole real part over 281 anchored models:', max_real_pole)
    print('Worst CARE relative residual for exact gains:', max_care_residual)
    theta, _, _, exact, _ = calculate(153.)
    fitted = np.polynomial.polynomial.polyval((153. - CENTER_MM) / SCALE_MM,
                                               coeff.reshape(4, 12)).reshape(2, 6)
    print('153 mm equilibrium theta_e:', theta)
    print('153 mm exact K:\n', exact)
    print('153 mm fitted K:\n', fitted)


if __name__ == '__main__':
    main()
