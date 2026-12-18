"""单点求解和腿长调度共用的连续时间 LQR 入口。依赖 NumPy。"""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from serial_leg_dynamics import Parameters, check, linearize


PROFILES = Path(__file__).resolve().with_name("profiles.json")
Q_DEFAULT = (10, 1, 50, 10, 800, 1)
R_DEFAULT = (20, 1)
STATE_ORDER = ("theta", "theta_dot", "x", "x_dot", "phi", "phi_dot")
INPUT_ORDER = ("T", "Tp")


def load_leg_data(path):
    """从 CAD 轮心和腿质心坐标投影出 L、y，保留单腿质心惯量 Ip。"""
    samples = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            lt, bx, by, gx, gy, ip = (
                float(row[key]) for key in ("Lt_mm", "Bx_mm", "By_mm", "Gpx_mm", "Gpy_mm", "Ip_kg_m2")
            )
            if not np.isfinite([lt, bx, by, gx, gy, ip]).all() or lt <= 0 or ip <= 0:
                raise ValueError(f"腿长样本包含无效数值，Lt={lt:g} mm")
            if abs(np.hypot(bx, by) - lt) > 0.01:
                raise ValueError(f"Lt 和轮心坐标不一致，Lt={lt:g} mm")
            length = ((bx - gx) * bx + (by - gy) * by) / lt
            offset = (by * gx - bx * gy) / lt
            samples.append((lt, length, offset, ip))

    if not samples:
        raise ValueError("腿长表没有数据")
    data = np.array(sorted(samples))
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("腿长表中的 Lt 不能重复")
    return data


def load_profile(path, name, leg_data=None):
    profile = json.loads(path.read_text(encoding="utf-8-sig"))[name]
    body = profile["body"]
    fixed = profile["wheel_and_leg"]
    physical = {
        "R": fixed["wheel_radius_mm"] / 1000,
        "mw": fixed["wheel_mass_kg"],
        "mp": fixed["leg_mass_kg"],
        "Iw": fixed["wheel_inertia_kg_m2"],
        "M": body["mass_kg"] / 2,
        "IM": body["pitch_inertia_kg_m2"] / 2,
        "body_x": body["com_x_mm"] / 1000,
        "l": -body["com_y_mm"] / 1000,
    }
    sweep = profile["leg_sweep"]
    if leg_data is None and "csv" in sweep:
        leg_data = path.parent / sweep["csv"]
    if leg_data is not None:
        return physical, load_leg_data(leg_data), dict(leg_model="cad_csv", leg_data=str(leg_data))
    if "left_csv" in sweep:
        # 仅在相同采样腿长上平均质量属性，两条腿运行时各自查曲线。
        left = load_leg_data(path.parent / sweep["left_csv"])
        right = load_leg_data(path.parent / sweep["right_csv"])
        if not np.array_equal(left[:, 0], right[:, 0]):
            raise ValueError("左右腿的 CAD 采样腿长必须逐点对应")
        return physical, (left + right) / 2, dict(leg_model="paired_cad", **sweep)

    # 早期无云台模型仅有一组腿质心属性，腿长扫描沿用这一组。
    lo, hi, count = sweep["fit_min_mm"], sweep["fit_max_mm"], sweep["fit_points"]
    if not 0 < lo < hi or count < 2:
        raise ValueError("固定质心的扫点范围和点数无效")
    lengths = np.linspace(lo, hi, count)
    const = np.tile([sweep["L_mm"], sweep["y_mm"], sweep["Ip_kg_m2"]], (count, 1))
    return physical, np.column_stack((lengths, const)), dict(
        leg_model="fixed_mass_properties", reference_lt_mm=sweep["reference_mm"]
    )


def params_at_length(lt, data, fixed):
    grid, length, offset, ip = data.T
    if not grid[0] <= lt <= grid[-1]:
        raise ValueError(f"Lt={lt:g} mm 超出数据区间 [{grid[0]:g}, {grid[-1]:g}] mm")
    return Parameters(
        Lt=lt / 1000, L=np.interp(lt, grid, length) / 1000,
        y=np.interp(lt, grid, offset) / 1000, Ip=np.interp(lt, grid, ip),
        **fixed,
    )


def manual_params():
    print("输入 SI 参数。COM 相对髋轴的两个坐标取车前、向上为正。")
    print("机体质量与惯量填整件值，脚本折半。轮和腿填单侧值。")
    radius = float(input("轮半径 R [m]: "))
    lt = float(input("轮心到髋轴 Lt [m]: "))
    length = float(input("轮心到腿质心的轴向投影 L [m]: "))
    offset = float(input("腿质心前向横偏 y [m]: "))
    body_x = float(input("机体质心前向偏移 [m，默认 0]: ") or "0")
    body_z = float(input("机体质心高度 [m，髋轴上方为正]: "))
    mw = float(input("单轮质量 [kg]: "))
    mp = float(input("单腿质量 [kg]: "))
    body_mass = float(input("机体整件质量 [kg]: "))
    iw = float(input("单轮绕轮轴惯量 [kg*m^2]: "))
    ip = float(input("单腿绕自身质心惯量 [kg*m^2]: "))
    body_inertia = float(input("机体整件绕自身质心俯仰惯量 [kg*m^2]: "))
    gravity = float(input("重力加速度 [m/s^2，默认 9.81]: ") or "9.81")
    return Parameters(R=radius, Lt=lt, L=length, y=offset, l=body_z, mw=mw, mp=mp,
                      M=body_mass / 2, Iw=iw, Ip=ip, IM=body_inertia / 2,
                      g=gravity, body_x=body_x)


def solve_at_length(p, phi, q, r):
    """用 Hamiltonian 稳定子空间求连续 CARE，并检查闭环极点。"""
    if not np.isfinite(list(asdict(p).values())).all() or min(
        p.R, p.Lt, p.mw, p.mp, p.M, p.Iw, p.Ip, p.IM, p.g
    ) <= 0:
        raise ValueError("物理参数须有限，质量、惯量、轮半径、腿长和重力须大于零")
    xe, ue, A, B = linearize(p, phi)
    Q, R = np.diag(q), np.diag(r)
    BRB = B @ np.linalg.solve(R, B.T)
    hamiltonian = np.block([[A, -BRB], [-Q, -A.T]])
    eigenvalues, eigenvectors = np.linalg.eig(hamiltonian)
    stable = eigenvalues.real < -1e-9
    n = len(xe)
    if np.count_nonzero(stable) != n:
        raise ValueError("Hamiltonian 稳定子空间维数异常，请核对参数和 Q/R")
    X, Y = eigenvectors[:n, stable], eigenvectors[n:, stable]
    if np.linalg.cond(X) > 1e12:
        raise ValueError("Riccati 求解病态，请核对量纲及权重")
    P = np.linalg.solve(X.T, Y.T).T
    if np.max(np.abs(P.imag)) > 1e-7 * max(1., np.max(np.abs(P.real))):
        raise ValueError("Riccati 解存在明显虚部")
    P = (P.real + P.real.T) / 2
    K = np.linalg.solve(R, B.T @ P)
    care = A.T @ P + P @ A - P @ BRB @ P + Q
    residual = np.linalg.norm(care) / max(1., np.linalg.norm(Q), np.linalg.norm(A.T @ P))
    poles = np.linalg.eigvals(A - B @ K)
    if residual > 1e-6 or np.max(poles.real) >= 0:
        raise ValueError(f"CARE 或闭环检查失败，Lt={1000 * p.Lt:g} mm")
    return xe, ue, A, B, K, residual, poles


def single(p, phi, q, r):
    xe, ue, A, B, K, residual, poles = solve_at_length(p, phi, q, r)
    print(f"Lt={1000 * p.Lt:g} mm, theta_e={xe[0]:.9g} rad ({np.degrees(xe[0]):.6g} deg)")
    print("xe =", xe, "\nue =", ue)
    print("A =\n", A, "\nB =\n", B, "\nK =\n", K)
    print("闭环极点 =", poles, "\nCARE 相对残差 =", residual)
    diagnostics = check(p, phi)
    print("动力学检查 =", diagnostics)
    return dict(parameters=asdict(p), xe=xe.tolist(), ue=ue.tolist(), A=A.tolist(),
                B=B.tolist(), K=K.tolist(), care_relative_residual=float(residual),
                closed_loop_poles=np.column_stack((poles.real, poles.imag)).tolist(),
                checks=diagnostics)


def fit(data, fixed, degree, phi, q, r):
    lengths = data[:, 0]
    if not 1 <= degree < len(lengths):
        raise ValueError(f"拟合阶数须介于 1 和 {len(lengths) - 1} 之间")

    # C 导出用 float，验证时也使用导出的精度。
    center = float(np.float32((lengths[-1] + lengths[0]) / 2))
    inv_half_range = float(np.float32(2 / (lengths[-1] - lengths[0])))
    samples, target = [], []
    print("Lt [mm]      theta_e [deg]   CARE 相对残差")
    for lt in lengths:
        p = params_at_length(lt, data, fixed)
        xe, ue, _, _, K, residual, _ = solve_at_length(p, phi, q, r)
        samples.append(dict(lt_mm=float(lt), parameters=asdict(p),
                            theta_e_rad=float(xe[0]), K=K.tolist()))
        target.append(np.r_[K.ravel(), xe[0]])
        print(f"{lt:11.6g}  {np.degrees(xe[0]):14.6g}   {residual:.3g}")

    coeff = np.polynomial.polynomial.polyfit(
        (lengths - center) * inv_half_range, target, degree
    ).astype(np.float32)
    k_coeff = coeff[:, :12].reshape(degree + 1, 2, 6)
    theta_coeff = coeff[:, 12]

    max_k_error = np.zeros((2, 6))
    max_theta_error = 0.
    worst_pole_real = -np.inf
    worst_pole_length = float(lengths[0])
    validation_grid = np.unique(np.r_[np.linspace(lengths[0], lengths[-1], 401), lengths])
    for lt in validation_grid:
        p = params_at_length(lt, data, fixed)
        xe, _, A, B, K, _, _ = solve_at_length(p, phi, q, r)
        s = (np.float32(lt) - np.float32(center)) * np.float32(inv_half_range)
        fitted = np.polynomial.polynomial.polyval(s, coeff)
        K_fit = fitted[:12].reshape(2, 6)
        max_k_error = np.maximum(max_k_error, np.abs(K_fit - K))
        max_theta_error = max(max_theta_error, abs(fitted[12] - xe[0]))
        pole_real = np.linalg.eigvals(A - B @ K_fit).real.max()
        if pole_real > worst_pole_real:
            worst_pole_real = pole_real
            worst_pole_length = float(lt)
    if worst_pole_real >= 0:
        raise ValueError(f"拟合 K 在 Lt={worst_pole_length:g} mm 处闭环不稳定，请调整拟合阶数或采样")

    print("\nK 各项最大绝对误差 =\n", max_k_error)
    print(f"theta_e 最大误差 = {np.degrees(max_theta_error):.6g} deg")
    print(f"最大闭环极点实部 = {worst_pole_real:.6g} 1/s，Lt={worst_pole_length:g} mm")
    print(f"\n// s = (Lt_mm - {c_float(center)}) * {c_float(inv_half_range)}")
    print("// 系数按升幂排列。K、theta_e 同用 Horner 求值。")
    print(f"static const float LQR_K_C[{degree + 1}][2][6] = {{")
    for pair in k_coeff:
        print("    { " + ", ".join(c_array(row) for row in pair) + " },")
    print("};")
    print(f"static const float LQR_THETA_E_C[{degree + 1}] = {c_array(theta_coeff)};")
    print(f"static const float LQR_TP_E_NM = {c_float(ue[1])};  // 单侧模型力矩")
    return dict(degree=degree, lt_range_mm=lengths[[0, -1]].tolist(), center_mm=center,
                inv_half_range_per_mm=inv_half_range, K_coeff_ascending=k_coeff.tolist(),
                theta_e_coeff_ascending=theta_coeff.tolist(), Tp_e_Nm=float(ue[1]),
                samples=samples, validation=dict(points=len(validation_grid),
                max_abs_K_error=max_k_error.tolist(), max_abs_theta_e_error_rad=float(max_theta_error),
                max_pole_real_per_s=float(worst_pole_real), max_pole_lt_mm=worst_pole_length))


def c_float(value):
    number = f"{value:.9g}"
    if "." not in number and "e" not in number:
        number += ".0"
    return number + "f"


def c_array(values):
    return "{ " + ", ".join(c_float(value) for value in values) + " }"


def main():
    parser = argparse.ArgumentParser(description="串联轮腿单侧 LQR 和配平角调度")
    commands = parser.add_subparsers(dest="mode", required=True)
    for command, desc in (
        ("single", "按选定构型算指定腿长的 A/B、K 和配平点"),
        ("fit", "按腿长样本拟合 K 和 theta_e"),
        ("manual", "交互输入一组物理参数，独立计算"),
    ):
        sub = commands.add_parser(command, help=desc)
        sub.add_argument("--q", nargs=6, type=float, default=Q_DEFAULT, metavar="Q")
        sub.add_argument("--r", nargs=2, type=float, default=R_DEFAULT, metavar="R")
        sub.add_argument("--phi-e", type=float, default=0., help="配平机体俯仰 [rad]")
        sub.add_argument("--save", type=Path, help="把本次结果保存到 JSON 文件")
        if command != "manual":
            sub.add_argument("--body", choices=("with-gimbal", "without-gimbal"), default="with-gimbal")
            sub.add_argument("--profiles", type=Path, default=PROFILES)
            sub.add_argument("--leg-data", type=Path, help="覆盖所选构型的腿长表")
        if command == "single":
            sub.add_argument("--lt-mm", required=True, type=float)
        elif command == "fit":
            sub.add_argument("--degree", type=int, help="默认采用构型指定的阶数，未指定时用五次")
    args = parser.parse_args()
    if not np.isfinite([*args.q, *args.r, args.phi_e]).all() or min(args.q) < 0 or min(args.r) <= 0:
        parser.error("Q 须非负，R 须为正，权重和 phi_e 须为有限值")

    np.set_printoptions(precision=9, suppress=True, linewidth=130)
    try:
        if args.mode == "manual":
            source = dict(body="manual")
            result = single(manual_params(), args.phi_e, args.q, args.r)
        else:
            fixed, data, leg_source = load_profile(args.profiles, args.body, args.leg_data)
            source = dict(body=args.body, profiles=str(args.profiles), **leg_source)
            print(f"构型 {args.body}，phi_e={args.phi_e:g} rad，Q={list(args.q)}，R={list(args.r)}")
            if leg_source["leg_model"] == "fixed_mass_properties":
                print(f"L、y、Ip 固定为 Lt={leg_source['reference_lt_mm']:g} mm 的原始值")
            if args.mode == "single":
                p = params_at_length(args.lt_mm, data, fixed)
                result = single(p, args.phi_e, args.q, args.r)
            else:
                degree = leg_source.get("degree", 5) if args.degree is None else args.degree
                result = fit(data, fixed, degree, args.phi_e, args.q, args.r)
        if args.save:
            output = dict(mode=args.mode, source=source, state_order=STATE_ORDER, input_order=INPUT_ORDER,
                          phi_e_rad=args.phi_e, Q_diag=args.q, R_diag=args.r, **result)
            args.save.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            print(f"已保存 {args.save}")
    except (ValueError, KeyError, TypeError, OSError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
