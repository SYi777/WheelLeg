# -*- coding: utf-8 -*-
"""
五连杆轮腿 雅可比矩阵 计算与验证 (Python 版, 无需 MATLAB)
===========================================================
机构 (与 Kinematics/forward_solution.c 一致):

        O (基座, 车体)
       / \\
     l1   l2     <- 主动杆, 驱动角 alpha, beta
     /     \\
    A       C    <- 主动关节
     \\     /
     l3   l4     <- 被动杆, 全局角 theta1, theta2
       \\ /
        B        <- 末端 = 轮心

    坐标系: 从车辆左侧看，车头在画面左边；O=(0,0)，X 向车头为正，Y 向下为正，角度逆时针为正
    杆长:   l1 = l2 = 210 mm,  l3 = l4 = 250 mm

验证内容:
  1. 符号推导: 闭环约束微分, 消去 theta1', theta2',
     解出 B' = J·[alpha'; beta'], 与 C 代码闭式逐项对比
  2. 数值验证: 与 forward_solution.c 相同正解 + 中心差分 d B/d(alpha,beta)
  3. 虚功校验: tau = J^T·F 的功率守恒
  4. 奇异扫描: 全工作空间 det(J) / 条件数, VMC 力映射放大与失效区
"""

import math
import re
from pathlib import Path
import sys

# Windows 控制台默认 GBK, 强制 UTF-8 输出避免中文乱码
if sys.stdout.encoding and sys.stdout.encoding.lower() != 'utf-8':
    sys.stdout.reconfigure(encoding='utf-8')

import numpy as np
from sympy import symbols, sin, cos, Matrix, simplify, trigsimp

# ---------------- 参数 (与 forward_solution.h 一致) ----------------
header = (Path(__file__).resolve().parents[2] / "Kinematics/forward_solution.h").read_text(encoding="utf-8")


def config(name):
    match = re.search(rf"^#define\s+{name}\s+([0-9.eE+-]+)", header, re.MULTILINE)
    if not match:
        raise ValueError(f"缺少运动学参数 {name}")
    return float(match[1])


L1 = L2 = config("L1")
L3 = L4 = config("L3")
EPS = config("EPS")
OPEN_MIN = math.radians(config("FK_OPEN_MIN_DEG"))
OPEN_MAX = math.radians(config("FK_OPEN_MAX_DEG"))
PASSIVE_MIN = math.radians(config("FK_PASSIVE_MIN_DEG"))
PASSIVE_MAX = math.radians(config("FK_PASSIVE_MAX_DEG"))
OPEN_SIGN = 1 if config("ASSEMBLY_MODE") == 0 else -1


# ---------------- 角度工具 (与 C 代码一致) ----------------
def wrap(a):
    a = math.fmod(a, 2.0 * math.pi)
    if a > math.pi:
        a -= 2.0 * math.pi
    if a < -math.pi:
        a += 2.0 * math.pi
    return a


def wrap_pos(a):
    a = math.fmod(a, 2.0 * math.pi)
    return a + 2.0 * math.pi if a < 0.0 else a


def fivebar_fk(alpha, beta, sign=OPEN_SIGN):
    ax, ay = L1 * math.cos(alpha), L1 * math.sin(alpha)
    cx, cy = L2 * math.cos(beta), L2 * math.sin(beta)
    dx, dy = cx - ax, cy - ay
    d2 = dx ** 2 + dy ** 2
    h2 = L3 ** 2 - d2 / 4
    if d2 < EPS ** 2 or h2 < 0:
        return None

    scale = sign * math.sqrt(h2 / d2)
    bx = (ax + cx) / 2 + scale * dy
    by = (ay + cy) / 2 - scale * dx
    th1 = wrap_pos(math.atan2(by - ay, bx - ax))
    th2 = wrap_pos(math.atan2(by - cy, bx - cx))
    opening = wrap_pos(sign * (beta - alpha))
    passive = abs(wrap(th2 - th1))
    if not (OPEN_MIN - EPS <= opening <= OPEN_MAX + EPS and
            PASSIVE_MIN - EPS <= passive <= PASSIVE_MAX + EPS):
        return None
    return dict(A=(ax, ay), C=(cx, cy), B=(bx, by), th1=th1, th2=th2,
                delta_input=opening, delta_passive=passive)


def fivebar_ik(x, y, sign=OPEN_SIGN):
    length = math.hypot(x, y)
    if length <= EPS:
        return None
    cosine = (L1 ** 2 + length ** 2 - L3 ** 2) / (2 * L1 * length)
    if abs(cosine) > 1.0 + EPS:
        return None
    offset = math.acos(max(-1.0, min(1.0, cosine)))
    polar = math.atan2(y, x)
    qa = wrap_pos(polar - sign * offset)
    qb = wrap_pos(polar + sign * offset)
    fk = fivebar_fk(qa, qb, sign)
    if not fk or math.dist(fk["B"], (x, y)) > 0.5:
        return None
    return qa, qb, fk


# ---------------- 雅可比闭式 (fivebar_jacobian 的 Python 移植) ----------------
def jac_closed(alpha, beta, th1, th2):
    sd = math.sin(wrap(th2 - th1))
    if abs(sd) < EPS:
        return None
    inv = 1.0 / sd
    s1 = L1 * math.sin(wrap(th1 - alpha))
    s2 = L2 * math.sin(wrap(th2 - beta))
    return np.array([
        [inv * math.sin(th2) * s1,   inv * (-math.sin(th1)) * s2],
        [inv * (-math.cos(th2)) * s1, inv * math.cos(th1) * s2],
    ])


# ======================================================================
# 1. 符号推导: 闭环约束微分 -> J
#    B = A + l3·u1 = C + l4·u2,  u1 = [cosθ1, sinθ1], u2 = [cosθ2, sinθ2]
#    B' = A' + l3·θ1'·v1 = C' + l4·θ2'·v2,  v = [-sinθ, cosθ]
# ======================================================================
print("=" * 70)
print("1. 符号推导 J (sympy), 与 C 代码闭式对比")
print("=" * 70)

alpha, beta, th1, th2 = symbols('alpha beta theta1 theta2', real=True)
l1, l2, l3, l4 = symbols('l1 l2 l3 l4', positive=True)
ad, bd, th1d, th2d, xbd, ybd = symbols("ad bd th1d th2d xbd ybd", real=True)

# M·[xbd, ybd, th1d, th2d]^T = N·[ad, bd]^T
M = Matrix([[1, 0,  l3 * sin(th1), 0],
            [0, 1, -l3 * cos(th1), 0],
            [1, 0,  0,             l4 * sin(th2)],
            [0, 1,  0,            -l4 * cos(th2)]])
N = Matrix([[-l1 * sin(alpha), 0],
            [l1 * cos(alpha),  0],
            [0,               -l2 * sin(beta)],
            [0,                l2 * cos(beta)]])

S = M.inv() * N          # 行 = [xbd, ybd, th1d, th2d], 列 = [ad, bd]
J_sym = S[0:2, :]        # B' = J_sym · [alpha'; beta']

# C 代码闭式 (forward_solution.c fivebar_jacobian)
s1 = l1 * sin(th1 - alpha)
s2 = l2 * sin(th2 - beta)
J_c = 1 / sin(th2 - th1) * Matrix([
    [sin(th2) * s1,  -sin(th1) * s2],
    [-cos(th2) * s1,  cos(th1) * s2],
])

D = simplify(trigsimp(J_sym - J_c))
if D == Matrix.zeros(2, 2):
    print("  [OK] sympy 推导结果 与 C 代码闭式 完全一致 (逐项化简为零)")
    print("  J = 1/sin(θ2-θ1) · [ sinθ2·l1·sin(θ1-α),  -sinθ1·l2·sin(θ2-β) ]")
    print("                     [ -cosθ2·l1·sin(θ1-α),  cosθ1·l2·sin(θ2-β) ]")
else:
    print("  [FAIL] 符号对比未化简为零, 改为随机数值点检查:")
    rng = np.random.default_rng(1)
    ok = True
    for _ in range(200):
        vals = dict(alpha=rng.uniform(0, 2 * np.pi), beta=rng.uniform(0, 2 * np.pi),
                    th1=rng.uniform(0, 2 * np.pi), th2=rng.uniform(0, 2 * np.pi),
                    l1=210.0, l2=210.0, l3=250.0, l4=250.0)
        dmax = max(abs(float((J_sym - J_c)[i, j].subs(vals))) for i in range(2) for j in range(2))
        if dmax > 1e-9:
            ok = False
            break
    print("  " + ("[OK] 200 个随机点数值一致" if ok else "[FAIL] 数值不一致!"))

# ======================================================================
# 2. 数值验证: 中心差分 vs 闭式
# ======================================================================
print()
print("=" * 70)
print("2. 数值验证: 中心差分 d B/d(alpha,beta) vs 闭式 J")
print("=" * 70)

# 独立用 OB 轴向投影计算腿长，验证跨 180 度、整腿转动和角度绕回。
checked = 0
max_position_error = 0.0
for sign in (1, -1):
    for opening in np.r_[np.linspace(OPEN_MIN, OPEN_MAX, 221), np.deg2rad([179.99, 180, 180.01])]:
        if not OPEN_MIN <= opening <= OPEN_MAX:
            continue
        half = opening / 2
        length = L1 * math.cos(half) + math.sqrt(L3 ** 2 - (L1 * math.sin(half)) ** 2)
        for polar in np.deg2rad(np.arange(-180, 180, 5)):
            x, y = length * math.cos(polar), length * math.sin(polar)
            qa, qb, fk = fivebar_ik(x, y, sign)
            assert abs(wrap(qa - (polar - sign * half))) < 1e-9
            assert abs(wrap(qb - (polar + sign * half))) < 1e-9
            assert abs(fk["delta_input"] - opening) < 1e-9
            assert jac_closed(qa, qb, fk["th1"], fk["th2"]) is not None
            err = math.dist(fk["B"], (x, y))
            max_position_error = max(max_position_error, err)
            checked += 1
    for opening in (OPEN_MIN - 0.001, OPEN_MAX + 0.001):
        assert fivebar_fk(0.0, sign * opening, sign) is None
assert fivebar_fk(0.0, 0.0) is None
assert fivebar_ik(0.0, 0.0) is None
assert fivebar_ik(0.0, L1 + L3 + 1) is None
assert max_position_error < 1e-8
print(f"  双装配方向正逆解闭环 {checked} 点，最大位置误差 {max_position_error:.3e} mm")


fd_max_err = 0.0
fd_tested = 0
h = 1e-6
rng = np.random.default_rng(42)

# 在 180 度及两侧直接对雅可比做中心差分
pose_list = []
for y_abs in (120.0, math.sqrt(L3 ** 2 - L1 ** 2), 155.0, 250.0, 300.0, 325.0):
    r = fivebar_ik(0.0, y_abs)
    if r:
        pose_list.append(('站立 B=(0,+%.3f)' % y_abs, r[0], r[1]))
assert pose_list, "站立样例超出当前限位"
# 随机有效位形
grid = np.arange(0.0, 2 * np.pi, np.deg2rad(3.0))
valid = [(a, b) for a in grid for b in grid if fivebar_fk(a, b)]
idx = rng.choice(len(valid), size=min(30, len(valid)), replace=False)
for i in idx:
    pose_list.append(('随机 #%d' % i, valid[i][0], valid[i][1]))

for name, a0, b0 in pose_list:
    fk0 = fivebar_fk(a0, b0)
    if not fk0:
        continue
    Jc = jac_closed(a0, b0, fk0['th1'], fk0['th2'])
    if Jc is None:
        continue
    # 中心差分 (检查扰动后位形仍在同一分支)
    fkp = fivebar_fk(a0 + h, b0)
    fkm = fivebar_fk(a0 - h, b0)
    if not (fkp and fkm and abs(wrap(fkp['th1'] - fkm['th1'])) < 0.1):
        continue
    Jn = np.zeros((2, 2))
    Jn[:, 0] = (np.array(fkp['B']) - np.array(fkm['B'])) / (2 * h)
    fkp = fivebar_fk(a0, b0 + h)
    fkm = fivebar_fk(a0, b0 - h)
    if not (fkp and fkm and abs(wrap(fkp['th1'] - fkm['th1'])) < 0.1):
        continue
    Jn[:, 1] = (np.array(fkp['B']) - np.array(fkm['B'])) / (2 * h)
    err = np.max(np.abs(Jn - Jc)) / max(1.0, np.max(np.abs(Jc)))
    fd_max_err = max(fd_max_err, err)
    fd_tested += 1
    print("  %-16s J 最大相对误差 = %.3e" % (name, err))

assert fd_tested > 0 and fd_max_err < 1e-6
print("  => %d 个位形全部通过, 最大相对误差 %.3e" % (fd_tested, fd_max_err))

# ======================================================================
# 3. 虚功校验 + VMC 力矩映射示例
# ======================================================================
print()
print("=" * 70)
print("3. 虚功校验 tau = J^T·F 与典型位形的 J")
print("=" * 70)

for name, a0, b0 in pose_list[:3]:
    fk = fivebar_fk(a0, b0)
    Jc = jac_closed(a0, b0, fk['th1'], fk['th2'])
    qd = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1)])
    Bd = Jc @ qd
    F = np.array([rng.uniform(-10, 10), rng.uniform(-10, 10)])
    p1 = F @ Bd
    p2 = (Jc.T @ F) @ qd
    print()
    print("  [%s]" % name)
    print("    alpha=%.3f rad(%.1f°) beta=%.3f rad(%.1f°)" %
          (a0, np.rad2deg(a0), b0, np.rad2deg(b0)))
    print("    theta1=%.3f° theta2=%.3f°  B=(%.1f, %.1f)" %
          (np.rad2deg(fk['th1']), np.rad2deg(fk['th2']), fk['B'][0], fk['B'][1]))
    print("    J =")
    print("      [ %8.3f  %8.3f ]" % tuple(Jc[0]))
    print("      [ %8.3f  %8.3f ]" % tuple(Jc[1]))
    print("    det(J) = %.1f   cond(J) = %.2f" % (np.linalg.det(Jc), np.linalg.cond(Jc)))
    print("    功率守恒: F·B' = %.6f, tau·q' = %.6f  (一致=%s)" %
          (p1, p2, abs(p1 - p2) < 1e-9))
    # 腿对轮心的向下推力示例: Y 向下为正，F=(0,+mg)；地面对轮的支持力方向相反。
    Fg = np.array([0.0, 196.0])
    tau = Jc.T @ Fg
    print("    腿向下推轮心 196N (F=(0,+196)N): tau = (%.1f, %.1f) N·mm" %
          (tau[0], tau[1]))

# ======================================================================
# 4. 工作空间奇异扫描
# ======================================================================
print()
print("=" * 70)
print("4. 工作空间奇异扫描 (alpha, beta 全圆 2° 网格)")
print("=" * 70)

g = np.arange(0.0, 2 * np.pi, np.deg2rad(2.0))
n_ok = 0
det_min, det_max = 1e30, -1e30
cond_max = 0.0
near_sing = 0
det_list = []
for a in g:
    for b in g:
        fk = fivebar_fk(a, b)
        if not fk:
            continue
        n_ok += 1
        Jc = jac_closed(a, b, fk['th1'], fk['th2'])
        if Jc is None:
            continue
        det = np.linalg.det(Jc)
        det_list.append(det)
        det_min = min(det_min, det)
        det_max = max(det_max, det)
        cond_max = max(cond_max, np.linalg.cond(Jc))
        if abs(math.sin(wrap(fk['th2'] - fk['th1']))) < 0.05 or \
           abs(math.sin(wrap(fk['th1'] - a))) < 0.05 or \
           abs(math.sin(wrap(fk['th2'] - b))) < 0.05:
            near_sing += 1

print("  有效位形: %d / %d (其余为超出杆长或关节角限制)" % (n_ok, g.size ** 2))
print("  det(J) 范围: [%.1f, %.1f] mm^2" % (det_min, det_max))
print("  |det(J)| 中位数: %.1f mm^2" % np.median(np.abs(det_list)))
print("  max cond(J): %.1f" % cond_max)
print("  近奇异位形 (任一 sin<0.05): %d 个" % near_sing)
print()
print("  奇异条件:  sin(θ2-θ1)=0  -> AB,CB 共线 (腿伸直/折死)")
print("             sin(θ1-α) =0  -> OA,AB 共线")
print("             sin(θ2-β) =0  -> OC,CB 共线")
print("  主动杆反向共线时，单独检查从动杆和雅可比即可。")
