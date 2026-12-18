function fk = fivebar_fk(alpha, beta)
% 共轴等效连杆，左侧观察，x 向车前、y 向下，角度单位 rad。
% 与 forward_solution.h 同步：0 为 AC × AB < 0，1 为 AC × AB > 0。
mode = 0;
direction = 1 - 2 * mode;
opening = deg2rad([95 205]);
passive = deg2rad([15 175]);
L1 = 210; L3 = 250;
tol = 1e-6;

fk.A = L1 * [cos(alpha); sin(alpha)];
fk.C = L1 * [cos(beta); sin(beta)];
fk.B = [0; 0];
fk.th1 = 0; fk.th2 = 0;
fk.delta_input = 0; fk.delta_passive = 0;
fk.status = 1;

% B 在 AC 的垂直平分线上，装配方向固定
ac = fk.C - fk.A;
d2 = ac' * ac;
h2 = L3^2 - d2 / 4;
if d2 < tol^2
    fk.status = 3;
    return;
end
if h2 < 0
    return;
end
fk.B = (fk.A + fk.C) / 2 + direction * sqrt(h2 / d2) * [ac(2); -ac(1)];
ab = fk.B - fk.A;
cb = fk.B - fk.C;
fk.th1 = mod(atan2(ab(2), ab(1)), 2*pi);
fk.th2 = mod(atan2(cb(2), cb(1)), 2*pi);

% 主动杆有向张角与从动杆小夹角分开检查
fk.delta_input = mod(direction * (beta - alpha), 2*pi);
fk.delta_passive = abs(mod(fk.th2 - fk.th1 + pi, 2*pi) - pi);
if fk.delta_input < opening(1) - tol || fk.delta_input > opening(2) + tol || ...
   fk.delta_passive < passive(1) - tol || fk.delta_passive > passive(2) + tol
    fk.status = 2;
    return;
end
fk.status = 0;
end
