%% ========================================================================
%  THIẾT KẾ LQR 7 TRẠNG THÁI (MIMO LQI + YAW STEERING LOCK)
%  Trạng thái (7x1): x = [x; x_dot; theta_P; theta_P_dot; int_x; delta; delta_dot]
%    - 5 trạng thái dọc (Longitudinal LQI): x (m), x_dot (m/s), theta_P (rad), theta_P_dot (rad/s), int_x (m*s)
%    - 2 trạng thái xoay ngang (Steering/Yaw - PT 23..26): delta (rad), delta_dot (rad/s)
%      với delta = (x_L - x_R) / d, delta_dot = (x_L_dot - x_R_dot) / d
%  Đầu vào điều khiển (2x1): u = [V_a; V_yaw]
%    - V_a   = (V_L + V_R) / 2 : Điện áp chung giữ cân bằng & tịnh tiến (Volt)
%    - V_yaw = (V_L - V_R) / 2 : Điện áp vi sai điều khiển/khóa góc xoay Yaw (Volt)
%    => Điện áp từng bánh: V_L = V_a + V_yaw,  V_R = V_a - V_yaw
%  Đánh giá: Tính ổn định, Cực - Không (Pole-Zero), Biểu đồ Bode, Biểu đồ Nyquist & Đáp ứng
%  Động cơ: JGA25-370-21.3K (12V - 280 RPM)
% =========================================================================

clear; clc; close all;

%% 1. KHAI BÁO THÔNG SỐ VẬT LÝ CỦA XE & ĐỘNG CƠ (Đơn vị SI: kg, m, s)
M = 0.675;          % Khối lượng phần thân xe (kg) - Gồm: Khung xe + Hai động cơ (Ko tính 2 bánh) (Nếu thêm 1 tầng nữa thì 710g)
m = 0.05;           % Khối lượng 1 bánh xe (kg)
r = 0.0325;         % Bán kính bánh xe (m) (đường kính 65mm -> r = 0.0325m)
L = 0.145;          % Tổng chiều cao thân xe (m)     (2 tầng + 3 khung = 14.5cm, 3 tầng + 4 khung = 18.68cm)
a = 0.10;           % Bề dày thân xe theo phương tiến/lùi (m)
d = 0.185;          % Khoảng cách giữa 2 bánh xe - Wheelbase (m) (18.5 cm = 0.185 m)
l = L / 2;          % Khoảng cách từ trục bánh xe O đến trọng tâm P (m)
g = 9.80665;        % Gia tốc trọng trường (m/s^2)

% Thông số động cơ JGA25-370-21.3K (Quy đổi tại trục bánh xe)
Mc = 0.0392266;     % Mô-men tải định mức
La = 0.0005;        % Cuộn cảm của động cơ
% Ra = 7.73798;     % Điện trở của động cơ
Ra = 6.66667;
Jeq= 0.0005;
Km_phi = 0.1089611; % Hằng số mô-men xoắn của động cơ
% Ke_phi = 0.4092556; % Hằng số sức điện động
Ke_phi = 0.3525948;
V_supply = 12.0;    % Điện áp nguồn cấp tối đa (V)

Ts = 0.005;         % Sampling time: 5ms


%% 2. TÍNH MÔ-MEN QUÁN TÍNH & HỆ SỐ ĐỘNG LỰC HỌC GỐC (Phương trình 19 & 25)
I       = 0.5 * m * r^2;                 % Mô-men quán tính 1 bánh xe (kg.m^2)
J_P     = (1/12) * M * (L^2 + a^2);      % Mô-men quán tính thân xe quanh trọng tâm P theo phương Pitch (kg.m^2)
J_delta = (1/12) * M * (a^2 + d^2);      % Mô-men quán tính thân xe khi quay quanh trục thẳng đứng Yaw (kg.m^2) (PT 20)

% --- A. Phân hệ chuyển động dọc (Forward & Pitch motion - Phương trình 19) ---
Q_eq = J_P * M + (J_P + M * l^2) * (2 * m + (2 * I) / (r^2));

% Các phần tử cơ học gốc khi đầu vào là tổng mô-men (T_L + T_R)
A23 = -(M^2 * l^2 * g) / Q_eq;
A43 =  (M * l * g * (M + 2 * m + (2 * I) / (r^2))) / Q_eq;

B21_torque =  (J_P + M * l^2 + M * l * r) / (Q_eq * r);
B41_torque = -((M * l) / r + M + 2 * m + (2 * I) / (r^2)) / Q_eq;

% --- B. Phân hệ chuyển động xoay ngang (Steering / Yaw motion - Phương trình 23..25) ---
% Phương trình (25): delta_ddot = (T_L - T_R) / [ r * (m*d + I*d/r^2 + 2*J_delta/d) ]
Q_yaw_eq         = r * (m * d + (I * d) / (r^2) + (2 * J_delta) / d);
B_yaw_torque     = 1 / Q_yaw_eq;         % Hệ số chuyển đổi hiệu mô-men (T_L - T_R) -> delta_ddot (rad/s^2)


%% 3. XÂY DỰNG MA TRẬN KHÔNG GIAN TRẠNG THÁI 7x7 (A) VÀ 7x2 (B)
% Phương trình động cơ DC cho bánh Trái (V_L) và bánh Phải (V_R):
%   T_L = (Km_phi/Ra)*V_L - (Km_phi*Ke_phi/(Ra*r))*x_L_dot
%   T_R = (Km_phi/Ra)*V_R - (Km_phi*Ke_phi/(Ra*r))*x_R_dot
%
% 1. Tổng mô-men tịnh tiến (với V_a = (V_L + V_R)/2 và x_dot = (x_L_dot + x_R_dot)/2):
%   T_L + T_R = (2*Km_phi/Ra)*V_a - (2*Km_phi*Ke_phi/(Ra*r))*x_dot
k_u = (2 * Km_phi) / Ra;                 % Hệ số chuyển đổi Điện áp V_a -> Tổng mô-men (T_L + T_R)
k_v = (2 * Km_phi * Ke_phi) / (Ra * r);  % Hệ số cản nhớt điện từ theo x_dot

A22 = -B21_torque * k_v;
A42 = -B41_torque * k_v;

B21 =  B21_torque * k_u;
B41 =  B41_torque * k_u;

% 2. Hiệu mô-men xoay góc Yaw (với V_yaw = (V_L - V_R)/2 và x_L_dot - x_R_dot = d * delta_dot theo PT 23):
%   T_L - T_R = (2*Km_phi/Ra)*V_yaw - (Km_phi*Ke_phi*d/(Ra*r))*delta_dot
k_u_yaw = (2 * Km_phi) / Ra;                   % Hệ số chuyển đổi Điện áp vi sai V_yaw -> Hiệu mô-men (T_L - T_R)
k_v_yaw = (Km_phi * Ke_phi * d) / (Ra * r);    % Hệ số cản nhớt điện từ khi xoay theo delta_dot

A77_yaw = -B_yaw_torque * k_v_yaw;             % Hệ số cản nhớt góc xoay: d(delta_dot)/dt theo delta_dot
B72_yaw =  B_yaw_torque * k_u_yaw;             % Hệ số khuếch đại V_yaw -> d(delta_dot)/dt

% Ma trận vật lý gốc 4 trạng thái dọc: x_phys = [x; x_dot; theta_P; theta_P_dot]
A_phys = [0,   1,   0, 0;
          0, A22, A23, 0;
          0,   0,   0, 1;
          0, A42, A43, 0];

B_phys = [  0;
          B21;
            0;
          B41];

C_phys = [1, 0, 0, 0;
          0, 0, 1, 0];
D_phys = [0; 0];

% Ma trận 5 trạng thái dọc (LQI): x_long = [x; x_dot; theta_P; theta_P_dot; int_x]
A_long = [A_phys, zeros(4, 1);
          1, 0, 0, 0, 0];
B_long = [B_phys;
          0];
C_long = [1, 0, 0, 0, 0;
          0, 0, 1, 0, 0];

% Ma trận 2 trạng thái xoay ngang (Yaw - PT 23..26): x_yaw = [delta; delta_dot]
A_yaw = [0,       1;
         0, A77_yaw];
B_yaw = [0;
         B72_yaw];
C_yaw = [1, 0];

% Ghép toàn bộ thành hệ 7 trạng thái (7x7) và 2 đầu vào u = [V_a; V_yaw] (7x2):
% x = [x; x_dot; theta_P; theta_P_dot; int_x; delta; delta_dot]
A = blkdiag(A_long, A_yaw);
B = [B_long,        zeros(5, 1);
     zeros(2, 1),   B_yaw];

% Ma trận đầu ra C (3x7): 3 đầu ra chính là Vị trí x (m), Góc nghiêng theta_P (rad), Góc hướng delta (rad)
C = eye(3, 7);
D = zeros(3, 2);

% Continuous-time & Discrete-time systems (7-state MIMO & decoupled sub-systems)
sysc      = ss(A, B, C, D);
sysd      = c2d(sysc, Ts);

sysc_long = ss(A_long, B_long, C_long, [0; 0]);
sysd_long = c2d(sysc_long, Ts);

sysc_yaw  = ss(A_yaw, B_yaw, C_yaw, 0);
sysd_yaw  = c2d(sysc_yaw, Ts);

fprintf('================ 1. MA TRAN KHONG GIAN TRANG THAI MO RONG (7x7) ================\n');
disp('Ma tran A (7x7):'); disp(A);
disp('Ma tran B (7x2) voi u = [V_a; V_yaw]:'); disp(B);

%% 4. ĐÁNH GIÁ TÍNH ỔN ĐỊNH HỆ HỞ, ĐIỀU KHIỂN ĐƯỢC & QUAN SÁT ĐƯỢC (7 TRẠNG THÁI)
fprintf('================ 2. DANH GIA HE THONG HO 7 TRANG THAI (OPEN-LOOP) ================\n');
poles_ol = eig(sysd.A);
fprintf('Toa do cac Diem cuc he ho roi rac (Open-Loop Discrete Poles = eig(Ad_7x7)):\n');
disp(poles_ol);
fprintf('Do lon (|z|) cua cac cuc he ho:\n');
disp(abs(poles_ol));

if any(abs(poles_ol) > 1.0)
    fprintf('=> [ĐÁNH GIÁ HỆ HỞ]: KHÔNG ỔN ĐỊNH (Unstable) do co cuc ngoai vong tron don vi |z| = %.4f > 1\n', max(abs(poles_ol)));
else
    fprintf('=> [ĐÁNH GIÁ HỆ HỞ]: Ổn định.\n');
end

% Kiểm tra tính điều khiển được (Controllability) & quan sát được (Observability)
rank_Tc = rank(ctrb(sysd.A, sysd.B));
rank_To = rank(obsv(sysd.A, sysd.C));
fprintf('=> Hang ma tran Dieu khien duoc: %d / 7\n', rank_Tc);
fprintf('=> Hang ma tran Quan sat duoc (tu x, theta_P va delta): %d / 7\n\n', rank_To);

%% 5. THIẾT KẾ BỘ ĐIỀU KHIỂN LQR 7 TRẠNG THÁI (MIMO 2x7) & ĐÁNH GIÁ ỔN ĐỊNH HỆ KÍN
% Trọng số phạt trạng thái Q (7x7) và phạt điện áp R (2x2):
%   - 5 trạng thái dọc: [x, x_dot, theta_P, theta_P_dot, int_x]
%   - 2 trạng thái xoay Yaw: [delta (rad), delta_dot (rad/s)]
q1_x         = 12605.00;  % Trọng số phạt vị trí x (m)
q2_x_dot     = 1e-8;      % Trọng số phạt vận tốc dài x_dot (m/s)
q3_theta     = 17830.00;  % Trọng số phạt góc nghiêng theta_P (rad)
q4_theta_dot = 1e-10;     % Trọng số phạt vận tốc góc theta_P_dot (rad/s)
q5_int_x     = 1000.00;     % Trọng số phạt trạng thái thứ 5 (Memory: tích phân vị trí int_x, m*s)
q6_delta     = 1000.00;    % Trọng số phạt trạng thái thứ 6 (Góc lệch hướng Yaw delta = (x_L - x_R)/d, rad)
q7_delta_dot = 1.00;      % Trọng số phạt trạng thái thứ 7 (Tốc độ góc xoay Yaw delta_dot = (v_L - v_R)/d, rad/s)

Q_long = diag([q1_x, q2_x_dot, q3_theta, q4_theta_dot, q5_int_x]);
Q_yaw  = diag([q6_delta, q7_delta_dot]);
Q      = blkdiag(Q_long, Q_yaw);          % Ma trận Q tổng hợp (7x7)

R_va   = 15.0;                            % Trọng số phạt điện áp cân bằng chung V_a (Volt)
R_vyaw = 15.0;                            % Trọng số phạt điện áp vi sai khóa hướng V_yaw (Volt)
R      = diag([R_va, R_vyaw]);            % Ma trận R tổng hợp (2x2)

% Giải phương trình Riccati rời rạc (DARE) cho toàn hệ MIMO 7 trạng thái (K_mimo: 2x7)
[K_mimo, P_riccati, poles_cl] = dlqr(sysd.A, sysd.B, Q, R);

% Tách riêng 7 hệ số phản hồi trạng thái K1..K7 vào Workspace (dùng cho Simulink & STM32)
%   Hàng 1 của K_mimo (điều khiển V_a)  : [K1, K2, K3, K4, K5,  0,  0]
%   Hàng 2 của K_mimo (điều khiển V_yaw): [ 0,  0,  0,  0,  0, K6, K7]
K1 = K_mimo(1, 1);        % Hệ số phản hồi vị trí x (V/m)
K2 = K_mimo(1, 2);        % Hệ số phản hồi vận tốc dài x_dot (V/(m/s))
K3 = K_mimo(1, 3);        % Hệ số phản hồi góc nghiêng theta_P (V/rad)
K4 = K_mimo(1, 4);        % Hệ số phản hồi vận tốc góc theta_P_dot (V/(rad/s))
K5 = K_mimo(1, 5);        % Hệ số phản hồi tích phân vị trí int_x (V/(m*s))
K6 = K_mimo(2, 6);        % Hệ số phản hồi góc lệch hướng Yaw delta (V/rad)
K7 = K_mimo(2, 7);        % Hệ số phản hồi tốc độ góc xoay Yaw delta_dot (V/(rad/s))

% Hệ số quy đổi sang hiệu vị trí bánh xe (x_L - x_R) (m) và (v_L - v_R) (m/s):
% Vì delta = (x_L - x_R)/d => K6 * delta = (K6 / d) * (x_L - x_R)
K6_pos_diff = K6 / d;     % Hệ số phản hồi theo hiệu vị trí (x_L - x_R) (V/m)
K7_vel_diff = K7 / d;     % Hệ số phản hồi theo hiệu vận tốc (v_L - v_R) (V/(m/s))

% Vector tương thích cho Simulink (K_long: 1x5, K_yaw: 1x2, K: 1x7)
K_phys = [K1, K2, K3, K4];
K_long = [K1, K2, K3, K4, K5];
K_yaw  = [K6, K7];
K      = [K1, K2, K3, K4, K5, K6, K7];

fprintf('================ 3. KET QUA LQR 7 TRANG THAI (MIMO 2x7) & ON DINH HE KIN ================\n');
fprintf('Ma tran he so phan hoi MIMO K_mimo (2x7) [Hang 1: V_a, Hang 2: V_yaw]:\n');
disp(K_mimo);
fprintf('Vector 7 he so K = [K1, K2, K3, K4, K5, K6, K7] (1x7):\n');
disp(K);
fprintf('   --- Kenh doc V_a = (V_L + V_R)/2 ---\n');
fprintf('   K1 (x)         = %10.4f  (V/m)\n',       K1);
fprintf('   K2 (x_dot)     = %10.4f  (V/(m/s))\n',   K2);
fprintf('   K3 (theta_P)   = %10.4f  (V/rad)\n',     K3);
fprintf('   K4 (theta_dot) = %10.4f  (V/(rad/s))\n', K4);
fprintf('   K5 (int_x)     = %10.4f  (V/(m*s))\n',   K5);
fprintf('   --- Kenh xoay ngang V_yaw = (V_L - V_R)/2 (d = %.3f m) ---\n', d);
fprintf('   K6 (delta)     = %10.4f  (V/rad)     <=>  K6/d (x_L - x_R) = %10.4f (V/m)\n',     K6, K6_pos_diff);
fprintf('   K7 (delta_dot) = %10.4f  (V/(rad/s)) <=>  K7/d (v_L - v_R) = %10.4f (V/(m/s))\n\n', K7, K7_vel_diff);

% Ma trận vòng kín rời rạc 7x7: A_cl = Ad - Bd * K_mimo
A_cl = sysd.A - sysd.B * K_mimo;
poles_cl_check = eig(A_cl);
fprintf('Toa do 7 Diem cuc he kin (Closed-Loop Poles = eig(Ad - Bd*K_mimo)):\n');
disp(poles_cl_check);
fprintf('Do lon cua 7 cuc he kin (|z|):\n');
disp(abs(poles_cl_check));

% Điều kiện ổn định miền rời rạc: Tất cả 7 cực phải nằm trong vòng tròn đơn vị (|z| < 1)
if all(abs(poles_cl_check) < 1.0)
    fprintf('=> [ĐÁNH GIÁ HỆ KÍN]: HỆ THỐNG 7 TRẠNG THÁI ỔN ĐỊNH TIỆM CẬN (Asymptotically Stable)!\n');
    fprintf('   (Tất cả 7 cực hệ kín đều nằm trong vòng tròn đơn vị, |z| < 1).\n\n');
else
    warning('=> [CẢNH BÁO]: Hệ kín KHÔNG ổn định (Tồn tại cực ngoài vòng tròn đơn vị: |z| >= 1)!\n\n');
end

fprintf('--- COPY DONG CODE C DUOI DAY VAO STM32 (stm32f4xx_lqr_v2.c) ---\n');
fprintf('lqr->K1 = %.4ff;\n', K1);
fprintf('lqr->K2 = %.4ff;\n', K2);
fprintf('lqr->K3 = %.4ff;\n', K3);
fprintf('lqr->K4 = %.4ff;  // Hoac dung K4_emp = -0.5627f de giam rung gyro\n', K4);
fprintf('lqr->K5 = %.4ff;\n', K5);
fprintf('lqr->K6 = %.4ff;  // Phản hồi góc Yaw delta = (x_L - x_R) / %.3ff (V/rad)\n', K6, d);
fprintf('lqr->K7 = %.4ff;  // Phản hồi tốc độ góc Yaw delta_dot = (v_L - v_R) / %.3ff (V/(rad/s))\n\n', K7, d);

%% 6. PHÂN TÍCH TỌA ĐỘ CỰC - KHÔNG (POLE-ZERO) & DỰ TRỮ ỔN ĐỊNH BODE (HỆ RỜI RẠC)
fprintf('================ 4. TOA DO CUC - KHONG & DU TRU BODE (DISCRETE) ================\n');

% A. Mô hình hệ kín rời rạc kênh dọc (Vị trí x, Góc nghiêng theta_P) và kênh xoay (Góc hướng delta)
A_cl_long = sysd_long.A - sysd_long.B * K_long;
sysd_cl_long = ss(A_cl_long, sysd_long.B, sysd_long.C, [0; 0], Ts);

A_cl_yaw  = sysd_yaw.A - sysd_yaw.B * K_yaw;
sysd_cl_yaw  = ss(A_cl_yaw, sysd_yaw.B, sysd_yaw.C, 0, Ts);

% Tách riêng kênh Góc nghiêng theta_P (Output thứ 2 của phân hệ dọc) và Góc hướng delta
sysd_ol_theta = sysd_long(2);
sysd_cl_theta = sysd_cl_long(2);

[zeros_ol_theta, poles_ol_theta] = zpkdata(sysd_ol_theta, 'v');
[zeros_cl_theta, poles_cl_theta] = zpkdata(sysd_cl_theta, 'v');

fprintf('1. Ham truyen He ho G_theta(z) = Theta_P(z) / Va(z):\n');
zpk(sysd_ol_theta)
fprintf('   - Toa do Zero cua G_theta(z):\n'); disp(zeros_ol_theta);
fprintf('   - Toa do Pole cua G_theta(z):\n'); disp(poles_ol_theta);

% B. Hàm truyền Vòng hở LQR rời rạc cho Kênh Cân Bằng Dọc L_long(z) và Kênh Xoay Yaw L_yaw(z)
sys_loop_LQR     = ss(sysd_long.A, sysd_long.B, K_long, 0, Ts);
sys_loop_LQR_yaw = ss(sysd_yaw.A,  sysd_yaw.B,  K_yaw,  0, Ts);

[GM, PM, Wcg, Wcp]             = margin(sys_loop_LQR);
[GM_yaw, PM_yaw, Wcg_y, Wcp_y] = margin(sys_loop_LQR_yaw);

fprintf('2. Danh gia Du tru On dinh tren Bieu do Bode:\n');
fprintf('   a) Kenh Can Bang Doc L_long(z) (cat tai dau vao V_a):\n');
fprintf('      - Du tru bien (Gain Margin - GM) : %.2f dB (tai tan so %.2f rad/s)\n', 20*log10(GM), Wcg);
fprintf('      - Du tru pha (Phase Margin - PM) : %.2f deg (tai tan so cat %.2f rad/s)\n', PM, Wcp);
fprintf('   b) Kenh Khoa Goc Xoay Yaw L_yaw(z) (cat tai dau vao V_yaw):\n');
fprintf('      - Du tru bien (Gain Margin - GM) : %.2f dB (tai tan so %.2f rad/s)\n', 20*log10(GM_yaw), Wcg_y);
fprintf('      - Du tru pha (Phase Margin - PM) : %.2f deg (tai tan so cat %.2f rad/s)\n\n', PM_yaw, Wcp_y);

% C. Đánh giá tính ổn định theo Tiêu chuẩn Nyquist rời rạc
poles_ol_A    = eig(sysd_long.A);
P_ol_unstable = sum(abs(poles_ol_A) > 1.0);  % Số cực hệ hở ngoài vòng tròn đơn vị (|z| > 1)
poles_cl_A    = eig(A_cl);
Z_cl_unstable = sum(abs(poles_cl_A) > 1.0);  % Số cực hệ kín 7x7 ngoài vòng tròn đơn vị (|z| > 1)

fprintf('3. Danh gia On dinh theo Tieu chuan Nyquist (Discrete Nyquist Stability Criterion):\n');
fprintf('   - So cuc khong on dinh he ho P (|z| > 1)        : %d\n', P_ol_unstable);
fprintf('   - So cuc khong on dinh he kin 7x7 Z (|z| > 1)   : %d\n', Z_cl_unstable);
if Z_cl_unstable == 0
    fprintf('   => [KET LUAN]: HE KIN 7 TRANG THAI ON DINH (N = P = %d, quy dao Nyquist bao quanh -1 dung %d vong nguoc chieu KĐH)!\n\n', P_ol_unstable, P_ol_unstable);
else
    fprintf('   => [CANH BAO]: HE KIN MAT ON DINH (Co %d cuc nam ngoai vong tron don vi)!\n\n', Z_cl_unstable);
end

%% 7. VẼ CÁC ĐỒ THỊ PHÂN TÍCH HỆ RỜI RẠC (3 CỬA SỔ ĐỒ HỌA)

% --- HÌNH 1: BẢN ĐỒ TỌA ĐỘ CỰC - KHÔNG (POLE-ZERO MAP TRÊN MẶT PHẲNG Z) ---
% figure('Name', '1. Toa do Cuc - Khong 7 Trang thai (Z-Plane)', 'Color', 'w', 'Position', [60, 100, 1250, 460]);
% 
% subplot(1, 3, 1);
% pzmap(sysd_ol_theta);
% grid on;
% title('Pole-Zero He Ho Doc: G_{\theta}(z)');
% 
% subplot(1, 3, 2);
% pzmap(sysd_cl_theta);
% grid on;
% title('Pole-Zero He Kin Doc LQI (5 cuc |z| < 1)');
% 
% subplot(1, 3, 3);
% pzmap(sysd_cl_yaw);
% grid on;
% title('Pole-Zero He Kin Yaw: T_{\delta}(z) (2 cuc |z| < 1)');
% 
% % --- HÌNH 2: BIỂU ĐỒ BODE RỜI RẠC (BODE DIAGRAM & STABILITY MARGINS) ---
% figure('Name', '2. Bieu do Bode Kenh Doc & Kenh Yaw (Discrete Bode & Margins)', 'Color', 'w', 'Position', [100, 80, 1250, 540]);
% 
% subplot(1, 3, 1);
% margin(sys_loop_LQR); % Vẽ Bode rời rạc kênh dọc kèm Gain Margin & Phase Margin
% grid on;
% 
% subplot(1, 3, 2);
% margin(sys_loop_LQR_yaw); % Vẽ Bode rời rạc kênh xoay Yaw kèm Gain Margin & Phase Margin
% grid on;
% 
% subplot(1, 3, 3);
% bode(sysd_ol_theta, 'r--', sysd_cl_theta, 'b', sysd_cl_yaw, 'm-.');
% grid on;
% title('So sanh Bode: He ho vs He kin (\Theta_P / V_a & \Delta / V_{yaw})');
% legend('He ho G_{\theta}(z)', 'He kin Doc T_{\theta}(z)', 'He kin Yaw T_{\delta}(z)', 'Location', 'southwest');
% % 
% % % --- HÌNH 3: BIỂU ĐỒ NYQUIST RỜI RẠC ---
% figure('Name', '3. Bieu do Nyquist (Discrete Nyquist Plot)', 'Color', 'w', 'Position', [160, 60, 1100, 520]);
% % 
% % % Subplot 1: Biểu đồ Nyquist toàn cảnh & hiển thị điểm tới hạn
% subplot(1, 2, 1);
% nyquist(sys_loop_LQR); hold on;
% plot(-1, 0, 'r+', 'MarkerSize', 14, 'LineWidth', 2.5);
% th_c = linspace(0, 2*pi, 200);
% plot(cos(th_c), sin(th_c), 'k:', 'LineWidth', 1.0);       % Vòng tròn đơn vị |L|=1
% plot(-1 + cos(th_c), sin(th_c), 'm--', 'LineWidth', 1.2); % Vòng tròn an toàn Kalman |1+L|=1
% grid on;
% title(sprintf('Nyquist Vong ho L(z) [GM = %.2f dB, PM = %.1f^\\circ]', 20*log10(GM), PM));
% legend('Nyquist L(e^{j\omega T})', 'Diem toi han (-1, 0j)', 'Vong tron don vi |L|=1', 'Vong tron an toan |1+L|=1', 'Location', 'best');
% 
% % Subplot 2: Zoom chi tiết quanh điểm tới hạn (-1, 0j) để kiểm tra bao quanh
% subplot(1, 2, 2);
% nyquist(sys_loop_LQR); hold on;
% plot(-1, 0, 'r+', 'MarkerSize', 16, 'LineWidth', 2.5);
% plot(cos(th_c), sin(th_c), 'k:', 'LineWidth', 1.2);
% plot(-1 + cos(th_c), sin(th_c), 'm--', 'LineWidth', 1.5);
% grid on;
% xlim([-2.5, 0.5]);
% ylim([-1.5, 1.5]);
% title('Zoom chi tiet quanh diem toi han (-1, 0j)');