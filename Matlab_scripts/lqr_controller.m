%% ========================================================================
%  THIẾT KẾ LQR 4 TRẠNG THÁI - ĐẦU VÀO ĐIỆN ÁP Va (1 PHẦN TỬ)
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
l = L / 2;          % Khoảng cách từ trục bánh xe O đến trọng tâm P (m)
g = 9.80665;        % Gia tốc trọng trường (m/s^2)

% Thông số động cơ JGA25-370-21.3K (Quy đổi tại trục bánh xe)
Mc = 0.0392266;     % Mô-men tải định mức
La = 0.0005;        % Cuộn cảm của động cơ
% Ra = 7.73798;       % Điện trở của động cơ
Ra = 6.66667;
Jeq= 0.0005;        
Km_phi = 0.1089611; % Hằng số mô-men xoắn của động cơ
% Ke_phi = 0.4092556; % Hằng số sức điện động
Ke_phi = 0.3525948;
V_supply = 12.0;    % Điện áp nguồn cấp tối đa (V)

Ts = 0.005;             % Sampling time: 5ms


%% 2. TÍNH MÔ-MEN QUÁN TÍNH & HỆ SỐ ĐỘNG LỰC HỌC GỐC (Phương trình 19)
I   = 0.5 * m * r^2;                 % Mô-men quán tính 1 bánh xe (kg.m^2)
J_P = (1/12) * M * (L^2 + a^2);      % Mô-men quán tính thân xe quanh trọng tâm P (kg.m^2)

% Mẫu số chung tương đương Q_eq
Q_eq = J_P * M + (J_P + M * l^2) * (2 * m + (2 * I) / (r^2));

% Các phần tử cơ học gốc khi đầu vào là tổng mô-men (T_L + T_R)
A23 = -(M^2 * l^2 * g) / Q_eq;
A43 =  (M * l * g * (M + 2 * m + (2 * I) / (r^2))) / Q_eq;

B21_torque =  (J_P + M * l^2 + M * l * r) / (Q_eq * r);
B41_torque = -((M * l) / r + M + 2 * m + (2 * I) / (r^2)) / Q_eq;

%% 3. XÂY DỰNG MA TRẬN A (4x4) VÀ B (4x1) VỚI ĐẦU VÀO LÀ ĐIỆN ÁP Va (Volt)
% Phương trình động cơ cho 2 bánh cùng nhận điện áp Va:
% T_L + T_R = (2*Km_phi/Ra)*Va - (2*Km_phi*Ke_phi/(Ra*r))*x_dot
k_u = (2 * Km_phi) / Ra;                % Hệ số chuyển đổi Điện áp Va -> Tổng mô-men
k_v = (2 * Km_phi * Ke_phi) / (Ra * r); % Hệ số cản nhớt điện từ theo x_dot

A22 = -B21_torque * k_v;
A42 = -B41_torque * k_v;

B21 =  B21_torque * k_u;
B41 =  B41_torque * k_u;

% Vector trạng thái (4x1): x = [x; x_dot; theta_P; theta_P_dot]
% Vector đầu vào (1x1):    u = Va (Volt)
A = [0,   1,   0, 0;
     0, A22, A23, 0;
     0,   0,   0, 1;
     0, A42, A43, 0];

B = [  0;
     B21;
       0;
     B41];

% Ma trận đầu ra C (Chọn 2 đầu ra chính để phân tích Cực-Không & Bode: Vị trí x và Góc nghiêng theta_P
C = [1, 0, 0, 0; 0, 0, 1, 0];           % Đầu ra là vị trí x (m), theta (rad)
D = [0; 0];

% Continous time system
sysc = ss(A, B, C, D);

% Discrete time system
sysd = c2d(sysc, Ts);

fprintf('================ 1. MA TRAN KHONG GIAN TRANG THAI ================\n');
disp('Ma tran A (4x4):'); disp(A);
disp('Ma tran B (4x1):'); disp(B);

%% 4. ĐÁNH GIÁ TÍNH ỔN ĐỊNH HỆ HỞ, ĐIỀU KHIỂN ĐƯỢC & QUAN SÁT ĐƯỢC
fprintf('================ 2. DANH GIA HE THONG HO (OPEN-LOOP) ================\n');
poles_ol = eig(sysd.A);
fprintf('Toa do cac Diem cuc he ho roi rac (Open-Loop Discrete Poles = eig(Ad)):\n');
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
fprintf('=> Hang ma tran Dieu khien duoc: %d / 4\n', rank_Tc);
fprintf('=> Hang ma tran Quan sat duoc (tu x va theta_P): %d / 4\n\n', rank_To);

%% 5. THIẾT KẾ BỘ ĐIỀU KHIỂN LQR & ĐÁNH GIÁ ỔN ĐỊNH HỆ KÍN
% Lưu ý:
% - Tăng q1_x sẽ không ảnh hưởng sự thay đổi của K2, K3, K4
% - q2_x_dot, q3_theta, q3_theta_dot: Cả 3 tham số trạng thái này có mối liên hệ với
% nhau. Do đó, khi thay đổi một trong các tham số này thì các tham số K của
% các trạng thái còn lại cũng sẽ thay đổi

% Tuning:
% Q = diag([5000.00 100.00 1.00 1.00]), R = 25-> K = [-14.1421  -25.784 -27.9003   -2.9137]
% Q = diag([100.00 10.00 1.00 1e-03]), R = 1 -> K = [-9.1848  -23.9202  -27.1346   -2.9710]
% Q = diag([500.00 10.00 1.00 1e-03]), R = 1 -> K = [-29.8016  -29.6835  -31.0161   -3.2926]
% Q = diag([200.00 10.00 0.05 1e-03]), R = 1 -> K = [-13.3760  -25.2412  -27.3643   -2.8535]
% Trọng số phạt trạng thái Q (4x4) và phạt điện áp R (1x1)
q1_x         = 50.00;               % Phạt sai số vị trí x (m)
q2_x_dot     = 50.00;                % Phạt vận tốc dài x_dot (m/s)
q3_theta     = 500.00;                % Phạt góc nghiêng theta_P (rad)
q4_theta_dot = 1e-010;               % Phạt vận tốc góc nghiêng theta_P_dot (rad/s)

Q = diag([q1_x, q2_x_dot, q3_theta, q4_theta_dot]);
R = 15.0;                % Trọng số phạt điện áp phần ứng Va (Volt)

% K_min = [0, -25.1852, -28.2267, -2.8746]
[K, P_riccati, poles_cl] = dlqr(sysd.A, sysd.B, Q, R);

fprintf('================ 3. KET QUA LQR & ON DINH HE KIN ================\n');
fprintf('Vector he so phan hoi K (1x4):\n');
disp(K);

% Ma trận vòng kín rời rạc: A_cl = Ad - Bd * K
A_cl = sysd.A - sysd.B * K;
poles_cl_check = eig(A_cl);
fprintf('Toa do cac Diem cuc he kin (Closed-Loop Poles = eig(Ad - Bd*K)):\n');
disp(poles_cl_check);
fprintf('Do lon cua cac cuc he kin (|z|):\n');
disp(abs(poles_cl_check));

% Điều kiện ổn định miền rời rạc: Tất cả các cực phải nằm trong vòng tròn đơn vị (|z| < 1)
if all(abs(poles_cl_check) < 1.0)
    fprintf('=> [ĐÁNH GIÁ HỆ KÍN]: HỆ THỐNG ỔN ĐỊNH TIỆM CẬN (Asymptotically Stable)!\n');
    fprintf('   (Tất cả 4 cực hệ kín đều nằm bên trái trục ảo, Re(s) < 0).\n\n');
else
    warning('=> [CẢNH BÁO]: Hệ kín KHÔNG ổn định (Tồn tại cực ngoài vòng tròn đơn vị: |z| >= 1)!\n\n');
end

fprintf('--- COPY DONG CODE C DUOI DAY VAO STM32 ---\n');
fprintf('float K1 = %.4ff, K2 = %.4ff, K3 = %.4ff, K4 = %.4ff;\n\n', K(1), K(2), K(3), K(4));

%% 6. PHÂN TÍCH TỌA ĐỘ CỰC - KHÔNG (POLE-ZERO) & DỰ TRỮ ỔN ĐỊNH BODE (HỆ RỜI RẠC)
fprintf('================ 4. TOA DO CUC - KHONG & DU TRU BODE (DISCRETE) ================\n');

% A. Mô hình hệ kín rời rạc (2 ngõ ra: Vị trí x và Góc nghiêng theta_P)
D = [0; 0];
sysd_cl = ss(A_cl, sysd.B, sysd.C, D, Ts);

% Tách riêng kênh Góc nghiêng theta_P (Output thứ 2)
sysd_ol_theta = sysd(2);
sysd_cl_theta = sysd_cl(2);

[zeros_ol_theta, poles_ol_theta] = zpkdata(sysd_ol_theta, 'v');
[zeros_cl_theta, poles_cl_theta] = zpkdata(sysd_cl_theta, 'v');

fprintf('1. Ham truyen He ho G_theta(z) = Theta_P(z) / Va(z):\n');
zpk(sysd_ol_theta)
fprintf('   - Toa do Zero cua G_theta(z):\n'); disp(zeros_ol_theta);
fprintf('   - Toa do Pole cua G_theta(z):\n'); disp(poles_ol_theta);

% B. Hàm truyền Vòng hở LQR rời rạc: L(z) = K * (zI - Ad)^(-1) * Bd
% Cắt vòng tại đầu vào điều khiển u = Va
sys_loop_LQR = ss(sysd.A, sysd.B, K, 0, Ts);
[GM, PM, Wcg, Wcp] = margin(sys_loop_LQR);
fprintf('2. Danh gia Du tru On dinh tren Bieu do Bode (Loop Transfer Function L(z)):\n');
fprintf('   - Du tru bien (Gain Margin - GM) : %.2f dB (tai tan so %.2f rad/s)\n', 20*log10(GM), Wcg);
fprintf('   - Du tru pha (Phase Margin - PM) : %.2f deg (tai tan so cat %.2f rad/s)\n\n', PM, Wcp);

% C. Đánh giá tính ổn định theo Tiêu chuẩn Nyquist rời rạc
poles_ol_A    = eig(sysd.A);
P_ol_unstable = sum(abs(poles_ol_A) > 1.0);  % Số cực hệ hở ngoài vòng tròn đơn vị (|z| > 1)
poles_cl_A    = eig(A_cl);
Z_cl_unstable = sum(abs(poles_cl_A) > 1.0);  % Số cực hệ kín ngoài vòng tròn đơn vị (|z| > 1)

fprintf('3. Danh gia On dinh theo Tieu chuan Nyquist (Discrete Nyquist Stability Criterion):\n');
fprintf('   - So cuc khong on dinh he ho P (|z| > 1)  : %d\n', P_ol_unstable);
fprintf('   - So cuc khong on dinh he kin Z (|z| > 1) : %d\n', Z_cl_unstable);
if Z_cl_unstable == 0
    fprintf('   => [KET LUAN]: HE KIN ON DINH (N = P = %d, quy dao Nyquist bao quanh -1 dung %d vong nguoc chieu KĐH)!\n\n', P_ol_unstable, P_ol_unstable);
else
    fprintf('   => [CANH BAO]: HE KIN MAT ON DINH (Co %d cuc nam ngoai vong tron don vi)!\n\n', Z_cl_unstable);
end

%% 7. VẼ CÁC ĐỒ THỊ PHÂN TÍCH HỆ RỜI RẠC (3 CỬA SỔ ĐỒ HỌA)

% --- HÌNH 1: BẢN ĐỒ TỌA ĐỘ CỰC - KHÔNG (POLE-ZERO MAP TRÊN MẶT PHẲNG Z) ---
figure('Name', '1. Toa do Cuc - Khong (Z-Plane)', 'Color', 'w', 'Position', [80, 100, 1000, 480]);

subplot(1, 2, 1);
pzmap(sysd_ol_theta);
grid on;
title('Pole-Zero Map He Ho: G_{\theta}(z)');

subplot(1, 2, 2);
pzmap(sysd_cl_theta);
grid on;
title('Pole-Zero Map He Kin LQR (|z| < 1)');

% --- HÌNH 2: BIỂU ĐỒ BODE RỜI RẠC (BODE DIAGRAM & STABILITY MARGINS) ---
figure('Name', '2. Bieu do Bode (Discrete Bode & Margins)', 'Color', 'w', 'Position', [120, 80, 1050, 550]);

subplot(1, 2, 1);
margin(sys_loop_LQR); % Vẽ Bode rời rạc kèm Gain Margin & Phase Margin
grid on;

subplot(1, 2, 2);
bode(sysd_ol_theta, 'r--', sysd_cl_theta, 'b');
grid on;
title('So sanh Bode: He ho vs He kin (\Theta_P / V_a)');
legend('He ho G_{\theta}(z)', 'He kin LQR T_{\theta}(z)', 'Location', 'southwest');

% --- HÌNH 3: BIỂU ĐỒ NYQUIST RỜI RẠC ---
figure('Name', '3. Bieu do Nyquist (Discrete Nyquist Plot)', 'Color', 'w', 'Position', [160, 60, 1100, 520]);

% Subplot 1: Biểu đồ Nyquist toàn cảnh & hiển thị điểm tới hạn
subplot(1, 2, 1);
nyquist(sys_loop_LQR); hold on;
plot(-1, 0, 'r+', 'MarkerSize', 14, 'LineWidth', 2.5);
th_c = linspace(0, 2*pi, 200);
plot(cos(th_c), sin(th_c), 'k:', 'LineWidth', 1.0);       % Vòng tròn đơn vị |L|=1
plot(-1 + cos(th_c), sin(th_c), 'm--', 'LineWidth', 1.2); % Vòng tròn an toàn Kalman |1+L|=1
grid on;
title(sprintf('Nyquist Vong ho L(z) [GM = %.2f dB, PM = %.1f^\\circ]', 20*log10(GM), PM));
legend('Nyquist L(e^{j\omega T})', 'Diem toi han (-1, 0j)', 'Vong tron don vi |L|=1', 'Vong tron an toan |1+L|=1', 'Location', 'best');

% Subplot 2: Zoom chi tiết quanh điểm tới hạn (-1, 0j) để kiểm tra bao quanh
subplot(1, 2, 2);
nyquist(sys_loop_LQR); hold on;
plot(-1, 0, 'r+', 'MarkerSize', 16, 'LineWidth', 2.5);
plot(cos(th_c), sin(th_c), 'k:', 'LineWidth', 1.2);
plot(-1 + cos(th_c), sin(th_c), 'm--', 'LineWidth', 1.5);
grid on;
xlim([-2.5, 0.5]);
ylim([-1.5, 1.5]);
title('Zoom chi tiet quanh diem toi han (-1, 0j)');