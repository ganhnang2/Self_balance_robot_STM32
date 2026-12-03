%% ========================================================================
%  PHAN TICH LOG DU LIEU THUC TE & CHAN DOAN TUNING LQR 7 TRANG THAI (MIMO LQI + YAW)
%  Trang thai (7x1): x = [x, x_dot, theta, theta_dot, int_x, delta, delta_dot]^T
%    - Kenh doc (5 trang thai -> Va)   : x, x_dot, theta, theta_dot, int_x
%    - Kenh xoay ngang (2 trang thai -> V_yaw): delta_err, delta_dot (kem v_L, v_R)
%  Muc tieu:
%    1. Tai tao trang thai thu 5 (int_x) & ve tong quan 5 trang thai doc + Va
%    2. Phan ra dong gop dien ap 5 trang thai doc (u_x..u_intx) tach ro DC (Mean) vs AC (Std)
%    3. Phan tich kenh khoa huong Yaw (delta_err, delta_dot, V_yaw, v_L vs v_R)
%       va phan ra u_delta (-K6*delta), u_deltadot (-K7*delta_dot) de tuning di thang
%    4. Ho tro tu dong ca file CSV 13 cot (moi, 7 trang thai) va 8 cot (cu, 5 trang thai)
% =========================================================================
clear; clc; close all;

%% 0. CAU HINH BO 7 HE SO K CHINH XAC DANG CHAY TREN STM32
% - Dat USE_MANUAL_K = true  : Su dung chinh xac vector K_manual (1x7) ben duoi.
% - Dat USE_MANUAL_K = false : Tu dong hoi quy tuyen tinh uoc luong K1..K7 tu log CSV.
USE_MANUAL_K = true;

% Nhap 7 he so [K1, K2, K3, K4, K5, K6, K7] thuc te dang chay tren STM32:
%   K1..K5: Kenh doc (x, x_dot, theta, theta_dot, int_x)
%   K6..K7: Kenh xoay ngang Yaw (delta, delta_dot)
K_manual     = [-30.0878, -33.6891, -48.0566, -0.5627, -0.00, 0.00, 0.00];
int_p_limit  = 1.50;        % Gioi han anti-windup int_pos (m*s) giong stm32f4xx_lqr.h
max_va_V     = 12.0;        % Gioi han dien ap nguon Va (V)
max_vyaw_V   = 4.0;         % Gioi han dien ap vi sai V_yaw (V)
wheelbase_m  = 0.185;       % Khoang cach 2 banh xe d (m)

%% 1. DOC DU LIEU TU FILE CSV
filename = '';
if isempty(filename) || ~isfile(filename)
    [file, path] = uigetfile('*.csv', 'Chon file log CSV cua xe can bang (LQR 7 trang thai)');
    if isequal(file, 0)
        fprintf('[HUY] Nguoi dung da huy chon file CSV.\n');
        return;
    end
    filename = fullfile(path, file);
end

data = readtable(filename);
var_names = data.Properties.VariableNames;

% Trich xuat 8 cot kenh doc co ban
t_raw         = data.Timestamp_s;
t             = t_raw - t_raw(1);               % Chuan hoa thoi gian bat dau tu 0 (s)
setpoint_deg  = data.Setpoint_deg;              % Goc dat (deg)
x_m           = data.x_m;                       % Vi tri khung xe (m)
x_dot_ms      = data.x_dot_m_s;                 % Van toc dai (m/s)
theta_deg     = data.theta_deg;                 % Goc nghieng thuc te (deg)
theta_dot_dps = data.theta_dot_dps;             % Van toc goc Pitch (deg/s)
Va_V          = data.Va_V;                      % Dien ap dieu khien kenh doc (V)
err_deg       = data.Error_deg;                 % Sai so goc Pitch: theta_deg - setpoint_deg (deg)

% Kiem tra & trich xuat 5 cot kenh Yaw + 2 banh (neu file CSV 13 cot moi)
has_yaw_data = ismember('Yaw_Err_deg', var_names) && ...
               ismember('Yaw_Rate_dps', var_names) && ...
               ismember('V_yaw_V', var_names);
has_wheel_vel = ismember('v_L_m_s', var_names) && ismember('v_R_m_s', var_names);

N = length(t);
if has_yaw_data
    yaw_err_deg  = data.Yaw_Err_deg;            % Sai so goc huong delta - yaw_ref (deg)
    yaw_rate_dps = data.Yaw_Rate_dps;           % Van toc goc xoay Yaw delta_dot (deg/s)
    V_yaw_V      = data.V_yaw_V;                % Dien ap vi sai khoa huong V_yaw (V)
else
    yaw_err_deg  = zeros(N, 1);
    yaw_rate_dps = zeros(N, 1);
    V_yaw_V      = zeros(N, 1);
end

if has_wheel_vel
    v_L_ms = data.v_L_m_s;                      % Van toc banh trai v_L (m/s)
    v_R_ms = data.v_R_m_s;                      % Van toc banh phai v_R (m/s)
else
    v_L_ms = x_dot_ms;
    v_R_ms = x_dot_ms;
end
dv_LR_ms = v_L_ms - v_R_ms;                     % Hieu van toc 2 banh (v_L - v_R) (m/s)

% Quy doi sang don vi SI chuan (rad, rad/s) khop voi mo hinh LQR 7 trang thai
deg2rad       = pi / 180;
theta_err_rad = err_deg * deg2rad;
theta_dot_rad = theta_dot_dps * deg2rad;
yaw_err_rad   = yaw_err_deg * deg2rad;
yaw_rate_rad  = yaw_rate_dps * deg2rad;

dt_vec  = [0; diff(t)];
dt_mean = mean(diff(t));
fs_mean = 1 / dt_mean;

% Tai tao trang thai thu 5 (int_x = int(x - x_ref) dt, don vi: m*s)
if ismember('int_x_ms', var_names)
    int_x_ms     = data.int_x_ms;
    int_x_source = 'Doc truc tiep tu cot int_x_ms trong CSV';
elseif USE_MANUAL_K && abs(K_manual(5)) > 1e-6
    u_4states_manual = -(K_manual(1) * x_m + ...
                         K_manual(2) * x_dot_ms + ...
                         K_manual(3) * theta_err_rad + ...
                         K_manual(4) * theta_dot_rad);
    u_intx_exact = Va_V - u_4states_manual;
    int_x_ms     = -u_intx_exact / K_manual(5);
    int_x_ms     = max(-int_p_limit, min(int_p_limit, int_x_ms));
    int_x_source = 'Tinh nguoc chinh xac tu Va_V va K_manual(1..5)';
else
    int_x_ms = zeros(N, 1);
    for k = 2:N
        int_x_ms(k) = int_x_ms(k-1) + x_m(k) * dt_vec(k);
        int_x_ms(k) = max(-int_p_limit, min(int_p_limit, int_x_ms(k)));
    end
    int_x_source = sprintf('Tai tao bang tich phan so (limit=%.2f m*s)', int_p_limit);
end

%% 2. HOI QUY / CHON VECTOR 7 HE SO K & PHAN RA DIEN AP (Va & V_yaw)
% A. Kenh doc (5 trang thai): Va = -(K1*x + K2*x_dot + K3*theta + K4*theta_dot + K5*int_x)
valid_long = abs(Va_V) < (max_va_V - 0.05) & (abs(Va_V) > 1e-4);
if sum(valid_long) >= 10
    X_long_reg = [x_m(valid_long), x_dot_ms(valid_long), theta_err_rad(valid_long), ...
                  theta_dot_rad(valid_long), int_x_ms(valid_long)];
    K_long_reg = (-X_long_reg \ Va_V(valid_long))';
else
    K_long_reg = K_manual(1:5);
end

% B. Kenh xoay ngang Yaw (2 trang thai): V_yaw = -(K6*delta_err + K7*delta_dot)
valid_yaw = has_yaw_data & (abs(V_yaw_V) < (max_vyaw_V - 0.05)) & (abs(V_yaw_V) > 1e-4);
if sum(valid_yaw) >= 6
    X_yaw_reg = [yaw_err_rad(valid_yaw), yaw_rate_rad(valid_yaw)];
    K_yaw_reg = (-X_yaw_reg \ V_yaw_V(valid_yaw))';
else
    K_yaw_reg = K_manual(6:7);
end

K_reg = [K_long_reg, K_yaw_reg];

if USE_MANUAL_K
    K_est      = K_manual;
    k_mode_str = 'He so K chinh xac nguoi dung nhap (K_manual 1x7)';
else
    K_est      = K_reg;
    k_mode_str = 'He so K hoi quy tuyen tinh tu Log (K_reg 1x7)';
end

K1_est = K_est(1); K2_est = K_est(2); K3_est = K_est(3);
K4_est = K_est(4); K5_est = K_est(5); K6_est = K_est(6); K7_est = K_est(7);

str_K_short = sprintf('K = [%.4f, %.4f, %.4f, %.4f, %.4f | %.4f, %.4f]', K_est);
str_K_long  = sprintf('K_{long} = [%.4f, %.4f, %.4f, %.4f, %.4f]', K1_est, K2_est, K3_est, K4_est, K5_est);
str_K_yaw   = sprintf('K_{yaw} = [%.4f, %.4f]  (K_6: \\delta, K_7: \\delta_{dot})', K6_est, K7_est);

% Phan ra 5 thanh phan dien ap kenh doc: Va = u_x + u_xdot + u_theta + u_thetadot + u_intx
u_x        = -K1_est * x_m;
u_xdot     = -K2_est * x_dot_ms;
u_theta    = -K3_est * theta_err_rad;
u_thetadot = -K4_est * theta_dot_rad;
u_intx     = -K5_est * int_x_ms;
u_long_tot = u_x + u_xdot + u_theta + u_thetadot + u_intx;

% Phan ra 2 thanh phan dien ap kenh Yaw: V_yaw = u_delta + u_deltadot
u_delta    = -K6_est * yaw_err_rad;
u_deltadot = -K7_est * yaw_rate_rad;
u_yaw_tot  = u_delta + u_deltadot;

% Dien ap uoc tinh tung banh (chua tinh steering_voltage thu cong)
V_L_est = Va_V + V_yaw_V;
V_R_est = Va_V - V_yaw_V;

% Thong ke RMS & Std (AC) cho 5 thanh phan doc & 2 thanh phan Yaw
rms_ux = rms(u_x); rms_uxdot = rms(u_xdot); rms_utheta = rms(u_theta);
rms_uthetadot = rms(u_thetadot); rms_uintx = rms(u_intx);
rms_long_sum = max(1e-9, rms_ux + rms_uxdot + rms_utheta + rms_uthetadot + rms_uintx);

std_ux = std(u_x); std_uxdot = std(u_xdot); std_utheta = std(u_theta);
std_uthetadot = std(u_thetadot); std_uintx = std(u_intx);
std_long_sum = max(1e-9, std_ux + std_uxdot + std_utheta + std_uthetadot + std_uintx);

rms_udelta = rms(u_delta); rms_udeltadot = rms(u_deltadot);
rms_yaw_sum = max(1e-9, rms_udelta + rms_udeltadot);

std_udelta = std(u_delta); std_udeltadot = std(u_deltadot);
std_yaw_sum = max(1e-9, std_udelta + std_udeltadot);

%% 3. IN BAO CAO CHAN DOAN CHI TIET 7 TRANG THAI RA COMMAND WINDOW
fprintf('=====================================================================================\n');
fprintf('      BAO CAO PHAN TICH LOG & CHAN DOAN LQR 7 TRANG THAI (N = %d mau)\n', N);
fprintf('=====================================================================================\n');
fprintf('1. THONG SO THOI GIAN & VECTOR 7 HE SO K (%s):\n', k_mode_str);
fprintf('   - File CSV               : %s\n', filename);
fprintf('   - Thoi luong do          : %.2f s (Chu ky log TB: %.1f ms ~ %.1f Hz)\n', t(end), dt_mean*1000, fs_mean);
fprintf('   - Du lieu kenh Yaw/2 banh: %s\n', string(ternary_str(has_yaw_data, 'CO (13 cot day du)', 'KHONG (file 8 cot cu)')));
fprintf('   - Nguon trang thai int_x : %s\n', int_x_source);
fprintf('   - Kenh Doc  (K1..K5): K1=%+.4f | K2=%+.4f | K3=%+.4f | K4=%+.4f | K5=%+.4f\n', ...
    K1_est, K2_est, K3_est, K4_est, K5_est);
fprintf('   - Kenh Yaw  (K6..K7): K6=%+.4f V/rad (%.2f V/m) | K7=%+.4f V/(rad/s) (%.2f V/(m/s))\n', ...
    K6_est, K6_est/wheelbase_m, K7_est, K7_est/wheelbase_m);
if has_yaw_data
    fprintf('   - Kiem chung hoi quy K_yaw_reg = [%.4f, %.4f]\n', K_yaw_reg(1), K_yaw_reg(2));
end
fprintf('\n');

fprintf('2. THONG KE 7 TRANG THAI & VAN TOC 2 BANH:\n');
fprintf('   [1] Vi tri x (m)          : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f]\n', mean(x_m), std(x_m), min(x_m), max(x_m));
fprintf('   [2] Van toc x_dot (m/s)   : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f]\n', mean(x_dot_ms), std(x_dot_ms), min(x_dot_ms), max(x_dot_ms));
fprintf('   [3] Goc Pitch theta (deg) : Mean = %+7.3f | Std = %6.3f | Setpoint = %.2f deg\n', mean(theta_deg), std(theta_deg), setpoint_deg(1));
fprintf('       Sai so Pitch Err (deg): Mean = %+7.3f | Std = %6.3f | Min/Max = [%+.2f, %+.2f]\n', mean(err_deg), std(err_deg), min(err_deg), max(err_deg));
fprintf('   [4] Van toc goc Pitch(dps): Mean = %+7.2f | Std = %6.2f | Min/Max = [%+.1f, %+.1f]\n', mean(theta_dot_dps), std(theta_dot_dps), min(theta_dot_dps), max(theta_dot_dps));
fprintf('   [5] Tich phan int_x (m*s) : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f] (Limit: %.2f)\n', mean(int_x_ms), std(int_x_ms), min(int_x_ms), max(int_x_ms), int_p_limit);
if has_yaw_data
    fprintf('   [6] Sai so Yaw delta (deg): Mean = %+7.3f | Std = %6.3f | Min/Max = [%+.2f, %+.2f]\n', mean(yaw_err_deg), std(yaw_err_deg), min(yaw_err_deg), max(yaw_err_deg));
    fprintf('   [7] Toc do Yaw rate (dps) : Mean = %+7.2f | Std = %6.2f | Min/Max = [%+.1f, %+.1f]\n', mean(yaw_rate_dps), std(yaw_rate_dps), min(yaw_rate_dps), max(yaw_rate_dps));
    fprintf('   --- Dien ap Va (V)        : Mean = %+7.3f | Std = %6.3f | Min/Max = [%+.2f, %+.2f]\n', mean(Va_V), std(Va_V), min(Va_V), max(Va_V));
    fprintf('   --- Dien ap V_yaw (V)     : Mean = %+7.3f | Std = %6.3f | Min/Max = [%+.2f, %+.2f]\n', mean(V_yaw_V), std(V_yaw_V), min(V_yaw_V), max(V_yaw_V));
end
if has_wheel_vel
    fprintf('   --- Banh Trai v_L (m/s)   : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f]\n', mean(v_L_ms), std(v_L_ms), min(v_L_ms), max(v_L_ms));
    fprintf('   --- Banh Phai v_R (m/s)   : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f]\n', mean(v_R_ms), std(v_R_ms), min(v_R_ms), max(v_R_ms));
    fprintf('   --- Hieu v_L - v_R (m/s)  : Mean = %+7.4f | Std = %6.4f | Min/Max = [%+.3f, %+.3f]\n', mean(dv_LR_ms), std(dv_LR_ms), min(dv_LR_ms), max(dv_LR_ms));
end
fprintf('\n');

fprintf('3. PHAN TICH DONG GOP DIEN AP 7 TRANG THAI (TACH RIENG DC vs AC RUNG):\n');
fprintf('   +--------------------------+------------+------------+------------+------------+------------+\n');
fprintf('   | Thanh phan dieu khien    |  Mean (DC) |  Std (AC)  |   RMS (V)  | Ty le AC   | Ty le RMS  |\n');
fprintf('   +--------------------------+------------+------------+------------+------------+------------+\n');
fprintf('   | [Va] u_x (-K1*x)         |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_x), std_ux, rms_ux, 100*std_ux/std_long_sum, 100*rms_ux/rms_long_sum);
fprintf('   | [Va] u_xdot (-K2*x_dot)  |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_xdot), std_uxdot, rms_uxdot, 100*std_uxdot/std_long_sum, 100*rms_uxdot/rms_long_sum);
fprintf('   | [Va] u_theta (-K3*err)   |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_theta), std_utheta, rms_utheta, 100*std_utheta/std_long_sum, 100*rms_utheta/rms_long_sum);
fprintf('   | [Va] u_thetadot (-K4*w)  |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_thetadot), std_uthetadot, rms_uthetadot, 100*std_uthetadot/std_long_sum, 100*rms_uthetadot/rms_long_sum);
fprintf('   | [Va] u_intx (-K5*int_x)  |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_intx), std_uintx, rms_uintx, 100*std_uintx/std_long_sum, 100*rms_uintx/rms_long_sum);
if has_yaw_data
    fprintf('   +--------------------------+------------+------------+------------+------------+------------+\n');
    fprintf('   | [Vy] u_delta (-K6*d_err) |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_delta), std_udelta, rms_udelta, 100*std_udelta/std_yaw_sum, 100*rms_udelta/rms_yaw_sum);
    fprintf('   | [Vy] u_deltadot (-K7*d.) |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |   %5.1f %%  |\n', mean(u_deltadot), std_udeltadot, rms_udeltadot, 100*std_udeltadot/std_yaw_sum, 100*rms_udeltadot/rms_yaw_sum);
end
fprintf('   +--------------------------+------------+------------+------------+------------+------------+\n\n');

if has_yaw_data
    yaw_sat_pct = 100 * mean(abs(V_yaw_V) >= (max_vyaw_V - 0.05));
    fprintf('4. CHAN DOAN NHANH KENH KHOA HUONG YAW (DI THANG 2 BANH):\n');
    fprintf('   - Ty le bao hoa |V_yaw| >= %.2fV : %.1f %%\n', max_vyaw_V - 0.05, yaw_sat_pct);
    fprintf('   - Do lech dien ap DC uoc tinh giua 2 banh (2 * Mean V_yaw) : %+.3f V\n', 2 * mean(V_yaw_V));
    if mean(V_yaw_V) > 0.15
        fprintf('   -> Nhan xet: V_yaw TB duong -> Banh TRAI dang yeu/nang ma sat hon banh PHAI (xe co xu huong lech trai).\n');
    elseif mean(V_yaw_V) < -0.15
        fprintf('   -> Nhan xet: V_yaw TB am    -> Banh PHAI dang yeu/nang ma sat hon banh TRAI (xe co xu huong lech phai).\n');
    else
        fprintf('   -> Nhan xet: Hai banh tuong doi can bang ve dien ap DC (|Mean V_yaw| <= 0.15 V).\n');
    end
    fprintf('\n');
end

%% 4. VE DO THI PHAN TICH TOAN DIEN (3 FIGURES)
set(0, 'DefaultFigureWindowStyle', 'normal');
set(0, 'DefaultFigureMenuBar',     'figure');
set(0, 'DefaultFigureToolBar',     'auto');
scr  = get(0, 'ScreenSize');
fpos = @(w, h) [ max(1, round((scr(3) - min(w, scr(3)-40)) / 2)), ...
                 max(1, round((scr(4) - min(h, scr(4)-120)) / 2)), ...
                 min(w, scr(3) - 40), ...
                 min(h, scr(4) - 120) ];

% --- FIGURE 1: TONG QUAN 5 TRANG THAI DOC & DIEN AP Va ---
figure('Name', sprintf('1. Tong quan Kenh Doc (5 Trang thai) | %s', str_K_short), 'Position', fpos(1200, 860));

ax1 = subplot(4, 1, 1);
plot(t, theta_deg, 'b-', 'LineWidth', 1.0); hold on;
plot(t, setpoint_deg, 'r--', 'LineWidth', 1.5);
yline(mean(theta_deg), 'g-.', sprintf('Goc TB (%.2f^\\circ)', mean(theta_deg)), 'LineWidth', 1.3);
grid on; ylabel('Pitch \theta (deg)');
title('1. Dap ung Goc nghieng \theta_P vs Setpoint');
legend('\theta_P thuc te', sprintf('Setpoint (%.2f^\\circ)', setpoint_deg(1)), sprintf('TB (%.2f^\\circ)', mean(theta_deg)), 'Location', 'northeast');

ax2 = subplot(4, 1, 2);
yyaxis left
plot(t, x_m * 100, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2); hold on;
yline(mean(x_m)*100, 'k--', sprintf('x TB = %.2f cm', mean(x_m)*100), 'LineWidth', 1.0);
yline(0, 'r:');
ylabel('Vi tri x (cm)');
yyaxis right
plot(t, int_x_ms, 'Color', [0.49 0.18 0.56], 'LineWidth', 1.2);
ylabel('Tich phan \intx dt (m\cdots)');
grid on;
title('2. Quy dao Vi tri x (cm) & Trang thai thu 5: Tich phan \intx dt (m\cdots)');

ax3 = subplot(4, 1, 3);
yyaxis left
plot(t, x_dot_ms, 'LineWidth', 1.0); ylabel('Van toc dai x_{dot} (m/s)');
yyaxis right
plot(t, theta_dot_dps, 'LineWidth', 0.8); ylabel('Van toc goc \theta_{dot} (deg/s)');
grid on;
title('3. Van toc dai x_{dot} (m/s) & Van toc goc \theta_{dot} (deg/s)');

ax4 = subplot(4, 1, 4);
plot(t, Va_V, 'k-', 'LineWidth', 1.0); hold on;
yline(max_va_V, 'r--', 'Bao hoa +12V'); yline(-max_va_V, 'r--', 'Bao hoa -12V');
grid on; xlabel('Thoi gian (s)'); ylabel('Dien ap V_a (V)');
title('4. Dien ap dieu khien kenh doc V_a (Volt)');

linkaxes([ax1, ax2, ax3, ax4], 'x');
xlim([0, max(t(end), 1e-3)]);
sgtitle({'\bf1. TONG QUAN KENH DOC (5 TRANG THAI LQI) & DIEN AP Va', ...
         ['\rm\fontsize{10}' str_K_long '   |   ' str_K_yaw]}, 'FontSize', 12);

% --- FIGURE 2: PHAN RA DIEN AP 5 TRANG THAI DOC (DC vs AC RUNG) ---
figure('Name', sprintf('2. Phan ra Dien ap Kenh Doc (5 Trang thai) | %s', str_K_short), 'Position', fpos(1200, 780));

subplot(2, 3, [1, 2, 3]);
plot(t, u_thetadot, 'Color', [0.85 0.33 0.10 0.7], 'LineWidth', 0.9); hold on;
plot(t, u_xdot,     'Color', [0.00 0.45 0.74 0.8], 'LineWidth', 1.0);
plot(t, u_theta,    'Color', [0.47 0.67 0.19],     'LineWidth', 1.3);
plot(t, u_x,        'm-',                          'LineWidth', 1.4);
plot(t, u_intx,     'Color', [0.49 0.18 0.56],     'LineWidth', 1.7);
grid on; xlabel('Thoi gian (s)'); ylabel('Dien ap thanh phan (V)');
title('So sanh 5 thanh phan dien ap kenh doc: V_a = u_x + u_{xdot} + u_{\theta} + u_{\thetadot} + u_{intx}');
legend(sprintf('u_{\\thetadot} (Std=%.2fV)', std_uthetadot), ...
       sprintf('u_{xdot} (Std=%.2fV)', std_uxdot), ...
       sprintf('u_{\\theta} (Mean=%+.2fV, Std=%.2fV)', mean(u_theta), std_utheta), ...
       sprintf('u_x (Mean=%+.2fV, Std=%.2fV)', mean(u_x), std_ux), ...
       sprintf('u_{intx} (Mean=%+.2fV, Std=%.2fV)', mean(u_intx), std_uintx), ...
       'Location', 'northeast');
xlim([0, max(t(end), 1e-3)]);

cat_names = {'u_x', 'u_{xdot}', 'u_{\theta}', 'u_{\thetadot}', 'u_{intx}'};
cats = reordercats(categorical(cat_names), cat_names);
bar_colors = [0.75 0.00 0.75;
              0.00 0.45 0.74;
              0.47 0.67 0.19;
              0.85 0.33 0.10;
              0.49 0.18 0.56];

subplot(2, 3, 4);
b_std = bar(cats, [std_ux, std_uxdot, std_utheta, std_uthetadot, std_uintx], 'FaceColor', 'flat');
b_std.CData = bar_colors;
grid on; ylabel('Std AC (Volt)');
title('Muc do gay RUNG thuc su (AC Std)');

subplot(2, 3, 5);
b_rms = bar(cats, [rms_ux, rms_uxdot, rms_utheta, rms_uthetadot, rms_uintx], 'FaceColor', 'flat');
b_rms.CData = bar_colors;
grid on; ylabel('RMS (Volt)');
title('Dien ap hieu dung tong (RMS)');

subplot(2, 3, 6);
b_mean = bar(cats, [mean(u_x), mean(u_xdot), mean(u_theta), mean(u_thetadot), mean(u_intx)], 'FaceColor', 'flat');
b_mean.CData = bar_colors;
grid on; ylabel('Mean DC (Volt)');
title('Thanh phan bu tinh / bu doc (DC Mean)');

sgtitle({'\bf2. PHAN RA DONG GOP DIEN AP 5 TRANG THAI KENH DOC (DC vs AC)', ...
         ['\rm\fontsize{10}' str_K_long]}, 'FontSize', 12);

% --- FIGURE 3: PHAN TICH KENH XOAY NGANG YAW (K6, K7) & SO SANH 2 BANH ---
if has_yaw_data
    figure('Name', sprintf('3. Phan tich Kenh Yaw (K6, K7) & 2 Banh | %s', str_K_yaw), 'Position', fpos(1200, 860));

    ay1 = subplot(4, 1, 1);
    yyaxis left
    plot(t, yaw_err_deg, 'b-', 'LineWidth', 1.2); hold on;
    yline(0, 'r:');
    yline(mean(yaw_err_deg), 'g-.', sprintf('TB = %+.2f^\\circ', mean(yaw_err_deg)), 'LineWidth', 1.2);
    ylabel('Yaw Err \delta (deg)');
    yyaxis right
    plot(t, yaw_rate_dps, 'Color', [0.85 0.33 0.10 0.7], 'LineWidth', 0.9);
    ylabel('Yaw Rate \delta_{dot} (deg/s)');
    grid on;
    title('1. Trang thai 6 & 7: Sai so goc huong Yaw \delta_{err} (deg) & Toc do xoay \delta_{dot} (deg/s)');

    ay2 = subplot(4, 1, 2);
    yyaxis left
    plot(t, v_L_ms, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.2); hold on;
    plot(t, v_R_ms, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2);
    ylabel('Van toc 2 banh (m/s)');
    yyaxis right
    plot(t, dv_LR_ms * 100, 'Color', [0.49 0.18 0.56 0.75], 'LineWidth', 1.0);
    yline(0, 'k:');
    ylabel('v_L - v_R (cm/s)');
    grid on;
    legend('Banh Trai v_L', 'Banh Phai v_R', 'Hieu (v_L - v_R)', 'Location', 'northeast');
    title(sprintf('2. So sanh van toc 2 banh (Mean v_L=%+.3f, v_R=%+.3f, v_L-v_R=%+.3f m/s)', ...
        mean(v_L_ms), mean(v_R_ms), mean(dv_LR_ms)));

    ay3 = subplot(4, 1, 3);
    plot(t, V_yaw_V, 'k-', 'LineWidth', 1.3); hold on;
    plot(t, u_delta, 'b--', 'LineWidth', 1.1);
    plot(t, u_deltadot, 'Color', [0.85 0.33 0.10], 'LineWidth', 0.9);
    yline(max_vyaw_V, 'r--', sprintf('+%0.1fV', max_vyaw_V));
    yline(-max_vyaw_V, 'r--', sprintf('-%0.1fV', max_vyaw_V));
    yline(0, 'k:');
    grid on; ylabel('Dien ap Yaw (V)');
    legend(sprintf('V_{yaw} thuc (Mean=%+.2fV)', mean(V_yaw_V)), ...
           sprintf('u_{\\delta} = -K_6\\delta (Std=%.2fV)', std_udelta), ...
           sprintf('u_{\\deltadot} = -K_7\\delta_{dot} (Std=%.2fV)', std_udeltadot), ...
           'Location', 'northeast');
    title('3. Phan ra dien ap khoa huong: V_{yaw} = u_{\delta} + u_{\deltadot}');

    ay4 = subplot(4, 1, 4);
    plot(t, V_L_est, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.1); hold on;
    plot(t, V_R_est, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.1);
    yline(max_va_V, 'r--'); yline(-max_va_V, 'r--');
    grid on; xlabel('Thoi gian (s)'); ylabel('Dien ap banh (V)');
    legend('V_L = V_a + V_{yaw}', 'V_R = V_a - V_{yaw}', 'Location', 'northeast');
    title('4. Dien ap tong uoc tinh cap cho banh Trai (V_L) & banh Phai (V_R)');

    linkaxes([ay1, ay2, ay3, ay4], 'x');
    xlim([0, max(t(end), 1e-3)]);
    sgtitle({'\bf3. PHAN TICH KENH XOAY NGANG YAW (TRANG THAI 6 & 7) VA CAN BANG 2 BANH', ...
             ['\rm\fontsize{10}' str_K_yaw '   |   Ty le bao hoa V_{yaw}: ' sprintf('%.1f%%', yaw_sat_pct)]}, 'FontSize', 12);
end

%% 5. AP THEME SANG CHO TAT CA FIGURE (MATLAB R2025a+)
figs = findall(0, 'Type', 'figure');
for k = 1:numel(figs)
    try
        figs(k).Theme = 'light';
    catch
    end
end

%% HAM PHU TRO
function out = ternary_str(cond, str_true, str_false)
    if cond
        out = str_true;
    else
        out = str_false;
    end
end


%% HAM PHU TRO
function out = ternary_str(cond, str_true, str_false)
    if cond
        out = str_true;
    else
        out = str_false;
    end
end