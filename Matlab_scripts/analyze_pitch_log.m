%% ========================================================================
%  PHAN TICH LOG DU LIEU THUC TE & CHAN DOAN TUNING LQR (Q, R)
%  File du lieu: pitch_log_20261113_205742.csv
%  Muc tieu:
%    1. Plot 4 trang thai (x, x_dot, theta, theta_dot) & Dien ap Va
%    2. Hoi quy tuyen tinh tim lai vector K thuc te dang chay tren STM32
%    3. Tach 4 thanh phan dien ap (u_x, u_xdot, u_theta, u_thetadot) de tim
%       chinh xac thanh phan nao dang gay RUNG va gay TROI
%    4. Phan tich pho tan so FFT & Goi y dieu chinh ma tran Q, R
% =========================================================================
clear; clc; close all;

%% 1. DOC DU LIEU TU FILE CSV
filename = 'pitch_log_20261114_013200.csv';
if ~isfile(filename)
    [file, path] = uigetfile('*.csv', 'Chon file log CSV cua xe can bang');
    filename = fullfile(path, file);
end

data = readtable(filename);

% Trich xuat cac cot du lieu
t_raw         = data.Timestamp_s;
t             = t_raw - t_raw(1);               % Chuan hoa thoi gian bat dau tu 0 (s)
setpoint_deg  = data.Setpoint_deg;              % Goc dat (deg)
x_m           = data.x_m;                       % Vi tri khung xe (m)
x_dot_ms      = data.x_dot_m_s;                 % Van toc dai (m/s)
theta_deg     = data.theta_deg;                 % Goc nghieng thuc te (deg)
theta_dot_dps = data.theta_dot_dps;             % Van toc goc (deg/s)
Va_V          = data.Va_V;                      % Dien ap dieu khien (V)
err_deg       = data.Error_deg;                 % Sai so goc: theta_deg - setpoint_deg (deg)

% Quy doi sang don vi SI chuan (rad, rad/s) khop voi mo hinh LQR
deg2rad       = pi / 180;
theta_err_rad = err_deg * deg2rad;
theta_dot_rad = theta_dot_dps * deg2rad;

N = length(t);
dt_mean = mean(diff(t));
fs_mean = 1 / dt_mean;

%% 2. NHAN DANG VECTOR K THUC TE TU LOG & PHAN RA DIEN AP DIEU KHIEN
% Phuong trinh LQR tren VDK: Va = -(K1*x + K2*x_dot + K3*theta_err_rad + K4*theta_dot_rad)
% Loai bo cac diem bao hoa (|Va| >= 11.95V) de hoi quy chinh xac he so K
valid_idx = abs(Va_V) < 11.95;
X_reg     = [x_m(valid_idx), x_dot_ms(valid_idx), theta_err_rad(valid_idx), theta_dot_rad(valid_idx)];
K_est     = (-X_reg \ Va_V(valid_idx))';        % K_est = [K1, K2, K3, K4]

% Chuoi van ban bieu dien he so K phuc vu hien thi Title tren cac Figure
str_K_short = sprintf('K = [%.4f, %.4f, %.4f, %.4f]', K_est(1), K_est(2), K_est(3), K_est(4));
str_K_latex = sprintf('K = [%.4f,  %.4f,  %.4f,  %.4f]  (K_1: x,  K_2: x_{dot},  K_3: \\theta,  K_4: \\theta_{dot})', ...
    K_est(1), K_est(2), K_est(3), K_est(4));

% Tinh dong gop dien ap cua tung trang thai: Va = u_x + u_xdot + u_theta + u_thetadot
u_x        = -K_est(1) * x_m;
u_xdot     = -K_est(2) * x_dot_ms;
u_theta    = -K_est(3) * theta_err_rad;
u_thetadot = -K_est(4) * theta_dot_rad;
u_total    = u_x + u_xdot + u_theta + u_thetadot;

% Thong ke RMS & Mean cua tung thanh phan
rms_ux        = rms(u_x);
rms_uxdot     = rms(u_xdot);
rms_utheta    = rms(u_theta);
rms_uthetadot = rms(u_thetadot);
rms_total     = rms_ux + rms_uxdot + rms_utheta + rms_uthetadot;

%% 3. IN BAO CAO CHAN DOAN CHI TIET RA COMMAND WINDOW
fprintf('=========================================================================\n');
fprintf('         BAO CAO PHAN TICH LOG & CHAN DOAN LQR (N = %d mau)\n', N);
fprintf('=========================================================================\n');
fprintf('1. THONG SO THOI GIAN & HE SO K NHAN DANG TU LOG:\n');
fprintf('   - Thoi luong do          : %.2f s (Chu ky log TB: %.1f ms ~ %.1f Hz)\n', t(end), dt_mean*1000, fs_mean);
fprintf('   - He so K dang chay      : K = [%.4f, %.4f, %.4f, %.4f]\n\n', K_est(1), K_est(2), K_est(3), K_est(4));

fprintf('2. THONG KE SAI SO TRANG THAI (STEADY-STATE & OSCILLATION):\n');
fprintf('   - Vi tri x (m)           : Mean = %+7.4f m   | Std = %6.4f m   | Min/Max = [%.3f, %.3f] m\n', mean(x_m), std(x_m), min(x_m), max(x_m));
fprintf('   - Van toc x_dot (m/s)    : Mean = %+7.4f m/s | Std = %6.4f m/s | Min/Max = [%.3f, %.3f] m/s\n', mean(x_dot_ms), std(x_dot_ms), min(x_dot_ms), max(x_dot_ms));
fprintf('   - Goc Pitch (deg)        : Mean = %+7.3f deg | Std = %6.3f deg | Setpoint = %.2f deg\n', mean(theta_deg), std(theta_deg), setpoint_deg(1));
fprintf('   - Sai so goc Error (deg) : Mean = %+7.3f deg | Std = %6.3f deg | Min/Max = [%.2f, %.2f] deg\n', mean(err_deg), std(err_deg), min(err_deg), max(err_deg));
fprintf('   - Van toc goc (deg/s)    : Mean = %+7.3f dps | Std = %6.3f dps | Min/Max = [%.1f, %.1f] dps\n\n', mean(theta_dot_dps), std(theta_dot_dps), min(theta_dot_dps), max(theta_dot_dps));

fprintf('3. PHAN TICH DONG GOP DIEN AP (NGUYEN NHAN GAY RUNG & TROI):\n');
fprintf('   +-----------------------+------------+------------+------------+------------+\n');
fprintf('   | Thanh phan dieu khien |  Mean (V)  |   Std (V)  |   RMS (V)  | Ty trong   |\n');
fprintf('   +-----------------------+------------+------------+------------+------------+\n');
fprintf('   | u_x (-K1*x)           |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |\n', mean(u_x), std(u_x), rms_ux, 100*rms_ux/rms_total);
fprintf('   | u_xdot (-K2*x_dot)    |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |\n', mean(u_xdot), std(u_xdot), rms_uxdot, 100*rms_uxdot/rms_total);
fprintf('   | u_theta (-K3*err)     |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |\n', mean(u_theta), std(u_theta), rms_utheta, 100*rms_utheta/rms_total);
fprintf('   | u_thetadot (-K4*rate) |  %+8.3f  |  %8.3f  |  %8.3f  |   %5.1f %%  |\n', mean(u_thetadot), std(u_thetadot), rms_uthetadot, 100*rms_uthetadot/rms_total);
fprintf('   +-----------------------+------------+------------+------------+------------+\n\n');


%% 4. VE DO THI PHAN TICH TOAN DIEN (2 FIGURES)

% Dua cua so Figure ve dang mac dinh giong khi goi plot() truc tiep:
%  - khong dock, co day du MenuBar/Toolbar
%  - kich thuoc/vi tri tinh theo man hinh de thanh cong cu khong bi tran ra ngoai
set(0, 'DefaultFigureWindowStyle', 'normal');
set(0, 'DefaultFigureMenuBar',     'figure');
set(0, 'DefaultFigureToolBar',     'auto');
scr  = get(0, 'ScreenSize');                       % [1 1 W H]
fpos = @(w, h) [ max(1, round((scr(3) - min(w, scr(3)-40)) / 2)), ...
                 max(1, round((scr(4) - min(h, scr(4)-120)) / 2)), ...
                 min(w, scr(3) - 40), ...
                 min(h, scr(4) - 120) ];

% --- FIGURE 1: TONG QUAN 4 TRANG THAI & DIEN AP Va THEO THOI GIAN ---
figure('Name', sprintf('1. Phan tich 4 Trang thai & Dien ap LQR | %s', str_K_short), 'Position', fpos(1200, 820));

ax1 = subplot(4, 1, 1);
plot(t, theta_deg, 'b-', 'LineWidth', 1.0); hold on;
plot(t, setpoint_deg, 'r--', 'LineWidth', 1.5);
yline(mean(theta_deg), 'g-.', sprintf('Goc TB thuc te (%.2f^\\circ)', mean(theta_deg)), 'LineWidth', 1.5);
grid on; ylabel('Goc Pitch (deg)');
title('1. Dap ung Goc nghieng \theta_P vs Setpoint (Phat hien lech Offset goc can bang)');
legend('\theta_P thuc te', sprintf('Setpoint dat (%.2f^\\circ)', setpoint_deg(1)), sprintf('Goc TB thuc te (%.2f^\\circ)', mean(theta_deg)), 'Location', 'northeast');

ax2 = subplot(4, 1, 2);
plot(t, x_m * 100, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2); hold on;
yline(mean(x_m)*100, 'k--', sprintf('Vi tri TB = %.1f cm (Do bu lech Setpoint)', mean(x_m)*100), 'LineWidth', 1.2);
yline(0, 'r:');
grid on; ylabel('Vi tri x (cm)');
title('2. Quy dao Vi tri khung xe x (cm) - Dao dong chu ky dai ~ 10-15s quanh vi tri lech');

ax3 = subplot(4, 1, 3);
yyaxis left
plot(t, x_dot_ms, 'LineWidth', 1.0); ylabel('Van toc dai x_{dot} (m/s)');
yyaxis right
plot(t, theta_dot_dps, 'LineWidth', 0.8); ylabel('Van toc goc \theta_{dot} (deg/s)');
grid on;
title('3. Van toc dai x_{dot} (m/s) & Van toc goc \theta_{dot} (deg/s) - Nguon gay gai nhon');

ax4 = subplot(4, 1, 4);
plot(t, Va_V, 'k-', 'LineWidth', 1.0); hold on;
yline(12, 'r--', 'Bao hoa +12V'); yline(-12, 'r--', 'Bao hoa -12V');
grid on; xlabel('Thoi gian (s)'); ylabel('Dien ap V_a (V)');
title('4. Dien ap dieu khien V_a (Volt)');

linkaxes([ax1, ax2, ax3, ax4], 'x');
xlim([0, t(end)]);

% Title tong the cho Figure 1 hien thi he so K tinh toan
sgtitle({'\bf1. TONG QUAN 4 TRANG THAI & DIEN AP DIEU KHIEN Va THEO THOI GIAN', ...
         ['\rm\fontsize{10}He so LQR tinh toan tu Log: \bf' str_K_latex]}, ...
        'FontSize', 12);

% --- FIGURE 2: PHAN RA DONG GOP DIEN AP CUA TUNG TRANG THAI (KEY TUNING PLOT) ---
figure('Name', sprintf('2. Phan ra Dien ap LQR (State Contribution Breakdown) | %s', str_K_short), 'Position', fpos(1200, 750));

subplot(2, 2, [1, 2]);
plot(t, u_thetadot, 'Color', [0.85 0.33 0.10 0.7], 'LineWidth', 0.9); hold on;
plot(t, u_xdot, 'Color', [0.00 0.45 0.74 0.8], 'LineWidth', 1.0);
plot(t, u_theta, 'Color', [0.47 0.67 0.19], 'LineWidth', 1.3);
plot(t, u_x, 'm-', 'LineWidth', 1.8);
grid on; xlabel('Thoi gian (s)'); ylabel('Dien ap thanh phan (V)');
title('So sanh 4 thanh phan dien ap LQR: V_a = u_x + u_{xdot} + u_{\theta} + u_{\thetadot}');
legend(sprintf('u_{\\thetadot} = -K_4\\cdot\\theta_{dot} (RMS = %.2fV - GAY RUNG CHINH)', rms_uthetadot), ...
       sprintf('u_{xdot} = -K_2\\cdotx_{dot} (RMS = %.2fV)', rms_uxdot), ...
       sprintf('u_{\\theta} = -K_3\\cdot\\theta_{err} (Mean = %.2fV)', mean(u_theta)), ...
       sprintf('u_x = -K_1\\cdotx (Mean = +%.2fV - CHONG TROI)', mean(u_x)), ...
       'Location', 'northeast');
xlim([0, t(end)]);

% Ve do thi Bar so sanh RMS va Mean
subplot(2, 2, 3);
cats = categorical({'u_x (Vi tri)', 'u_{xdot} (Van toc)', 'u_{\theta} (Goc Pitch)', 'u_{\thetadot} (Gyro Rate)'});
cats = reordercats(cats, {'u_x (Vi tri)', 'u_{xdot} (Van toc)', 'u_{\theta} (Goc Pitch)', 'u_{\thetadot} (Gyro Rate)'});
b_rms = bar(cats, [rms_ux, rms_uxdot, rms_utheta, rms_uthetadot], 'FaceColor', 'flat');
b_rms.CData = [0.75 0 0.75; 0 0.45 0.74; 0.47 0.67 0.19; 0.85 0.33 0.10];
grid on; ylabel('Dien ap hieu dung RMS (Volt)');
title('Muc do gay RUNG (RMS Voltage) cua tung trang thai');

subplot(2, 2, 4);
b_mean = bar(cats, [mean(u_x), mean(u_xdot), mean(u_theta), mean(u_thetadot)], 'FaceColor', 'flat');
b_mean.CData = [0.75 0 0.75; 0 0.45 0.74; 0.47 0.67 0.19; 0.85 0.33 0.10];
grid on; ylabel('Dien ap trung binh DC (Volt)');
title('Muc do gay TROI TINH (Mean DC Voltage): u_x + u_{\theta} \approx 0');

% Title tong the cho Figure 2 hien thi he so K tinh toan
sgtitle({'\bf2. PHAN RA DONG GOP DIEN AP CUA TUNG TRANG THAI LQR', ...
         ['\rm\fontsize{10}He so LQR tinh toan tu Log: \bf' str_K_latex]}, ...
        'FontSize', 12);

%% 5. AP THEME SANG CHO TAT CA FIGURE (sau khi da tao xong)
% Thuoc tinh 'Theme' chi co tu MATLAB R2025a; ban cu se bo qua, khong bao loi.
figs = findall(0, 'Type', 'figure');
for k = 1:numel(figs)
    try
        figs(k).Theme = 'light';
    catch
    end
end