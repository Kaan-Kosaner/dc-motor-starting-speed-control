%% EEC Project: DC Motor Starting and Speed Control (MATLAB R2021a)
% Description: Analytical & dynamic ODE simulation of Direct-on-Line (DOL)
%              starting, Resistor-assisted starting, and Armature Voltage
%              speed control for a Separately Excited / PM DC Motor.

clear; clc; close all;

%% 1. MOTOR PARAMETRELERI (SI Birimleri - R2021a Simulink ile Ortak)
Va_rated = 220;     % Nominal enduvi gerilimi [V]
Ra       = 2.0;     % Enduvi direnci [Ohm]
La       = 0.05;    % Enduvi enduktansi [H]
Kt       = 1.0;     % Elektromanyetik moment sabiti [Nm/A]
Ke       = 1.0;     % Zit EMK sabiti [V.s/rad]
J        = 0.02;    % Rotor eylemsizlik momenti [kg.m^2]
B        = 0.002;   % Viskoz surtunme katsayisi [N.m.s/rad]
TL_rated = 5.0;     % Nominal yuk torku [Nm]

% Yol verme direnci hesabi (I_start_max = 30 A hedefi icin)
I_limit  = 30.0;
Rext_val = (Va_rated / I_limit) - Ra;   % 5.3333 Ohm

%% 2. SENARYO 1 & 2: DOGRUDAN YOL VERME vs. DIRENCLI YOL VERME
% t = 0.00 s : Motor kalkisi
% t = 0.25 s : Senaryo 2'de yol verme direnci (Rext) devreden cikarilir
% t = 0.50 s : Nominal yuk torku (TL = 5 Nm) uygulanir

tspan1 = [0 0.8];
x0     = [0; 0];    % Baslangic kosullari: Ia(0) = 0 A, w(0) = 0 rad/s

% Senaryo 1: Dogrudan Yol Verme (Rext = 0 Ohm)
ode_dol = @(t, x) [
    (1/La) * (Va_rated - Ra*x(1) - Ke*x(2));
    (1/J)  * (Kt*x(1) - (TL_rated * (t >= 0.5)) - B*x(2))
];
[t_dol, x_dol] = ode45(ode_dol, tspan1, x0);

Ia_dol = x_dol(:,1);
w_dol  = x_dol(:,2);
N_dol  = w_dol * (60 / (2*pi));
Te_dol = Kt * Ia_dol;

% Senaryo 2: Direncli Yol Verme (0 <= t < 0.25s icin Rext = 5.33 Ohm)
ode_res = @(t, x) [
    (1/La) * (Va_rated - (Ra + Rext_val*(t < 0.25))*x(1) - Ke*x(2));
    (1/J)  * (Kt*x(1) - (TL_rated * (t >= 0.5)) - B*x(2))
];
[t_res, x_res] = ode45(ode_res, tspan1, x0);

Ia_res = x_res(:,1);
w_res  = x_res(:,2);
N_res  = w_res * (60 / (2*pi));
Te_res = Kt * Ia_res;

%% 3. SENARYO 3: ENDUVI GERILIMI (Va) ILE HIZ KONTROLU
% 0.0 - 0.8 s : Va = 220 V (t=0.25s Rext bypass, t=0.45s TL=5 Nm aktif)
% 0.8 - 1.3 s : Va = 165 V
% 1.3 - 1.8 s : Va = 110 V

tspan2 = [0 1.8];
Va_profile = @(t) 220*(t < 0.8) + 165*(t >= 0.8 & t < 1.3) + 110*(t >= 1.3);

ode_spd = @(t, x) [
    (1/La) * (Va_profile(t) - (Ra + Rext_val*(t < 0.25))*x(1) - Ke*x(2));
    (1/J)  * (Kt*x(1) - (TL_rated * (t >= 0.45)) - B*x(2))
];
[t_spd, x_spd] = ode45(ode_spd, tspan2, x0);

Ia_spd = x_spd(:,1);
w_spd  = x_spd(:,2);
N_spd  = w_spd * (60 / (2*pi));
Te_spd = Kt * Ia_spd;

%% 4. SAYISAL SONUCLARIN COMMAND WINDOW'A YAZDIRILMASI
fprintf('==============================================================\n');
fprintf('     DC MOTOR SIMULASYON SONUCLARI (MATLAB R2021a CIKTISI)    \n');
fprintf('==============================================================\n');
fprintf('Hesaplanan Yol Verme Direnci (Rext)     : %.2f Ohm\n', Rext_val);
fprintf('Teorik Direncsiz Kalkis Akimi (Va/Ra)  : %.2f A\n', Va_rated/Ra);
fprintf('Dinamik Tepe Akimi (Dogrudan Yol Verme) : %.2f A\n', max(Ia_dol));
fprintf('Dinamik Tepe Akimi (Direncli Yol Verme) : %.2f A (Limit: 30 A)\n', max(Ia_res));
fprintf('--------------------------------------------------------------\n');
fprintf('Kalici Hal Hizi (Va = 220 V, TL = 5 Nm) : %.2f rpm\n', interp1(t_spd, N_spd, 0.78));
fprintf('Kalici Hal Hizi (Va = 165 V, TL = 5 Nm) : %.2f rpm\n', interp1(t_spd, N_spd, 1.28));
fprintf('Kalici Hal Hizi (Va = 110 V, TL = 5 Nm) : %.2f rpm\n', interp1(t_spd, N_spd, 1.78));
fprintf('Kalici Hal Enduvi Akimi (TL = 5 Nm)     : %.2f A\n', Ia_spd(end));
fprintf('==============================================================\n');

%% 5. GRAFIK 1: YOL VERME KARSILASTIRMASI (DOL vs. Rext)
fig1 = figure('Name', 'Starting Methods Comparison', 'Color', 'w', 'Position', [80 80 880 680]);
sgtitle('DC Motor Yol Verme Yontemleri Karsilastirmasi (R_{ext} = 5.33 \Omega)', 'FontWeight', 'bold');

subplot(3,1,1);
plot(t_dol, Ia_dol, 'r--', 'LineWidth', 1.5); hold on;
plot(t_res, Ia_res, 'b-', 'LineWidth', 1.8);
plot([0 0.8], [30 30], 'k:', 'LineWidth', 1.2);
grid on;
ylabel('Akim I_a [A]');
title('Enduvi Akimi Tepkisi');
legend('Dogrudan Yol Verme (R_{ext}=0)', 'Direncli Yol Verme (R_{ext}=5.33 \Omega)', '30 A Guvenlik Siniri', 'Location', 'northeast');

subplot(3,1,2);
plot(t_dol, N_dol, 'r--', 'LineWidth', 1.5); hold on;
plot(t_res, N_res, 'b-', 'LineWidth', 1.8);
grid on;
ylabel('Devir N [rpm]');
title('Motor Hizi Tepkisi');
legend('Dogrudan Yol Verme', 'Direncli Yol Verme', 'Location', 'southeast');

subplot(3,1,3);
plot(t_dol, Te_dol, 'r--', 'LineWidth', 1.5); hold on;
plot(t_res, Te_res, 'b-', 'LineWidth', 1.8);
grid on;
xlabel('Zaman t [s]');
ylabel('Tork T_e [Nm]');
title('Elektromanyetik Tork Tepkisi');
legend('Dogrudan Yol Verme', 'Direncli Yol Verme', 'Location', 'northeast');

%% 6. GRAFIK 2: ENDUVI GERILIMI ILE HIZ KONTROLU VE TORK-HIZ KARAKTERISTIGI
fig2 = figure('Name', 'Armature Voltage Speed Control', 'Color', 'w', 'Position', [140 60 880 680]);
sgtitle('Enduvi Gerilimi (V_a) ile Dinamik ve Kararli Hal Hiz Kontrolu', 'FontWeight', 'bold');

subplot(3,1,1);
plot(t_spd, N_spd, 'b-', 'LineWidth', 1.8);
grid on;
ylabel('Devir N [rpm]');
title('Kademeli Gerilim Dusumunde Hiz Tepkisi (T_L = 5 Nm)');
text(0.52, 2120, 'V_a = 220 V', 'FontWeight', 'bold');
text(0.95, 1620, 'V_a = 165 V', 'FontWeight', 'bold');
text(1.45, 1100, 'V_a = 110 V', 'FontWeight', 'bold');

subplot(3,1,2);
plot(t_spd, Ia_spd, 'm-', 'LineWidth', 1.6);
grid on;
ylabel('Akim I_a [A]');
title('Hiz Degisimi Sirasindaki Enduvi Akimi ve Gecici Frenleme');

subplot(3,1,3);
TL_axis = linspace(0, 20, 100);
Va_levels = [110, 165, 220, 260];
colors = {'g', 'm', 'b', 'r'};
hold on;
for k = 1:length(Va_levels)
    w_char = (Kt*Va_levels(k) - Ra*TL_axis) / (Kt*Ke + Ra*B);
    N_char = w_char * (60 / (2*pi));
    plot(TL_axis, N_char, colors{k}, 'LineWidth', 1.6);
end
plot([5 5], [0 2600], 'k--', 'LineWidth', 1.1);
grid on;
xlabel('Yuk Torku T_L [Nm]');
ylabel('Kalici Devir N [rpm]');
title('Farkli Enduvi Gerilimleri Icin Tork-Hiz Karakteristik Ailesi');
legend('V_a = 110 V', 'V_a = 165 V', 'V_a = 220 V (Nominal)', 'V_a = 260 V', 'Nominal Yuk (5 Nm)', 'Location', 'northeast');

%% 7. GITHUB VE PDF RAPORU ICIN YUKSEK COZUNURLUKLU KAYIT (R2021a)
exportgraphics(fig1, 'fig1_starting_comparison.png', 'Resolution', 300);
exportgraphics(fig2, 'fig2_speed_control.png', 'Resolution', 300);
fprintf('Grafikler Current Folder icine 300 DPI PNG olarak kaydedildi.\n');