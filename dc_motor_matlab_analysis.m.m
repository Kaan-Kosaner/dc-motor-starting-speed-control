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
%% 8. INTERACTIVE GUI WORKBENCH (Mevcut Degiskenleri Otomatik Okur)
dc_motor_gui_panel;

function dc_motor_gui_panel()
    % Ustteki scriptten mevcut motor parametrelerini cek
    Va0   = readScriptVar('Va_rated', 220);
    Ra    = readScriptVar('Ra',       2.0);
    La    = readScriptVar('La',       0.05);
    Kt    = readScriptVar('Kt',       1.0);
    Ke    = readScriptVar('Ke',       1.0);
    J     = readScriptVar('J',        0.02);
    B     = readScriptVar('B',        0.002);
    TL0   = readScriptVar('TL_rated', 5.0);
    Ilim0 = readScriptVar('I_limit',  30.0);
    Rext0 = readScriptVar('Rext_val', (Va0 / Ilim0) - Ra);

    bgMain   = [0.95 0.96 0.98];
    bgCard   = [1.00 1.00 1.00];
    bgHeader = [0.11 0.17 0.27];
    btnGreen = [0.07 0.54 0.43];

    figGui = figure('Name', 'DC Motor Drive & Speed Control Workbench', ...
                    'NumberTitle', 'off', 'Color', bgMain, ...
                    'Position', [100 70 1220 710], 'Resize', 'on');

    % Ust Baslik ve Hizli Senaryo Butonlari
    pTop = uipanel('Parent', figGui, 'BorderType', 'none', ...
                   'BackgroundColor', bgHeader, 'Units', 'normalized', ...
                   'Position', [0.00 0.92 1.00 0.08]);

    uicontrol('Parent', pTop, 'Style', 'text', ...
              'String', '  SEPARATELY EXCITED DC MOTOR  |  STARTING & SPEED CONTROL WORKBENCH', ...
              'HorizontalAlignment', 'left', 'FontSize', 11, 'FontWeight', 'bold', ...
              'ForegroundColor', 'white', 'BackgroundColor', bgHeader, ...
              'Units', 'normalized', 'Position', [0.01 0.22 0.52 0.55]);

    uicontrol('Parent', pTop, 'Style', 'pushbutton', 'String', 'Preset: Nominal (220V)', ...
              'FontSize', 8.5, 'FontWeight', 'bold', ...
              'BackgroundColor', [0.22 0.32 0.46], 'ForegroundColor', 'white', ...
              'Units', 'normalized', 'Position', [0.54 0.20 0.11 0.60], ...
              'Callback', @(~,~) applyPreset(220, 5.33, 0.25, 5.0, 0.50, 1));

    uicontrol('Parent', pTop, 'Style', 'pushbutton', 'String', 'Preset: Direct Start', ...
              'FontSize', 8.5, 'FontWeight', 'bold', ...
              'BackgroundColor', [0.68 0.24 0.24], 'ForegroundColor', 'white', ...
              'Units', 'normalized', 'Position', [0.66 0.20 0.10 0.60], ...
              'Callback', @(~,~) applyPreset(220, 0.00, 0.25, 5.0, 0.50, 2));

    uicontrol('Parent', pTop, 'Style', 'pushbutton', 'String', 'Preset: Half Speed (110V)', ...
              'FontSize', 8.5, 'FontWeight', 'bold', ...
              'BackgroundColor', [0.22 0.32 0.46], 'ForegroundColor', 'white', ...
              'Units', 'normalized', 'Position', [0.77 0.20 0.11 0.60], ...
              'Callback', @(~,~) applyPreset(110, 5.33, 0.25, 5.0, 0.50, 1));

    uicontrol('Parent', pTop, 'Style', 'pushbutton', 'String', 'Open Simulink', ...
              'FontSize', 8.5, 'FontWeight', 'bold', ...
              'BackgroundColor', [0.90 0.62 0.12], 'ForegroundColor', 'black', ...
              'Units', 'normalized', 'Position', [0.89 0.20 0.10 0.60], ...
              'Callback', @openSimulinkModel);

    % Sol Ust: Parametre Giris Paneli
    pCtrl = uipanel('Parent', figGui, 'Title', 'Drive & Load Configuration', ...
                    'FontWeight', 'bold', 'FontSize', 9.5, 'BackgroundColor', bgCard, ...
                    'Units', 'normalized', 'Position', [0.015 0.44 0.255 0.46]);

    labels = {'Armature Voltage Va [V]:', 'Starting Resistor Rext [Ohm]:', ...
              'Bypass Switch Time [s]:', 'Mechanical Load TL [Nm]:', ...
              'Load Apply Time [s]:', 'Current Safety Limit [A]:', 'Starting Method:'};
    defaults = {num2str(Va0), sprintf('%.2f', Rext0), '0.25', ...
                num2str(TL0), '0.50', num2str(Ilim0)};
    hEdits = cell(1, 6);
    yPos = [0.85, 0.73, 0.61, 0.49, 0.37, 0.25, 0.14];

    for k = 1:6
        uicontrol('Parent', pCtrl, 'Style', 'text', 'String', labels{k}, ...
                  'HorizontalAlignment', 'left', 'FontSize', 8.5, 'BackgroundColor', bgCard, ...
                  'Units', 'normalized', 'Position', [0.05 yPos(k) 0.58 0.08]);
        hEdits{k} = uicontrol('Parent', pCtrl, 'Style', 'edit', 'String', defaults{k}, ...
                  'FontSize', 9, 'FontWeight', 'bold', 'BackgroundColor', [0.97 0.98 1.00], ...
                  'Units', 'normalized', 'Position', [0.65 yPos(k)+0.01 0.30 0.08]);
    end

    uicontrol('Parent', pCtrl, 'Style', 'text', 'String', labels{7}, ...
              'HorizontalAlignment', 'left', 'FontSize', 8.5, 'BackgroundColor', bgCard, ...
              'Units', 'normalized', 'Position', [0.05 yPos(7) 0.42 0.08]);
    hStartMode = uicontrol('Parent', pCtrl, 'Style', 'popupmenu', ...
              'String', {'Resistor-Assisted', 'Direct-On-Line'}, 'FontSize', 8.5, ...
              'BackgroundColor', 'white', 'Units', 'normalized', ...
              'Position', [0.48 yPos(7)+0.01 0.47 0.08]);

    uicontrol('Parent', pCtrl, 'Style', 'pushbutton', 'String', 'RUN SIMULATION', ...
              'FontWeight', 'bold', 'FontSize', 10, 'BackgroundColor', btnGreen, ...
              'ForegroundColor', 'white', 'Units', 'normalized', ...
              'Position', [0.05 0.02 0.90 0.095], 'Callback', @updateDashboard);

    % Sol Alt: Canli Durum Kartlari ve Sayisal Ozet
    pMetrics = uipanel('Parent', figGui, 'Title', 'Simulation Telemetry & Verification', ...
                       'FontWeight', 'bold', 'FontSize', 9.5, 'BackgroundColor', bgCard, ...
                       'Units', 'normalized', 'Position', [0.015 0.02 0.255 0.40]);

    pKpi1 = uipanel('Parent', pMetrics, 'BackgroundColor', [0.90 0.97 0.93], ...
                    'Units', 'normalized', 'Position', [0.04 0.67 0.44 0.28]);
    uicontrol('Parent', pKpi1, 'Style', 'text', 'String', 'PEAK CURRENT', ...
              'FontSize', 7.5, 'FontWeight', 'bold', 'BackgroundColor', [0.90 0.97 0.93], ...
              'Units', 'normalized', 'Position', [0.05 0.65 0.90 0.28]);
    hValIpeak = uicontrol('Parent', pKpi1, 'Style', 'text', 'String', '26.85 A', ...
              'FontSize', 12, 'FontWeight', 'bold', 'ForegroundColor', [0.05 0.45 0.25], ...
              'BackgroundColor', [0.90 0.97 0.93], 'Units', 'normalized', 'Position', [0.05 0.12 0.90 0.50]);

    pKpi2 = uipanel('Parent', pMetrics, 'BackgroundColor', [0.92 0.95 0.99], ...
                    'Units', 'normalized', 'Position', [0.52 0.67 0.44 0.28]);
    uicontrol('Parent', pKpi2, 'Style', 'text', 'String', 'STEADY SPEED', ...
              'FontSize', 7.5, 'FontWeight', 'bold', 'BackgroundColor', [0.92 0.95 0.99], ...
              'Units', 'normalized', 'Position', [0.05 0.65 0.90 0.28]);
    hValSpeed = uicontrol('Parent', pKpi2, 'Style', 'text', 'String', '1997.4 RPM', ...
              'FontSize', 11.5, 'FontWeight', 'bold', 'ForegroundColor', [0.10 0.30 0.65], ...
              'BackgroundColor', [0.92 0.95 0.99], 'Units', 'normalized', 'Position', [0.05 0.12 0.90 0.50]);

    pKpi3 = uipanel('Parent', pMetrics, 'BackgroundColor', [0.96 0.96 0.97], ...
                    'Units', 'normalized', 'Position', [0.04 0.36 0.44 0.27]);
    uicontrol('Parent', pKpi3, 'Style', 'text', 'String', 'STEADY CURRENT', ...
              'FontSize', 7.5, 'FontWeight', 'bold', 'BackgroundColor', [0.96 0.96 0.97], ...
              'Units', 'normalized', 'Position', [0.05 0.65 0.90 0.28]);
    hValIss = uicontrol('Parent', pKpi3, 'Style', 'text', 'String', '5.42 A', ...
              'FontSize', 11.5, 'FontWeight', 'bold', 'ForegroundColor', [0.20 0.20 0.25], ...
              'BackgroundColor', [0.96 0.96 0.97], 'Units', 'normalized', 'Position', [0.05 0.12 0.90 0.50]);

    pKpi4 = uipanel('Parent', pMetrics, 'BackgroundColor', [0.96 0.96 0.97], ...
                    'Units', 'normalized', 'Position', [0.52 0.36 0.44 0.27]);
    uicontrol('Parent', pKpi4, 'Style', 'text', 'String', 'OUTPUT POWER', ...
              'FontSize', 7.5, 'FontWeight', 'bold', 'BackgroundColor', [0.96 0.96 0.97], ...
              'Units', 'normalized', 'Position', [0.05 0.65 0.90 0.28]);
    hValPow = uicontrol('Parent', pKpi4, 'Style', 'text', 'String', '1046 W', ...
              'FontSize', 11.5, 'FontWeight', 'bold', 'ForegroundColor', [0.20 0.20 0.25], ...
              'BackgroundColor', [0.96 0.96 0.97], 'Units', 'normalized', 'Position', [0.05 0.12 0.90 0.50]);

    hSummary = uicontrol('Parent', pMetrics, 'Style', 'edit', 'Max', 2, 'Min', 0, ...
                         'Enable', 'inactive', 'HorizontalAlignment', 'left', ...
                         'FontName', 'Consolas', 'FontSize', 8.5, ...
                         'BackgroundColor', [0.98 0.98 0.99], ...
                         'Units', 'normalized', 'Position', [0.04 0.03 0.92 0.30]);

    % Sag Taraf: 2x2 Grafik Izgarasi
    ax1 = axes('Parent', figGui, 'Units', 'normalized', 'Position', [0.32 0.54 0.31 0.33]);
    ax2 = axes('Parent', figGui, 'Units', 'normalized', 'Position', [0.67 0.54 0.31 0.33]);
    ax3 = axes('Parent', figGui, 'Units', 'normalized', 'Position', [0.32 0.09 0.31 0.33]);
    ax4 = axes('Parent', figGui, 'Units', 'normalized', 'Position', [0.67 0.09 0.31 0.33]);

    updateDashboard();

    function applyPreset(va_v, rext_v, tsw_v, tl_v, tld_v, mode_idx)
        set(hEdits{1}, 'String', num2str(va_v));
        set(hEdits{2}, 'String', num2str(rext_v));
        set(hEdits{3}, 'String', num2str(tsw_v));
        set(hEdits{4}, 'String', num2str(tl_v));
        set(hEdits{5}, 'String', num2str(tld_v));
        set(hStartMode, 'Value', mode_idx);
        updateDashboard();
    end

    function updateDashboard(~, ~)
        Va     = str2double(get(hEdits{1}, 'String'));
        Rext   = str2double(get(hEdits{2}, 'String'));
        t_sw   = str2double(get(hEdits{3}, 'String'));
        TL     = str2double(get(hEdits{4}, 'String'));
        t_load = str2double(get(hEdits{5}, 'String'));
        I_lim  = str2double(get(hEdits{6}, 'String'));
        mode   = get(hStartMode, 'Value');

        if any(isnan([Va, Rext, t_sw, TL, t_load, I_lim])) || any([Va, Rext, t_sw, t_load, I_lim] < 0)
            errordlg('Please enter valid non-negative numbers.', 'Invalid Input');
            return;
        end

        t_end  = max([0.8, t_sw + 0.4, t_load + 0.3]);
        useRes = (mode == 1) && (Rext > 0);

        [t, Ia, w] = solveMotor(Va, Rext, t_sw, TL, t_load, t_end, useRes);
        N  = w * 60 / (2 * pi);
        Te = Kt * Ia;
        TL_profile = TL * (t >= t_load);

        [t_ref, Ia_ref, w_ref] = solveMotor(Va, 0, 0, TL, t_load, t_end, false);
        N_ref = w_ref * 60 / (2 * pi);

        w_ss  = max(0, (Va * Kt - Ra * TL) / (Ra * B + Ke * Kt));
        N_ss  = w_ss * 60 / (2 * pi);
        Ia_ss = (TL + B * w_ss) / Kt;
        P_out = TL * w_ss;
        I_pk  = max(Ia);

        set(hValIpeak, 'String', sprintf('%.2f A', I_pk));
        if I_pk <= I_lim
            set(pKpi1, 'BackgroundColor', [0.88 0.97 0.91]);
            set(hValIpeak, 'BackgroundColor', [0.88 0.97 0.91], 'ForegroundColor', [0.05 0.48 0.24]);
            statusTxt = 'SAFE (< Limit)';
        else
            set(pKpi1, 'BackgroundColor', [0.99 0.89 0.89]);
            set(hValIpeak, 'BackgroundColor', [0.99 0.89 0.89], 'ForegroundColor', [0.75 0.12 0.12]);
            statusTxt = 'OVER LIMIT!';
        end

        set(hValSpeed, 'String', sprintf('%.1f RPM', N_ss));
        set(hValIss,   'String', sprintf('%.2f A', Ia_ss));
        set(hValPow,   'String', sprintf('%.0f W', P_out));

        set(hSummary, 'String', { ...
            sprintf('Status     : %s', statusTxt), ...
            sprintf('Ideal Inrush (Va/Ra): %.1f A', Va / Ra), ...
            sprintf('Omega_ss   : %.2f rad/s', w_ss), ...
            sprintf('Required Rext (%.0fA): %.2f Ohm', I_lim, max(0, Va/I_lim - Ra))});

        cla(ax1); hold(ax1, 'on');
        if useRes
            plot(ax1, t_ref, Ia_ref, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Uncontrolled');
            plot(ax1, t, Ia, 'Color', [0.07 0.45 0.78], 'LineWidth', 2.0, 'DisplayName', 'With Rext');
        else
            plot(ax1, t, Ia, 'r-', 'LineWidth', 2.0, 'DisplayName', 'Direct Start');
        end
        plot(ax1, [0 t_end], [I_lim I_lim], 'k:', 'LineWidth', 1.3, 'DisplayName', 'Safety Limit');
        hold(ax1, 'off'); grid(ax1, 'on');
        title(ax1, '1. Armature Current Ia(t)', 'FontWeight', 'bold', 'FontSize', 9.5);
        xlabel(ax1, 'Time [s]'); ylabel(ax1, 'Current [A]');
        legend(ax1, 'Location', 'northeast', 'FontSize', 7.5);

        cla(ax2); hold(ax2, 'on');
        if useRes
            plot(ax2, t_ref, N_ref, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Uncontrolled');
            plot(ax2, t, N, 'Color', [0.07 0.54 0.43], 'LineWidth', 2.0, 'DisplayName', 'With Rext');
            legend(ax2, 'Location', 'southeast', 'FontSize', 7.5);
        else
            plot(ax2, t, N, 'Color', [0.07 0.54 0.43], 'LineWidth', 2.0);
        end
        hold(ax2, 'off'); grid(ax2, 'on');
        title(ax2, '2. Motor Speed N(t)', 'FontWeight', 'bold', 'FontSize', 9.5);
        xlabel(ax2, 'Time [s]'); ylabel(ax2, 'Speed [rpm]');

        cla(ax3); hold(ax3, 'on');
        plot(ax3, t, Te, 'Color', [0.48 0.22 0.72], 'LineWidth', 1.9, 'DisplayName', 'Motor Torque Te');
        plot(ax3, t, TL_profile, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Load Torque TL');
        hold(ax3, 'off'); grid(ax3, 'on');
        title(ax3, '3. Electromagnetic & Load Torque', 'FontWeight', 'bold', 'FontSize', 9.5);
        xlabel(ax3, 'Time [s]'); ylabel(ax3, 'Torque [Nm]');
        legend(ax3, 'Location', 'northeast', 'FontSize', 7.5);

        cla(ax4); hold(ax4, 'on');
        TL_grid = linspace(0, 15, 80);
        V_set = unique([110, 165, 220, Va]);
        for m = 1:length(V_set)
            w_line = max(0, (V_set(m)*Kt - Ra*TL_grid) / (Ra*B + Ke*Kt));
            N_line = w_line * 60 / (2*pi);
            if abs(V_set(m) - Va) < 1e-3
                plot(ax4, TL_grid, N_line, 'b-', 'LineWidth', 2.1, 'DisplayName', sprintf('Active Va=%.0fV', V_set(m)));
            else
                plot(ax4, TL_grid, N_line, '--', 'LineWidth', 1.2, 'DisplayName', sprintf('Va=%.0fV', V_set(m)));
            end
        end
        plot(ax4, TL, N_ss, 'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r', 'DisplayName', 'Operating Point');
        hold(ax4, 'off'); grid(ax4, 'on');
        title(ax4, '4. Speed Control Characteristic (N vs TL)', 'FontWeight', 'bold', 'FontSize', 9.5);
        xlabel(ax4, 'Load Torque TL [Nm]'); ylabel(ax4, 'Steady Speed [rpm]');
        legend(ax4, 'Location', 'northeast', 'FontSize', 7);
    end

    function [t_out, Ia_out, w_out] = solveMotor(Va_v, Re_v, tsw_v, TL_v, tld_v, tf_v, useR)
        breaks = unique([0, tsw_v, tld_v, tf_v]);
        breaks = breaks(breaks >= 0 & breaks <= tf_v);
        opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
        t_out = []; Ia_out = []; w_out = [];
        x_init = [0; 0];

        for idx = 1:(length(breaks)-1)
            tA = breaks(idx); tB = breaks(idx+1);
            if tB <= tA, continue; end
            tMid = 0.5 * (tA + tB);
            if useR && (tMid < tsw_v), R_eff = Ra + Re_v; else, R_eff = Ra; end
            if tMid >= tld_v, TL_eff = TL_v; else, TL_eff = 0; end

            sysODE = @(t, x) [(Va_v - R_eff*x(1) - Ke*x(2)) / La; ...
                              (Kt*x(1) - TL_eff - B*x(2)) / J];
            [ts, xs] = ode45(sysODE, [tA, tB], x_init, opts);

            if idx == 1
                t_out = ts; Ia_out = xs(:, 1); w_out = xs(:, 2);
            else
                t_out = [t_out; ts(2:end)]; Ia_out = [Ia_out; xs(2:end, 1)]; w_out = [w_out; xs(2:end, 2)];
            end
            x_init = xs(end, :)';
        end
    end

    function openSimulinkModel(~, ~)
        if exist('dc_motor_simulink.slx', 'file')
            open_system('dc_motor_simulink.slx');
        else
            warndlg('dc_motor_simulink.slx must be in the same folder.', 'Model Not Found');
        end
    end

    function val = readScriptVar(varName, fallback)
        if evalin('caller', sprintf('exist(''%s'', ''var'')', varName))
            val = evalin('caller', varName);
        else
            val = fallback;
        end
    end
end
