%% ADIM 5 — Kutup yerlestirme vs LQR: gurultusuz ve sensor gurultulu
% Once adim2_kontrolcu_tasarim calismis olmali (kontrolcu.mat gerekli).
% Cikti: sonuclar_gurultu/ klasorune PNG grafikler + tablo (CSV).
clear; clc; close all;
p = parametreler();
g = gurultu_parametreleri();
simulink_gurultu_kur(p);      % dengeleyici_gurultu.slx olusur ve acilir
cikti = 'sonuclar_gurultu';
if ~exist(cikti, 'dir'), mkdir(cikti); end

kont  = {'PP', 'LQR'};
adlar = {'Kutup yerlestirme', 'LQR'};
renk  = {[0 0.447 0.741], [0.850 0.325 0.098]};      % mavi, turuncu
acik  = @(c) c + (1 - c)*0.45;                        % gurultulu = acik ton
gdurum = {'gurultusuz', 'gurultulu'};
t_son = 8;
th0 = deg2rad(10);
s0 = [0; 0; th0; 0];

%% 1) Dort kosu: 2 kontrolcu x (gurultusuz, gurultulu), 10 derece egik baslangic
R = cell(2, 2);    % R{kontrolcu, gurultu+1}
for k = 1:2
    for gk = 0:1
        R{k, gk+1} = robot_sim_gurultu(kont{k}, gk, s0, t_son);
    end
end

%% Grafik 1: genel bakis (aci, konum, tork)
f1 = figure('Name', '1 - Gurultusuz vs gurultulu', 'Position', [50 50 900 800]);
etiket = {};
for k = 1:2
    for gk = [1 0]      % once gurultulu (arkada), sonra gurultusuz (onde)
        r = R{k, gk+1};
        if gk, c = acik(renk{k}); w = 0.8; else, c = renk{k}; w = 2; end
        subplot(3,1,1); hold on; plot(r.t, rad2deg(r.s(:,3)), 'Color', c, 'LineWidth', w);
        subplot(3,1,2); hold on; plot(r.t, 100*r.s(:,1),      'Color', c, 'LineWidth', w);
        subplot(3,1,3); hold on; plot(r.t, r.u,               'Color', c, 'LineWidth', w);
        etiket{end+1} = sprintf('%s (%s)', adlar{k}, gdurum{gk+1}); %#ok<SAGROW>
    end
end
subplot(3,1,1); grid on; ylabel('\theta [deg]'); title('Govde acisi (10 derece egik baslangic)');
legend(etiket, 'Location', 'northeast');
subplot(3,1,2); grid on; ylabel('x [cm]'); title('Tekerlek konumu');
subplot(3,1,3); grid on; ylabel('\tau [N m]'); xlabel('Zaman [s]'); title('Motor torku');
exportgraphics(f1, fullfile(cikti, '01_genel_bakis.png'), 'Resolution', 150);

%% Grafik 2: yakin plan, robot toparlandiktan sonra (t >= 3 s) gurultunun etkisi
f2 = figure('Name', '2 - Yakin plan t >= 3 s', 'Position', [80 80 1000 650]);
eks = gobjects(2, 2);
for k = 1:2
    for satir = 1:2
        eks(satir, k) = subplot(2, 2, (satir-1)*2 + k); hold on; grid on;
        for gk = [1 0]
            r = R{k, gk+1}; sec = r.t >= 3;
            if gk, c = acik(renk{k}); w = 0.8; else, c = renk{k}; w = 2; end
            if satir == 1, y = rad2deg(r.s(sec,3)); else, y = 1000*r.u(sec); end
            plot(r.t(sec), y, 'Color', c, 'LineWidth', w);
        end
        legend(gdurum{2}, gdurum{1}, 'Location', 'northeast');
        if satir == 1, ylabel('\theta [deg]'); title(adlar{k});
        else, ylabel('\tau [mN m]'); xlabel('Zaman [s]'); end
    end
end
linkaxes(eks(1,:), 'y'); linkaxes(eks(2,:), 'y');   % ayni olcek -> adil kiyas
sgtitle('Robot toparlandiktan sonra: gurultu aciyi ve torku nasil titretiyor?');
exportgraphics(f2, fullfile(cikti, '02_yakin_plan.png'), 'Resolution', 150);

%% Grafik 3: sensor ne goruyor? (LQR, gurultulu kosu)
r = R{2, 2};
f3 = figure('Name', '3 - Gercek vs olculen aci', 'Position', [110 110 900 400]);
plot(r.t, rad2deg(r.olcum(:,3)), 'Color', [0.6 0.6 0.6]); hold on;
plot(r.t, rad2deg(r.s(:,3)), 'Color', renk{2}, 'LineWidth', 2); grid on;
legend('Olculen \theta (sensor, kontrolcu bunu gorur)', 'Gercek \theta (robot)');
xlabel('Zaman [s]'); ylabel('\theta [deg]');
title(sprintf('Sensor gurultusu: aci olcumunde %.1f derece standart sapma', rad2deg(g.sigma(3))));
exportgraphics(f3, fullfile(cikti, '03_gercek_vs_olculen.png'), 'Resolution', 150);

%% Tablo: metrikler
satirlar = {};
M = {};
for k = 1:2
    for gk = 0:1
        M{end+1, 1} = performans_olc(R{k, gk+1}, th0); %#ok<SAGROW>
        satirlar{end+1, 1} = sprintf('%s - %s', adlar{k}, gdurum{gk+1}); %#ok<SAGROW>
    end
end
T = struct2table(vertcat(M{:}), 'RowNames', satirlar);
T.Properties.VariableNames = {'Oturma_s', 'Asim_yuzde', 'MaxX_cm', ...
    'RMS_theta_deg', 'RMS_tork_mNm', 'MaxTork_Nm', 'Dustu'};
disp('=== 10 derece egik baslangic (RMS degerleri t >= 3 s) ===');
disp(T);
writetable(T, fullfile(cikti, 'tablo_10_derece.csv'), 'WriteRowNames', true);

%% Grafik 4: RMS cubuk grafik (raporda tek bakista ozet)
f4 = figure('Name', '4 - RMS ozet', 'Position', [140 140 900 380]);
subplot(1,2,1);
b = bar(reshape(T.RMS_theta_deg, 2, 2).');          % satir: kontrolcu, sutun: gurultu
set(gca, 'XTickLabel', adlar); ylabel('RMS \theta [deg]'); grid on;
legend(b, gdurum, 'Location', 'northwest'); title('Aci titremesi (t >= 3 s)');
subplot(1,2,2);
b = bar(reshape(T.RMS_tork_mNm, 2, 2).');
set(gca, 'XTickLabel', adlar); ylabel('RMS \tau [mN m]'); grid on;
legend(b, gdurum, 'Location', 'northwest'); title('Tork titremesi (t >= 3 s)');
exportgraphics(f4, fullfile(cikti, '04_rms_ozet.png'), 'Resolution', 150);

%% 2) Itme: dik dururken t = 1 s'de 0.1 s boyunca 2 N
itme = [1, 0.1, 2];
f5 = figure('Name', '5 - Itme', 'Position', [170 170 900 600]);
fprintf('\n=== Itme (2 N, 0.1 s) ===\n');
for k = 1:2
    for gk = [1 0]
        r = robot_sim_gurultu(kont{k}, gk, [0;0;0;0], 6, itme);
        if gk, c = acik(renk{k}); w = 0.8; else, c = renk{k}; w = 2; end
        subplot(2,1,1); hold on; plot(r.t, rad2deg(r.s(:,3)), 'Color', c, 'LineWidth', w);
        subplot(2,1,2); hold on; plot(r.t, 100*r.s(:,1),      'Color', c, 'LineWidth', w);
        fprintf('%-18s %-11s: max theta = %5.2f deg, max x = %5.2f cm, dustu = %d\n', ...
            adlar{k}, gdurum{gk+1}, rad2deg(max(abs(r.s(:,3)))), 100*max(abs(r.s(:,1))), r.dustu);
    end
end
subplot(2,1,1); grid on; ylabel('\theta [deg]'); title('Itmeye cevap (t = 1 s, 2 N, 0.1 s)');
legend(etiket, 'Location', 'northeast');
subplot(2,1,2); grid on; ylabel('x [cm]'); xlabel('Zaman [s]');
exportgraphics(f5, fullfile(cikti, '05_itme.png'), 'Resolution', 150);

fprintf('\nGrafikler ve tablo kaydedildi: %s/\n', cikti);

%% 3) Kendin dene: Simulink penceresinde Run ile izlemek icin
% Degiskenleri degistir, modelde Run'a bas; 'Grafik' ve
% 'Gercek_vs_olculen_aci' Scope'larina cift tikla.
k = load('kontrolcu.mat');
K_lqr = k.K_lqr; K_place = k.K_place; tau_max = p.tau_max; t_son = 8;
kontrolcu_sec = 2;                 % 1 kutup yerlestirme, 2 LQR
gurultu_ac = 1;                    % 0 kapali, 1 acik
gurultu_sigma = g.sigma; gurultu_Ts = g.Ts; tohum = g.tohum;
s0 = [0; 0; deg2rad(10); 0];
itme_t0 = 2; itme_sure = 0.1; itme_F = 0;   % itme istersen itme_F = 2
disp('Degiskenler hazir: Simulink penceresinde Run''a bas.');
