%% ADIM 7 — Takip (tracking) kontrolu: robotu dengede tutarak x_ref'e gotur
% Once adim2_kontrolcu_tasarim (kontrolcu.mat). Sonuclar: sonuclar_takip/
clear; clc; close all;
p = parametreler();
T = takip_tasarim(p);
fprintf('Artirilmis sistem kontrol edilebilirlik rank = %d (5 olmali)\n', T.rank_ctrb_a);
fprintf('det([A B; -C 0]) = %.2f (0 degil -> integral etki eklenebilir)\n', T.det_rosenbrock);
disp('K_pp_I  = '); disp(T.K_pp_I);  disp('K_lqr_I = '); disp(T.K_lqr_I);
disp('Integral tasarim kutuplari (PP):');  disp(T.eig_pp_I.');
disp('Integral tasarim kutuplari (LQR):'); disp(T.eig_lqr_I.');
simulink_takip_kur(p);
cikti = 'sonuclar_takip'; if ~exist(cikti, 'dir'), mkdir(cikti); end
renk = {[0 0.447 0.741], [0.850 0.325 0.098]}; kont = {'PP', 'LQR'};
ad = {'Kutup yerlestirme', 'LQR'};

%% 1) Noktadan noktaya: 0 -> 30 cm (1.5 s, yumusak), gurultusuz ve gurultulu
% (Rapor: Sekil 5, Tablo 5) — gozlemcili (robot_sim_takip varsayilani)
satir = {}; M = {};
f = figure('Name', 'Takip 0 -> 30 cm', 'Position', [50 50 900 750]);
for k = 1:2
    for gk = [1 0]
        r = robot_sim_takip(kont{k}, 0, 1, gk, 8);
        M{end+1,1} = takip_metrik(r); satir{end+1,1} = sprintf('%s, yumusak, gurultu=%d', kont{k}, gk); %#ok<SAGROW>
        if gk, c = renk{k} + (1 - renk{k})*0.45; w = 0.8; else, c = renk{k}; w = 2; end
        subplot(3,1,1); hold on; plot(r.t, 100*r.s(:,1), 'Color', c, 'LineWidth', w);
        subplot(3,1,2); hold on; plot(r.t, rad2deg(r.s(:,3)), 'Color', c, 'LineWidth', w);
        subplot(3,1,3); hold on; plot(r.t, r.u, 'Color', c, 'LineWidth', w);
    end
end
subplot(3,1,1); plot(r.t, 100*r.x_ref, 'k--'); ylabel('x [cm]'); grid on;
title('Noktadan noktaya takip (acik renk = gurultulu)');
subplot(3,1,2); ylabel('\theta [deg]'); grid on;
subplot(3,1,3); ylabel('\tau [N m]'); xlabel('Zaman [s]'); grid on;
exportgraphics(f, fullfile(cikti, '01_noktadan_noktaya.png'), 'Resolution', 150);

%% 2) Basamak referans: ters faz (non-minimum phase) -> once geri gider
% (Rapor: Tablo 5 ilk satir)
f = figure('Name', 'Basamak', 'Position', [80 80 900 450]);
for k = 1:2
    r = robot_sim_takip(kont{k}, 0, 2, 0, 8);
    M{end+1,1} = takip_metrik(r); satir{end+1,1} = sprintf('%s, basamak, gurultu=0', kont{k}); %#ok<SAGROW>
    plot(r.t, 100*r.s(:,1), 'Color', renk{k}, 'LineWidth', 2); hold on;
    fprintf('%s basamak: once geri gitme = %.2f cm\n', ad{k}, -100*min(r.s(r.t >= 1, 1)));
end
plot(r.t, 100*r.x_ref, 'k--'); grid on; legend([ad, {'x_r'}]); xlabel('Zaman [s]'); ylabel('x [cm]');
title('Basamak: robot ileri gitmek icin once geri kayar (sag yari duzlem sifiri)');
exportgraphics(f, fullfile(cikti, '02_basamak.png'), 'Resolution', 150);

%% 3) Sinus yorunge: ileri beslemesiz vs model tabanli ileri besleme (gurultulu)
% (Rapor: Tablo 5)
fprintf('\n=== Tablo 5: sinus takibi, t >= 5 s ===\n');
f = figure('Name', 'Sinus', 'Position', [110 110 900 600]);
for k = 1:2
    for tip = [4 3]
        r = robot_sim_takip(kont{k}, 0, tip, 1, 15);
        if tip == 4, ls = ':'; else, ls = '-'; end
        subplot(2,1,1); hold on; plot(r.t, 100*r.s(:,1), ls, 'Color', renk{k}, 'LineWidth', 1.5);
        subplot(2,1,2); hold on; plot(r.t, 100*(r.s(:,1) - r.x_ref), ls, 'Color', renk{k});
        tip_ad = {'ileri beslemeli', 'ileri beslemesiz'};
        rt = robot_sim_takip(kont{k}, 0, tip, 0, 15);          % ayni, gurultusuz
        fprintf('%-18s %-17s: RMS hata gurultusuz = %6.3f cm, gurultulu = %6.3f cm\n', ...
            ad{k}, tip_ad{tip - 2}, rms_hata(rt), rms_hata(r));
    end
end
subplot(2,1,1); plot(r.t, 100*r.x_ref, 'k--'); ylabel('x [cm]'); grid on;
title('Sinus takibi (noktali: ileri beslemesiz, duz: ileri beslemeli)');
subplot(2,1,2); ylabel('x - x_r [cm]'); xlabel('Zaman [s]'); grid on;
exportgraphics(f, fullfile(cikti, '03_sinus.png'), 'Resolution', 150);

%% 4) Sabit bozucu (0.3 N, t >= 1 s): integralsiz vs integral etkili
% (Rapor: Tablo 5). Analitik (21), gozlemcili: PP 13.91 cm, LQR 18.76 cm
f = figure('Name', 'Bozucu', 'Position', [140 140 900 600]);
fprintf('\n=== Tablo 5: sabit bozucu F = 0.3 N ===\n');
for k = 1:2
    for ig = [0 1]
        r = robot_sim_takip(kont{k}, ig, 0, 0, 15, 0.3);
        if ig, ls = '-'; else, ls = '--'; end
        subplot(2,1,1); hold on; plot(r.t, 100*r.s(:,1), ls, 'Color', renk{k}, 'LineWidth', 1.8);
        subplot(2,1,2); hold on; plot(r.t, rad2deg(r.s(:,3)), ls, 'Color', renk{k}, 'LineWidth', 1.5);
        fprintf('%-4s integral=%d: son x = %6.2f cm, tepe |x| = %6.2f cm, son theta = %5.2f deg\n', ...
            kont{k}, ig, 100*r.s(end,1), 100*max(abs(r.s(:,1))), rad2deg(r.s(end,3)));
    end
end
subplot(2,1,1); grid on; ylabel('x [cm]');
legend('PP', 'PP + integral', 'LQR', 'LQR + integral');
title('Sabit 0.3 N bozucu: integral etki kalici hatayi sifirlar');
subplot(2,1,2); grid on; ylabel('\theta [deg]'); xlabel('Zaman [s]');
exportgraphics(f, fullfile(cikti, '04_bozucu.png'), 'Resolution', 150);

%% 5) Integral etkinin bedeli: noktadan noktaya takipte asim (Rapor: Sekil 5, noktali)
f = figure('Name', 'Integral asim', 'Position', [170 170 900 400]);
for k = 1:2
    r0 = robot_sim_takip(kont{k}, 0, 1, 0, 8);
    r1 = robot_sim_takip(kont{k}, 1, 1, 0, 8);
    plot(r0.t, 100*r0.s(:,1), ':', 'Color', renk{k}, 'LineWidth', 1.8); hold on;
    plot(r1.t, 100*r1.s(:,1), '-', 'Color', renk{k}, 'LineWidth', 2);
    M{end+1,1} = takip_metrik(r1); satir{end+1,1} = sprintf('%s + integral, yumusak, gurultu=0', kont{k}); %#ok<SAGROW>
end
plot(r0.t, 100*r0.x_ref, 'k--'); grid on; xlabel('Zaman [s]'); ylabel('x [cm]');
legend('PP', 'PP + integral', 'LQR', 'LQR + integral', 'x_r', 'Location', 'southeast');
title('Integral etkinin bedeli: referans takibinde asim');
exportgraphics(f, fullfile(cikti, '05_integral_asim.png'), 'Resolution', 150);

%% 6) Tablo 5: noktadan noktaya takip metrikleri
T7 = struct2table(vertcat(M{:}), 'RowNames', satir);
T7.Properties.VariableNames = {'Ters_cm', 'Asim_cm', 'Oturma_s', 'MaxTheta_deg', 'MaxTork_Nm'};
fprintf('\n=== Tablo 5: noktadan noktaya takip (0 -> 30 cm) ===\n'); disp(T7);
writetable(T7, fullfile(cikti, 'tablo5_takip.csv'), 'WriteRowNames', true);
fprintf('Grafikler ve tablo kaydedildi: %s/\n', cikti);

function e = rms_hata(r)
% t >= 5 s icin konum takip hatasinin RMS degeri [cm] (1 ms esit aralik)
[t, i] = unique(r.t, 'last');
tt = (5:0.001:t(end)).';
e = 100*sqrt(mean((interp1(t, r.s(i,1), tt) - interp1(t, r.x_ref(i), tt)).^2));
end
