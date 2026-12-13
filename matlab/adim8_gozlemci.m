%% ADIM 8 — Tam dereceli gozlemci (full-order observer)
% Olculen: x (enkoder), theta (IMU ivmeolcer), thetadot (IMU jiroskop).
% Olculmeyen: xdot -> gozlemci tahmin eder. Python karsiligi: python/gozlemci.py,
% python/rapor_hesap_gozlemci.py. Once adim2_kontrolcu_tasarim (kontrolcu.mat).
% Rapor: Bolum 5 (denklem 14-18), Tablo 2 (gozlemcili paylar), Tablo 3 ve 4, Sekil 3.
clear; clc; close all;
p = parametreler(); g = gurultu_parametreleri();
T = takip_tasarim(p);
k = load('kontrolcu.mat'); A = k.A; B = k.B; C = T.C_Y; L = T.L;
cikti = 'sonuclar_gozlemci'; if ~exist(cikti, 'dir'), mkdir(cikti); end

%% 1) Gozlemci tasarimi (denklem 15-17)
fprintf('rank(obsv(A, C)) = %d (4 olmali)\n', rank(obsv(A, C)));
fprintf('rank(obsv(A, C_theta)) = %d (yalniz theta: 2)\n', rank(obsv(A, [0 0 1 0])));
disp('L = '); disp(L);
disp('A - L C = '); disp(A - L*C);
fprintf('Gozlemci kutuplari: %s\n', mat2str(sort(eig(A - L*C)).', 4));

%% 2) Ayrisma ilkesi (denklem 18) ve kararlilik paylari (Tablo 2)
kont = {'PP', 'LQR'}; KK = {k.K_place, k.K_lqr};
for i = 1:2
    K = KK{i};
    Acl = [A, -B*K; L*C, A - B*K - L*C];
    fprintf('\n%s: kapali cevrim ozdegerleri = %s\n', kont{i}, mat2str(sort(eig(Acl)).', 4));
    Ltam = ss(A, B, K, 0);                              % tam durum: L(s) = K (sI-A)^-1 B
    Lgoz = ss(A - B*K - L*C, L, K, 0) * ss(A, B, C, 0); % gozlemci: Kc(s) G(s)
    for j = 1:2
        if j == 1, Ld = Ltam; nm = 'tam durum'; else, Ld = Lgoz; nm = 'gozlemci'; end
        mg = allmargin(Ld);
        [pm, ip] = min(abs(mg.PhaseMargin)); wc = mg.PMFrequency(ip);
        fprintf('  %-9s: faz payi = %5.1f deg, wc = %6.1f rad/s, gecikme payi = %5.1f ms\n', ...
            nm, mg.PhaseMargin(ip), wc, 1000*deg2rad(pm)/wc);
    end
end

%% 3) Gurultu: Lyapunov ile analitik tahmin (denklem 23, Tablo 3)
W = diag(g.sigma([1 3 4]).^2 * g.Ts);
for i = 1:2
    K = KK{i};
    Acl = [A, -B*K; L*C, A - B*K - L*C];
    Bn = [zeros(4,3); L];
    S = lyap(Acl, Bn*W*Bn.');
    fprintf('%s: sigma_u = %.2f mN m, sigma_theta = %.3f deg (analitik, gozlemcili)\n', ...
        kont{i}, 1000*sqrt(K*S(5:8,5:8)*K.'), rad2deg(sqrt(S(3,3))));
    fprintf('%s: sigma_u = %.2f mN m (gozlemcisiz, 4 durum gurultulu olculur)\n', ...
        kont{i}, 1000*sqrt(sum((K(:).*g.sigma).^2)));
end

%% 4) 10 derece egikten toparlanma, gozlemcili / gozlemcisiz (Tablo 4, Sekil 3)
simulink_takip_kur(p);
s0 = [0; 0; deg2rad(10); 0];
satir = {}; M = {};
f = figure('Name', 'Gozlemci ve gurultu', 'Position', [60 60 1000 700]);
renk = {[0 0.447 0.741], [0.850 0.325 0.098]};
for i = 1:2
    for goz = [0 1]
        for gk = [0 1]
            r = robot_sim_takip(kont{i}, 0, 0, gk, 8, 0, goz, s0);
            M{end+1,1} = performans_olc(r, s0(3)); %#ok<SAGROW>
            satir{end+1,1} = sprintf('%s, gozlemci=%d, gurultu=%d', kont{i}, goz, gk); %#ok<SAGROW>
            if gk
                m = r.t >= 3;
                if goz, c = renk{i}; w = 1.2; else, c = [0.6 0.6 0.6]; w = 0.7; end
                subplot(2,2,i); hold on; plot(r.t(m), rad2deg(r.s(m,3)), 'Color', c, 'LineWidth', w);
                subplot(2,2,2+i); hold on; plot(r.t(m), 1000*r.u(m), 'Color', c, 'LineWidth', w);
            end
        end
    end
    subplot(2,2,i); grid on; title(kont{i}); ylabel('\theta [deg]');
    legend('tam durum olcumu', 'gozlemci');
    subplot(2,2,2+i); grid on; ylabel('\tau [mN m]'); xlabel('Zaman [s]');
end
exportgraphics(f, fullfile(cikti, '01_gozlemci_gurultu.png'), 'Resolution', 150);
T4 = struct2table(vertcat(M{:}), 'RowNames', satir);
fprintf('\n=== Tablo 4: 10 derece egikten toparlanma ===\n'); disp(T4);
writetable(T4, fullfile(cikti, 'tablo4_gozlemci.csv'), 'WriteRowNames', true);
fprintf('Kaydedildi: %s/\n', cikti);
