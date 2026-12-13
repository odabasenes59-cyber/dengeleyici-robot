function mdl = simulink_canli_kur(p)
%SIMULINK_CANLI_KUR dengeleyici_canli.slx: iki robot ayni anda, canli 3B.
%   Ust sira: KUTUP YERLESTIRME dongusu.  Alt sira: LQR dongusu.
%   Ikisi de AYNI sensor gurultusunu (ayni blok) ve ayni itmeyi gorur.
%   'Canli_3B' blogu saniyede 30 kez canli_3b_ciz.m'yi cagirir.
%   Pacing acik: simulasyon gercek zamanda akar (pacing_hiz = 1).
%
%   Degiskenler (adim6 script'i base workspace'e yazar):
%   s0, t_son, K_place, K_lqr, tau_max, itme_t0, itme_sure, itme_F,
%   gurultu_ac, gurultu_sigma, gurultu_Ts, tohum, animasyon_ac, anim_Ts
if nargin < 1, p = parametreler(); end
mdl = 'dengeleyici_canli';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', 't_son', 'Solver', 'ode45', 'MaxStep', '1e-3');
try   % gercek zamanli oynatma (R2018b+)
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', '1');
catch
end

ekle = @(lib, ad, poz, varargin) add_block(lib, [mdl '/' ad], 'Position', poz, varargin{:});
bagla = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
isim = @(h, ad) set_param(h, 'Name', ad);
SOL = {'Orientation', 'left'};
kod = robot_kodu(p);
rt = sfroot;

%% Ortak kaynaklar: sensor gurultusu, itme
ekle('simulink/Sources/Band-Limited White Noise', 'Sensor_gurultusu', [40 330 90 370], ...
     'Cov', 'gurultu_sigma.^2 * gurultu_Ts', 'Ts', 'gurultu_Ts', 'seed', 'tohum + [0 1 2 3]');
ekle('simulink/Math Operations/Gain', 'gurultu_ac', [130 335 170 365], 'Gain', 'gurultu_ac');
ekle('simulink/Sources/Pulse Generator', 'Itme', [40 420 90 450], 'PulseType', 'Time based', ...
     'Amplitude', 'itme_F', 'Period', '1000', 'PulseWidth', 'itme_sure/10', ...
     'PhaseDelay', 'itme_t0');
isim(bagla('Sensor_gurultusu/1', 'gurultu_ac/1'), 'n');

%% Iki dongu
dongu = {'PP', 'K_place', 60; 'LQR', 'K_lqr', 520};
for k = 1:2
    on = dongu{k, 1}; Kad = dongu{k, 2}; y = dongu{k, 3};
    ekle('simulink/Discontinuities/Saturation', ['Tork_siniri_' on], [330 y+65 370 y+95], ...
         'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max');
    ekle('simulink/User-Defined Functions/MATLAB Function', ['Robot_' on], [430 y+40 550 y+160]);
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Robot_' on]);
    ch.Script = kod;
    ekle('simulink/Continuous/Integrator', ['Durum_' on], [600 y+85 635 y+115], 'InitialCondition', 's0');
    ekle('simulink/Math Operations/Sum', ['Olculen_' on], [640 y+200 670 y+230], 'Inputs', '++', SOL{:});
    ekle('simulink/Math Operations/Gain', Kad, [470 y+195 550 y+235], 'Gain', ['-' Kad], ...
         'Multiplication', 'Matrix(K*u)', SOL{:});
    ekle('simulink/Sinks/To Workspace', ['durum_kayit_' on], [700 y+20 780 y+50], ...
         'VariableName', ['durum_' lower(on)], 'SaveFormat', 'Timeseries');
    ekle('simulink/Sinks/To Workspace', ['tork_kayit_' on], [430 y-10 510 y+20], ...
         'VariableName', ['tork_' lower(on)], 'SaveFormat', 'Timeseries');
    ekle('simulink/Signal Routing/Demux', ['Ayir_' on], [700 y+70 705 y+130], 'Outputs', '4');
    ekle('simulink/Math Operations/Abs', ['Abs_' on], [760 y+95 790 y+115]);
    ekle('simulink/Logic and Bit Operations/Compare To Constant', ['Dustu_' on], ...
         [820 y+90 880 y+120], 'relop', '>', 'const', 'pi/2');
    ekle('simulink/Sinks/Stop Simulation', ['Dur_' on], [910 y+90 940 y+120]);
    ekle('simulink/Sinks/Terminator', ['Term_' on '_1'], [760 y+65 775 y+80]);
    ekle('simulink/Sinks/Terminator', ['Term_' on '_2'], [760 y+80 775 y+95]);
    ekle('simulink/Sinks/Terminator', ['Term_' on '_4'], [760 y+120 775 y+135]);

    isim(bagla(['Robot_' on '/1'], ['Durum_' on '/1']), 'sdot');
    isim(bagla(['Durum_' on '/1'], ['Robot_' on '/1']), 's (gercek)');
    bagla(['Durum_' on '/1'], ['durum_kayit_' on '/1']);
    bagla(['Durum_' on '/1'], ['Ayir_' on '/1']);
    bagla(['Durum_' on '/1'], ['Olculen_' on '/1']);
    bagla('gurultu_ac/1', ['Olculen_' on '/2']);
    isim(bagla(['Olculen_' on '/1'], [Kad '/1']), 's olculen');
    bagla([Kad '/1'], ['Tork_siniri_' on '/1']);
    isim(bagla(['Tork_siniri_' on '/1'], ['Robot_' on '/2']), 'tau');
    bagla(['Tork_siniri_' on '/1'], ['tork_kayit_' on '/1']);
    isim(bagla('Itme/1', ['Robot_' on '/3']), 'F (itme)');
    bagla(['Ayir_' on '/1'], ['Term_' on '_1/1']);
    bagla(['Ayir_' on '/2'], ['Term_' on '_2/1']);
    isim(bagla(['Ayir_' on '/3'], ['Abs_' on '/1']), 'theta');
    bagla(['Ayir_' on '/4'], ['Term_' on '_4/1']);
    bagla(['Abs_' on '/1'], ['Dustu_' on '/1']);
    bagla(['Dustu_' on '/1'], ['Dur_' on '/1']);
end

%% Canli 3B animasyon blogu
% Giris: [t; s_pp; s_lqr; u_pp; u_lqr; gurultu_ac; animasyon_ac] (13 eleman)
ekle('simulink/Sources/Clock', 'Saat', [960 300 990 320]);
ekle('simulink/Sources/Constant', 'gurultu_durumu', [940 470 1000 490], 'Value', 'gurultu_ac');
ekle('simulink/Sources/Constant', 'animasyon_ac', [940 510 1000 530], 'Value', 'animasyon_ac');
ekle('simulink/Signal Routing/Mux', 'Anim_mux', [1060 290 1065 540], 'Inputs', '7');
ekle('simulink/Discrete/Zero-Order Hold', 'Saniyede_30_kare', [1110 400 1150 430], ...
     'SampleTime', 'anim_Ts');
ekle('simulink/User-Defined Functions/MATLAB Function', 'Canli_3B', [1200 380 1300 450]);
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Canli_3B']);
ch.Script = sprintf([ ...
    'function y = canli(v)\n' ...
    '%% Her anim_Ts saniyede bir 3B sahneyi gunceller (bkz. canli_3b_ciz.m)\n' ...
    'coder.extrinsic(''canli_3b_ciz'');\n' ...
    'canli_3b_ciz(v);\n' ...
    'y = 0;\n']);
ekle('simulink/Sinks/Terminator', 'Term_anim', [1340 405 1355 425]);

bagla('Saat/1', 'Anim_mux/1');
bagla('Durum_PP/1', 'Anim_mux/2');
bagla('Durum_LQR/1', 'Anim_mux/3');
bagla('Tork_siniri_PP/1', 'Anim_mux/4');
bagla('Tork_siniri_LQR/1', 'Anim_mux/5');
bagla('gurultu_durumu/1', 'Anim_mux/6');
bagla('animasyon_ac/1', 'Anim_mux/7');
bagla('Anim_mux/1', 'Saniyede_30_kare/1');
bagla('Saniyede_30_kare/1', 'Canli_3B/1');
bagla('Canli_3B/1', 'Term_anim/1');

%% Grafikler (Scope): iki robotun acisi ve torku ust uste
ekle('simulink/Math Operations/Gain', 'rad2deg_PP',  [1110 150 1150 180], 'Gain', '180/pi');
ekle('simulink/Math Operations/Gain', 'rad2deg_LQR', [1110 200 1150 230], 'Gain', '180/pi');
ekle('simulink/Signal Routing/Mux', 'Aci_mux', [1190 150 1195 230], 'Inputs', '2');
ekle('simulink/Signal Routing/Mux', 'Tork_mux', [1190 600 1195 680], 'Inputs', '2');
ekle('simulink/Sinks/Scope', 'Aci_PP_vs_LQR', [1240 170 1280 210]);
ekle('simulink/Sinks/Scope', 'Tork_PP_vs_LQR', [1240 620 1280 660]);
bagla('Ayir_PP/3', 'rad2deg_PP/1');
bagla('Ayir_LQR/3', 'rad2deg_LQR/1');
bagla('rad2deg_PP/1', 'Aci_mux/1');
bagla('rad2deg_LQR/1', 'Aci_mux/2');
bagla('Aci_mux/1', 'Aci_PP_vs_LQR/1');
bagla('Tork_siniri_PP/1', 'Tork_mux/1');
bagla('Tork_siniri_LQR/1', 'Tork_mux/2');
bagla('Tork_mux/1', 'Tork_PP_vs_LQR/1');

%% Aciklamalar
aciklama(mdl, 'UST: KUTUP YERLESTIRME dongusu', [330 30]);
aciklama(mdl, 'ALT: LQR dongusu', [330 490]);
aciklama(mdl, 'ORTAK: ayni sensor gurultusu ve ayni itme iki robota da gider', [40 300]);
aciklama(mdl, 'CANLI 3B: Run''a basinca ayri pencerede iki robot hareket eder', [1110 350]);

save_system(mdl);
end

function kod = robot_kodu(p)
kod = sprintf([ ...
 'function sdot = robot(s, tau, F)\n' ...
 '%% Dogrusal olmayan tekerlekli ters sarkac (bkz. robot_dinamik.m)\n' ...
 'M = %.10g; l = %.10g; Ib = %.10g; mw = %.10g; Iw = %.10g; r = %.10g; g = %.10g;\n' ...
 'th = s(3); thd = s(4);\n' ...
 'a11 = M + mw + Iw/r^2;  a22 = Ib + M*l^2;\n' ...
 'Mk  = [a11, M*l*cos(th); M*l*cos(th), a22];\n' ...
 'sag = [tau/r + M*l*sin(th)*thd^2 + F; M*g*l*sin(th) - tau + F*l*cos(th)];\n' ...
 'ivme = Mk \\ sag;\n' ...
 'sdot = [s(2); ivme(1); thd; ivme(2)];\n'], ...
 p.M, p.l, p.Ib, p.mw, p.Iw, p.r, p.g);
end

function aciklama(mdl, yazi, xy)
try
    a = Simulink.Annotation(mdl, yazi);
    a.Position = [xy(1), xy(2), xy(1) + 7*numel(yazi), xy(2) + 16];
catch
end
end
