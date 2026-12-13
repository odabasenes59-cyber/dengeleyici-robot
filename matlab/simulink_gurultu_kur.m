function mdl = simulink_gurultu_kur(p)
%SIMULINK_GURULTU_KUR dengeleyici_gurultu.slx modelini kurar.
%   Eski dengeleyici_robot.slx'e DOKUNMAZ; bu ayri bir modeldir.
%   Fark: kontrolcu GERCEK durumu degil, sensor gurultusu eklenmis OLCULEN
%   durumu gorur:   tau = -K * (s + n)
%
%   Model su degiskenleri kullanir (robot_sim_gurultu bunlari verir):
%   s0, t_son, kontrolcu_sec (1 kutup yerlestirme, 2 LQR), K_place, K_lqr,
%   tau_max, itme_t0, itme_sure, itme_F,
%   gurultu_ac (0 kapali / 1 acik), gurultu_sigma (4x1), gurultu_Ts, tohum
if nargin < 1, p = parametreler(); end
mdl = 'dengeleyici_gurultu';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', 't_son', 'Solver', 'ode45', 'MaxStep', '1e-3');

ekle = @(lib, ad, poz, varargin) add_block(lib, [mdl '/' ad], 'Position', poz, varargin{:});
bagla = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
isim = @(h, ad) set_param(h, 'Name', ad);
SOL = {'Orientation', 'left'};   % geri besleme yolu sagdan sola akar

%% Robot (dogrusal olmayan model) — eski modeldekiyle ayni denklemler
ekle('simulink/User-Defined Functions/MATLAB Function', 'Robot', [560 140 680 280]);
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
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Robot']);
ch.Script = kod;

%% Ileri yol: kontrolcu secimi -> tork siniri -> robot -> durum
ekle('simulink/Sources/Constant', 'kontrolcu_sec', [230 55 300 85], 'Value', 'kontrolcu_sec');
ekle('simulink/Signal Routing/Multiport Switch', 'Secici', [360 100 400 260], 'Inputs', '2');
ekle('simulink/Discontinuities/Saturation', 'Tork_siniri', [450 165 490 195], ...
     'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max');
ekle('simulink/Sources/Pulse Generator', 'Itme', [450 235 490 265], 'PulseType', 'Time based', ...
     'Amplitude', 'itme_F', 'Period', '1000', 'PulseWidth', 'itme_sure/10', ...
     'PhaseDelay', 'itme_t0');
ekle('simulink/Continuous/Integrator', 'Durum', [730 195 765 225], 'InitialCondition', 's0');
ekle('simulink/Signal Routing/Demux', 'Ayir', [830 140 835 280], 'Outputs', '4');

%% Sensor: olculen durum = gercek durum + gurultu
% Band-Limited White Noise cikisinin varyansi = Cov/Ts  ->  Cov = sigma^2 * Ts
ekle('simulink/Sources/Band-Limited White Noise', 'Sensor_gurultusu', [1080 430 1130 470], ...
     'Cov', 'gurultu_sigma.^2 * gurultu_Ts', 'Ts', 'gurultu_Ts', ...
     'seed', 'tohum + [0 1 2 3]', SOL{:});
ekle('simulink/Math Operations/Gain', 'gurultu_ac', [980 435 1020 465], 'Gain', 'gurultu_ac', SOL{:});
ekle('simulink/Math Operations/Sum', 'Olculen_durum', [880 390 910 420], 'Inputs', '++', SOL{:});

%% Geri besleme kontrolculeri: tau = -K * s_olculen
ekle('simulink/Math Operations/Gain', 'K_place', [620 360 700 400], 'Gain', '-K_place', ...
     'Multiplication', 'Matrix(K*u)', SOL{:});
ekle('simulink/Math Operations/Gain', 'K_lqr', [620 440 700 480], 'Gain', '-K_lqr', ...
     'Multiplication', 'Matrix(K*u)', SOL{:});

%% Kayitlar ve grafikler
ekle('simulink/Sinks/To Workspace', 'tork_kayit', [440 100 520 130], ...
     'VariableName', 'tork', 'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'durum_kayit', [700 290 780 320], ...
     'VariableName', 'durum', 'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'olcum_kayit', [760 500 840 530], ...
     'VariableName', 'olcum', 'SaveFormat', 'Timeseries', SOL{:});
ekle('simulink/Math Operations/Gain', 'm2cm', [900 140 940 170], 'Gain', '100');
ekle('simulink/Math Operations/Gain', 'rad2deg', [900 200 940 230], 'Gain', '180/pi');
ekle('simulink/Sinks/Scope', 'Grafik', [1010 150 1050 270], 'NumInputPorts', '3');
% Gercek ve olculen aciyi ayni eksende gostermek icin
ekle('simulink/Signal Routing/Demux', 'Olcum_ayir', [780 560 785 640], 'Outputs', '4', SOL{:});
ekle('simulink/Signal Routing/Mux', 'Aci_mux', [960 300 965 340], 'Inputs', '2');
ekle('simulink/Math Operations/Gain', 'rad2deg_olc', [880 590 920 620], 'Gain', '180/pi');
ekle('simulink/Sinks/Scope', 'Gercek_vs_olculen_aci', [1010 300 1050 340]);
ekle('simulink/Math Operations/Abs', 'Abs_theta', [900 40 930 70]);
ekle('simulink/Logic and Bit Operations/Compare To Constant', 'Dustu_mu', [970 40 1030 70], ...
     'relop', '>', 'const', 'pi/2');
ekle('simulink/Sinks/Stop Simulation', 'Dur', [1070 40 1100 70]);

%% Baglantilar
isim(bagla('Robot/1', 'Durum/1'), 'sdot');
isim(bagla('Durum/1', 'Robot/1'), 's (gercek)');
bagla('Durum/1', 'Ayir/1');
bagla('Durum/1', 'durum_kayit/1');
bagla('Durum/1', 'Olculen_durum/1');
isim(bagla('Sensor_gurultusu/1', 'gurultu_ac/1'), 'n');
bagla('gurultu_ac/1', 'Olculen_durum/2');
isim(bagla('Olculen_durum/1', 'K_place/1'), 's olculen = s + n');
bagla('Olculen_durum/1', 'K_lqr/1');
bagla('Olculen_durum/1', 'olcum_kayit/1');
bagla('Olculen_durum/1', 'Olcum_ayir/1');
bagla('kontrolcu_sec/1', 'Secici/1');
bagla('K_place/1', 'Secici/2');
bagla('K_lqr/1', 'Secici/3');
bagla('Secici/1', 'Tork_siniri/1');
isim(bagla('Tork_siniri/1', 'Robot/2'), 'tau');
bagla('Tork_siniri/1', 'tork_kayit/1');
bagla('Tork_siniri/1', 'Grafik/3');
isim(bagla('Itme/1', 'Robot/3'), 'F (itme)');
isim(bagla('Ayir/1', 'm2cm/1'), 'x');
isim(bagla('Ayir/3', 'rad2deg/1'), 'theta');
bagla('Ayir/3', 'Abs_theta/1');
bagla('rad2deg/1', 'Grafik/1');
bagla('m2cm/1', 'Grafik/2');
bagla('rad2deg/1', 'Aci_mux/1');
isim(bagla('Olcum_ayir/3', 'rad2deg_olc/1'), 'theta olculen');
bagla('rad2deg_olc/1', 'Aci_mux/2');
bagla('Aci_mux/1', 'Gercek_vs_olculen_aci/1');
bagla('Abs_theta/1', 'Dustu_mu/1');
bagla('Dustu_mu/1', 'Dur/1');

%% Aciklamalar
aciklama(mdl, 'ROBOT: dogrusal olmayan tekerlekli ters sarkac', [560 115]);
aciklama(mdl, 'SENSOR: kontrolcu gercek durumu degil, gurultulu olcumu gorur (gurultu_ac = 0 kapali, 1 acik)', [700 480]);
aciklama(mdl, 'kontrolcu_sec = 1 kutup yerlestirme, 2 LQR', [230 30]);
aciklama(mdl, 'Grafik: 1 theta [deg], 2 x [cm], 3 tork [N m]', [960 280]);
aciklama(mdl, '|theta| > 90 derece -> robot dustu, simulasyon durur', [900 20]);

save_system(mdl);
end

function aciklama(mdl, yazi, xy)
% Diyagrama yazi notu ekler (eski/yeni surum farkina karsi korumali)
try
    a = Simulink.Annotation(mdl, yazi);
    a.Position = [xy(1), xy(2), xy(1) + 7*numel(yazi), xy(2) + 16];
catch
end
end
