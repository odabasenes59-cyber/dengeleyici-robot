function mdl = simulink_model_kur(p)
%SIMULINK_MODEL_KUR dengeleyici_robot.slx modelini add_block ile kurar.
%   Model, calistirilirken su degiskenleri kullanir (robot_sim bunlari verir):
%   s0, t_son, kontrolcu_sec (1 PID, 2 kutup yerl., 3 LQR), K_lqr, K_place,
%   kp, ki, kd, tau_max, itme_t0, itme_sure, itme_F
%
%   Yerlesim (klasik kontrol diyagrami):
%     ust sira (soldan saga) : Secici -> Tork siniri -> Robot -> Durum -> Ayir -> grafikler
%     alt sira (sagdan sola) : geri besleme kontrolculeri (K_lqr, K_place, PID)
if nargin < 1, p = parametreler(); end
mdl = 'dengeleyici_robot';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', 't_son', 'Solver', 'ode45', 'MaxStep', '1e-3');

% ekle(kutuphane, ad, [sol ust sag alt], parametreler...)
ekle = @(lib, ad, poz, varargin) add_block(lib, [mdl '/' ad], 'Position', poz, varargin{:});
bagla = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
SOL = {'Orientation', 'left'};   % geri besleme bloklari sagdan sola akar

%% Robot (dogrusal olmayan model) — MATLAB Function blogu
ekle('simulink/User-Defined Functions/MATLAB Function', 'Robot', [560 150 680 290]);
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

%% Ileri yol
ekle('simulink/Sources/Constant', 'kontrolcu_sec', [230 55 300 85], 'Value', 'kontrolcu_sec');
ekle('simulink/Signal Routing/Multiport Switch', 'Secici', [360 100 400 300], 'Inputs', '3');
ekle('simulink/Discontinuities/Saturation', 'Tork_siniri', [450 185 490 215], ...
     'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max');
ekle('simulink/Sources/Pulse Generator', 'Itme', [450 255 490 285], 'PulseType', 'Time based', ...
     'Amplitude', 'itme_F', 'Period', '1000', 'PulseWidth', 'itme_sure/10', ...
     'PhaseDelay', 'itme_t0');
ekle('simulink/Continuous/Integrator', 'Durum', [730 205 765 235], 'InitialCondition', 's0');
ekle('simulink/Signal Routing/Demux', 'Ayir', [830 140 835 300], 'Outputs', '4');

%% Cikislar ve dusme tespiti
ekle('simulink/Sinks/To Workspace', 'tork_kayit', [440 110 520 140], ...
     'VariableName', 'tork', 'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'durum_kayit', [700 300 780 330], ...
     'VariableName', 'durum', 'SaveFormat', 'Timeseries');
ekle('simulink/Math Operations/Gain', 'm2cm', [900 140 940 170], 'Gain', '100');
ekle('simulink/Math Operations/Gain', 'rad2deg', [900 210 940 240], 'Gain', '180/pi');
ekle('simulink/Sinks/Scope', 'Grafik', [1010 150 1050 270], 'NumInputPorts', '3');
ekle('simulink/Math Operations/Abs', 'Abs_theta', [900 40 930 70]);
ekle('simulink/Logic and Bit Operations/Compare To Constant', 'Dustu_mu', [970 40 1030 70], ...
     'relop', '>', 'const', 'pi/2');
ekle('simulink/Sinks/Stop Simulation', 'Dur', [1070 40 1100 70]);

%% Geri besleme kontrolculeri (sagdan sola)
% 2) ve 3) Durum geri beslemesi: tau = -K*s
ekle('simulink/Math Operations/Gain', 'K_lqr', [560 380 640 420], 'Gain', '-K_lqr', ...
     'Multiplication', 'Matrix(K*u)', SOL{:});
ekle('simulink/Math Operations/Gain', 'K_place', [560 450 640 490], 'Gain', '-K_place', ...
     'Multiplication', 'Matrix(K*u)', SOL{:});
% 1) Sadece aci PID: tau = kp*th + ki*int(th) + kd*thd (integral sinirli = anti-windup)
ekle('simulink/Math Operations/Gain', 'kp', [620 530 660 560], 'Gain', 'kp', SOL{:});
ekle('simulink/Continuous/Integrator', 'int_theta', [700 585 730 615], 'LimitOutput', 'on', ...
     'UpperSaturationLimit', 'tau_max/ki', 'LowerSaturationLimit', '-tau_max/ki', SOL{:});
ekle('simulink/Math Operations/Gain', 'ki', [620 585 660 615], 'Gain', 'ki', SOL{:});
ekle('simulink/Math Operations/Gain', 'kd', [620 640 660 670], 'Gain', 'kd', SOL{:});
ekle('simulink/Math Operations/Sum', 'PID_topla', [520 575 550 625], 'Inputs', '+++', SOL{:});

%% Baglantilar (bazi hatlara isim veriliyor)
isim = @(h, ad) set_param(h, 'Name', ad);
isim(bagla('Robot/1', 'Durum/1'), 'sdot');
isim(bagla('Durum/1', 'Robot/1'), 's = [x, xdot, theta, thetadot]');
bagla('Durum/1', 'Ayir/1');
bagla('Durum/1', 'durum_kayit/1');
bagla('Durum/1', 'K_lqr/1');
bagla('Durum/1', 'K_place/1');
isim(bagla('Ayir/1', 'm2cm/1'), 'x');
isim(bagla('Ayir/3', 'rad2deg/1'), 'theta');
bagla('Ayir/3', 'Abs_theta/1');
bagla('Ayir/3', 'kp/1');
bagla('Ayir/3', 'int_theta/1');
isim(bagla('Ayir/4', 'kd/1'), 'thetadot');
bagla('int_theta/1', 'ki/1');
bagla('kp/1', 'PID_topla/1');
bagla('ki/1', 'PID_topla/2');
bagla('kd/1', 'PID_topla/3');
bagla('kontrolcu_sec/1', 'Secici/1');
bagla('PID_topla/1', 'Secici/2');
bagla('K_place/1', 'Secici/3');
bagla('K_lqr/1', 'Secici/4');
bagla('Secici/1', 'Tork_siniri/1');
isim(bagla('Tork_siniri/1', 'Robot/2'), 'tau');
bagla('Tork_siniri/1', 'tork_kayit/1');
bagla('Tork_siniri/1', 'Grafik/3');
isim(bagla('Itme/1', 'Robot/3'), 'F (itme)');
bagla('Abs_theta/1', 'Dustu_mu/1');
bagla('Dustu_mu/1', 'Dur/1');
bagla('m2cm/1', 'Grafik/2');
bagla('rad2deg/1', 'Grafik/1');

%% PID bloklarini tek alt sisteme topla (diyagram sade kalsin)
pid_bloklar = cellfun(@(b) get_param([mdl '/' b], 'Handle'), ...
                      {'kp', 'ki', 'kd', 'int_theta', 'PID_topla'});
Simulink.BlockDiagram.createSubsystem(pid_bloklar);
yeni = find_system(mdl, 'SearchDepth', 1, 'Name', 'Subsystem');
if ~isempty(yeni)
    set_param(yeni{1}, 'Name', 'PID_sadece_aci', 'Orientation', 'left', ...
              'Position', [560 530 660 640]);
end

%% Aciklamalar
aciklama(mdl, 'ROBOT: dogrusal olmayan tekerlekli ters sarkac', [560 120]);
aciklama(mdl, 'GERI BESLEME: kontrolcu_sec = 1 PID (sadece aci), 2 kutup yerlestirme, 3 LQR', [380 360]);
aciklama(mdl, '|theta| > 90 derece -> robot dustu, simulasyon durur', [900 20]);
aciklama(mdl, 'Grafik: 1 theta [deg], 2 x [cm], 3 tork [N m]', [960 290]);

save_system(mdl);
end

function aciklama(mdl, yazi, xy)
% Diyagrama yazi notu ekler (eski/yeni surum farkina karsi korumali)
try
    a = Simulink.Annotation(mdl, yazi);
    a.Position = [xy(1), xy(2), xy(1) + 7*numel(yazi), xy(2) + 16];
catch
    % not eklenemezse model yine calisir
end
end
