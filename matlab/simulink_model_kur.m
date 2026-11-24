function mdl = simulink_model_kur(p)
%SIMULINK_MODEL_KUR dengeleyici_robot.slx modelini add_block ile kurar.
%   Model, calistirilirken su degiskenleri kullanir (robot_sim bunlari verir):
%   s0, t_son, kontrolcu_sec (1 PID, 2 kutup yerl., 3 LQR), K_lqr, K_place,
%   kp, ki, kd, tau_max, itme_t0, itme_sure, itme_F
if nargin < 1, p = parametreler(); end
mdl = 'dengeleyici_robot';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', 't_son', 'Solver', 'ode45', 'MaxStep', '1e-3');

ekle = @(lib, ad, varargin) add_block(lib, [mdl '/' ad], varargin{:});
bagla = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');

%% Robot (dogrusal olmayan model) — MATLAB Function blogu
ekle('simulink/User-Defined Functions/MATLAB Function', 'Robot');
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

%% Durum integratoru: s = integral(sdot), baslangic s0
ekle('simulink/Continuous/Integrator', 'Durum', 'InitialCondition', 's0');
ekle('simulink/Signal Routing/Demux', 'Ayir', 'Outputs', '4');

%% Kontrolculer
% 1) Sadece aci PID: tau = kp*th + ki*int(th) + kd*thd (integral sinirli = anti-windup)
ekle('simulink/Math Operations/Gain', 'kp', 'Gain', 'kp');
ekle('simulink/Math Operations/Gain', 'kd', 'Gain', 'kd');
ekle('simulink/Math Operations/Gain', 'ki', 'Gain', 'ki');
ekle('simulink/Continuous/Integrator', 'int_theta', 'LimitOutput', 'on', ...
     'UpperSaturationLimit', 'tau_max/ki', 'LowerSaturationLimit', '-tau_max/ki');
ekle('simulink/Math Operations/Sum', 'PID_topla', 'Inputs', '+++');
% 2) ve 3) Durum geri beslemesi: tau = -K*s
ekle('simulink/Math Operations/Gain', 'K_place', 'Gain', '-K_place', ...
     'Multiplication', 'Matrix(K*u)');
ekle('simulink/Math Operations/Gain', 'K_lqr', 'Gain', '-K_lqr', ...
     'Multiplication', 'Matrix(K*u)');
ekle('simulink/Sources/Constant', 'kontrolcu_sec', 'Value', 'kontrolcu_sec');
ekle('simulink/Signal Routing/Multiport Switch', 'Secici', 'Inputs', '3');
ekle('simulink/Discontinuities/Saturation', 'Tork_siniri', ...
     'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max');

%% Itme bozucusu: itme_t0 aninda itme_sure boyunca itme_F [N]
ekle('simulink/Sources/Pulse Generator', 'Itme', 'PulseType', 'Time based', ...
     'Amplitude', 'itme_F', 'Period', '1000', 'PulseWidth', 'itme_sure/10', ...
     'PhaseDelay', 'itme_t0');

%% Dusme tespiti: |theta| > 90 derece -> simulasyonu durdur
ekle('simulink/Math Operations/Abs', 'Abs_theta');
ekle('simulink/Logic and Bit Operations/Compare To Constant', 'Dustu_mu', ...
     'relop', '>', 'const', 'pi/2');
ekle('simulink/Sinks/Stop Simulation', 'Dur');

%% Cikislar
ekle('simulink/Math Operations/Gain', 'rad2deg', 'Gain', '180/pi');
ekle('simulink/Math Operations/Gain', 'm2cm', 'Gain', '100');
ekle('simulink/Sinks/Scope', 'Grafik', 'NumInputPorts', '3');
ekle('simulink/Sinks/To Workspace', 'durum_kayit', 'VariableName', 'durum', ...
     'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'tork_kayit', 'VariableName', 'tork', ...
     'SaveFormat', 'Timeseries');

%% Baglantilar
bagla('Robot/1', 'Durum/1');
bagla('Durum/1', 'Robot/1');
bagla('Durum/1', 'Ayir/1');
bagla('Durum/1', 'K_place/1');
bagla('Durum/1', 'K_lqr/1');
bagla('Durum/1', 'durum_kayit/1');
% Ayir: 1 x, 2 xdot, 3 theta, 4 thetadot
bagla('Ayir/3', 'kp/1');
bagla('Ayir/3', 'int_theta/1');
bagla('int_theta/1', 'ki/1');
bagla('Ayir/4', 'kd/1');
bagla('kp/1', 'PID_topla/1');
bagla('ki/1', 'PID_topla/2');
bagla('kd/1', 'PID_topla/3');
bagla('kontrolcu_sec/1', 'Secici/1');
bagla('PID_topla/1', 'Secici/2');
bagla('K_place/1', 'Secici/3');
bagla('K_lqr/1', 'Secici/4');
bagla('Secici/1', 'Tork_siniri/1');
bagla('Tork_siniri/1', 'Robot/2');
bagla('Tork_siniri/1', 'tork_kayit/1');
bagla('Tork_siniri/1', 'Grafik/3');
bagla('Itme/1', 'Robot/3');
bagla('Ayir/3', 'Abs_theta/1');
bagla('Abs_theta/1', 'Dustu_mu/1');
bagla('Dustu_mu/1', 'Dur/1');
bagla('Ayir/3', 'rad2deg/1');
bagla('rad2deg/1', 'Grafik/1');
bagla('Ayir/1', 'm2cm/1');
bagla('m2cm/1', 'Grafik/2');

Simulink.BlockDiagram.arrangeSystem(mdl);
save_system(mdl);
end
