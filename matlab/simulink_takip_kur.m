function mdl = simulink_takip_kur(p)
%SIMULINK_TAKIP_KUR dengeleyici_takip.slx: konum takibi (tracking) modeli.
%   u = u_ff + K (s_ref - s_olculen) - k_i * xi,   xi_dot = x_r - x_olculen
%   Degiskenler (robot_sim_takip verir): s0, t_son, K_takip (1x4), k_i,
%   ref_tip (0 sifir, 1 yumusak 0->X, 2 basamak, 3 sinus+ileri besleme,
%   4 sinus ileri beslemesiz), ref_X, ref_T, ref_f, tau_max, F_sabit, F_t0,
%   gurultu_ac, gurultu_sigma, gurultu_Ts, tohum,
%   gozlemci_ac (1: kontrolcu gozlemci tahminini kullanir, 0: olculen tam durum),
%   Ao, Bo (gozlemci: sh_dot = Ao sh + Bo [tau; y], y = [x; theta; thetadot] olculen)
if nargin < 1, p = parametreler(); end
mdl = 'dengeleyici_takip';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);
set_param(mdl, 'StopTime', 't_son', 'Solver', 'ode45', 'MaxStep', '1e-3');
ekle = @(lib, ad, poz, varargin) add_block(lib, [mdl '/' ad], 'Position', poz, varargin{:});
bagla = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
isim = @(h, ad) set_param(h, 'Name', ad);
SOL = {'Orientation', 'left'};
rt = sfroot;
a11 = p.M + p.mw + p.Iw/p.r^2;  a22 = p.Ib + p.M*p.l^2;

%% Referans ureteci: [s_ref; u_ff] = f(t)
ekle('simulink/Sources/Clock', 'Saat', [30 140 60 160]);
ekle('simulink/User-Defined Functions/MATLAB Function', 'Referans', [100 110 230 190]);
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Referans']);
ch.Script = sprintf([ ...
 'function [s_ref, u_ff] = referans(t, tip, X, T, f)\n' ...
 '%% tip 0: sifir, 1: yumusak (min-jerk) 0->X, 2: basamak, 3: sinus + ileri besleme,\n' ...
 '%% 4: sinus ileri beslemesiz. Noktadan noktaya: s_ref = [x_r 0 0 0], u_ff = 0.\n' ...
 'M = %.10g; l = %.10g; r = %.10g; g = %.10g; a11 = %.10g; a22 = %.10g;\n' ...
 's_ref = zeros(4,1); u_ff = 0; t0 = 1;\n' ...
 'if tip == 1 && t >= t0\n' ...
 '    s = min((t - t0)/T, 1); s_ref(1) = X*(10*s^3 - 15*s^4 + 6*s^5);\n' ...
 'elseif tip == 2 && t >= t0\n' ...
 '    s_ref(1) = X;\n' ...
 'elseif tip == 3 || tip == 4\n' ...
 '    w = 2*pi*f; sn = sin(w*t); cs = cos(w*t);\n' ...
 '    s_ref(1) = X*sn; s_ref(2) = X*w*cs;\n' ...
 '    if tip == 3\n' ...
 '        %% ters dinamik: (a22 + M l r) thdd - M g l th = -(M l + a11 r) xdd\n' ...
 '        Th = -(M*l + a11*r)*w^2*X/((a22 + M*l*r)*w^2 + M*g*l);\n' ...
 '        s_ref(3) = Th*sn; s_ref(4) = Th*w*cs;\n' ...
 '        u_ff = a11*r*(-X*w^2*sn) + M*l*r*(-Th*w^2*sn);\n' ...
 '    end\n' ...
 'end\n'], p.M, p.l, p.r, p.g, a11, a22);
for i = 1:4
    nm = {'ref_tip', 'ref_X', 'ref_T', 'ref_f'};
    ekle('simulink/Sources/Constant', nm{i}, [20 180+30*i 70 200+30*i], 'Value', nm{i});
    bagla([nm{i} '/1'], sprintf('Referans/%d', i+1));
end
bagla('Saat/1', 'Referans/1');

%% Ana yol
ekle('simulink/Math Operations/Sum', 'Hata', [290 120 320 150], 'Inputs', '+-');
ekle('simulink/Math Operations/Gain', 'K_takip', [360 115 440 155], 'Gain', 'K_takip', ...
     'Multiplication', 'Matrix(K*u)');
ekle('simulink/Math Operations/Sum', 'u_topla', [490 110 520 200], 'Inputs', '++-');
ekle('simulink/Discontinuities/Saturation', 'Tork_siniri', [560 140 600 170], ...
     'UpperLimit', 'tau_max', 'LowerLimit', '-tau_max');
ekle('simulink/User-Defined Functions/MATLAB Function', 'Robot', [650 110 770 250]);
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/Robot']);
ch.Script = sprintf([ ...
 'function sdot = robot(s, tau, F)\n' ...
 'M = %.10g; l = %.10g; Ib = %.10g; mw = %.10g; Iw = %.10g; r = %.10g; g = %.10g;\n' ...
 'th = s(3); thd = s(4);\n' ...
 'a11 = M + mw + Iw/r^2;  a22 = Ib + M*l^2;\n' ...
 'Mk  = [a11, M*l*cos(th); M*l*cos(th), a22];\n' ...
 'sag = [tau/r + M*l*sin(th)*thd^2 + F; M*g*l*sin(th) - tau + F*l*cos(th)];\n' ...
 'ivme = Mk \\ sag;\n' ...
 'sdot = [s(2); ivme(1); thd; ivme(2)];\n'], p.M, p.l, p.Ib, p.mw, p.Iw, p.r, p.g);
ekle('simulink/Sources/Step', 'Sabit_bozucu', [560 220 600 250], 'Time', 'F_t0', ...
     'Before', '0', 'After', 'F_sabit');
ekle('simulink/Continuous/Integrator', 'Durum', [820 165 855 195], 'InitialCondition', 's0');

%% Sensor gurultusu ve olculen durum
ekle('simulink/Sources/Band-Limited White Noise', 'Sensor_gurultusu', [1000 300 1050 340], ...
     'Cov', 'gurultu_sigma.^2 * gurultu_Ts', 'Ts', 'gurultu_Ts', 'seed', 'tohum + [0 1 2 3]', SOL{:});
ekle('simulink/Math Operations/Gain', 'gurultu_ac', [920 305 960 335], 'Gain', 'gurultu_ac', SOL{:});
ekle('simulink/Math Operations/Sum', 'Olculen_durum', [840 300 870 330], 'Inputs', '++', SOL{:});

%% Tam dereceli gozlemci: y = olculen [x; theta; thetadot]
ekle('simulink/Signal Routing/Selector', 'y_sec', [780 460 810 490], 'InputPortWidth', '4', ...
     'Indices', '[1 3 4]', SOL{:});
ekle('simulink/Signal Routing/Mux', 'tau_y', [700 455 705 505], 'Inputs', '2', SOL{:});
h = ekle('simulink/Continuous/State-Space', 'Gozlemci', [560 455 660 505], 'A', 'Ao', 'B', 'Bo', ...
     'C', 'eye(4)', 'D', 'zeros(4,4)', SOL{:});
try, set_param(h, 'X0', 's0'); catch, set_param(h, 'InitialCondition', 's0'); end
ekle('simulink/Sources/Constant', 'gozlemci_ac', [600 530 650 550], 'Value', 'gozlemci_ac', SOL{:});
ekle('simulink/Signal Routing/Switch', 'Tahmin_mi', [480 440 510 520], 'Criteria', 'u2 >= Threshold', ...
     'Threshold', '0.5', SOL{:});

%% Integral dal: xi_dot = x_r - x_olculen
ekle('simulink/Signal Routing/Demux', 'Ref_ayir', [260 200 265 260], 'Outputs', '4');
ekle('simulink/Signal Routing/Demux', 'Olcum_ayir', [760 380 765 440], 'Outputs', '4', SOL{:});
ekle('simulink/Math Operations/Sum', 'x_hata', [330 380 360 410], 'Inputs', '+-');
ekle('simulink/Continuous/Integrator', 'xi', [400 380 430 410]);
ekle('simulink/Math Operations/Gain', 'k_i', [460 380 500 410], 'Gain', 'k_i');
for i = [2 3 4]
    ekle('simulink/Sinks/Terminator', sprintf('T_ref%d', i), [290 195+15*i 300 205+15*i]);
    ekle('simulink/Sinks/Terminator', sprintf('T_olc%d', i), [700 370+15*i 710 380+15*i], SOL{:});
end

%% Kayitlar
ekle('simulink/Sinks/To Workspace', 'durum_kayit', [900 110 980 140], 'VariableName', 'durum', 'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'tork_kayit', [650 40 730 70], 'VariableName', 'tork', 'SaveFormat', 'Timeseries');
ekle('simulink/Sinks/To Workspace', 'ref_kayit', [290 40 370 70], 'VariableName', 'sref', 'SaveFormat', 'Timeseries');
ekle('simulink/Signal Routing/Demux', 'Ayir', [900 170 905 230], 'Outputs', '4');
ekle('simulink/Signal Routing/Mux', 'x_mux', [1000 170 1005 210], 'Inputs', '2');
ekle('simulink/Sinks/Scope', 'x_ve_referans', [1040 175 1080 205]);
ekle('simulink/Math Operations/Abs', 'Abs_theta', [950 230 980 250]);
ekle('simulink/Logic and Bit Operations/Compare To Constant', 'Dustu_mu', [1000 225 1060 255], 'relop', '>', 'const', 'pi/2');
ekle('simulink/Sinks/Stop Simulation', 'Dur', [1090 225 1120 255]);
ekle('simulink/Sinks/Terminator', 'T_a2', [950 185 960 195]);
ekle('simulink/Sinks/Terminator', 'T_a4', [950 215 960 225]);

%% Baglantilar
isim(bagla('Referans/1', 'Hata/1'), 's_ref');
bagla('Referans/1', 'Ref_ayir/1');
bagla('Referans/1', 'ref_kayit/1');
isim(bagla('Referans/2', 'u_topla/2'), 'u_ff');
isim(bagla('Hata/1', 'K_takip/1'), 's_ref - s_hat');
bagla('K_takip/1', 'u_topla/1');
isim(bagla('k_i/1', 'u_topla/3'), 'k_i xi');
bagla('u_topla/1', 'Tork_siniri/1');
isim(bagla('Tork_siniri/1', 'Robot/2'), 'tau');
bagla('Tork_siniri/1', 'tork_kayit/1');
isim(bagla('Sabit_bozucu/1', 'Robot/3'), 'F');
isim(bagla('Robot/1', 'Durum/1'), 'sdot');
isim(bagla('Durum/1', 'Robot/1'), 's (gercek)');
bagla('Durum/1', 'durum_kayit/1');
bagla('Durum/1', 'Ayir/1');
bagla('Durum/1', 'Olculen_durum/1');
isim(bagla('Sensor_gurultusu/1', 'gurultu_ac/1'), 'n');
bagla('gurultu_ac/1', 'Olculen_durum/2');
bagla('Olculen_durum/1', 'y_sec/1');
isim(bagla('y_sec/1', 'tau_y/2'), 'y');
bagla('Tork_siniri/1', 'tau_y/1');
bagla('tau_y/1', 'Gozlemci/1');
isim(bagla('Gozlemci/1', 'Tahmin_mi/1'), 's_hat (tahmin)');
bagla('gozlemci_ac/1', 'Tahmin_mi/2');
bagla('Olculen_durum/1', 'Tahmin_mi/3');
isim(bagla('Tahmin_mi/1', 'Hata/2'), 's kontrol');
bagla('Olculen_durum/1', 'Olcum_ayir/1');
isim(bagla('Ref_ayir/1', 'x_hata/1'), 'x_r');
isim(bagla('Olcum_ayir/1', 'x_hata/2'), 'x olculen');
bagla('x_hata/1', 'xi/1');
isim(bagla('xi/1', 'k_i/1'), 'xi');
for i = [2 3 4]
    bagla(sprintf('Ref_ayir/%d', i), sprintf('T_ref%d/1', i));
    bagla(sprintf('Olcum_ayir/%d', i), sprintf('T_olc%d/1', i));
end
bagla('Ayir/1', 'x_mux/1');
bagla('Ref_ayir/1', 'x_mux/2');
bagla('x_mux/1', 'x_ve_referans/1');
bagla('Ayir/2', 'T_a2/1');
bagla('Ayir/3', 'Abs_theta/1');
bagla('Ayir/4', 'T_a4/1');
bagla('Abs_theta/1', 'Dustu_mu/1');
bagla('Dustu_mu/1', 'Dur/1');

save_system(mdl);
end
