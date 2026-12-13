function r = robot_sim_gurultu(kontrolcu, gurultu_ac, s0, t_son, itme, tohum)
%ROBOT_SIM_GURULTU dengeleyici_gurultu.slx modelini calistirir.
%   kontrolcu : 'PP' (kutup yerlestirme) veya 'LQR'
%   gurultu_ac: 0 = gurultusuz, 1 = sensor gurultusu acik
%   s0        : [x; xdot; theta; thetadot] baslangic (theta radyan)
%   itme      : [t0, sure, F_N] (opsiyonel, [] = itme yok)
%   tohum     : gurultu tohumu (opsiyonel; ayni tohum = ayni gurultu)
%   r.t, r.s (gercek durum, N x 4), r.olcum (kontrolcunun gordugu, N x 4),
%   r.u (tork), r.dustu
if nargin < 5 || isempty(itme), itme = [1, 0.1, 0]; end
g = gurultu_parametreleri();
if nargin < 6 || isempty(tohum), tohum = g.tohum; end
switch upper(kontrolcu)
    case 'PP',  sec = 1;
    case 'LQR', sec = 2;
    otherwise,  error('kontrolcu ''PP'' veya ''LQR'' olmali');
end

klasor = fileparts(mfilename('fullpath'));
mdl = 'dengeleyici_gurultu';
if ~bdIsLoaded(mdl)
    if exist(fullfile(klasor, [mdl '.slx']), 'file')
        load_system(fullfile(klasor, [mdl '.slx']));
    else
        simulink_gurultu_kur();
    end
end
k = load(fullfile(klasor, 'kontrolcu.mat'));
in = Simulink.SimulationInput(mdl);
degisken = {'s0', s0(:), 't_son', t_son, 'kontrolcu_sec', sec, ...
            'K_lqr', k.K_lqr, 'K_place', k.K_place, 'tau_max', k.p.tau_max, ...
            'itme_t0', itme(1), 'itme_sure', itme(2), 'itme_F', itme(3), ...
            'gurultu_ac', gurultu_ac, 'gurultu_sigma', g.sigma, ...
            'gurultu_Ts', g.Ts, 'tohum', tohum};
for i = 1:2:numel(degisken)
    in = in.setVariable(degisken{i}, degisken{i+1});
end
out = sim(in);
r.t = out.durum.Time;
r.s = satir_yap(out.durum.Data);
r.olcum = hizala(out.olcum.Time, satir_yap(out.olcum.Data), r.t);
r.u = hizala(out.tork.Time, squeeze(out.tork.Data), r.t);
r.dustu = any(abs(r.s(:,3)) > pi/2) || r.t(end) < t_son - 1e-9;
end

function X = satir_yap(D)
% To Workspace 4 elemanli sinyali (N x 4) veya (4 x 1 x N) verebilir
X = squeeze(D);
if size(X, 1) == 4 && size(X, 2) ~= 4, X = X.'; end
end

function Y = hizala(ts, X, t)
% Kayitlar ayni zaman noktalarindaysa oldugu gibi al; degilse t'ye tasi.
% (Simulink ayni zamani iki kez yazabilir -> interp1 icin tekillestir.)
if numel(ts) == numel(t) && all(ts(:) == t(:)), Y = X; return; end
[ts, i] = unique(ts, 'last');
Y = interp1(ts, X(i, :), t, 'previous', 'extrap');
end
