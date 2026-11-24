function r = robot_sim(kontrolcu_sec, s0, t_son, itme)
%ROBOT_SIM dengeleyici_robot.slx modelini calistirir.
%   kontrolcu_sec: 1 = sadece aci PID, 2 = kutup yerlestirme, 3 = LQR
%   s0   : [x; xdot; theta; thetadot] baslangic (theta radyan)
%   itme : [t0, sure, F_N] (opsiyonel, yoksa itme yok)
%   r.t, r.s (N x 4), r.u (tork), r.dustu
if nargin < 4 || isempty(itme), itme = [1, 0.1, 0]; end
klasor = fileparts(mfilename('fullpath'));
mdl = 'dengeleyici_robot';
if ~bdIsLoaded(mdl)
    if exist(fullfile(klasor, [mdl '.slx']), 'file')
        load_system(fullfile(klasor, [mdl '.slx']));
    else
        simulink_model_kur();
    end
end
k = load(fullfile(klasor, 'kontrolcu.mat'));
in = Simulink.SimulationInput(mdl);
degisken = {'s0', s0(:), 't_son', t_son, 'kontrolcu_sec', kontrolcu_sec, ...
            'K_lqr', k.K_lqr, 'K_place', k.K_place, ...
            'kp', k.pid.kp, 'ki', k.pid.ki, 'kd', k.pid.kd, ...
            'tau_max', k.p.tau_max, ...
            'itme_t0', itme(1), 'itme_sure', itme(2), 'itme_F', itme(3)};
for i = 1:2:numel(degisken)
    in = in.setVariable(degisken{i}, degisken{i+1});
end
out = sim(in);
r.t = out.durum.Time;
r.s = squeeze(out.durum.Data);
if size(r.s, 1) == 4 && size(r.s, 2) ~= 4, r.s = r.s.'; end
r.u = squeeze(out.tork.Data);
r.dustu = any(abs(r.s(:,3)) > pi/2) || r.t(end) < t_son - 1e-9;
end
