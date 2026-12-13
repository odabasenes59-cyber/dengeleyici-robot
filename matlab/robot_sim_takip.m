function r = robot_sim_takip(kontrolcu, integral, ref_tip, gurultu_ac, t_son, F_sabit, gozlemci_ac, s0)
%ROBOT_SIM_TAKIP dengeleyici_takip.slx'i calistirir.
%   kontrolcu: 'PP' veya 'LQR';  integral: 0/1
%   ref_tip  : 0 sifir, 1 yumusak 0->30 cm, 2 basamak, 3 sinus+ileri besleme,
%              4 sinus ileri beslemesiz
%   F_sabit  : t = 1 s'den itibaren sabit bozucu kuvvet [N] (opsiyonel)
%   gozlemci_ac: 1 (varsayilan) tam dereceli gozlemci, 0 olculen tam durum
%   s0       : baslangic durumu (varsayilan 0)
%   r.t, r.s (N x 4), r.x_ref, r.u, r.dustu
if nargin < 6, F_sabit = 0; end
if nargin < 7, gozlemci_ac = 1; end
if nargin < 8, s0 = zeros(4,1); end
p = parametreler(); g = gurultu_parametreleri();
klasor = fileparts(mfilename('fullpath'));
mdl = 'dengeleyici_takip';
if ~bdIsLoaded(mdl)
    if exist(fullfile(klasor, [mdl '.slx']), 'file'), load_system(fullfile(klasor, [mdl '.slx']));
    else, simulink_takip_kur(p); end
end
if isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'Gozlemci'))   % eski model -> yeniden kur
    simulink_takip_kur(p);
end
T = takip_tasarim(p);
switch upper(kontrolcu)
    case 'PP',  K4 = T.K_pp;  KI = T.K_pp_I;
    case 'LQR', K4 = T.K_lqr; KI = T.K_lqr_I;
end
if integral, K = KI(1:4); ki = KI(5); else, K = K4; ki = 0; end
in = Simulink.SimulationInput(mdl);
d = {'s0', s0(:), 't_son', t_son, 'K_takip', K, 'k_i', ki, 'ref_tip', ref_tip, ...
     'ref_X', 0.3*(ref_tip <= 2) + 0.15*(ref_tip >= 3), 'ref_T', 1.5, 'ref_f', 0.2, ...
     'tau_max', p.tau_max, 'F_sabit', F_sabit, 'F_t0', 1, ...
     'gurultu_ac', gurultu_ac, 'gurultu_sigma', g.sigma, 'gurultu_Ts', g.Ts, 'tohum', g.tohum, ...
     'gozlemci_ac', gozlemci_ac, 'Ao', T.Ao, 'Bo', T.Bo};
for i = 1:2:numel(d), in = in.setVariable(d{i}, d{i+1}); end
out = sim(in);
r.t = out.durum.Time;
r.s = squeeze(out.durum.Data); if size(r.s,1) == 4 && size(r.s,2) ~= 4, r.s = r.s.'; end
R = squeeze(out.sref.Data); if size(R,1) == 4 && size(R,2) ~= 4, R = R.'; end
r.x_ref = R(:,1);
r.u = squeeze(out.tork.Data);
r.dustu = any(abs(r.s(:,3)) > pi/2) || r.t(end) < t_son - 1e-9;
end
