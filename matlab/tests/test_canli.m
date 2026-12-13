function tests = test_canli
%TEST_CANLI Adim 6: iki donguli canli model dogru calisiyor mu?
% (Animasyon kapali ve pacing kapali calistirilir -> hizli.)
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
if ~exist(fullfile(klasor, 'kontrolcu.mat'), 'file')
    evalin('base', sprintf('run(''%s'')', fullfile(klasor, 'adim2_kontrolcu_tasarim.m'))); close all;
end
mdl = simulink_canli_kur(parametreler());
try, set_param(mdl, 'EnablePacing', 'off'); catch, end
tc.TestData.mdl = mdl;
end

function r = kos(tc, gurultu_ac, animasyon_ac)
p = parametreler(); g = gurultu_parametreleri(); k = load('kontrolcu.mat');
in = Simulink.SimulationInput(tc.TestData.mdl);
d = {'s0', [0;0;deg2rad(10);0], 't_son', 8, 'K_place', k.K_place, 'K_lqr', k.K_lqr, ...
     'tau_max', p.tau_max, 'itme_t0', 1, 'itme_sure', 0.1, 'itme_F', 0, ...
     'gurultu_ac', gurultu_ac, 'gurultu_sigma', g.sigma, 'gurultu_Ts', g.Ts, ...
     'tohum', g.tohum, 'animasyon_ac', animasyon_ac, 'anim_Ts', 1/30};
for i = 1:2:numel(d), in = in.setVariable(d{i}, d{i+1}); end
out = sim(in);
r.pp  = son_durum(out.durum_pp);
r.lqr = son_durum(out.durum_lqr);
end

function s = son_durum(ts)
X = squeeze(ts.Data); if size(X,1) == 4 && size(X,2) ~= 4, X = X.'; end
s = X(end, :);
end

function test_gurultulu_modelle_ayni_sonuc(tc)
% Canli modeldeki iki dongu, adim5 modeliyle (ayni tohum) ayni sonucu vermeli
r = kos(tc, 1, 0);
pp  = robot_sim_gurultu('PP', 1, [0;0;deg2rad(10);0], 8);
lqr = robot_sim_gurultu('LQR', 1, [0;0;deg2rad(10);0], 8);
tc.verifyEqual(r.pp,  pp.s(end,:),  'AbsTol', 1e-4);
tc.verifyEqual(r.lqr, lqr.s(end,:), 'AbsTol', 1e-4);
end

function test_animasyon_hata_vermez(tc)
% 3B cizim acikken de calismali (pencere acilir, sonra kapatilir)
r = kos(tc, 1, 1);
tc.verifyLessThan(abs(r.lqr(3)), deg2rad(2));
close(findobj('Type', 'figure', 'Tag', 'canli_3b'));
end
