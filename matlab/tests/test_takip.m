function tests = test_takip
%TEST_TAKIP Adim 7: takip modeli Python referansiyla uyumlu mu?
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
if ~exist(fullfile(klasor, 'kontrolcu.mat'), 'file')
    evalin('base', sprintf('run(''%s'')', fullfile(klasor, 'adim2_kontrolcu_tasarim.m'))); close all;
end
simulink_takip_kur(parametreler());
end

function test_tasarim(tc)
T = takip_tasarim();
tc.verifyEqual(T.rank_ctrb_a, 5);
tc.verifyEqual(sort(real(T.eig_pp_I)).', [-9 -8 -3 -2.5 -2], 'AbsTol', 1e-6);
tc.verifyEqual(T.K_pp_I, [-0.24201 -0.13539 -0.52898 -0.04352 0.1647], 'AbsTol', 2e-4);  % Python
tc.verifyEqual(T.K_lqr_I, [-0.55676 -0.46953 -1.69328 -0.1746 0.22361], 'AbsTol', 2e-4);
end

function test_noktadan_noktaya(tc)
% Python: PP asim 0, son hata < 0.1 mm; LQR asim ~0.77 cm
r = robot_sim_takip('PP', 0, 1, 0, 8);
tc.verifyFalse(r.dustu);
tc.verifyLessThan(abs(r.s(end,1) - 0.3), 1e-3);
tc.verifyLessThan(max(r.s(:,1)) - 0.3, 1e-3);
end

function test_basamakta_once_geri(tc)
% Sag yari duzlem sifiri: basamakta robot once geri gider (Python: PP 0.69 cm)
r = robot_sim_takip('PP', 0, 2, 0, 6);
tc.verifyGreaterThan(-min(r.s(:,1)), 0.004);
end

function test_ileri_besleme_hatayi_azaltir(tc)
r3 = robot_sim_takip('PP', 0, 3, 0, 15);
r4 = robot_sim_takip('PP', 0, 4, 0, 15);
m = r3.t >= 5; e3 = sqrt(mean((r3.s(m,1) - r3.x_ref(m)).^2));
m = r4.t >= 5; e4 = sqrt(mean((r4.s(m,1) - r4.x_ref(m)).^2));
tc.verifyLessThan(e3, 1e-3);            % Python: 0.05 mm
tc.verifyGreaterThan(e4, 0.03);         % Python: 5.1 cm
end

function test_integral_bozucuyu_yok_eder(tc)
r0 = robot_sim_takip('PP', 0, 0, 0, 15, 0.3, 0);       % gozlemcisiz (tam durum)
rg = robot_sim_takip('PP', 0, 0, 0, 15, 0.3, 1);       % gozlemcili
r1 = robot_sim_takip('PP', 1, 0, 0, 15, 0.3, 1);
tc.verifyEqual(r0.s(end,1), 0.1256, 'AbsTol', 2e-3);   % analitik: 12.56 cm
tc.verifyEqual(rg.s(end,1), 0.1391, 'AbsTol', 2e-3);   % analitik (21): 13.91 cm
tc.verifyLessThan(abs(r1.s(end,1)), 1e-3);
end

function test_gozlemci(tc)
T = takip_tasarim();
tc.verifyEqual(sort(real(T.eig_gozlemci)).', [-80 -80 -55 -50], 'AbsTol', 1e-6);
tc.verifyEqual(T.L(2,1), 2750, 'AbsTol', 1e-9);
% gurultusuz 10 derece: gozlemcili ve gozlemcisiz ayni cevap (Python: oturma 0.79 s)
s0 = [0; 0; deg2rad(10); 0];
ra = robot_sim_takip('PP', 0, 0, 0, 5, 0, 1, s0);
rb = robot_sim_takip('PP', 0, 0, 0, 5, 0, 0, s0);
tc.verifyFalse(ra.dustu);
tc.verifyEqual(max(abs(ra.s(:,1))), max(abs(rb.s(:,1))), 'AbsTol', 1e-3);
end
