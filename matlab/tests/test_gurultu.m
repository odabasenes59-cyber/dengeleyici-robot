function tests = test_gurultu
%TEST_GURULTU Adim 5: gurultulu Simulink modeli dogru calisiyor mu?
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
tc.TestData.ref = jsondecode(fileread(fullfile(klasor, 'referans.json')));
if ~exist(fullfile(klasor, 'kontrolcu.mat'), 'file')
    evalin('base', sprintf('run(''%s'')', fullfile(klasor, 'adim2_kontrolcu_tasarim.m'))); close all;
end
simulink_gurultu_kur(parametreler());
s0 = [0; 0; deg2rad(10); 0];
tc.TestData.s0 = s0;
tc.TestData.lqr_temiz = robot_sim_gurultu('LQR', 0, s0, 8);
tc.TestData.lqr_gur   = robot_sim_gurultu('LQR', 1, s0, 8);
tc.TestData.pp_gur    = robot_sim_gurultu('PP',  1, s0, 8);
end

function test_gurultu_kapaliyken_eski_sonuc(tc)
% Gurultu kapali LQR, eski modelle (Python referansi) ayni yorungeyi vermeli
r = tc.TestData.lqr_temiz;
ref = tc.TestData.ref.lqr_10_derece;
th = interp1(r.t, r.s(:,3), ref.t);
tc.verifyLessThan(max(abs(th - ref.theta)), deg2rad(0.2));
tc.verifyEqual(r.olcum, r.s, 'AbsTol', 1e-12);   % olcum = gercek
end

function test_olcum_gurultusu_dogru_buyuklukte(tc)
% Band-Limited White Noise ayari: olculen - gercek farkinin std'si ~ sigma
g = gurultu_parametreleri();
r = tc.TestData.lqr_gur;
tt = (0:g.Ts:r.t(end)-g.Ts).' + g.Ts/2;           % her ornekten bir deger
[t, i] = unique(r.t, 'last');
fark = interp1(t, r.olcum(i,:) - r.s(i,:), tt);
oran = std(fark) ./ g.sigma.';
tc.verifyGreaterThan(oran, 0.8 * ones(1, 4));
tc.verifyLessThan(oran, 1.2 * ones(1, 4));
end

function test_gurultuyle_dusmez(tc)
tc.verifyFalse(tc.TestData.lqr_gur.dustu);
tc.verifyFalse(tc.TestData.pp_gur.dustu);
end

function test_lqr_torku_daha_gurultulu_ama_aci_daha_sakin(tc)
th0 = tc.TestData.s0(3);
lq = performans_olc(tc.TestData.lqr_gur, th0);
pp = performans_olc(tc.TestData.pp_gur, th0);
tc.verifyGreaterThan(lq.rms_tork_mNm, 2 * pp.rms_tork_mNm);
tc.verifyLessThan(lq.rms_theta_deg, pp.rms_theta_deg);
end

function test_gurultu_torku_buyutur(tc)
th0 = tc.TestData.s0(3);
temiz = performans_olc(tc.TestData.lqr_temiz, th0);
gur   = performans_olc(tc.TestData.lqr_gur, th0);
tc.verifyGreaterThan(gur.rms_tork_mNm, 10 * temiz.rms_tork_mNm);
end

function test_ayni_tohum_ayni_sonuc(tc)
r2 = robot_sim_gurultu('LQR', 1, tc.TestData.s0, 8);
tc.verifyEqual(r2.s(end,:), tc.TestData.lqr_gur.s(end,:), 'AbsTol', 1e-12);
end
