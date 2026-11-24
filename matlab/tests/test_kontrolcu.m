function tests = test_kontrolcu
%TEST_KONTROLCU Adim 2: K_lqr ve K_place Python referansi ile ayni mi?
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
tc.TestData.ref = jsondecode(fileread(fullfile(klasor, 'referans.json')));
% script 'clear' icerdigi icin base workspace'te calistir
evalin('base', sprintf('run(''%s'')', fullfile(klasor, 'adim2_kontrolcu_tasarim.m')));
close all;
tc.TestData.k = load(fullfile(klasor, 'kontrolcu.mat'));
end

function test_lqr_python_ile_ayni(tc)
tc.verifyEqual(tc.TestData.k.K_lqr, tc.TestData.ref.K_lqr, 'RelTol', 1e-4);
end

function test_place_python_ile_ayni(tc)
tc.verifyEqual(tc.TestData.k.K_place, tc.TestData.ref.K_place, 'RelTol', 1e-4);
end

function test_kapali_cevrim_kararli(tc)
k = tc.TestData.k;
tc.verifyLessThan(max(real(eig(k.A - k.B*k.K_lqr))), 0);
tc.verifyLessThan(max(real(eig(k.A - k.B*k.K_place))), 0);
end
