function tests = test_simulink
%TEST_SIMULINK Adim 3: otomatik kurulan Simulink modeli dogru calisiyor mu?
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
tc.TestData.ref = jsondecode(fileread(fullfile(klasor, 'referans.json')));
if ~exist(fullfile(klasor, 'kontrolcu.mat'), 'file')
    % script 'clear' icerdigi icin base workspace'te calistir
evalin('base', sprintf('run(''%s'')', fullfile(klasor, 'adim2_kontrolcu_tasarim.m'))); close all;
end
simulink_model_kur(parametreler());
end

function test_lqr_10_derece_toparlar(tc)
r = robot_sim(3, [0;0;deg2rad(10);0], 5);
tc.verifyFalse(r.dustu);
tc.verifyLessThan(max(abs(r.s(r.t >= 2, 3))), deg2rad(0.5));
tc.verifyLessThan(abs(r.s(end, 1)), 0.05);
end

function test_python_ile_ayni_yorunge(tc)
r = robot_sim(3, [0;0;deg2rad(10);0], 5);
ref = tc.TestData.ref.lqr_10_derece;
th = interp1(r.t, r.s(:,3), ref.t);
tc.verifyLessThan(max(abs(th - ref.theta)), deg2rad(0.2));
end

function test_itmeden_toparlar(tc)
r = robot_sim(3, [0;0;0;0], 5, [1, 0.1, 2]);
tc.verifyFalse(r.dustu);
tc.verifyGreaterThan(max(abs(r.s(:,3))), deg2rad(1));
tc.verifyLessThan(abs(interp1(r.t, r.s(:,3), 4)), deg2rad(1));
end

function test_tork_siniri(tc)
r = robot_sim(1, [0;0;deg2rad(30);0], 3);
tc.verifyLessThanOrEqual(max(abs(r.u)), 0.5 + 1e-12);
end
