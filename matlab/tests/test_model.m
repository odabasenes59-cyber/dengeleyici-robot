function tests = test_model
%TEST_MODEL Adim 1: MATLAB modeli Python referansi ile ayni mi?
tests = functiontests(localfunctions);
end

function setupOnce(tc)
klasor = fileparts(fileparts(mfilename('fullpath')));
tc.applyFixture(matlab.unittest.fixtures.PathFixture(klasor));
tc.applyFixture(matlab.unittest.fixtures.CurrentFolderFixture(klasor));
tc.TestData.ref = jsondecode(fileread(fullfile(klasor, 'referans.json')));
tc.TestData.p = parametreler();
end

function test_A_B_python_ile_ayni(tc)
[A, B] = model_turet(tc.TestData.p, true, 0);
tc.verifyEqual(A, tc.TestData.ref.A, 'AbsTol', 1e-6);
tc.verifyEqual(B, tc.TestData.ref.B, 'AbsTol', 1e-6);
end

function test_sembolik_esittir_elle(tc)
for th0 = [0, pi]
    [A1, B1] = model_turet(tc.TestData.p, true, th0);
    [A2, B2] = model_turet(tc.TestData.p, false, th0);
    tc.verifyEqual(A1, A2, 'AbsTol', 1e-9);
    tc.verifyEqual(B1, B2, 'AbsTol', 1e-9);
end
end

function test_denge_noktalari(tc)
p = tc.TestData.p;
tc.verifyEqual(robot_dinamik([0;0;0;0], 0, p),  zeros(4,1), 'AbsTol', 1e-12);
tc.verifyEqual(robot_dinamik([0;0;pi;0], 0, p), zeros(4,1), 'AbsTol', 1e-12);
end

function test_dik_kararsiz_sarkik_kararli(tc)
A0 = model_turet(tc.TestData.p, false, 0);
Api = model_turet(tc.TestData.p, false, pi);
tc.verifyGreaterThan(max(real(eig(A0))), 0);
tc.verifyLessThanOrEqual(max(real(eig(Api))), 1e-9);
end

function test_kontrol_edilebilir(tc)
[A, B] = model_turet(tc.TestData.p, false, 0);
tc.verifyEqual(rank(ctrb(A, B)), 4);
end
