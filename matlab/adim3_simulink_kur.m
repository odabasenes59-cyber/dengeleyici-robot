%% ADIM 3 — Simulink modelini kur ve dogrusal olmayan robotu simule et
% Once adim2_kontrolcu_tasarim calismis olmali (kontrolcu.mat gerekli).
clear; clc;
p = parametreler();
simulink_model_kur(p);     % dengeleyici_robot.slx olusur ve acilir
disp('Model kuruldu: dengeleyici_robot.slx (ekranda acik, bloklari incele)');

%% 1) 10 derece egik baslangic — uc kontrolcu
s0 = [0; 0; deg2rad(10); 0];
adlar = {'Sadece aci PID', 'Kutup yerlestirme', 'LQR'};
figure('Name', 'Simulink - 10 derece egik baslangic');
for k = 1:3
    r = robot_sim(k, s0, 5);
    subplot(3,1,1); hold on; plot(r.t, rad2deg(r.s(:,3)));
    subplot(3,1,2); hold on; plot(r.t, 100*r.s(:,1));
    subplot(3,1,3); hold on; plot(r.t, r.u);
    fprintf('%-18s: son theta = %6.3f deg, son x = %6.2f cm, dustu = %d\n', ...
            adlar{k}, rad2deg(r.s(end,3)), 100*r.s(end,1), r.dustu);
end
subplot(3,1,1); ylabel('\theta [deg]'); grid on; legend(adlar); title('Govde acisi');
subplot(3,1,2); ylabel('x [cm]'); grid on; title('Tekerlek konumu');
subplot(3,1,3); ylabel('\tau [N m]'); xlabel('Zaman [s]'); grid on; title('Tork');

%% 2) Itme: dik dururken t=1 s'de 0.1 s boyunca 2 N
figure('Name', 'Simulink - itme');
for k = 1:3
    r = robot_sim(k, [0;0;0;0], 5, [1, 0.1, 2]);
    subplot(2,1,1); hold on; plot(r.t, rad2deg(r.s(:,3)));
    subplot(2,1,2); hold on; plot(r.t, 100*r.s(:,1));
end
subplot(2,1,1); ylabel('\theta [deg]'); grid on; legend(adlar); title('Itmeye cevap');
subplot(2,1,2); ylabel('x [cm]'); xlabel('Zaman [s]'); grid on;

%% 3) Kendin dene: Simulink'te Scope'u acip izlemek icin
% Asagidaki degiskenleri degistirip modeldeki Run (yesil ok) tusuna bas.
k = load('kontrolcu.mat');
K_lqr = k.K_lqr; K_place = k.K_place; kp = k.pid.kp; ki = k.pid.ki; kd = k.pid.kd;
tau_max = p.tau_max; t_son = 5;
kontrolcu_sec = 3;                 % 1 PID, 2 kutup yerlestirme, 3 LQR
s0 = [0; 0; deg2rad(10); 0];       % baslangic egikligi
itme_t0 = 2; itme_sure = 0.1; itme_F = 2;   % itme
disp('Degiskenler hazir: Simulink penceresinde Run''a bas, Grafik (Scope) bloguna cift tikla.');
