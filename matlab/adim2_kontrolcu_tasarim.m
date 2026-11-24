%% ADIM 2 — Kontrolcu tasarimi (dogrusal model uzerinde)
clear; clc;
p = parametreler();
[A, B] = model_turet(p, false, 0);   % adim1 ile ayni (hizli yol)
sys = ss(A, B, eye(4), 0);

%% 1) Sadece aciya PID
% Dogrusal modelde theta alt sistemi: thdd = A(4,3)*th + B(4)*tau
% tau = kp*th + kd*thd -> thdd = (A43 + B4*kp)*th + B4*kd*thd
% wn = 10 rad/s, zeta = 0.8 icin: -(A43 + B4*kp) = wn^2 , -B4*kd = 2*zeta*wn
wn = 10; zeta = 0.8;
pid.kp = -(wn^2 + A(4,3))/B(4);
pid.kd = -(2*zeta*wn)/B(4);
pid.ki = 0.5;
fprintf('PID: kp = %.4f, ki = %.2f, kd = %.4f\n', pid.kp, pid.ki, pid.kd);
% (Python'da yuvarlanmis: kp=0.37, kd=0.0176)
pid.kp = 0.37; pid.kd = 0.0176;   % Python ile ayni sayilar

%% 2) Kutup yerlestirme
kutuplar = [-2 -3 -8 -9];
K_place = place(A, B, kutuplar);
disp('K_place ='); disp(K_place)
disp('Kapali cevrim kutuplari:'); disp(eig(A - B*K_place).')

%% 3) LQR
% Q: theta (100) > x (10) > hizlar (1).  R = 100: R=1'de bir kutup -916 rad/s
% olur (gercek motor takip edemez), R=100 -> en hizli kutup ~ -94 rad/s.
Q = diag([10 1 100 1]);
R = 100;
K_lqr = lqr(A, B, Q, R);
disp('K_lqr ='); disp(K_lqr)
disp('Kapali cevrim kutuplari:'); disp(eig(A - B*K_lqr).')

%% 4) Dogrusal modelde 10 derece baslangic cevabi
s0 = [0; 0; deg2rad(10); 0];
t = 0:0.002:5;
[~, ~, s_lqr]   = initial(ss(A - B*K_lqr,   B, eye(4), 0), s0, t);
[~, ~, s_place] = initial(ss(A - B*K_place, B, eye(4), 0), s0, t);
figure('Name', 'Dogrusal model - 10 derece');
subplot(2,1,1); plot(t, rad2deg(s_lqr(:,3)), t, rad2deg(s_place(:,3))); grid on
ylabel('\theta [deg]'); legend('LQR', 'Kutup yerlestirme'); title('Govde acisi');
subplot(2,1,2); plot(t, 100*s_lqr(:,1), t, 100*s_place(:,1)); grid on
ylabel('x [cm]'); xlabel('Zaman [s]'); title('Tekerlek konumu');

save('kontrolcu.mat', 'p', 'A', 'B', 'K_lqr', 'K_place', 'pid', 'Q', 'R', 'kutuplar');
disp('kontrolcu.mat kaydedildi. Siradaki: adim3_simulink_kur');
