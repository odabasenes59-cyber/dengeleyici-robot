%% ADIM 4 — Robotu hareket halinde izle (animasyon)
% Once adim2 (kontrolcu.mat) gerekli. Her bolumu Ctrl+Enter ile calistir.

%% 1) LQR: 10 derece egik baslangic -> dogrulur ve yerine doner
r = robot_sim(3, [0;0;deg2rad(10);0], 4);
robot_animasyon(r, 'LQR');

%% 2) LQR: dik dururken itme -> sendeler, toparlanir, yerine doner
itme = [1, 0.1, 2];
r = robot_sim(3, [0;0;0;0], 5, itme);
robot_animasyon(r, 'LQR + itme', itme);

%% 3) Sadece aci PID: itmeden sonra dik durur ama KAYIP GIDER
r = robot_sim(1, [0;0;0;0], 5, itme);
robot_animasyon(r, 'Sadece aci PID + itme', itme);

%% 4) Yavas cekim: 10 derece, kutup yerlestirme (hiz = 0.3)
r = robot_sim(2, [0;0;deg2rad(10);0], 3);
robot_animasyon(r, 'Kutup yerlestirme (yavas cekim)', [], 0.3);

%% 5) Sinir: tork siniri (0.5 N m) yuzunden LQR ~65 dereceye kadar kurtarir
% (Python'da 60 derece kurtariyor, 70 derecede dusuyor.) Kendin dene!
r = robot_sim(3, [0;0;deg2rad(60);0], 4);
robot_animasyon(r, 'LQR 60 derece');
r = robot_sim(3, [0;0;deg2rad(75);0], 4);
robot_animasyon(r, 'LQR 75 derece');
