%% ADIM 6 — Canli 3B simulasyon: kutup yerlestirme ve LQR yan yana
% Once adim2_kontrolcu_tasarim calismis olmali (kontrolcu.mat gerekli).
% Her bolumu sirayla calistir (bolume tikla -> Ctrl+Enter, ya da Run Section).
% Simulink calisirken ayri bir pencerede iki robot 3B olarak hareket eder.

%% 0) Modeli kur ve degiskenleri hazirla (bir kez)
clear; clc;
p = parametreler();
g = gurultu_parametreleri();
k = load('kontrolcu.mat');
K_place = k.K_place; K_lqr = k.K_lqr; tau_max = p.tau_max;
gurultu_sigma = g.sigma; gurultu_Ts = g.Ts; tohum = g.tohum;
animasyon_ac = 1; anim_Ts = 1/30;                  % saniyede 30 kare
mdl = simulink_canli_kur(p);                       % dengeleyici_canli.slx acilir
disp('Model hazir. Simulink penceresindeki bloklari incele, sonra bolum 1''e gec.');

%% 1) SENSOR GURULTULU: 10 derece egik baslangic
s0 = [0; 0; deg2rad(10); 0]; t_son = 6;
gurultu_ac = 1; itme_t0 = 1; itme_sure = 0.1; itme_F = 0;
sim(mdl);
% Izle: ikisi de dogrulur. LQR daha az geri tasar ama kirmizi tork cubugu
% (motor) surekli titrer; kutup yerlestirmede motor sakin, govde biraz sallanir.

%% 2) GURULTUSUZ: ayni baslangic (fark: tork cubugu dururken kipirdamaz)
gurultu_ac = 0;
sim(mdl);

%% 3) ITME: dik dururken t = 1 s'de 2 N (gurultulu)
s0 = [0; 0; 0; 0]; t_son = 5;
gurultu_ac = 1; itme_t0 = 1; itme_sure = 0.1; itme_F = 2;
sim(mdl);

%% 4) Yavas cekim (0.3x): 10 derece, gurultulu
set_param(mdl, 'PacingRate', '0.3');
s0 = [0; 0; deg2rad(10); 0]; t_son = 3; itme_F = 0; gurultu_ac = 1;
sim(mdl);
set_param(mdl, 'PacingRate', '1');

%% 5) Kendin dene: degiskenleri degistir, Simulink penceresinde Run'a bas
% Ornek: s0 = [0;0;deg2rad(30);0]; gurultu_ac = 1; itme_F = 0; t_son = 5;
% 'Aci_PP_vs_LQR' ve 'Tork_PP_vs_LQR' Scope'larina cift tiklayarak grafiklere bak.
