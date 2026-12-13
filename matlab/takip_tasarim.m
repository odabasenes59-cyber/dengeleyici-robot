function T = takip_tasarim(p)
%TAKIP_TASARIM Takip (tracking) kontrolculeri. Python: python/takip.py
%   1) Referans-durum:  u = u_ff + K (s_ref - s_olculen)          (K: adim2)
%   2) Integral etkili: xi_dot = x_r - x_olculen,
%                       u = u_ff + K_I(1:4) (s_ref - s_olculen) - K_I(5) xi
%   Artirilmis sistem: z = [s; xi],  Aa = [A 0; -C 0],  Ba = [B; 0]
if nargin < 1, p = parametreler(); end
k = load('kontrolcu.mat');
A = k.A; B = k.B;
C = [1 0 0 0];
T.Aa = [A, zeros(4,1); -C, 0];
T.Ba = [B; 0];
T.rank_ctrb_a = rank(ctrb(T.Aa, T.Ba));            % 5 olmali
T.det_rosenbrock = det([A, B; -C, 0]);             % 0 degilse integral eklenebilir
T.kutuplar_I = [-2 -2.5 -3 -8 -9];
T.Q_I = diag([10 1 100 1 5]);
T.R = k.R;
Kpp = place(T.Aa, T.Ba, T.kutuplar_I);
Klq = lqr(T.Aa, T.Ba, T.Q_I, T.R);
% place/lqr u = -K z verir:  u = -K(1:4) s - K(5) xi.  Referansla:
%   u = -K(1:4) (s - s_ref) - K(5) xi = K(1:4) (s_ref - s) - K(5) xi
% Yani modeldeki K_takip = K(1:4) (isaret degismez), k_i = K(5).
T.K_pp   = k.K_place;   T.K_lqr   = k.K_lqr;
T.K_pp_I = Kpp;         T.K_lqr_I = Klq;
T.eig_pp_I  = eig(T.Aa - T.Ba*Kpp);
T.eig_lqr_I = eig(T.Aa - T.Ba*Klq);
% Tam dereceli gozlemci (Python: gozlemci.py). Olculen: x, theta, thetadot
%   sh_dot = A sh + B tau + L (y - C_Y sh);  A - L C_Y iki 2x2 bloga ayrilir:
%   x blogu (s+p1)(s+p2), theta blogu (s+lam)^2
T.C_Y = [1 0 0 0; 0 0 1 0; 0 0 0 1];
p1 = 50; p2 = 55; lam = 80;
T.L = [p1+p2, 0, 0; p1*p2, A(2,3), 0; 0, lam, 0; 0, A(4,3), lam];
T.eig_gozlemci = eig(A - T.L*T.C_Y);          % -50 -55 -80 -80
T.Ao = A - T.L*T.C_Y;                          % State-Space blogu: girdi [tau; y]
T.Bo = [B, T.L];
% Model tabanli ileri besleme katsayilari (sinus yorunge)
a11 = p.M + p.mw + p.Iw/p.r^2;  a22 = p.Ib + p.M*p.l^2;
T.ff = [a22 + p.M*p.l*p.r, p.M*p.g*p.l, p.M*p.l + a11*p.r, a11*p.r, p.M*p.l*p.r];
end
