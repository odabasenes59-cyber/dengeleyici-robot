function sdot = robot_dinamik(s, tau, p, F)
%ROBOT_DINAMIK Dogrusal olmayan model: sdot = f(s, tau)
%   s = [x; xdot; theta; thetadot], theta=0 dik, >0 ileri egik
%   tau = toplam tekerlek torku [N m], F = govdeye yatay itme [N] (opsiyonel)
%   Hareket denklemleri (Lagrange):
%     a11*xdd + M*l*cos(th)*thdd - M*l*sin(th)*thd^2 = tau/r + F
%     M*l*cos(th)*xdd + a22*thdd - M*g*l*sin(th)     = -tau + F*l*cos(th)
if nargin < 4, F = 0; end
th = s(3); thd = s(4);
a11 = p.M + p.mw + p.Iw/p.r^2;
a22 = p.Ib + p.M*p.l^2;
Mk  = [a11, p.M*p.l*cos(th); p.M*p.l*cos(th), a22];   % kutle matrisi
sag = [tau/p.r + p.M*p.l*sin(th)*thd^2 + F;
       p.M*p.g*p.l*sin(th) - tau + F*p.l*cos(th)];
ivme = Mk \ sag;                                        % [xdd; thdd]
sdot = [s(2); ivme(1); thd; ivme(2)];
end
