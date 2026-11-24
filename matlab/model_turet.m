function [A, B, bilgi] = model_turet(p, kullan_sembolik, th0)
%MODEL_TURET Lagrange ile hareket denklemlerini turetir ve denge noktasi
%   theta = th0 (0: dik, pi: sarkik) etrafinda dogrusallastirir.
%   [A,B] sayisal; bilgi: sembolik ifadeler (L, Euler-Lagrange, A_sym, B_sym).
%   kullan_sembolik=false -> Symbolic Toolbox olmadan elle turetilmis sonuc.
if nargin < 2, kullan_sembolik = true; end
if nargin < 3, th0 = 0; end
bilgi = struct();

if kullan_sembolik
    % Not: 'syms' yerine sym(): 'thd' Signal Processing Toolbox'ta bir
    % fonksiyon adi (total harmonic distortion), syms onu golgeleyemiyor.
    x = sym('x', 'real');     xd = sym('xd', 'real');
    th = sym('th', 'real');   thd = sym('thd', 'real');
    xdd = sym('xdd', 'real'); thdd = sym('thdd', 'real');
    tau = sym('tau', 'real');
    M = sym('M', 'positive');   l = sym('l', 'positive');
    Ib = sym('Ib', 'positive'); mw = sym('mw', 'positive');
    Iw = sym('Iw', 'positive'); r = sym('r', 'positive');
    g = sym('g', 'positive');
    q = [x; th]; qd = [xd; thd]; qdd = [xdd; thdd];

    % 1) Kinetik enerji
    %    tekerlekler: oteleme 1/2*mw*xd^2 + donme 1/2*Iw*(xd/r)^2
    %    govde agirlik merkezi: (x + l*sin th, l*cos th) -> hizi
    vbx = xd + l*cos(th)*thd;
    vbz = -l*sin(th)*thd;
    T = 1/2*mw*xd^2 + 1/2*Iw*(xd/r)^2 + 1/2*M*(vbx^2 + vbz^2) + 1/2*Ib*thd^2;
    % 2) Potansiyel enerji (sadece govde yukselir)
    V = M*g*l*cos(th);
    L = T - V;

    % 3) Euler-Lagrange: d/dt(dL/dqd) - dL/dq = Q
    %    Motor torku tekerlege +tau, govdeye -tau -> Q = [tau/r; -tau]
    Q = [tau/r; -tau];
    dL_dqd = jacobian(L, qd).';
    ddt    = jacobian(dL_dqd, q)*qd + jacobian(dL_dqd, qd)*qdd;  % zincir kurali
    EL     = simplify(ddt - jacobian(L, q).' - Q);               % = 0

    % 4) Ivmeleri cek: EL dogrusal -> Mk*qdd + h = 0
    Mk = jacobian(EL, qdd);
    h  = subs(EL, qdd, [0; 0]);
    ivme = simplify(-Mk \ h);
    s = [x; xd; th; thd];
    f = [xd; ivme(1); thd; ivme(2)];                             % sdot = f(s,tau)

    % 5) Jacobian ve denge noktasinda degerlendirme
    denge = [x, xd, th, thd, tau];
    dval  = [0, 0, th0, 0, 0];
    A_sym = simplify(subs(jacobian(f, s),  denge, dval));
    B_sym = simplify(subs(jacobian(f, tau), denge, dval));

    pv = [p.M, p.l, p.Ib, p.mw, p.Iw, p.r, p.g];
    A = double(subs(A_sym, [M l Ib mw Iw r g], pv));
    B = double(subs(B_sym, [M l Ib mw Iw r g], pv));

    bilgi.T = T; bilgi.V = V; bilgi.L = L; bilgi.EL = EL; bilgi.Mk = Mk;
    bilgi.f = f; bilgi.A_sym = A_sym; bilgi.B_sym = B_sym;
    bilgi.semboller = struct('th', th, 'xd', xd, 'thd', thd, 'tau', tau);
else
    % Elle dogrusallastirma (sin(th0+d) ~ sin th0 + cos th0*d, thd^2 ~ 0):
    %   a11*xdd + c0*M*l*thdd = tau/r
    %   c0*M*l*xdd + a22*thdd - c0*M*g*l*d = -tau
    a11 = p.M + p.mw + p.Iw/p.r^2;
    a22 = p.Ib + p.M*p.l^2;
    c0  = cos(th0);
    D   = a11*a22 - (c0*p.M*p.l)^2;
    A = zeros(4); A(1,2) = 1; A(3,4) = 1;
    A(2,3) = -(c0*p.M*p.l)*(c0*p.M*p.g*p.l)/D;
    A(4,3) = a11*(c0*p.M*p.g*p.l)/D;
    B = zeros(4,1);
    B(2) = (a22/p.r + c0*p.M*p.l)/D;
    B(4) = (-c0*p.M*p.l/p.r - a11)/D;
end
end
