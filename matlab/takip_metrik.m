function m = takip_metrik(r, X, t0)
%TAKIP_METRIK Noktadan noktaya takip metrikleri (Python: takip.py takip_metrik)
%   ters_cm : komuttan sonra once geri gitme (sag yari duzlem sifiri)
%   asim_cm : X'i ne kadar gecti;  oturma_s: X'in %2 bandina son giris (t0'dan)
if nargin < 2, X = 0.3; end
if nargin < 3, t0 = 1; end
[t, i] = unique(r.t, 'last'); x = r.s(i,1); th = r.s(i,3); u = r.u(i);
m.ters_cm  = max(0, -min(x(t >= t0)))*100;
m.asim_cm  = max(0, max(x) - X)*100;
d = find(abs(x - X) > 0.02*X, 1, 'last');
if isempty(d), m.oturma_s = 0; else, m.oturma_s = t(d) - t0; end
m.max_theta_deg = rad2deg(max(abs(th)));
m.max_tork_Nm   = max(abs(u));
end
