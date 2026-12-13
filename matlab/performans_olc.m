function m = performans_olc(r, theta0)
%PERFORMANS_OLC Karsilastirma metrikleri (GERCEK duruma gore).
%   Simulink degisken adimli calistigi icin once 1 ms'lik esit araliga cevrilir.
%   oturma_s      : |theta| son kez 1 dereceyi astigi an
%   asim_yuzde    : one egikten baslayip ters tarafa yuzde kac gecti
%   max_x_cm      : tekerlegin en uzak gittigi yer
%   rms_theta_deg : t >= 3 s'deki aci titremesi (robot toparlandiktan sonra)
%   rms_tork_mNm  : t >= 3 s'deki tork titremesi (gurultunun motora etkisi)
%   max_tork_Nm   : en buyuk tork
%   Python karsiligi: python/gurultu.py performans()
tt = (0:0.001:r.t(end)).';
[t, i] = unique(r.t, 'last');          % Simulink ayni zamani iki kez yazabilir
th = interp1(t, r.s(i,3), tt);
x  = interp1(t, r.s(i,1), tt);
u  = interp1(t, r.u(i), tt, 'previous', 'extrap');

disarida = find(abs(th) > deg2rad(1), 1, 'last');
if isempty(disarida), m.oturma_s = 0; else, m.oturma_s = tt(disarida); end
if theta0 > 0, ters = -min(th); else, ters = max(th); end
if theta0 == 0, m.asim_yuzde = 0; else, m.asim_yuzde = max(0, ters)/abs(theta0)*100; end
m.max_x_cm = max(abs(x))*100;
sabit = tt >= 3;
m.rms_theta_deg = rad2deg(sqrt(mean(th(sabit).^2)));
m.rms_tork_mNm  = sqrt(mean(u(sabit).^2))*1000;
m.max_tork_Nm   = max(abs(u));
m.dustu = r.dustu;
end
