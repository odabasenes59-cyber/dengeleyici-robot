function g = gurultu_parametreleri()
%GURULTU_PARAMETRELERI Sensor olcum gurultusu (tek yer).
%   Kontrolcu durumu sensorden okur: s_olculen = s_gercek + n
%   n: her Ts saniyede yenilenen beyaz gurultu, standart sapmasi sigma.
%   Python karsiligi: python/gurultu.py (SIGMA, TS)
g.Ts = 0.005;                 % sensor ornekleme periyodu [s] (200 Hz)
g.sigma = [1e-4;              % x      : enkoder (~0.1 mm, kuantalama)    [m]
           0.01;              % xdot   : enkoderin turevi                  [m/s]
           deg2rad(0.5);      % theta  : IMU ivmeolcer acisi (0.5 derece)  [rad]
           deg2rad(0.5)];     % thdot  : IMU jiroskop (0.5 derece/s)       [rad/s]
g.tohum = 1;                  % ayni tohum -> ayni gurultu (adil karsilastirma)
end
