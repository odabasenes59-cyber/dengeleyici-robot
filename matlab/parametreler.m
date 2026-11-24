function p = parametreler()
%PARAMETRELER Robotun fiziksel parametreleri (tek yer). Gercek robot
%   olculunce burasi guncellenir. Python: python/robot.py parametreler()
p.M  = 1.0;            % govde kutlesi [kg]
p.l  = 0.10;           % aks -> govde agirlik merkezi mesafesi [m]
p.Ib = p.M*p.l^2/3;    % govde ataleti (agirlik merkezi etrafinda) [kg m^2]
p.m  = 0.03;           % tek tekerlek kutlesi [kg]
p.mw = 2*p.m;          % iki tekerlek toplam kutle
p.r  = 0.033;          % tekerlek yaricapi [m]
p.Iw = 2*(p.m*p.r^2/2);% iki tekerlegin toplam ataleti (dolu disk)
p.g  = 9.81;           % yercekimi [m/s^2]
p.tau_max = 0.5;       % iki motorun toplam tork siniri [N m]
end
