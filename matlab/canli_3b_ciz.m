function canli_3b_ciz(v)
%CANLI_3B_CIZ Simulink calisirken iki robotu (kutup yerlestirme ve LQR) 3B cizer.
%   dengeleyici_canli.slx icindeki 'Canli_3B' blogu bunu saniyede 30 kez cagirir.
%   v = [t; s_pp(4); s_lqr(4); u_pp; u_lqr; gurultu_ac; animasyon_ac]
%   s = [x; xdot; theta; thetadot]
%   Sadece MATLAB grafikleri kullanir (Simscape / 3D Animation gerekmez).
persistent G
v = double(v(:));
if v(13) == 0, return; end                        % animasyon kapali (testler)
t = v(1);
S = {v(2:5), v(6:9)};
U = [v(10), v(11)];

if isempty(G) || ~isvalid(G.fig) || t < G.t_son
    G = sahne_kur(v(12));                          % yeni kosu -> sahneyi sifirdan kur
end
G.t_son = t;

p = G.p;
for k = 1:2
    x = S{k}(1); th = S{k}(3);
    set(G.robot(k), 'Matrix', makehgtform('translate', [x, G.y0(k), p.r]));
    set(G.teker(k), 'Matrix', makehgtform('yrotate', x/p.r));   % yuvarlanma
    set(G.govde(k), 'Matrix', makehgtform('yrotate', th));      % govde egimi
    % motor torku gostergesi: zemin uzerinde, torkla orantili cubuk
    L = U(k)/0.3*0.12;                             % 0.3 N m -> 12 cm
    set(G.tork(k), 'Vertices', kutu_kose([0 L] + x, G.y0(k) + [0.09 0.11], [0 0.006]));
    set(G.yazi(k), 'Position', [x, G.y0(k), 0.34], 'String', sprintf( ...
        '%s\n\\theta = %+5.2f°   x = %+5.1f cm\n\\tau = %+6.3f N m', ...
        G.ad{k}, rad2deg(th), 100*x, U(k)));
    addpoints(G.th_cizgi(k), t, rad2deg(th));
    addpoints(G.u_cizgi(k), t, U(k));
end
set(G.baslik, 'String', sprintf('t = %.2f s', t));
drawnow limitrate;
end

%% ---------------------------------------------------------------------------
function G = sahne_kur(gurultu_ac)
p = parametreler();
G.p = p; G.t_son = -inf;
G.ad = {'Kutup yerlestirme', 'LQR'};
G.y0 = [-0.18, 0.18];                              % iki robot yan yana (y ekseni)
renk = {[0 0.447 0.741], [0.850 0.325 0.098]};

f = findobj('Type', 'figure', 'Tag', 'canli_3b');
if isempty(f)
    f = figure('Tag', 'canli_3b', 'Name', 'Canli 3B simulasyon', 'Color', 'w', ...
               'Position', [60 60 1100 800]);
else
    f = f(1); clf(f); figure(f);
end
G.fig = f;
if gurultu_ac, durum = 'SENSOR GURULTULU'; else, durum = 'GURULTUSUZ'; end

%% 3B sahne
ax = axes(f, 'Position', [0.03 0.36 0.94 0.60]);
hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
xlim(ax, [-0.35 0.45]); ylim(ax, [-0.35 0.35]); zlim(ax, [0 0.40]);
view(ax, [-28 16]);
% zemin + izgara
patch(ax, 'XData', [-0.35 0.45 0.45 -0.35], 'YData', [-0.35 -0.35 0.35 0.35], ...
      'ZData', [0 0 0 0], 'FaceColor', [0.93 0.93 0.90], 'EdgeColor', 'none');
for xg = -0.3:0.1:0.4
    plot3(ax, [xg xg], [-0.35 0.35], [0 0]+1e-4, 'Color', [0.75 0.75 0.75]);
end
for yg = -0.3:0.1:0.3
    plot3(ax, [-0.35 0.45], [yg yg], [0 0]+1e-4, 'Color', [0.75 0.75 0.75]);
end
plot3(ax, [0 0], [-0.35 0.35], [0 0]+2e-4, 'k--', 'LineWidth', 1);   % baslangic cizgisi
text(ax, 0, -0.34, 0.005, 'x = 0', 'FontSize', 9);

for k = 1:2
    G.robot(k) = hgtransform(ax);                 % aks merkezi (x, y0, r)
    G.teker(k) = hgtransform(G.robot(k));          % tekerlekler (yuvarlanir)
    G.govde(k) = hgtransform(G.robot(k));          % govde (theta kadar egilir)
    for yt = [-0.075, 0.075]                       % iki tekerlek
        tekerlek_ciz(G.teker(k), p.r, yt, 0.02);
    end
    % aks
    [X, Y, Z] = cylinder(0.004, 12);
    surface(X, (Y*0) + (Z - 0.5)*0.15, Y, 'Parent', G.teker(k), ...
         'FaceColor', [0.6 0.6 0.6], 'EdgeColor', 'none');
    % govde: aks -> 2l boyunda kutu
    patch('Parent', G.govde(k), 'Vertices', kutu_kose([-0.02 0.02], [-0.06 0.06], [0 2*p.l]), ...
          'Faces', kutu_yuz(), 'FaceColor', renk{k}, 'EdgeColor', [0.2 0.2 0.2]);
    % agirlik merkezi (sari top)
    [X, Y, Z] = sphere(16); rr = 0.012;
    surface(rr*X + 0.025, rr*Y, rr*Z + p.l, 'Parent', G.govde(k), ...
         'FaceColor', 'y', 'EdgeColor', 'none');
    % motor torku gostergesi
    G.tork(k) = patch(ax, 'Vertices', kutu_kose([0 0], [0 0], [0 0]), 'Faces', kutu_yuz(), ...
                      'FaceColor', [0.85 0.1 0.2], 'EdgeColor', 'none');
    G.yazi(k) = text(ax, 0, G.y0(k), 0.34, '', 'HorizontalAlignment', 'center', ...
                     'FontSize', 10, 'Color', renk{k}, 'FontWeight', 'bold');
end
camlight(ax, 'headlight'); lighting(ax, 'gouraud'); material(ax, 'dull');
G.baslik = title(ax, '', 'FontSize', 13);
annotation(f, 'textbox', [0.03 0.93 0.94 0.05], 'String', ...
    ['Dengeleyici robot - canli simulasyon  |  ' durum ...
     '  |  kirmizi cubuk = motor torku'], ...
    'EdgeColor', 'none', 'FontSize', 13, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

%% Alt grafikler: canli aci ve tork
a1 = axes(f, 'Position', [0.07 0.19 0.88 0.13]); hold(a1, 'on'); grid(a1, 'on');
ylabel(a1, '\theta [deg]');
a2 = axes(f, 'Position', [0.07 0.04 0.88 0.13]); hold(a2, 'on'); grid(a2, 'on');
ylabel(a2, '\tau [N m]'); xlabel(a2, 'Zaman [s]');
for k = 1:2
    G.th_cizgi(k) = animatedline(a1, 'Color', renk{k}, 'LineWidth', 1.5);
    G.u_cizgi(k)  = animatedline(a2, 'Color', renk{k}, 'LineWidth', 1);
end
legend(a1, G.ad, 'Location', 'northeast');
end

function tekerlek_ciz(ebeveyn, R, yc, w)
% y ekseni boyunca duran tekerlek: lastik (silindir) + iki yan kapak + jant cizgisi
[X, Y, Z] = cylinder(R, 32);
surface(X, (Z - 0.5)*w + yc, Y, 'Parent', ebeveyn, 'FaceColor', [0.15 0.15 0.15], ...
     'EdgeColor', 'none');
a = linspace(0, 2*pi, 33);
for ys = yc + [-w/2, w/2]
    patch('Parent', ebeveyn, 'XData', R*cos(a), 'YData', ys + 0*a, 'ZData', R*sin(a), ...
          'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'none');
    % jant cizgisi: donmeyi gormek icin
    line([0 0], [ys ys] + sign(yc)*1e-3, [-R R]*0.9, 'Parent', ebeveyn, ...
         'Color', 'w', 'LineWidth', 2);
end
end

function V = kutu_kose(xa, ya, za)
[X, Y, Z] = ndgrid(xa, ya, za);
V = [X(:), Y(:), Z(:)];
end

function F = kutu_yuz()
% kutu_kose siralamasi (ndgrid: x en hizli degisir)
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
end
