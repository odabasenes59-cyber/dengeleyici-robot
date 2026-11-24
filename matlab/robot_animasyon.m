function robot_animasyon(r, baslik, itme, hiz)
%ROBOT_ANIMASYON Simulasyon sonucunu (robot_sim ciktisi) robot olarak oynatir.
%   robot_animasyon(r)                      r = robot_sim(...)
%   robot_animasyon(r, 'LQR', [1 0.1 2])    itme aninda kirmizi ok gosterir
%   hiz: 1 = gercek zaman, 0.5 = yavas cekim
if nargin < 2, baslik = ''; end
if nargin < 3, itme = []; end
if nargin < 4, hiz = 1; end
p = parametreler();
R = p.r; L = 2*p.l;                 % govde boyu: agirlik merkezi ortada
fps = 30;
t = (r.t(1):hiz/fps:r.t(end)).';    % esit aralikli kareler
[tt, iu] = unique(r.t);            % degisken adimli cozucu ayni zamani tekrarlayabilir
s = interp1(tt, r.s(iu,:), t);
u = interp1(tt, r.u(iu), t);

f = figure('Name', ['Animasyon ' baslik], 'Color', 'w');
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'x [m]'); ylabel(ax, 'yukseklik [m]');
zemin = plot(ax, [-10 10], [0 0], 'k', 'LineWidth', 2);            %#ok<NASGU>
aci = linspace(0, 2*pi, 40);
tekerlek = patch(ax, R*cos(aci), R + R*sin(aci), [0.3 0.3 0.3]);
jant  = plot(ax, [0 0], [0 0], 'w', 'LineWidth', 2);              % donmeyi gostermek icin
govde = plot(ax, [0 0], [0 0], 'Color', [0 0.45 0.74], 'LineWidth', 8);
am    = plot(ax, 0, 0, 'ko', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
etk_g = text(ax, 0, 0, '  \leftarrow govde', 'FontSize', 9);
etk_t = text(ax, 0, 0, '  \leftarrow tekerlek', 'FontSize', 9);
etk_a = text(ax, 0, 0, '  \leftarrow agirlik merkezi', 'FontSize', 9);
itme_ok = quiver(ax, 0, 0, 0, 0, 0, 'r', 'LineWidth', 3, 'MaxHeadSize', 2, 'Visible', 'off');
bilgi = title(ax, '');

for k = 1:numel(t)
    if ~isvalid(f), return; end
    x = s(k,1); th = s(k,3);
    phi = x/R;                                   % tekerlek donme acisi
    ust = [x + L*sin(th), R + L*cos(th)];        % govde ucu
    agm = [x + p.l*sin(th), R + p.l*cos(th)];    % agirlik merkezi
    set(tekerlek, 'XData', x + R*cos(aci));
    set(jant,  'XData', [x, x + R*sin(phi)], 'YData', [R, R + R*cos(phi)]);
    set(govde, 'XData', [x, ust(1)], 'YData', [R, ust(2)]);
    set(am, 'XData', agm(1), 'YData', agm(2));
    set(etk_g, 'Position', [ust(1), ust(2)]);
    set(etk_t, 'Position', [x + R, R/2]);
    set(etk_a, 'Position', [agm(1), agm(2)]);
    itme_var = ~isempty(itme) && itme(3) ~= 0 && t(k) >= itme(1) && t(k) < itme(1) + max(itme(2), 0.3);
    if itme_var
        set(itme_ok, 'XData', agm(1) - 0.12, 'YData', agm(2), 'UData', 0.1, 'VData', 0, 'Visible', 'on');
    else
        set(itme_ok, 'Visible', 'off');
    end
    xlim(ax, x + [-0.35 0.35]); ylim(ax, [-0.02 0.32]);
    set(bilgi, 'String', sprintf('%s   t = %.2f s   \\theta = %+.1f°   x = %+.1f cm   \\tau = %+.3f N·m', ...
        baslik, t(k), rad2deg(th), 100*x, u(k)));
    drawnow;
    pause(1/fps);
end
if r.dustu
    text(ax, x, 0.25, 'DUSTU!', 'Color', 'r', 'FontSize', 20, 'FontWeight', 'bold', ...
         'HorizontalAlignment', 'center');
end
end
