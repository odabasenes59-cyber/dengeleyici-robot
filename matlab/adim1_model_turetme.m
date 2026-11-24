%% ADIM 1 — Model turetme, denge noktalari, dogrusallastirma
% Bu script'i bolum bolum calistir: Editor'de "Run Section" (Ctrl+Enter)
% her %% bolumunu ayri calistirir, sonuclari Command Window'da gorursun.
clear; clc;
p = parametreler();
disp(p)

%% 1) Lagrange ile hareket denklemleri (sembolik)
[A, B, b] = model_turet(p, true, 0);
disp('--- Kinetik enerji T ---');            disp(b.T)
disp('--- Potansiyel enerji V ---');         disp(b.V)
disp('--- Euler-Lagrange denklemleri (= 0) ---');
disp(b.EL)
disp('--- Kutle matrisi (ivmelerin katsayilari) ---');
disp(b.Mk)

%% 2) Denge noktalari: hizlar = 0, tork = 0 iken ivme = 0 olan acilar
thdd0 = subs(b.f(4), [b.semboller.xd, b.semboller.thd, b.semboller.tau], [0 0 0]);
disp('--- Hizlar ve tork sifirken govde acisal ivmesi ---');
disp(simplify(thdd0))
cozum = solve(thdd0 == 0, b.semboller.th, 'ReturnConditions', true);
fprintf('Denge acilari: th = %s,  kosul: %s\n', char(cozum.th), char(cozum.conditions));
disp('=> th = 0 (dik) ve th = pi (sarkik) iki denge noktasi.');

%% 3) Dik denge (th = 0) etrafinda dogrusallastirma: sdot = A s + B tau
disp('--- A (sembolik) ---'); disp(b.A_sym)
disp('--- B (sembolik) ---'); disp(b.B_sym)
disp('--- A (sayisal) ---');  disp(A)
disp('--- B (sayisal) ---');  disp(B)

%% 4) Kararlilik: ozdegerler
e_dik = eig(A);
[A_pi, ~] = model_turet(p, true, pi);
e_sarkik = eig(A_pi);
disp('Dik (th=0) ozdegerleri:');     disp(e_dik.')
disp('Sarkik (th=pi) ozdegerleri:'); disp(e_sarkik.')
fprintf('Dik durumda pozitif ozdeger %.2f 1/s -> KARARSIZ (dusme zaman sabiti %.0f ms)\n', ...
        max(real(e_dik)), 1000/max(real(e_dik)));
disp('Sarkik durumda ozdegerler sanal eksende -> MARJINAL kararli (surtunmesiz sonsuz salinim; gercekte surtunme kokleri sola kaydirir)');

%% 5) Kontrol edilebilirlik
Co = ctrb(A, B);
fprintf('rank(ctrb) = %d (4 olmali) -> tek torkla tum durumlar kontrol edilebilir\n', rank(Co));

%% 6) Kontrol: elle turetilmis sonuc ayni mi?
[A2, B2] = model_turet(p, false, 0);
fprintf('Sembolik - elle fark: %.2e\n', max(abs([A(:)-A2(:); B(:)-B2(:)])));
save('model.mat', 'p', 'A', 'B');
disp('model.mat kaydedildi. Siradaki: adim2_kontrolcu_tasarim');
