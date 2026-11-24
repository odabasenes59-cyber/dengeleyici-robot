# İki Tekerlekli Dengeleyici Robot — Tasarım (Kontrol Sistem Tasarımı dersi)

Tarih: 2026-11-24

## Amaç ve neden
Kontrol Sistem Tasarımı dersi için masada kendini dengeleyen iki tekerlekli robot.
Asıl hedef **öğrenmek**: robotun nasıl modellendiği, denge (kararsız) noktasının
nasıl bulunduğu, o noktada nasıl doğrusallaştırıldığı ve kontrolcünün nasıl
tasarlandığı. Fiziksel robot sonra yapılabilir; önce model + simülasyon.

## Hedefler
1. Fizikten (Lagrange) hareket denklemlerini adım adım türetmek.
2. Denge noktalarını bulmak (θ=0 dik → kararsız, θ=π sarkık → kararlı) ve bunu
   özdeğerlerle göstermek.
3. θ=0 etrafında doğrusallaştırıp ẋ = Ax + Bu modelini elde etmek; kontrol
   edilebilirliği kontrol etmek.
4. Kontrolcüler: (a) sadece açıya PID → robot dik durur ama kayar (neden?),
   (b) pole placement, (c) LQR (tam durum geri besleme).
5. Simulink'te **doğrusal olmayan** robot modeli üzerinde kontrolcüleri denemek:
   başlangıç eğikliği, itme bozucusu, tork doyumu.

## Hedef dışı (şimdilik)
- Dönme (yaw), 3B hareket — sadece düzlemsel (pitch) model.
- Donanım, motor sürücü, firmware (faz 2).
- Kalman / tümleyici filtre (faz 2, donanıma geçince).

## Anti-hedef
- Anlamadan çalıştırılan kara kutu kod. Her script adımı derste anlatılabilir
  olmalı, yorumlar Türkçe ve denklemlere referanslı.

## Kısıtlar
- MATLAB bu Linux makinede yok; kullanıcının diğer PC'sinde var. Scriptleri ben
  yazıyorum, kullanıcı çalıştırıyor. Symbolic Toolbox olup olmadığı belli değil.
- Ben burada Python ile aynı hesabı yapıp sonuçları çapraz kontrol ediyorum.

## Yaklaşımlar
- A) Simulink'te blokları elle kurmak — en öğretici ama yavaş, uzaktan hata ayıklama zor.
- **B) MATLAB script + Simulink modelini otomatik kuran script — SEÇİLDİ.**
  Hem öğretici (adım adım script) hem tekrarlanabilir; Python çapraz kontrolü var.
- C) Sadece Python — ders MATLAB odaklıysa teslimde işe yaramaz.

## Model (benim kararlarım, düzeltilebilir)
- Tekerlekli ters sarkaç, düzlemsel. Durumlar: x (tekerlek konumu), ẋ, θ (gövde
  açısı, dik=0), θ̇. Giriş: u = toplam tekerlek torku τ [N·m].
- Örnek parametreler (hobi robotu boyutu, gerçek robota göre sonra güncellenir):
  gövde kütlesi M=1.0 kg, ağırlık merkezi yüksekliği l=0.10 m (aks üstü),
  gövde ataleti I=M·l²/3, tekerlek kütlesi m=0.03 kg (×2), yarıçap r=0.033 m,
  g=9.81, tork doyumu ±0.5 N·m (iki motor toplam).
- Motor elektrik modeli (gerilim→tork) faz 1'de yok; tork giriş. Sonra eklenebilir.

## Dosyalar (~/dengeleyici-robot/)
- `matlab/parametreler.m` — tüm sayılar tek yerde.
- `matlab/01_model_turetme.m` — Lagrange ile denklemler (Symbolic varsa sembolik,
  yoksa elle türetilmiş denklemler hazır), denge noktaları, Jacobian ile A,B,
  özdeğerler, kontrol edilebilirlik.
- `matlab/02_kontrolcu_tasarim.m` — PID (sadece θ), pole placement, LQR; doğrusal
  modelde adım/ilk koşul cevapları.
- `matlab/03_simulink_kur.m` — `dengeleyici_robot.slx` modelini `add_block` ile
  oluşturur: doğrusal olmayan robot (MATLAB Function bloğu), kontrolcü seçici,
  itme bozucusu, doyum, scope'lar.
- `python/kontrol.py` — aynı hesabın Python sürümü (çapraz kontrol, grafikler).
- `docs/` — bu doküman + adım adım anlatım notları (modelleme notu).

## Başarı ölçütü
- Simulink'te 10° eğik başlatılan robot LQR ile <2 s'de dik duruma gelir, x de
  sıfıra döner; itmeden sonra toparlanır. Sadece-θ PID'de kayma görülür ve nedeni
  açıklanabilir.
- MATLAB ve Python A, B, K sonuçları aynı çıkar.

## Builder'a bırakılanlar
- LQR Q/R ağırlıkları, pole placement kutup yerleri, PID kazançları (gerekçesiyle).
- Simulink blok yerleşimi.
