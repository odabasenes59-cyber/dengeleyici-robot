# Gürültü karşılaştırması: Kutup yerleştirme vs LQR

`adim5_gurultu_karsilastirma.m` çalışınca bu klasöre PNG grafikler ve `tablo_10_derece.csv` yazılır.

## Senaryo
- Robot **10° öne eğik** başlıyor, 8 s simüle ediliyor (doğrusal olmayan model, tork sınırı ±0.5 N·m).
- **Gürültülü** durum: kontrolcü gerçek durumu değil, sensör ölçümünü görüyor: `τ = −K·(s + n)`.
  Robotun kendisi gürültüsüz; kontrolcü yanlış gördüğü için yanlış tork veriyor.
- Sensör gürültüsü (200 Hz örnekleme, standart sapma):

| Durum | Sensör | σ |
|---|---|---|
| θ (açı) | IMU ivmeölçer | 0.5° |
| θ̇ (açısal hız) | IMU jiroskop | 0.5 °/s |
| x (konum) | tekerlek enkoderi | 0.1 mm |
| ẋ (hız) | enkoderin türevi | 0.01 m/s |

- İki kontrolcü **aynı gürültü dizisini** görüyor (aynı tohum), böylece karşılaştırma adil.
- Kazançlar: PP `K = [-0.066 -0.071 -0.447 -0.033]`, LQR `K = [-0.316 -0.356 -1.595 -0.160]`.
  **LQR'nin açı kazancı ~3.6 kat büyük.**

## Grafikler
| Dosya | Ne gösteriyor |
|---|---|
| `01_genel_bakis.png` | Açı, konum ve tork; 4 eğri (koyu = gürültüsüz, açık = gürültülü) |
| `02_yakin_plan.png` | t ≥ 3 s yakın plan: robot toparlandıktan sonra gürültünün açıya ve torka etkisi (eksenler aynı ölçekte) |
| `03_gercek_vs_olculen.png` | Sensörün gördüğü açı (gri) ve robotun gerçek açısı. Robot, ölçümden çok daha sakin. |
| `04_rms_ozet.png` | RMS açı titremesi ve RMS tork titremesi, çubuk grafik |
| `05_itme.png` | Dik dururken t = 1 s'de 2 N itme (0.1 s) |

## Python referans sonuçları (MATLAB'dakiler çok yakın çıkmalı)
Gürültü rastgele olduğu için MATLAB sayıları birebir aynı olmaz, mertebeleri aynı olur.

| Kontrolcü | Gürültü | Oturma [s] (±1°) | Aşım [%] | max x [cm] | RMS θ [°] (t≥3 s) | RMS tork [mN·m] (t≥3 s) | max tork [N·m] |
|---|---|---|---|---|---|---|---|
| Kutup yerleştirme | yok | 0.79 | 36.4 | 7.50 | 0.011 | 0.05 | 0.078 |
| Kutup yerleştirme | var | 0.84 | 33.1 | 7.77 | **0.211** | **4.1** | 0.079 |
| LQR | yok | 0.71 | 16.0 | 5.92 | 0.032 | 0.14 | 0.278 |
| LQR | var | 0.74 | 15.2 | 6.17 | **0.121** | **13.2** | 0.284 |

İtme (2 N, 0.1 s): PP en fazla 4.2°, LQR 2.8° eğiliyor; ikisi de düşmüyor. Gürültüyle bu değerler 4.4° ve 2.9° oluyor.

## Ne anlama geliyor?
1. **Gürültü toparlanmayı neredeyse değiştirmiyor.** Oturma süresi ve aşım hemen hemen aynı kalıyor. 10° hata, 0.5° gürültünün yanında büyük; robot bu aşamada gürültüyü "fark etmiyor".
2. **Gürültünün asıl etkisi, robot dik durduktan sonra çıkıyor.** Açı sıfır yerine ±0.1–0.2° civarında titriyor, tork ise sürekli titreşiyor.
3. **Ödünleşim:** LQR'nin kazancı büyük olduğu için gürültüyü torka **~3 kat fazla** taşıyor (13.2'ye karşı 4.1 mN·m). Buna karşılık açıyı daha sıkı tuttuğu için açı titremesi **~%40 daha az** (0.12°'ye karşı 0.21°). PP'de motor sakin ama robot daha çok sallanıyor.
   - Teorik sebep: `τ = −K·s − K·n`. Torktaki gürültü payı doğrudan `K·n`, yani kazançla orantılı.
   - Torktaki gürültünün çoğu θ ölçümünden geliyor (`K₃·σθ`: LQR'de 13.9, PP'de 3.9 mN·m).
4. **Gerçek robot için yorum:** Titreyen tork, motorda ısınma, ses ve dişli aşınması demek. Bu yüzden bir sonraki adım **filtre** (ölçümü yumuşatmak). Ama filtre gecikme ekler ve dengeleyici robot gecikmeye hassastır; bu ödünleşim ayrıca incelenecek.
5. LQR'de R büyütülürse kazanç düşer, tork sakinleşir ama açı daha çok sallanır. Yani Q/R seçimi, "hızlı ve sıkı mı, sakin mi" sorusuna karşılık geliyor.
