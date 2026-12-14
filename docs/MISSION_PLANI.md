# Mission Planı: "This Time, I Will Wait" (Düz Yürüme, 5 Karşılaşma Analizi ve Selektörlü Yol Verme)

Bu belge, projede var olan altyapı ile yeni eklenen **Mission** (Görev) sekmesini ve davranış akışını özetler.

---

## 1. Önceden Var Olanlar vs. Yeni Eklenenler

| Özellik | Önceden Var Mıydı? | Yeni Durum (Mission Güncellemesi) |
|---|---|---|
| Düz yürüme & koridor döngüsü | Kısmen (`Route` sekmesinde koridor döngüsü vardı) | Tek tuşla **Düz Yürü Başlat** (belirlenen mesafe kadar düz gider) ve **Koridor** modu |
| Yüz tanıma & otomatik kayıt | Evet (`YuNet + SFace`, max 5 kişi `Person-1..5`) | Korundu; karşılaşma duruşu otomatik kayıt tamamlanırken ek süre (`enroll_wait_s`) bekler |
| Yaklaşınca durma | Evet (`1.5 m`, `MIN_STOP_S = 1.0 s`) | Korundu ve parametreleri arayüzden düzenlenebilir |
| Puanlama (`+1 / 0`) | Hayır (`100 / 50 / 0` ve `MIN_ENCOUNTERS = 2` idi) | İki sonuç: **+1** (yol verdi: robotu önce geçirdi) veya **0** (yol vermedi: kendisi önce geçti). Kararsız (+0.5) sınıfı 14 Aralık'ta kaldırıldı (bkz. bölüm 8) |
| 5 karşılaşma analizi | Hayır (2 karşılaşmada sınıflandırıyordu) | Varsayılan **`min_encounters = 5`**; son 5 karşılaşmada en az %60'ında (5'te 3) yol verdiyse **İyi İnsan**, değilse **Kötü İnsan**; 5 dolmadıysa **Yeni** |
| Kötü / İyi insan tepkisi | Kısmen (yalnız OLED `I GO` / `YOU GO`) | **Kötü İnsan:** yol vermeyip **kırmızı selektör** atarak geçer · **İyi İnsan:** durup **mavi selektör** yakarak yol verir |
| LED selektör kontrolü | Hayır (`car-interface` kapalı olduğu için LED yoktu) | Doğrudan `led_driver_node/led_pattern` yayını + arayüzde canlı 5 LED önizleme |
| Ayrı `Mission` sekmesi & Test Lab | Hayır | Ayrı **Mission** sekmesi, canlı düzenlenebilir ayarlar (`/mission/config`) ve adım adım **Test Paneli** |

---

## 2. Görev Akışı

1. **Düz Yürüme:** Robot başlangıç noktasından odometriyle ileri doğru (`walk_distance_m`, varsayılan `1.5 m`, `walk_speed` = `0.30`) düz yürür. İstenirse `walk_loop` ile koridor (ileri-geri) döngüsü seçilebilir.
2. **İnsan Algılama ve Otomatik Kayıt:** Kamera yol bandında (`%20–%80`) ve `engage_m` (`1.5 m`) içinde yüz gördüğünde robot durur (`WAIT`).
   - Yüz galeride kayıtlıysa tanınır (`Person-N` veya verilen kod).
   - Kayıtlı değilse ve otomatik kayıt açıksa (`auto_enroll = true`), yüz kaliteli karelerle otomatik olarak `Person-N` olarak kaydedilir.
3. **Analiz Durumu (`< 5` Karşılaşma, Yeni kişi):**
   - Robot gözlem penceresinde insanın hareketini izler:
     - **+1 (Yol verdi):** `wait_detect_s` (3 s) boyunca durup bekledi, kenara çekildi veya geri çekildi.
     - **0 (Yol vermedi):** Robotun önünden geçti, robot kalkarken yürüdü ya da güvenlik mesafesine girdi.
     - Ara sınıf yoktur; kişi görüntüden kararsız biçimde çıkarsa karşılaşma puanlanmaz (ayrıntı: bölüm 8).
4. **5 Karşılaşma Sonrası Sınıflandırma:**
   - Son `window` (5) karşılaşmada en az `min_encounters` (5) veri birikince yol verme oranı hesaplanır:
     - Oran $\ge$ `good_min` (`0.60`, yani 5'te en az 3 kez yol verdi) $\rightarrow$ **İyi İnsan (`good`)**
     - Altı (5'te 0–2) $\rightarrow$ **Kötü İnsan (`bad`)**. Üçüncü bir sınıf yoktur.
5. **Etiketli Karşılaşmada Robot Tepkisi:**
   - **Kötü İnsan (`bad`):** Kısa duruş (`bad_stop_s`, varsayılan `0.5 s`) sonrası **kırmızı ışık selektörü** (`red_flash_hz = 5 Hz`) açar, OLED'de `I GO` gösterir ve yol vermeden ilerler. *(Ön ToF `< safety_m = 0.15 m` çarpma önleme kilidi her zaman aktiftir.)*
   - **İyi İnsan (`good`):** Tam duruş (`min_stop_s = 1.0 s`) sonrası **mavi ışık selektörü** (`blue_flash_hz = 3 Hz`) açar, OLED'de `YOU GO` gösterir ve kişi geçene kadar bekler (`good_yield_wait_s`). Kişi hiç hareket etmeyip beklerse (`good_pass_if_waits = true`), süre dolunca robot geçer.

---

## 3. Düzenlenebilir Ayarlar (`Mission` Sekmesi → Ayarlar)

Tüm parametreler çalışma anında `/mission/config` üzerinden düzenlenip robotta `/data/hri/mission_config.json` dosyasına kalıcı olarak kaydedilir:
- **Hareket:** `walk_distance_m`, `walk_speed`, `walk_loop`, `encounter_speed`, `safety_m`
- **Algılama & Duruş:** `engage_m`, `min_stop_s`, `id_wait_s`, `enroll_wait_s`, `auto_enroll`, `cooldown_s`
- **Yol Verdi mi?:** `wait_detect_s`, `observe_max_s`, `approach_m`, `still_m`
- **Analiz Eşikleri:** `min_encounters`, `window`, `good_min` (yol verme oranı), `update_score_after_label`
- Kaldırılan ayarlar (`score_yield`, `score_hesitate`, `score_no_yield`, `hesitate_min_s`, `close_m`, `bad_max`) eski kayıtlı ayar dosyasında ya da eski sayfadan gelirse sessizce yok sayılır.
- **Tepki & Selektör:** `good_yield_wait_s`, `good_pass_if_waits`, `bad_stop_s`, `led_enabled`, `red_flash_hz`, `blue_flash_hz`

---

## 4. Adım Adım Test Kontrol Listesi (`Test Paneli`)

1. **LED Selektör Testi (Hareketsiz):** `Kırmızı Selektör (3s)` ve `Mavi Selektör (3s)` butonlarıyla hem fiziksel LED'ler (`led_driver_node/led_pattern`) hem arayüz LED önizlemesi test edilir.
2. **OLED Ekran Testi (Hareketsiz):** `WAIT`, `YOU GO (İyi)`, `I GO (Kötü)` butonlarıyla robotun ön küçük ekranı kontrol edilir.
3. **Yüz Tanıma & Otomatik Kayıt:** Kamera karşısında durulup `Person-N` otomatik kaydı veya kod girerek elle kayıt doğrulanır.
4. **Simülasyon Testi (Hareketsiz):** Seçilen kişi üzerinde `+1` (yol verdi), `0` (yol vermedi) tekil karşılaşma veya `5× İyi İnsan + Mavi Selektör` / `5× Kötü İnsan + Kırmızı Selektör` senaryoları robot hareket etmeden test edilir.
5. **Düz Yürüme Testi (Hareketli — Robot Yerde):** Önce `0.5 m Düz (HRI Kapalı)` ile düz yürüme, sonra `1.0 m Düz (Görev Açık)` ve tam `Düz Yürü Başlat` akışı denenir.

---

## 5. Etik ve Güvenlik Notu

- **Etik:** Otomatik yüz kaydı (`auto_enroll`) yalnızca 128 boyutlu yüz vektörü ve anonim kod (`Person-1..5`) saklar, fotoğraf kaydetmez; **Mission** sekmesinden tek tıkla kapatılabilir veya kişi silinebilir.
- **Güvenlik:** Üstteki kırmızı **STOP** / `Space` tuşu, sayfa bağlantısı kesildiğinde otomatik durma ve ön ToF `< safety_m` çarpma kilidi tüm görev ve test modlarında her zaman aktiftir.

---

## 6. 2026-12-13 güncellemesi: Canlı akış, bildirimler, operatör modu, hareket anlama testi

### 6.1 Canlı Görev Akışı (7 adım)
Mission sekmesinin üst kartı her karşılaşmayı adım adım gösterir; her adımın yanında karşılaşma başından beri geçen süre yazar:
1. **İnsan tespit edildi** (ilk mesafe) → 2. **Robot durdu** → 3. **Kimlik** (kayıtlı / yeni kaydedildi / tanınamadı; kayıt sürüyorsa "3/5 örnek") →
4. **Analiz: İyi / Kötü** (son 5 karşılaşma: kaçında yol verdi, puan kutuları; 5 dolmadıysa Yeni) → 5. **Karar** (İyi: mavi selektör + yol ver · Kötü: kırmızı selektör + geç · Yeni: gözle → +1 yol verdi / 0 yol vermedi) →
6. **Robot yola devam ediyor** → 7. **Sonuç kaydı** (son 5'te kaç kez yol verdi ve etiket).
Karşılaşma bitince son karşılaşma, yenisi başlayana kadar ekranda tamamlanmış olarak kalır. Üstteki renkli bant robotun o an ne yaptığını tek cümleyle söyler.

### 6.2 Bildirimler
Sunucu (`encounter.py`) her aşamada bir bildirim üretir: `detect` ("Yeni insan tespit edildi — robot DURUYOR"), `identify`, `analyze`, `decide`, `result`, `continue` ("Robot: Tamam, yola devam ediyorum"), `done`, `pause`, `cancel`. Bildirimler `/status` içindeki `hri.events` (son 15) ve `hri.ev_seq` ile gelir; sayfa yeni olanları köşede açılır bildirim olarak gösterir (tespitte telefon titrer) ve **Bildirimler** kartında listeler. Açılır bildirimler kapatılabilir (tarayıcıda hatırlanır).

### 6.3 Görev biçimi: Otonom Gidiş / Operatör Sürüşü
- **Otonom Gidiş:** önceki gibi (Düz Yürü / Koridor).
- **Operatör Sürüşü:** "Operatör Modunu Başlat" kamerayı tam ekran açar. Robotu operatör sürer (W A S D / oklar / ekrandaki yön tuşları, Boşluk = STOP). Karşılaşma motoru (`operator_mode.py`, 10 Hz) aynı kurallarla çalışır ama tekerlekleri sürmez; kararını büyük komut olarak yazar: **İLERLE**, **DUR**, **YAVAŞ İLERLE**, ayrıca "İYİ İNSAN · Mavi selektör yak (B)" / "KÖTÜ İNSAN · Kırmızı selektör at (R)". Selektörleri operatör yakar (R / B, L = kapat); motor bu modda LED'i kendisi yakmaz. Altta 7 adım şeridi, sağ üstte bildirimler görünür.
- **DUR'da ileri kilidi** (varsayılan açık): DUR komutunda sunucu ileri sürüşü reddeder (geri gitmeye izin var), YAVAŞ komutunda hızı `encounter_speed` ile sınırlar. Böylece robot kişiye doğru kayıp gözlemi bozmaz.
- Otonom görev başlarsa ya da sayfa cevap vermezse operatör modu kendiliğinden kapanır. Esc / tam ekrandan çıkmak modu kapatır.
- Uç noktalar: `POST /mission/operator {"on": true|false, "lock_forward": bool}`, `POST /mission/operator_lock {"lock_forward": bool}`; durum `/status` → `operator`.

### 6.4 Hareket Anlama Testi (`motion_probe.py`)
Robot durur; kişi 1.5–2 m önde durur. Beklenen hareket seçilir (**İlerliyor**, **Durup İlerliyor**, **Duruyor**), 3 s geri sayım, sonra 4/6/8 s kayıt. Ekran kişiye ne yapacağını söyler ("ŞİMDİ: robota doğru yürü"), canlı mesafe, hız ve "şu an algılanan" (YAKLAŞIYOR / DURUYOR / UZAKLAŞIYOR) gösterir, mesafe grafiği çizer. Sonuçta iki cevap verilir, ikisi de beklenenle karşılaştırılır (✓/✗) ve deneme geçmişinde doğruluk sayılır:
- **Hareket analizi:** kaydın tamamı ("durdu 1.3 s → yaklaştı 1.24 m").
- **Görev kararı:** kayıt, gerçek `EncounterManager` ile 20 Hz'de yeniden oynatılır: **YOL VERDİ (+1)** (Duruyor, Uzaklaşıyor için beklenen) ya da **YOL VERMEDİ (0)** (İlerliyor, Durup İlerliyor için beklenen), ve kararın kaçıncı saniyede verildiği.
Uç nokta: `POST /mission/probe {"action": "start", "expected": "approach|stop_go|stop", "duration": 6}`, `{"action": "cancel"}`, `{"action": "reset"}`; durum `/status` → `probe`.

**Bulgu (sentetik testte, 2026-12-13):** Hareket analizi 60/60 doğru. Görev kuralı ise "durup ilerleme"yi ancak duraksama `hesitate_min_s` (0.7 s) ile `wait_detect_s` (1.5 s) arasındaysa +0.5 sayıyor; kişi 1.5 s'den uzun durursa görev erkenden "yol verdi (+1)" der ve robot geçer, kişinin sonradan yürümesi puanı değiştirmez (20 denemenin 16'sında böyle oldu). Gerçek kişilerle test edip gerekirse `wait_detect_s` uzatılmalı. Görev mantığı değiştirilmedi. *(14 Aralık: +0.5 kaldırıldı; bu bulgu artık geçerli değil, bkz. bölüm 8.)*

### 6.5 Canlı Akış ve Bildirim Testi (hareketsiz)
Test Paneli → 1. grup: "Yeni Kişi (Gözlem +1)", "İyi İnsan (Mavi)", "Kötü İnsan (Kırmızı)". Sahte bir karşılaşma ~8 s içinde tüm adımlardan ve bildirimlerden geçer; tekerlekler dönmez, puan kaydedilmez, LED kısa süre yanar. Uç nokta: `POST /mission/walkthrough {"kind": "new|good|bad"}`.

## 7. Güncelleme 2026-12-13 (2): Yaklaşma/uzaklaşma algısı ve süreler

**Sorun:** Yüz kutusu 320x240'ta, saniyede ~4 kez bulunuyor. 2 m'de yüz ~14 piksel olduğu için 1 piksel oynama ~0.18 m demek. Eski hız ölçümü bu gürültüyü "yaklaşıyor/uzaklaşıyor" diye okuyordu.

**Yeni ölçüm (`server/motion_est.py`, görev ve test aynısını kullanır):**
- Mesafe, kutunun hem yüksekliğinden hem genişliğinden hesaplanır (h/w oranı çalışırken öğrenilir; kenardan kesik kutuda sağlam taraf kullanılır).
- Hız, son ~1.2 s'nin tüm ölçümlerine Theil-Sen eğimi uydurularak bulunur; tek tük hatalı kutudan etkilenmez.
- Eşikler mesafeyle büyür (gürültü ~d²). 1 m altında ve yüzle uyuşuyorsa ön ToF kullanılır.
- Canlı etiket ancak 0.35 s doğrulanınca değişir, belirsizlikte kısa süre sonra bırakılır. Yüz görünüp yol bandı dışındaysa "YOLDA DEĞİL" yazar.

**Görev kuralı:**
- Yaklaşma için hem birikmiş mesafe farkı hem sağlam eğim "yaklaşıyor" demeli (ya da fark iki katı eşiği aşmalı).
- Referans mesafe robotun durduğu andan alınır; kimlik tanınırken düz yürüyen kişi hemen "yol vermedi" sayılır. *(14 Aralık: duraksama artık ayrı sınıf değil, bkz. bölüm 8.)*
- **Yeniden kontrol:** "Yol verdi" deyip robot kalkarken kişi yürümeye başlarsa robot yeniden DURUR, kişiyi geçirir; sonuç 14 Aralık'tan beri 0 (yol vermedi) olur (önce +0.5 idi). Robotun kendi yolu hesaptan düşülür. İyi insana mavi selektörle beklendikten sonra da geçerlidir.

**Varsayılanlar (robotta da kayıtlı ayara yazıldı):** Başlama mesafesi 0.5 → 2.0 m (üst sınır 3.0), En az durma 1.0 → 1.5 s, Bekleme tespiti 1.5 → 3.0 s (üst sınır 6.0), Maks. gözlem 4 → 6 s (üst sınır 12), İyi insana bekleme 3 → 5 s, karşılaşma üst süresi 20 → 30 s.

**Hareket Anlama Testi:** "Uzaklaşıyor" seçeneği ve 10 s kayıt eklendi. Görev kararı artık yeniden kontrolü de çalıştırır.

**Sentetik test (60'ar deneme, gürültülü 4 Hz yüz kutusu, eski → yeni):** hareket analizi İlerliyor 43→56, Durup İlerliyor 38→58, Duruyor 45→58, Uzaklaşıyor 60→60; görev kararı 44→60, 15→58, 50→60, 60→60; canlı etiket (kararlı kısımlarda) %35→%89. Uçtan uca `gate()` senaryoları (20'şer): duran +1 19/20, durmadan yürüyen 0 20/20, durup yürüyen +0.5 20/20, robot kalkarken yürüyen yeniden durma 18/20, iyi insan için yeniden durma 19/20, duran kişide yanlış yeniden durma 0/40.

## 8. Güncelleme 2026-12-14: Kararsız sınıfı kaldırıldı — yalnızca "yol verdi / yol vermedi"

**Neden:** Üç sınıf (+1 / +0.5 / 0) birbirine yakın durumları ayırmaya çalışıyordu; gürültülü yüz ölçümünde "durup ilerledi" ile "bekledi" arası sık karışıyor, karşılaşmaların büyük kısmı +0.5'e düşüyordu. Soru artık tek: **kim önce geçti?**

**Bir karşılaşmanın sonucu (`server/encounter.py`):**

| Kişi ne yaptı | Sonuç |
|---|---|
| `wait_detect_s` (3 s) boyunca durup bekledi (önce yürüyüp sonra durduysa da) | **+1 yol verdi** |
| Kenara çekildi / geri çekildi | **+1 yol verdi** |
| Robotun önünden geçti, robota doğru yürümeye devam etti | **0 yol vermedi** |
| Robot "yol verdi" deyip kalkarken yürüdü | **0 yol vermedi** (robot yine durur ve geçirir) |
| Güvenlik mesafesine girdi | **0 yol vermedi** |
| Görüntüden belirsiz çıktı (ne geçtiği ne çekildiği görüldü) | puanlanmaz |

- Robot karar verene kadar **bekler**: kişi yürümeye başlarsa robot yine durur ve onu geçirir, ama bu ilk izlenim kesin değildir; kişi sonra `wait_detect_s` boyunca durursa karar "yol verdi"ye döner. Kesin olan yalnızca kişinin gerçekten geçmesi, robota iyice yaklaşması ya da güvenlik sınırıdır.
- Mesafe artık kameranın görüş açısı (120°) hesaba katılarak robotun gittiği yön boyunca ölçülür; yanından geçen kişi "durdu" sanılmaz. Her yüz ölçümü kendi zamanıyla bir kez sayılır; ToF serisi yalnızca yeterince uzun sürdüyse kullanılır.
- Hızlı yürüyüşçü için iki ek kanıt: ilk ve son ölçümlerin medyanı arasında iki eşik kadar yaklaşma, ya da art arda hep yaklaşan ölçümler.

**Etiket:** son 5 karşılaşmada en az 3 kez yol verdiyse **İyi**, değilse **Kötü**; 5 dolmadıysa **Yeni (veri az)**. Eski kayıtlardaki 0.5 puanlar okunurken **0** sayılır (o kişi önce geçmişti). Kayıt dosyası değiştirilmedi.

**Ayarlar:** `score_yield`, `score_hesitate`, `score_no_yield`, `hesitate_min_s`, `close_m`, `bad_max` kaldırıldı. Kalanlar "Yol Verdi mi?" grubunda: `wait_detect_s`, `observe_max_s`, `approach_m`, `still_m`; analizde `good_min` artık yol verme oranıdır.

**Arayüz:** "+0.5 Kararsız" ve "5× Kararsız" test düğmeleri kaldırıldı; puan kutusuna dokunma sırası +1 → 0 → sil. Hareket Anlama Testi'nde "Görev kararı" YOL VERDİ (+1) / YOL VERMEDİ (0) / KARAR YOK yazar ve kaydı gerçek karşılaşma motoruyla yeniden oynatır.

**Ölçüm (`tools/test_yield_decision.py`: 20 Hz `gate()`, 4 Hz gürültülü yüz kutusu, kaçırılan yüz, 110° görüş, ToF konisi, robot hareketi; 20 senaryo × tohum):**

| | Eski (+1 / +0.5 / 0) | Yeni (+1 / 0) |
|---|---|---|
| Normal algılama, 800 karşılaşma | %75.5 doğru, 42 yanlış, 148 kez +0.5, 6 puansız | **800/800 doğru** |
| Normal algılama, 2000 karşılaşma (100 tohum) | — | **2000/2000 doğru** |
| Yüzlerin %25'i kaçırılınca, 800 | %68.0 doğru, 52 yanlış, 178 kez +0.5, 26 puansız | **792 doğru, 2 yanlış, 6 puansız** |
| Karşılaşma süresi (yol verdi) | medyan 9.6 s, p90 12.4 s | medyan 9.6 s, p90 9.8 s |
| Karşılaşma süresi (yol vermedi) | p90 9.5 s | p90 8.0 s |

Birim testleri: `tools/test_yield_rules.py` (37 kontrol: puan okuma, etiket, eski kayıt, kaldırılan ayarlar, simülasyonun +0.5'i reddetmesi, olay metinlerinde kararsızlık kelimesi olmaması, Hareket Anlama Testi'nin yeniden oynatması).

**Gerçek robotta denenmesi gereken:** görev durdurulmuşken Hareket Anlama Testi ile dört hareket (İlerliyor, Durup İlerliyor, Duruyor, Uzaklaşıyor) birkaç kez; beklenen: Duruyor ve Uzaklaşıyor → YOL VERDİ (+1), diğer ikisi → YOL VERMEDİ (0).

## 9. Güncelleme 2026-12-14 (2): Yaklaşan kişiye "yol verdi" deme hatası — yüz büyümesi (looming)

**Sorun (robottaki kayıtlarda görüldü):** Yüzünü robota yaklaştıran kişi "yol verdi (+1)" sayılıyordu. Kayıtlarda ilk mesafe hep `0.10 m`, sonuç "yielded" ya da "stepped aside" idi.

**Nedenleri:**
1. Mesafe formülü `d = 0.137 / s − 0.40` (s: yüz kutusunun resim yüksekliğine oranı), yüz resmin %27'sini geçince 0'a iniyor ve `0.10 m`'de kilitleniyordu (gerçekte ~35–40 cm). Daha da yaklaşan yüz "aynı mesafede duruyor" görünüyordu; 3 s sonra "yol verdi" deniyordu.
2. Eşikler sabit metreydi (`approach_m = 0.20 m`): yakında öne eğilmek bunun çok altında kalıyor.
3. 6 s içinde yaklaşma görülmezse otomatik "yol verdi" deniyordu.
4. Yüz kameraya çok yaklaşıp kaybolunca, kutu ortadan kaymışsa "kenara çekildi (+1)" deniyordu.
5. ToF yokken uzaklaşma ölçülmüyordu (eksik ToF "0 m yaklaştı" sayılıyordu).

**Yeni kural (`server/encounter.py`, `server/motion_est.py`):**
- **Yüz büyümesi kesin kanıttır.** Robot durduktan sonra yüz, o andan beri görülen en küçük halinden (3 kutunun ortancası) belirgin biçimde büyürse kişi yaklaşmıştır: **0 yol vermedi, kesin** (sonra durup beklemek değiştirmez). Eşik: en az %18 büyüme; uzakta kutu gürültüsüne göre, ayrıca bu yüzde ölçülen titremeye göre daha büyük (en çok %42). Büyüme en az 3 ardışık kutuda ve 0.5 s sürmeli. Ölçü kalibrasyondan, yüz boyundan ve mesafeden bağımsızdır: 2 m'de 30 cm'lik adım da, 40 cm'de 7 cm'lik eğilme de aynı oranla görülür.
- **Tepki payı:** yalnızca robot durduğunda **1 m'den uzakta** ve **zaten yürüyerek gelen** kişiye 1.5 s verilir (durmadan önceki yüzler ya da duruştan sonraki ilk 1 s'de büyüyen yüz). Yüzü aniden beliren ya da 1 m'den yakın kişiye pay yoktur.
- **Robotun kendi hareketi** (duruş sırasında kayma, geçerken ilerleme) odometriyle hesaptan çıkarılır.
- **"Yol verdi" için yüz sabit olmalı:** son kutular durulan yerdekinden büyükse karar verilmez; karar sonrası robot **1 s daha bekleyip doğrular** (bu sırada büyüme başlarsa karar iptal). 6 s kuralı da yüz sabitse uygulanır.
- **Açıkça geri çekilme** (yüz eşik kadar küçüldü ve mesafe arttı): 3 s beklemeden, 1 s doğrulamayla "geri çekildi: yol verdi (+1)".
- **Kaybolma:** büyüyerek kaybolan yüz (son kutu tek başına bile eşiği aşıyorsa) "geçti: 0". "Kenara çekildi" için yüzün son 1 s'de gerçekten yana kayması gerekir.
- **Robot geçerken:** yüz büyümesi (robotun ilerlemesi çıkarılmış, 1.5 kat pay) ya da mesafe kuralı (yüz büyümesiyle doğrulanırsa) kişinin yürüdüğünü gösterirse robot yeniden durur, sonuç 0.
- **Mesafe:** 0.5 m altında artık kilitlenmez (iğne deliği kamera gibi: yüz büyüdükçe mesafe hep küçülür).

**Kayıt ve tekrar oynatma:** Her gerçek karşılaşma `/data/hri/encounter_traces.jsonl`, her Hareket Anlama Testi `/data/hri/probe_traces.jsonl` dosyasına ham veriyle (yüz boyu, konumu, mesafe, robot yolu, ToF, bildirimler) yazılır (400 KB'ı geçince eski yarısı silinir). `python tools/replay_traces.py <dosya>` her kaydı **güncel kodla** yeniden oynatır: robotun o anki kararı ile şimdiki kodun kararını yan yana yazar.

**Ölçüm (`tools/test_yield_decision.py`, artık gerçekçi kamera):** Test robotun formülünü tersine çalıştırmıyor: yakında gerçek yüz formülün söylediğinden büyük (0.8 m altı iğne deliği), kişiden kişiye yüz boyu ±%15, kutu başına %3 poz titremesi, kadrajı dolduran yüz algılanmıyor. 9 yeni masa başı senaryosu: yüz 70/45/30 cm'de sabit, 0.5/2/4 s sonra öne eğilme, yakında eğilme, yavaşça yaklaşma, kameraya kadar gelme, yakında kenara çekilme, geri çekilme.

| | Eski kod | Yeni kod |
|---|---|---|
| Normal, 1240 karşılaşma | 1008 doğru, **194 yanlış**, 38 puansız | **1240 doğru, 0 yanlış** |
| Masa başı eğilme/yaklaşma (6 senaryo × 40 = 240) | 10 doğru, **193'üne "yol verdi"**, 37 puansız | **240/240** |
| Yüzlerin %25'i kaçırılınca, 930 | 750 doğru, 145 yanlış, 35 puansız | 923 doğru, **0 yanlış**, 7 puansız |
| %6 poz titremesi, 930 | 756 doğru, 144 yanlış, 30 puansız | **930/930** |
| Normal, 3100 karşılaşma (100 tohum) | — | 3098 doğru, 2 yanlış |

Birim testleri `tools/test_yield_rules.py`: 43 kontrol. Yeni olanlar eski kodda kırılıyor (masa başı eğilmeye eski kod "3.7 s yerinde durup bekledi: yol verdi (+1)" diyor).

**Bilinen sınır:** %18'den az yaklaşma (40 cm'de ~6 cm, 2 m'de ~30 cm) "kanıt yok" sayılır; bu, baş hareketi ve kutu titremesine karşı bilinçli bir paydır. "Yol verdi" kararı ~1 s daha geç gelir (doğrulama).
