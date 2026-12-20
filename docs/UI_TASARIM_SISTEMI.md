# Web Arayüzü Tasarım Sistemi

Robotun web arayüzü (`server/duckie_teleop_server.py` içindeki `HTML_PAGE`) koyu temalı bir robot kontrol konsoludur. Bu belgede arayüzün kuralları var. Yeni bir kart, buton ya da sekme eklerken buradaki değerleri kullanın, kendi renginizi ya da ölçünüzü yazmayın.

Tasarım sistemi ui-ux-pro-max veri tabanından seçildi:
- **Stil:** "Data-Dense Dashboard" ve "Real-Time Monitoring".
- **Yazı tipi:** Fira Code (sayılar) ve Fira Sans (metin).
- **Renk:** koyu zemin üzerinde durum renkleri.

## 1. Temel ilkeler

- **Gerçek veri:** Ekrandaki her değer robottan gelir (`/status`, `/system`, `/mission` ...). Veri yoksa `--` yazılır. Sahte grafik ya da örnek değer yoktur.
- **Tek kırmızı:** Kırmızı dolgu yalnızca STOP içindir. Duraklat gibi sıradan butonlar gridir.
- **Sabit STOP:** Üst çubuktaki STOP her sekmede görünür ve <kbd>Boşluk</kbd> her sekmede çalışır.
- **Silinmez kimlikler:** JavaScript, öğelere `id` ve bazı sınıflarla bağlanır (bkz. §6). Bunlar yeniden adlandırılmaz.
- **İnternetsiz çalışma:** Robotun kendi Wi-Fi ağında internet yoktur. Bu yüzden Google Fonts ya da CDN kullanılmaz. Yazı tipleri sistem listesinden seçilir, simgeler sayfanın içindeki SVG'lerdir (`<symbol id="i-...">`).

## 2. Renkler (`:root` değişkenleri)

| Rol | Değişken | Değer |
|---|---|---|
| Sayfa zemini | `--bg` | `#0b0d10` |
| Kenar çubuğu | `--sidebar` | `#0e1115` |
| Kart | `--card` | `#13171c` |
| Kart içi kutu | `--inset` | `#191e24` |
| Üzerine gelme (hover) | `--raised` | `#20262e` |
| Çizgi / güçlü çizgi | `--border` / `--border-strong` | `#232a32` / `#343d48` |
| Metin / ikincil metin | `--text` / `--muted` | `#e7ebf0` / `#8d98a6` |
| Vurgu (çizgi, yazı) / dolgu | `--accent` / `--accent-fill` | `#5b9dff` / `#2563eb` |
| İyi | `--ok` / `--ok-fill` | `#3ecf8e` / `#15803d` |
| Uyarı | `--warn` / `--warn-fill` | `#f5b342` / `#b45309` |
| Tehlike | `--danger` / `--danger-fill` | `#f87171` / `#dc2626` |
| Kamera ve operatör ekranı | `--screen*` | koyu siyah tonlar |

Ek değişkenler:
- **Çizgi tonları:** `--ok-line`, `--danger-line`, `--warn-line`, `--accent-line`.
- **LED önizleme:** `--led-off`, `--led-red`, `--led-blue` ve parlamaları.
- **Yarı saydam zeminler:** `--topbar-bg`, `--appbar-bg`.
- **Diğer:** `--border-hover`, `--placeholder`, `--on-brand`, `--danger-glow`, `--stop-kbd-*`.

Bileşenlerde sabit renk yazılmaz. Gereken her renk önce burada adlandırılır.

Değişkenlerin kullanım kuralı:
- **Ekleri olmayan değişkenler** (`--ok`, `--danger`, `--warn`, `--accent`) koyu zemin üzerindeki yazı ve çizgiler içindir.
- **`-fill` değişkenleri** beyaz yazılı dolgular içindir. Hepsinde kontrast 4.5:1'in üstündedir.
- **`-soft` değişkenleri** hafif renk tonlarıdır (bildirim ve durum arka planları).

Tuvaller (harita, hareket grafiği, kameradaki yüz kutuları) renkleri bu değişkenlerden `getComputedStyle` ile okur:
- `--muted`, `--border`, `--border-strong`, `--text`, `--accent`, `--ok`, `--danger`, `--bg`, `--screen-text`
- `--on-bright`: parlak kişi renkleri üzerindeki koyu etiket yazısı.

## 3. Yazı, boşluk, köşe

- **Yazı tipi:** `--font` (Fira Sans, ardından Segoe UI / sistem yazı tipi). Sayılar, ölçüm değerleri ve kart başlığındaki `.pill` etiketi `--mono` (Fira Code, ardından Cascadia Mono / Consolas) ile yazılır. Üst çubuktaki `.badge` etiketleri (Bağlantı, Etkinlik, Pil) cümle olduğu için metin yazı tipiyle yazılır.
- **Boyutlar:** 12 / 13 / 14 / 16 / 18 px (`--fs-xs` … `--fs-lg`). 11 px (`--fs-2xs`) yalnızca kısa etiketler içindir: telefondaki alt gezinme çubuğu, tuş etiketleri (`kbd`) ve operatör ekranındaki adım şeridi. Metin girişleri 16 px'tir, böylece telefon ekranı yakınlaştırma yapmaz.
- **Boşluk:** 4 px tabanlıdır: `--s1` 4, `--s2` 8, `--s3` 12, `--s4` 16, `--s5` 20, `--s6` 24, `--s8` 32. Bu kuralın istisnaları:
  - 2 px ve altı optik düzeltmeler (yazı ile alt yazı arası, ince çizgiler).
  - Çizim geometrisi: adımları birleştiren çizginin konumu, sekme işaretçisi, 6 px kalınlığındaki ilerleme çubuğu.
- **Köşe:** kart `--radius` 10 px, buton ve kutu `--radius-sm` 6 px, küçük etiket `--radius-xs` 4 px. İstisnalar:
  - Büyük sürüş tuşları (`.dpad`, `.op-pad`), marka kutusu ve parçalı seçimin dış çerçevesi kart köşesini (`--radius`) kullanır.
  - İlerleme çubuğu tam yuvarlaktır.
- **Dokunma hedefi:** fareyle 40 px, dokunmatik ekranda 44 px (`--tap`, `pointer: coarse`).

## 4. Yerleşim

- **Masaüstü (1200 px ve üstü):** solda kenar çubuğu (marka, sekmeler, klavye kısayolları). Üstte sabit durum çubuğu: sayfa başlığı, Bağlantı, Etkinlik ve Pil etiketleri, ardından STOP.
- **1200 px altı:** kenar çubuğu simge şeridine dönüşür.
- **1000 px altı:** içerik tek sütuna iner. Durum etiketleri, başlık ve STOP'un altındaki satıra geçer.
- **640 px altı (telefon):** sekmeler alttaki uygulama çubuğuna geçer. Ölçüm kutuları iki sütun olur.

Sekmeler (soldan sağa ya da yukarıdan aşağı): Sürüş, Görev, Kişiler, Rota, Test, Sistem, Ayarlar. Arayüzün bütün metni Türkçedir (kullanıcı isteği, 12-19).
- **Görev:** solda Otonom Sürüş kartı ve altında Operatör Modu kartı; sağda kamera, Canlı Görev Akışı ve Bildirimler.
  - Otonom Sürüş kartı plan panelidir (`#mAutoRow`): 1 · Rota (İleri-Geri / Kayıtlı Rota; ikisi de STOP'a kadar döngülü, tek yönlü Düz Git 12-19'da kaldırıldı), 2 · Robot nerede dönsün (dönüş noktası, hız), 3 · İnsan tespiti (aç/kapa, kişinin duracağı yer, fark etme mesafesi), ölçekli çizim, plan özeti, Otonom Sürüşü Başlat / Tam Ekran / Elle Devral (duraklamışken Otonoma Al) / STOP.
  - Kişinin duracağı yer yalnızca planlama içindir ve tarayıcıda (localStorage) kalır; robota gönderilmez. Dönüş noktası, hız ve fark etme mesafesi başlatırken görev ayarlarına (`/mission/config`) yazılır. Plan notu `meetText()` ile kişiye durma mesafesine (`identify_m`, 12-20'den beri herkes için) kadar yaklaşılıp durulduğunu söyler. Otonom Sürüş ekranının durum sözcükleri büyük harf ve -IYOR biçimindedir (İLERLİYOR, BEKLİYOR, YAKLAŞIYOR…); tanımak için yaklaşma `slow` rengini kullanır.
  - Otonom Sürüşü Başlat, tam ekran Otonom Sürüş ekranını (`#auOverlay`) açar ve planı başlatır. Bu ekran operatör ekranının parçalarını kullanır (`.op-overlay`, `.op-cmd`, `.op-steps`, `.op-pad`, `.op-actions`); `data-cmd` renkleri: go yeşil, stop kırmızı, slow turuncu, yield mavi, off gri.
  - Bildirimler kartındaki Telefon Sesi düğmesi ile ekrandaki düğme aynı ayarı (`voiceOn`) açıp kapar. Telefon sese henüz izin vermediyse iki düğmenin yazısı (`.voice-label`) "Sesi Aç" olur, `aria-pressed` false kalır ve sayfanın üstünde `#voiceBanner` izin ister; ana eylem (`.btn-primary`) yalnızca o banttaki Sesi Aç düğmesidir.
- **Kişiler:** solda kamera, sağda tek kart "Kişiler ve Puanlar": katılımcı kodu ile kayıt, altında kayıt mesajı, kişi satırları ("x/n yol verdi · ort 0.67"; 3 karşılaşmadan sonra son karşılaşmaların ortalaması 0.5 ve üstüyse İyi, altıysa Kötü, puanlama etiketten sonra da sürer), CSV / sıfırla / otomatik kayıt, en altta açıklama.
- **Test:** solda kamera ve Hareket Anlama Testi, sağda Adım Adım Test Paneli (6. grup: telefon sesi). Kamera bu sekmede de açıktır, çünkü hareket testi yüz algılamaya ihtiyaç duyar.
- **Ayarlar:** üstte açıklama kartı, altta konu başına bir kart (Gidiş; Kişiyi fark etme ve durma; Yol verdi mi?; İyi / Kötü insan kararı; Tepki ve LED selektör, en sonda Ekran animasyonu ek süresi `display_hold_s`). Kaydet / Varsayılana Dön satırı sayfanın altına yapışıktır (`.cfg-actions`).

Sekmelerin iç düzeni:
- **İki sütunlu sekmeler** (`.split`): solda geniş ana sütun (kamera ya da harita), sağda kontrol sütunu.
- **İkili kart ızgarası:** `.grid-2`.
- **Kamera:** tek bir kutudur ve sekme değiştikçe o sekmenin `.cam-slot` yuvasına taşınır. Operatör modunda `#opCam`, otonom sürüş ekranında `#auCam` içine taşınır.

## 5. Bileşenler

| Bileşen | Sınıf | Not |
|---|---|---|
| Kart | `.controls-card` | Başlık satırı `.card-head`: içinde `h2.card-title` (simge ve ad) ve sağda durum etiketi `.pill` |
| Ölçüm kutusu | `.stat` > `.label` + `.value` | `data-meter` verilirse alt çizgi yüzdeyi gösterir (pil, CPU, RAM, disk) |
| Buton | `.btn` | `.btn-primary` ana eylem (kartta bir tane). `.btn-stop` yalnızca STOP |
| Seçili / açık durum | `.btn.active` + `aria-pressed` | Basılı tutulan sürüş tuşu dolu mavi olur |
| Parçalı seçim | `.btn-row.m-mode` | Plan rotası, beklenen hareket, enerji profili |
| Alan | `.field` > `label.field-label` + `.faceid-row` | Görünür etiket kullanılır, yalnızca placeholder yetmez. Buton satırındaki seçim kutuları `label.inline-label` alır |
| Kart içi alt başlık | `.mission-group` > `.mission-group-title` | Üstte ince çizgi, küçük büyük harf başlık |
| STOP | `.btn-stop` | Sekizgen simge ve "STOP" yazısı; yer varsa `kbd` ile Boşluk. Operatör ekranında bütün tuş ipuçları `<small>` ile yazılır (R, B, L, Boşluk, Esc) |
| Seçim kutusu | `.mission-select` | Seçenekleri kelime olduğu için ("Kayıt 6 s") metin yazı tipiyle yazılır. Ayar formundaki değer kutuları `--mono` kullanır |
| Açıklama ve hata | `.hints`, `.hints.err` | |
| Durum noktası | `.dot.ok / .err / .warn / .info` | |
| Bağlantı yok uyarısı | `#offlineBanner` | `/status` cevap vermeyince görünür |
| Ses izni bandı | `#voiceBanner` (`.offline-banner.voice-banner`) | Telefon sese izin vermediyse görünür; renkler `--accent-soft` / `--accent-line` / `--accent`. Sesi Aç (`#btn-voice-allow`, `.btn-primary`) ve Şimdi Değil (`#btn-voice-later`) |
| Plan paneli | `.plan` | Alt başlıklar `.mission-group`; özet kutusu `.m-now` ve `data-level` (good / warn / info) |
| Plan çizimi | `.plan-map` > `svg#mPlanSvg` | Renkler `pm-*` sınıflarından gelir: robot `--accent`, dönüş `--ok`, kişi `--warn`, fark etme alanı `--accent-soft` |
| Dil seçimi | `#langCard` (Ayarlar'ın ilk kartı), `#langRow` `.btn-row.m-mode` | Türkçe / English düğmeleri `translate="no"` ve kendi `lang` öznitelikleriyle; seçim tarayıcıda saklanır (`uiLang`), sayfa aynı sekmede yeniden yüklenir |
| Ayar alanı | `.cfg-field` > `label.cfg-name` (ad ve sağda aralık) + kutu + `.cfg-help` | Her ayarın altında ne işe yaradığı yazar. Değişen alan `.changed` alır (sarı çerçeve). Aç/kapa ayarlarında ad ve kutu `.cfg-check` satırındadır |

Simgeler sayfadaki SVG sprite'tan `<use href="#i-...">` ile çağrılır ve her simge tek bir anlam taşır. Sabitlenmiş eşleşmeler: sekmeler `i-nav-*`, sil `i-x`, adım tamam `i-check`, adım kötü `i-bang`, ses / telefon sesi `i-volume` (yalnızca bu anlamda), dil `i-globe`. Emoji ya da `×` / `✓` gibi karakterler simge olarak kullanılmaz. Metin içindeki ✓ / ✗ işaretleri (ör. "Doğru anladı ✓") birer cümle parçasıdır, simge sayılmaz.

## 6. JavaScript'in dayandığı noktalar (değiştirmeyin)

- Tüm `id`'ler. Sayfa değiştikten sonra eski `id`'lerin hepsinin yerinde olduğu betikle doğrulandı.
- Sınıf ve seçiciler:
  - `.camera-box` ve `.cam-slot`
  - `#pwrRow [data-pwr]`, `#shapeRow .btn`, `#pExpRow [data-exp]`
  - `#mWalkRow`, `#mLedTestRow`, `#mDispTestRow`, `#mVoiceTestRow [data-voice]`
  - `#missionTestCard [data-sim]`, `#mLedDots .led-dot`, `[data-opdir]`
  - `#mPlanRoute [data-plan]`
  - `.voice-label` (Telefon Sesi düğmelerinin yazısı), `#btn-voice-allow`, `#btn-voice-later`
- Sekme listeleri: `TABS`, `CAMERA_TABS` (kamerayı açan sekmeler; `test` dahil) ve `MISSION_TABS` (`/mission/status` okuyan sekmeler: mission, faces, test, settings).
- Betiğin ürettiği sınıflar:
  - `badge`, `dot`, `hri-person`, `hri-slots`
  - `m-step` (ve `todo` / `active` / `done` / `skip` / `tone-*`), `m-toast`, `lvl-*`
  - `p-row`, `cfg-field`, `cfg-name`, `cfg-help`, `changed`, `tag-*`
  - plan çizimindeki `pm-*`
- **İngilizce:** sayfa Türkçe yazılır; İngilizce `server/ui_lang_en.py` tablolarından gelir (tam metin, `{0}`/`{@0}`/`{#0}` şablonları, parça parça). Yeni bir Türkçe metin eklerken İngilizcesini de oraya yazın ve `python tools/test_ui_lang.py` çalıştırın. Sayfaya metin olarak girmeyen yazılar (`confirm`, canvas `fillText`) `T('...')` ile sarılır. Ad ya da kod gösteren öğeye çeviri istenmiyorsa `translate="no"` verin.
- `hidden` özniteliği her zaman gizler: `[hidden] { display: none !important; }`.
  - Bu kural eklenmeden önce Otonom ve Operatör mod satırları ikisi birden görünüyordu.
- Simgeler: her simge tek anlam taşır. Operatör Modu kartı `i-headset`, Elle Sürüş kartı `i-gamepad` kullanır.

## 7. Kontrol

Arayüz değişince şunları çalıştırın:

```bash
python -m py_compile server/duckie_teleop_server.py
python tools/test_drive_cmd.py
```

Robot bağlı olmadan arayüzü açmak için:
1. `server/` klasörünü geçici bir klasöre kopyalayın.
2. ROS modüllerini taklit eden bir başlatıcıyla çalıştırın (`FACE_DETECT=0`, `TELEOP_BIND=127.0.0.1`).
3. Tarayıcıda `http://127.0.0.1:8888` adresini açın. Tekerlere giden komutlar hiçbir yere gitmez.
