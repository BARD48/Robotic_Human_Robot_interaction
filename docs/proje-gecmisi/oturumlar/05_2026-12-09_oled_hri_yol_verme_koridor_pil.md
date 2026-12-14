# Bölüm s2_4 — 2026-12-09 11:07 → 14:49 (Duckiebot "chicken")

Kaynak: düzleştirilmiş transkript s2_4.txt. Saatler transkript saatleri. Robotun saati CST (11:14 transkript = robotta 05:14 CST). PC log saatleri 3 saat ileride (14:49 transkript = PC log 17:49). Saat dilimi farkının nedeni belirsiz.
Repo: `C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop`. Eski oturumun scratchpad'i (test, mock, robot betikleri): `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\`. Bu bölümün ortasında (11:57) bir compact-summary var. Bölümün ilk kısmının özeti oradan alındı.

## 1. Zaman çizelgesi

- **2026-12-09 11:07** — OLED "person display" özelliği bitiriliyor. Bu, bir önceki bölümdeki "ekranda bulunan kişiyi good/bad animasyonuyla göster" isteğinin devamı.
  - `server/person_display.py` sprite ince ayarları yapıldı (tırnak kaldırıldı, "?" metni).
  - Etiketler ve robot ekranı `server/duckie_teleop_server.py`'ye bağlandı. Yedek: scratchpad `duckie_teleop_server.before_display.py`.
- **11:08** — `ui-consistency:adjusting` skill'i ile Faces sekmesindeki her katılımcı çipine (`#faceIdList`, `renderGallery`) Good/Bad toggle eklendi (POST `/faces/label {code,label}`).
  - `--ok` rengi #1f9d55'ten #15803d'ye değişti (beyaz metin okunur kalsın diye).
  - Mock sunucu (`mock_ui.py`) `/faces/label` öğrendi. Headless Chrome ile telefon görüntüsü alındı.
- **11:10–11:15** — Robota deploy yapıldı.
  - İlk deneme: ekran sürücüsü "bad callback" hatası verdi. Neden: mono8 Image `step` yanlıştı. Düzeltme: `to_imgmsg` (kütüphanenin `mono8_to_imgmsg`'i).
  - İkinci deneme: robotta PIL 9.5 dar `rounded_rectangle`'da çöktü. Düzeltme: `_rrect` yardımcısı yarıçapı kırpıyor.
  - 8 s'lik ekran testi 4 durumu (bad/good/etiketsiz/unknown) hatasız oynattı. "published 32 frames, step 1024".
- **11:18** — Kullanıcıya rapor verildi.
  - Etiketler `/data/hri/face_labels.json`'da tutuluyor. Galeriye dokunulmadı.
  - Kişi silinince etiketi de siliniyor.
  - Görüntü yalnız ekranın ana sayfasında (PAGE_HOME) çıkıyor.
  - Yüz algılama artık sürekli açık. Auto-enroll sayfa kapalıyken de çalışıyor.
  - Etik notu verildi: bad = orta parmak hareketi.
- **11:19–11:20** — Denetçi alt ajanın 2 küçük bulgusu düzeltildi ve deploy edildi:
  - dar telefonda uzun çip taşması → `.faceid-list .badge { flex-wrap: wrap; white-space: normal; }`;
  - ipucu metni "can show their name" olarak yumuşatıldı.
  - Galeride o an 4 kişi vardı (Person-1..4). Sürücüdeki 726 eski "bad callback" kaydı sabit kaldı.
- **11:30** — Kullanıcı HRI "kim yol veriyor" davranışını istedi:
  - robot kişiyi tespit eder ve karşılaşınca HER ZAMAN önce durur;
  - hep yol veren kişiye robot yol verir; hep yol vermeyen kişide robot durmadan geçer;
  - önce md dosyasında adım adım plan, onaydan sonra kod.
- **11:31–11:32** — `docs/HRI_YOL_VERME_PLANI.md` yazıldı. Asistan 4 soru sordu (yol veren beklerse ne olsun, good/bad otomatik mi, "hep" ne demek, deney ortamı).
- **11:37** — Kullanıcı yanıtları:
  - koridor modunda da test edilsin;
  - "son5 in hepsine baksın";
  - yol veren de hemen geçsin;
  - good/bad etiketleri puandan otomatik çıksın, puanı biz de değiştirebilelim.
- **11:39** — Kullanıcı düzeltti: **"hayır 5 karşılamada ayrı ayrı puanlasın"**. Asistan "hepsi aynı olmalı" diye anlamıştı. Karar: her karşılaşma ayrı puanlanır, son 5'in ortalaması karar verir. Plan §4 güncellendi.
- **11:41–11:48** — Kod yazıldı:
  - yeni dosyalar: `server/yield_policy.py`, `server/encounter.py`;
  - `route_follow.py`'ye gate ve loop eklendi (yedek: `route_follow.before_hri.py`);
  - sunucuya book, encounters ve endpoint'ler bağlandı (yedek: `duckie_teleop_server.before_hri.py`);
  - ekran modu kareleri eklendi (WAIT/YOU GO/I GO);
  - Route sekmesine "Who goes first" kartı eklendi; Faces'teki Good/Bad butonları kaldırıldı.
  - Simülasyon testi: scratchpad `test_encounter.py`.
- **11:49–11:51** — Telefon görüntüsü kontrol edildi, `a.btn { text-decoration: none; }` eklendi ve deploy yapıldı.
  - Log: "Yield behaviour on: 0 person(s) in /data/hri/yield_history.json", "Person display on (labels from the yield scores)".
  - Simülasyonda 10 senaryo geçti.
- **11:55–11:56** — Denetçi alt ajan 6 gerçek sorun buldu (bkz. §5). Hepsi düzeltildi.
- **11:57** — Compact-summary (bağlam sıkıştırması).
- **11:58–11:59** — İnceleme düzeltmeleri için testler eklendi.
  - Testler yeni bir hata buldu: kenara çıkan kişi PATH_BAND dışına çıkınca izlenmiyordu. Düzeltme: `_beside`, SIDE_EXIT 0.25.
  - Plan §5 yeni "kaybolma" kuralıyla güncellendi.
- **11:59–12:01** — Robot boştaydı (route idle). `robot_hri_check.sh` ile deploy edildi (ROBOT_IP=<iPhone ağı IP>) ve doğrulandı (`robot_verify_enc.sh`). Robot hareket ettirilmedi.
- **12:53** — Kullanıcı: "duckie botu da benim internete bağla, tekrar çalıştır".
  - Robot chicken-hri yedek AP'sine (10.42.0.1) düşmüştü.
  - Kablo üzerinden `robot_join_phone.sh` ile `hri-internet`e (iPhone) geri bağlandı: <iPhone ağı IP>, internet var (http 204). Teleop yeniden başlatıldı.
- **13:02** — Kullanıcı "nasıl kontrol edeceğiz, aşama aşama" diye sordu. 5 aşamalı test protokolü verildi (bkz. §6).
- **13:06** — Kullanıcı robotun Galaxy A54 5G hotspot'una bağlanmasını istedi (şifreyi mesajda verdi; bu notta yok).
  - Kablo takılı değildi, robota ulaşılamadı. PC "<Galaxy hotspot adı>"ye bağlıydı. Şifreli tek seferlik betik silindi.
- **13:07–13:09** — "samsunga bağlamak istiyorum", "telden bağlanmak için ne yapayım". Asistan kabloyu takmayı tarif etti; PC Ethernet'i zaten sabit 192.168.77.1.
- **13:11–13:12** — Kablo takıldı, robot cevap verdi.
  - `robot_join_galaxy.sh` ile NM bağlantısı `hri-galaxy` oluşturuldu. Robot <Galaxy ağı IP> aldı, internet var.
  - Sayfa PC'den http://<Galaxy ağı IP>:8888 ile açıldı (200).
  - Memory'deki `robot-wifi-hotspot.md` güncellendi (şifre yok).
- **13:25** — Kullanıcı telefondan hangi adrese gireceğini sordu: http://<Galaxy ağı IP>:8888 (Chrome/Samsung Internet adres çubuğu).
- **13:28–13:32** — Mesafe ölçüm (Aşama 0) protokolü anlatıldı. Kullanıcı "etherneti çıkarabilir miyim" diye sordu.
  - Wi-Fi SSH başta çalışmadı, çünkü ROBOT_IP WSL'e geçmiyordu. `WSLENV=ROBOT_IP/u` ile çözüldü ve memory'deki `robot-ssh-via-wsl.md`'ye eklendi.
  - O an yield behaviour kapalıydı (telefondan kapatılmış), route "stopped" görünüyordu.
- **13:33–13:39** — K_FACE kalibrasyonu yapıldı (`robot_kface.sh`, 40 örnek):
  - 1 m → h 0.0963 (Person-2);
  - 1.5 m → 0.0743 (Person-2);
  - 2 m → 0.0568, kimlik '-' (kullanıcı: "2 metrede unknown atıyor").
  - Yeni model: d = FACE_A/h + FACE_B, FACE_A=0.137, FACE_B=-0.40 (fit 3 cm içinde: 1.02/1.44/2.01 m). Eski K_FACE=0.16 ile tahminler 1.66/2.15/2.81 m'ydi, robot ~0.9 m'de duruyordu.
  - Testte tanıma sınırı d<1.8 yapıldı. Wi-Fi üzerinden deploy edildi. Log: "Yield behaviour off: 2 person(s)".
- **13:50–13:51** — Kullanıcı "robot hareket edecek mi" diye sordu. Asistan: yalnız Start corridor'a basılınca. Koridor davranışı ve durma koşulları anlatıldı (bkz. §3).
- **13:53** — Kullanıcı: "koridoru başlat, A kişisi yapacağım, personları sıfırla, baştan tanısın".
  - Robot Wi-Fi'da yoktu (No route to host; Samsung ağı taramasında :8888 bulunamadı).
- **13:57** — Kablo takıldı.
  - Robot 07:49 (robot saati) civarı `hri-galaxy` aktivasyonu başarısız olunca `hri-hotspot`a düşmüştü. `nmcli con up hri-galaxy` ile geri bağlandı (yine <Galaxy ağı IP>).
- **13:58–14:00** — `robot_reset_people.sh` çalıştırıldı:
  - yedek alındı: `/data/hri/backup-20261209-075847` (face_gallery.json, face_labels.json, odometry.json, yield_history.json);
  - Person-1..5 silindi, skorlar sıfırlandı, yield açıldı.
  - Kullanıcı auto-enroll ile hemen yeni **Person-1** oldu (`robot_wait_enroll.sh`).
  - Wi-Fi geri dönüş servisi (`sdcard/hri-wifi-return.sh`) kurulmak istendi; **Claude Code auto-mode classifier reddetti**, hiçbir dosya yazılmadı. Kullanıcı onayı bekleniyor.
- **14:01** — Kullanıcı "başlat" dedi.
  - `robot_corridor_start.sh` ile koridor başlatıldı (1.5 m, hız 0.3, loop). Robot 3 s içinde "Someone ahead: stopped, looking." dedi.
- **14:02–14:04** — Koridor ~10 s sonra hatayla durdu: "Stopped: no progress towards point 1 for 4 s".
  - Trace: ~0.7 m ilerledi, WAIT'e girdi, ~3.5 s sonra yavaş devam komutu verdi, ama enkoderler sabit kaldı.
  - I2C 0x40 (PCA9685) yerinde. Pil %15, 3.42 V, charging False.
  - Teşhis: büyük olasılıkla zayıf pil. Karşılaşma puanlanmadı (yarıda kaldı, kişi "Someone" kaldı).
  - Trace'te "yön elle çevrilmiş olabilir" diye küçük bir işaret de var (belirsiz).
- **14:05–14:13** — Kullanıcı birkaç kez "şarj oluyor mu" diye sordu.
  - Her seferinde input_voltage 0.02 V, current −1.5…−1.75 A, %14 → %13 → %12. Şarj OLMUYOR.
  - Asistan IN/CHARGE girişini, 5 V 2 A duvar adaptörünü, başka kabloyu ve fotoğraf yüklemeyi önerdi. Pil %10'un altında kapanabilir; düzgün kapatma için "kapat" yazılmasını teklif etti.
- **14:17–14:18** — Robota hiçbir yoldan ulaşılamadı. Pil bitip kapanmış olabilir (belirsiz).
- **14:19–14:20** — Kullanıcı: "sd kartı robottan aldım". Kart PC'de Disk 1 (64 GB, SDXC, 63864569856 bayt).
  - Asistan uyardı: Windows "biçimlendir" derse İptal'e basılmalı.
  - Karta YAZILMAYACAK: eski block-patch yöntemi kart robotta hiç açılmamışken geçerliydi, artık kartı bozar.
- **14:20** — Kullanıcı "yedek al" dedi.
  - Yeni salt-okuma betiği yazıldı: `sdcard/backup_card.ps1`. Parse 0 hata.
  - Betik yönetici olarak başlatıldı (`Start-Process -Verb RunAs`).
- **14:49** — UAC onaylandı ve yedekleme başladı (PC log 17:49:18).
  - Çıktı: `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz` ve `.log`.
  - İlk hız 7 MB/s, "about 142 min left".
  - Arka planda `until grep -qE "DONE|FAILED" log` bekleme görevi var. Bölüm burada bitiyor; yedek sürüyor.

## 2. Donanım ve ağ

- **Robot:**
  - Duckietown DB21M, Jetson Nano, hostname `chicken`, ROS Noetic.
  - Teleop sunucusu `duckiebot-interface` container'ında `/tmp/duckie_teleop/` altında, port 8888 (`http://0.0.0.0:8888`, vehicle=chicken).
  - Host tarafındaki kopya: `~/duckie_teleop` (hri-setup.sh ile container'a `docker cp`).
- **Robotta curl yok.** Uzak betiklerde python `urllib` kullanılıyor.
- **OLED:**
  - `display_driver_node`, topic `/{vehicle}/display_driver_node/fragments`, mesaj `DisplayFragment`.
  - Alanlar: region BODY=2, page PAGE_HOME=0, data = sensor_msgs/Image mono8 (sürücü `step = width*8` bekliyor), z, ttl (int8 s).
  - Body bölgesi 128x44. Maks 5 fps; 4 fps yayınlanıyor.
  - Robotta PIL 9.5 var.
- **Kamera / yüz:**
  - YuNet algılama 4 Hz (~85 ms/kare), 2 thread, SFace kimlik; OpenCV 4.2.0.
  - Yüz kutuları normalize x,y,w,h, opsiyonel id/sim. TRACK_KEEP_S 1.5 s.
  - Galeri maks 5 kişi (Person-N auto-enroll, ENROLL_SAMPLES/AUTO_SAMPLES=5). Eşik 0.45.
  - Tanıma ~1.5 m'ye kadar güvenilir (40/40). 2 m'de yüz görülüyor ama tanınmıyor (39/40 görüldü, id '-').
- **ToF ön mesafe sensörü:** `tof_m`, SAFETY_M 0.15 m.
- **Motor sürücü:** HAT PCA9685, I2C bus 1, adres 0x40 (`i2cdetect -y -r 1`).
- **Odometri:** wheel radius 0.0318 m, baseline 0.1 m, encoders + gyro. Rota trim ~0.369 (öğrenilmiş).
- **Pil** (`/system` → battery):
  - 14:04'te %15, 3.42 V; 14:13'te %12, 3.38–3.40 V. input_voltage 0.02 V, current ≈ −1.5…−1.75 A, charging False.
  - Şarj kablosu takıldığı söylenmesine rağmen pile elektrik gelmedi. Çözülmedi.
  - Pil %10 altında robot kendini kapatabilir; ani kapanma SD'ye zarar verebilir.
- **IP'ler / ağlar** (robot NetworkManager bağlantıları):
  - `hri-ethernet` (eth0): kablo. Robot 192.168.77.2, PC Ethernet sabit 192.168.77.1/24 (DHCP kapalı).
  - `hri-hotspot`: robotun kendi WPA2 AP'si, SSID `chicken-hri`, 10.42.0.1/24, priority 50, açılışta son yedek. Ana plan bu.
  - `hri-internet`: "<iPhone hotspot adı>" (kıvrık ’) istemcisi, priority 200. Robot IP <iPhone ağı IP>, PC o ağdayken <iPhone ağı IP>.
  - `hri-galaxy` (13:11'de eklendi): "<Galaxy hotspot adı>" (WPA2-Personal, CCMP) istemcisi, tercih edilen. Robot <Galaxy ağı IP>, PC <Galaxy ağı IP>, telefon/gateway <Galaxy ağı IP> (arp).
  - Açılış sırası: Galaxy → iPhone → chicken-hri.
  - IP telefon tarafından veriliyor, değişebilir.
  - Robotun MAC'i (wlan, arp) <MAC>.
- **Şifreler:**
  - iPhone ve Galaxy hotspot şifreleri yalnız robotun NM bağlantı ayarlarında var. Kullanıcı bunları sohbette yazdı; dosyaya ya da memory'ye yazılmamalı.
  - Robot SSH (`duckie`) şifresi yalnız `robot_run.sh`'nin geçici askpass dosyasında var (çıkışta siliniyor).
- **Hotspot düşmesi:** NM bir kez `hri-hotspot`a düşünce telefon geri gelse de kendiliğinden dönmüyor.
  - 12:53'te robot iPhone'dan düşmüştü.
  - 07:49 robot saatinde (≈13:49 transkript) `hri-galaxy` "Activation: failed" ile düştü.
- **SD kart:**
  - 64 GB SDXC; PC'de Disk 1, BusType SD, Size 63864569856.
  - Eski tam yedek: `C:\Users\<kullanıcı>\robo_yedek.img.gz` (12.5 GB, 2 Aralık) + `.sha256`.
  - Yeni yedek (sürüyor): `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz` (~13 GB bekleniyor) + `.img.gz.log`.
  - Kart 14:19'da robottan çıkarıldı; robot şu an kartsız.
- **Kablo:** Ethernet, Jetson'ın büyük kare RJ45 girişine; PC'de gerekirse USB-Ethernet adaptörü. Koridor sırasında kablo takılı olmamalı.

## 3. Yazılım / özellikler

### 3.1 OLED kişi ekranı — `server/person_display.py` (yeni)
- **Ne gösteriyor:** kameranın önündeki kişinin adı + etikete göre animasyon, pil göstergesinin altında.
  - good: zıplayan OK eli + parıltı;
  - bad: "BAD" + orta parmak açılıp kapanıyor;
  - etiketsiz: "no label" + düz yüz;
  - tanınmayan: "Someone" / "unknown" + soru işareti.
  - Kişi gidince 2–3 s içinde kaybolur (HOLD_S 1.5, TTL 2 s).
- **Karşılaşma modu kareleri** (öncelikli): MODE_TEXT WAIT (yanıp sönen dur işareti), YOU GO, I GO (bad kişide yanında orta parmak).
- **API:**
  - `render_frame(name, label, k, mode=None)`;
  - `PersonDisplay(publish, label_of, encounter=None, clock)`: `update(faces)`, `current()`, `step()`, `loop()`; FPS 4.
  - Çizim yardımcıları: `_rrect`, `_finger`, `_middle_finger`, `_ok_hand`, `_sparkle`, `_stop_sign`, `_label_picture`, `_plain_face`, `_question`, `_text`.
- **Etiket kaynağı:**
  - İlk sürümde `LabelStore` → `/data/hri/face_labels.json` (Faces sekmesinde Good/Bad butonları, POST `/faces/label`).
  - HRI ile **kaldırıldı**: etiket artık `book.label` (yield puanından). `/faces/label` endpoint'i silindi.
- **Sunucu sabitleri:**
  - `FACE_DISPLAY` env (varsayılan "1"; "0" kapatır);
  - `DISPLAY_Z = 200`, `DISPLAY_TTL_S = 2`.
  - `_start_display`, `mono8_to_imgmsg`, yoksa fallback `step=w*8` ile yayınlıyor.
  - Display ya da book açıkken `_wants_faces` true olur → yüz algılama sayfa kapalıyken de çalışır.
- **Önizlemeler:** scratchpad `display_preview.png`, `encounter_preview.png`. Kendi testi: `test_person_display.py <server dir>`.

### 3.2 HRI "Who goes first" (yol verme) — plan `docs/HRI_YOL_VERME_PLANI.md`
- **`server/yield_policy.py` (yeni):**
  - WINDOW=5, MIN_ENCOUNTERS=2, YIELDER_MIN=60, NON_YIELDER_MAX=40, SCORES=(100,50,0), LABELS={"yielder":"good","non_yielder":"bad"}.
  - `classify(scores)` → (class, mean).
  - `YieldBook(path)`: JSON {"enabled", "people": {code: {"scores","encounters"}}}.
    - Okuma: klass, label, summary, listing.
    - Yazma: record, set_score(code,index,score|None), set_enabled, remove, reset. Atomik `_save`.
  - `default_book_path` → galeri klasörü/`yield_history.json` (= `/data/hri/yield_history.json`).
- **Puanlama (karar 2026-12-09):**
  - Her karşılaşma ayrı puanlanır: 100 = açıkça yol verdi; 50 = geç kaldı ya da <0.8 m'de durdu; 0 = yol vermedi.
  - Son 5'in ortalaması: ≥60 → yielder/good; ≤40 → non_yielder/bad; arası mixed/new. En az 2 karşılaşma gerekir.
- **`server/encounter.py` (yeni):**
  - `EncounterManager(book, get_faces, get_tof, get_travel, clock, log_path, wall, known=None)`.
  - Durumlar: idle → stop (≥1 s, tanıma ≤2 s) → go (non_yielder) ya da observe → let_pass / pass.
  - MODES: stop/observe→"wait", let_pass→"you_go", pass/go→"i_go".
  - Gate dönüşleri: drive / hold / slow (0.2) / pause. Rota takipçisi saniyede 20 kez çağırıyor.
  - Sabitler: ENGAGE_M 1.5, FACE_A 0.137 / FACE_B −0.40 (eski K_FACE 0.16 yerine), PATH_BAND (0.2,0.8), MIN_STOP_S 1, ID_WAIT_S 2, WAIT_DETECT_S 1.5, OBSERVE_MAX_S 4, STILL_M 0.1, CLOSE_M 0.8, SAFETY_M 0.15, ENCOUNTER_SPEED 0.2, GO_MAX_S 8, ENCOUNTER_MAX_S 20, COOLDOWN_S 6, COOLDOWN_ANY_S 2, STALE_S 1, SIDE_EXIT 0.25.
  - Davranış kuralları:
    - `still = approach < STILL_M`: uzaklaşmak "bekliyor" sayılır.
    - Görüntüden çıkma: yanal çıkış (son x merkezden ≥%25) → 100 "stepped aside"; ortada kaybolma → puansız "left the view"; yanından geçip gitti → 0.
    - Tanınmayan kişi loglanır ama puanlanmaz.
    - `_finish` yalnız `known(code)` ise puan yazar.
  - Log: `encounters.jsonl` (galeri klasöründe). Log reasons: "stepped aside", "kept coming", "left the view".
- **`server/route_follow.py`:**
  - `gate=None` parametresi; `start(..., loop=False)`; status'ta loop ve laps.
  - Loop modunda waypoint indeksi sarar (laps+=1); `ENCOUNTER_CAP = 0.2`.
  - `MAX_LOOP_RUN_S = 3600` (koridor 1 saat; normal rota MAX_RUN_S 900).
  - Loop modunda resume() mesajı "Driving the corridor.".
  - `/route/trace` (son ~30 s, deque 600) satırları: t i x y th err mode L R trim.
- **`server/duckie_teleop_server.py`:**
  - Book ve encounters RouteFollower'dan önce kuruluyor; follower `gate=self._hri_gate` alıyor.
  - `known=lambda code: code in self._participants()`. `delete_face` → `book.remove`.
  - `gallery_status` people[].label/.score + "display" döndürüyor; `get_status_all` "hri": brief ekliyor.
  - `CORRIDOR_MIN_M/MAX_M = 0.5/3.0`. `import csv`, `import io` eklendi.
  - Endpoint'ler:
    - GET `/hri/status`, GET `/hri/log.csv` (`_send_csv`);
    - POST `/hri/corridor`, `/hri/enable`, `/hri/score`, `/hri/reset` (`_hri_post`): dict olmayan gövde → 400, `enabled` bool olmalı, OSError → 500.
  - CSV kolonları: time, person, class, score_before, seen_at_m, person_did, encoun… (kesik).
- **Sayfa (Route sekmesi, kart `hriCard`):**
  - hriState pill, `btn-hri-toggle` ("Yield behaviour"), `btn-corridor-start` ("Start corridor"), `corridorLen` slider (0.5–3.0, varsayılan 1.5).
  - Kişi satırları (`hriPeople`): 5 puan kutusu; dokununca 100→50→0→silinir; "+" 100 ekler.
  - Son 10 kayıt (`hriLog`), "Download log (CSV)" (`btn-hri-csv`, href `/hri/log.csv`), `btn-hri-reset`, `hriMsg`.
  - JS: renderHriBrief, loadHri, renderHri, hriPost, setHriScore (hriBusy guard).
  - updateRouteUi "corridor: lap N" gösteriyor.
  - Hız Route kartındaki `routeSpeed` slider'ından (0.15–0.50, varsayılan 0.30).
- **Koridor davranışı:** robot bulunduğu yerden ileri gider (route points [[0,1.5],[0,0]]), dönüp başlangıca gelir ve STOP'a kadar tekrarlar.
- **Güvenlik / durma koşulları:**
  - STOP butonu / Space;
  - ToF <15 cm engel;
  - sayfa 1.5 s yanıt vermezse (CLIENT_TIMEOUT_S, `last_poll`) pause, sonra Resume;
  - 4 s ilerleme yoksa ("wheels on the floor?") error;
  - ters dönmüşse error;
  - koridor 1 saat; karşılaşma 20 s.
- **Testler** (eski scratchpad): `test_encounter.py <repo>` (test_route_follow'u import ediyor; 10+ senaryo + review fix testleri), `test_person_display.py`, `test_route_follow.py`. Mock UI: `mock_ui.py <repo> <scratchpad>` port 8899, `/hri` endpoint'leri var.

### 3.3 SD yedek betiği — `sdcard/backup_card.ps1` (yeni, 14:21)
- Kartın tamamını salt-okuma ile gzip imaja okuyor. İçinde C# kodu (`@'...'@`, Add-Type) var.
- Disk 1 / beklenen boyut 63864569856 kontrolü (`write_patch.ps1` ile aynı yaklaşım).
- Çıktı: `C:\Users\<kullanıcı>\robo_yedek_<tarih>.img.gz` + `.log`. Her ~15 s ilerleme yazıyor, sonda "DONE" ya da "FAILED".
- Yönetici PowerShell gerekiyor.

### 3.4 Deploy altyapısı (mevcut)
- `sdcard/hri-setup.sh` klasördeki tüm `*.py`'leri ve `models/`'i container'a `docker cp` ediyor; `HRI_QUICK=1` ile hızlı.
- Deploy'lar robotun `hri.env`'ine ve `/data/hri` galerisine dokunmaz.

## 4. Kararlar ve gerekçeleri

- **Önce plan, sonra kod (kullanıcı isteği).** Plan md onaylanmadan HRI kodu yazılmadı.
- **"Hep" = son 5 ayrı puanlanır, ortalama karar verir.**
  - Kullanıcı açıkça düzeltti ("hayır 5 karşılamada ayrı ayrı puanlasın").
  - Önerilen "5'te 3" ve "5'in hepsi aynı" yorumları reddedildi.
- **Yol veren kişi beklerse robot hemen geçer.** Plandaki "AFTER YOU, 5 s bekle" fikri reddedildi.
- **Good/Bad etiketi puandan otomatik çıkar, puan sayfadan elle düzenlenebilir.** Bu yüzden Faces sekmesindeki manuel Good/Bad toggle ve `face_labels.json` kullanımı kaldırıldı.
- **Koridor modu da var.** Rota yerine iki nokta arası gidip gelme, deney için.
- **Robot her karşılaşmada önce ≥1 s durur, bad kişide de.** Kullanıcının temel şartı.
- **Kişiyi uzaktan yüzle tanı, yakında ToF kullan.** Gerekçe: kamera alçakta, ayakta duran kişinin yüzü yakında kadrajdan çıkabilir.
- **Ortada kaybolan kişi puanlanmaz, yana çıkan 100 alır.** Gerekçe: plan §5 "belirsiz sinyal puanı etkilemez" diyor; denetçi bulgusu.
- **Mesafe modeli değişti:** d = A/h + B. Basit K/h ölçümle uyuşmadı (yüz mesafeyle beklenenden yavaş küçülüyordu).
- **Robot kullanıcı onayı olmadan hareket ettirilmez.** Koridoru ya kullanıcı başlatır ya da "başlat" der. Kullanıcı önündeyken başlatılmadı; önce 3 m uzaklaşması istendi.
- **Galaxy tercih edilen test Wi-Fi'ı oldu**, iPhone yedek kaldı (kullanıcı isteği). Ana plan hâlâ chicken-hri.
- **Wi-Fi geri dönüş servisi:** auto-mode classifier reddetti. Kurulmadı, kullanıcı onayı isteniyor.
- **SD karta yazılmaz.** Block-patch yöntemi kart robotta hiç açılmamışken geçerliydi; artık kartı bozar. Kod robota ağ üzerinden deploy ediliyor.
- **Yedek yavaş olsa da yarıda kesilmez.** Gerekçe: güvenli yedek daha önemli.
- **Kişi sıfırlamadan önce robotta yedek alındı:** `/data/hri/backup-20261209-075847`.

## 5. Sorunlar ve çözümler

- **Ekran sürücüsü "bad callback" / AssertionError (c == num_channels).**
  - Neden: mono8 `step=w` gönderildi, sürücü `width*8` bekliyor.
  - Çözüm: `duckietown.utils.image.ros.mono8_to_imgmsg` (yoksa fallback step=w*8). 726 eski hata kaydı kaldı, yenisi yok.
- **Robotta PIL 9.5 dar `rounded_rectangle` ValueError.** Çözüm: `_rrect` yarıçapı kutuya göre kırpıyor (6 çağrı değiştirildi).
- **Uzak betikte `curl: command not found`.** Çözüm: python urllib.
- **Dar telefonda çip taşması ve yanlış vaat eden ipucu metni.** Denetçi buldu, CSS ve metinle düzeltildi.
- **Kenara çekilen kişi "late" sayılıyordu** (uzaklaşma hareket sayılıyordu). Çözüm: `still = approach < STILL_M`.
- **mock_ui import hatası** (yield_policy bulunamadı). Çözüm: `sys.path.insert(REPO/server)`.
- **TDZ riski:** `btnCorridor`, tanımından önce `updateRouteUi`'de kullanılıyordu. Çözüm: `getElementById`.
- **Headless Chrome 390 px'te kesiyordu.** Çözüm: 390 px iframe sarmalayıcı (`frame.html`).
- **Denetçinin HRI bulguları (hepsi düzeltildi ve deploy edildi, 12:01):**
  1. Geri dönen kişinin cooldown'u atlanıyordu (yeni track id'siz geliyor). Çözüm: stop sırasında id gelince cooldown kontrolü, sessiz iptal.
  2. Kişi önde kalınca 20 s timeout'ta verilmiş 0 kayboluyordu. Çözüm: timeout karar verilmiş puanı tutuyor.
  3. STOP sonrası WAIT ekranda ve sayfada asılı kalıyordu. Çözüm: `_drop_if_stale` gate/display_state/brief'te.
  4. Kaybolan kişi her zaman 100 alıyordu. Çözüm: yanal/orta ayrımı.
  5. Sayfa hataları: çift dokunma iki puanı değiştiriyordu (hriBusy); yüz tanıma kapalıyken toggle sessizdi; başarısız tablo yüklemesi tekrar denenmiyordu (hriSeen yalnız başarıda set).
  6. Sunucu: bazı hatalı isteklere yanıt dönmüyordu (400/500 eklendi); `"false"` string'i true sayılıyordu; karşılaşma sırasında silinen kişinin kaydı geri geliyordu (`known`); koridor 900 s'de duruyordu (→3600 s).
- **Testlerin bulduğu yeni hata:** yana çıkan kişi PATH_BAND dışında izlenmiyordu. Çözüm: band dışındaki aynı yüz de izleniyor (`_beside`), SIDE_EXIT 0.3 → 0.25.
- **K_FACE tahmini yanlıştı** (1 m'yi 1.66 m sanıyordu, robot ~0.9 m'de duruyordu). Çözüm: ölçüm ve FACE_A/FACE_B fit. Deploy edildi.
- **Robot iPhone ve sonra Galaxy hotspot'undan düşüp chicken-hri'ye geçti, geri dönmedi.**
  - Neden: telefon hotspot'u kapanınca NM yedek AP'yi açıyor ve sonra kendiliğinden ayrılmıyor; Galaxy'de "Activation: failed".
  - Geçici çözüm: kabloyla `nmcli con up hri-internet` / `hri-galaxy`.
  - Kalıcı çözüm (`hri-wifi-return.sh`: 2 dk'da bir, chicken-hri'de ve bağlı istemci yokken telefonlara dönmeyi dener) classifier tarafından reddedildi. **Açık.**
  - Önlem önerileri: iPhone'da Kişisel Erişim Noktası ekranı açık + "Uyumluluğu En Üst Düzeye Çıkar"; Samsung'da "bağlı cihaz yokken kapat" zaman aşımı kapatılsın.
- **Wi-Fi üzerinden SSH yine 192.168.77.2'ye gidiyordu.** Neden: env değişkeni WSL'e geçmiyor. Çözüm: `WSLENV=ROBOT_IP/u` (memory'ye yazıldı).
- **Koridor 10 s'de "no progress for 4 s" ile durdu.**
  - Motor komutu gidiyor, enkoderler sabit; I2C 0x40 var. Muhtemel neden: düşük pil (%15, 3.42 V), yavaş kalkışta motorlar dönemiyor.
  - Elle müdahale ihtimali belirsiz. **Açık:** pil dolunca tekrar denenmeli.
- **Pil şarj olmuyor** (input_voltage 0.02 V, akım negatif). Kablo yanlış girişte ya da kablo/adaptör enerji vermiyor olabilir. **Açık.** Kullanıcıdan fotoğraf ya da port bilgisi istendi.
- **Robot 14:17'de erişilemez oldu.** Muhtemelen pil bitti (belirsiz). Sonra SD kart çıkarıldı.
- **PowerShell `[ref]$errs` hatası** (değişken tanımsız). Çözüm: `$t=$null; $e=$null` ile ParseFile. Parse 0 hata.
- **Yedek ilk hızı 7 MB/s** (~142 dk tahmini). Kesilmeyecek; düşük kalırsa nedeni araştırılacak.

## 6. Prosedürler / komutlar

- **Robota komut (WSL, betik dosyasıyla; eski scratchpad'den):**
  - Kablo: `wsl.exe -- bash robot_run.sh <script.sh>`. Varsayılan HOST `duckie@192.168.77.2`; şifre geçici askpass ile veriliyor.
  - Wi-Fi: `ROBOT_IP=<ip> WSLENV=ROBOT_IP/u wsl.exe -- bash robot_run.sh <script.sh>`. WSLENV şart.
  - IP seçimi deseni: `ip=<Galaxy ağı IP>; ping -n 1 -w 1000 192.168.77.2 | grep -q "TTL=" && ip=192.168.77.2`.
  - sshd banner'ı geç gelebiliyor: ConnectTimeout≈40.
- **Deploy:** `ROBOT_IP=… WSLENV=ROBOT_IP/u wsl.exe -- bash robot_deploy_face.sh robot_hri_check.sh`.
  - Akış: dosyaları kopyalar → `docker exec duckiebot-interface pkill -f '[p]ython3 /tmp/duckie_teleop.*server.py'` → `HRI_QUICK=1 setsid nohup bash ~/duckie_teleop/hri-setup.sh` → ~20–40 s'de "teleop up" → log, `/hri/status`, `status.hri`, csv kontrolü.
  - Deploy öncesi robotun boşta olduğunu kontrol et: `robot_idle.sh` (route state + hri brief).
  - Doğrulama: `robot_verify_enc.sh` (container'daki encounter.py'de `_beside` / SIDE_EXIT / MAX_LOOP_RUN_S grep'i).
  - Diğer betikler: `robot_restart.sh`, `robot_display_check.sh`.
- **Wi-Fi betikleri** (robotta çalışır, `sudo -n` var):
  - `robot_wifi_diag.sh`, `robot_wifi_ready.sh`, `robot_wifi_now.sh` (aktif bağlantı + journalctl), `robot_wifi_why.sh`;
  - `robot_join_phone.sh` (hri-internet);
  - `robot_join_galaxy.sh` (hri-galaxy'yi ekler; şifreli sürümü silindi);
  - `robot_rejoin.sh` (`nmcli con up hri-galaxy ifname wlan0`).
- **Robotu ağda bulma:** PC'den <Galaxy ağı IP>–254 ve 192.168.77.2'de :8888 port taraması (python socket, ThreadPool 64); `arp -a`; `netsh wlan show interfaces/networks`.
- **Sağlık / teşhis betikleri:**
  - `robot_battery_now.sh` (`/system` battery: percentage, charging, current_a, input_voltage, cell_voltage);
  - `robot_motor_passive.sh` (i2c 0x40, pil, enkoder; hareketsiz). `robot_motor_power.sh` robotu 1 s döndürür, kullanılmadı;
  - `robot_trace.sh` (GET `/route/trace`); `robot_route_why.sh` (hri log + route + odom);
  - `robot_watch.sh` (60 s status izleme).
- **Kişi sıfırlama:** `robot_reset_people.sh`:
  - `/data/hri/backup-<tarih>` yedeği alır;
  - tüm katılımcıları POST `/faces/delete` ile siler;
  - `/hri/reset` ve `/hri/enable` çağırır.
  - Ardından `robot_wait_enroll.sh` 90 s boyunca `/status`'u poll eder (algılamayı açık tutmak için) ve auto-enroll'u bekler.
- **Koridor başlatma:** `robot_corridor_start.sh` → POST `/hri/corridor` (uzunluk 1.5, hız 0.3). Yalnız kullanıcı "başlat" deyince ya da kullanıcı sayfadan basınca.
- **Mesafe kalibrasyonu:** `robot_kface.sh`: ~10 s, 40 örnek `/status` face h/w/x/ids medyanı.
  - Kişi kameradan (lensten) 1 / 1.5 / 2 m'de, yüzü dönük ve tam karşıda durur; kullanıcı "1 metre" yazınca okunur.
- **Test protokolü** (13:02'de kullanıcıya verilen 5 aşama):
  1. Bağlantı: sayfa açılıyor mu (Wi-Fi IP:8888, kabloda 192.168.77.2:8888); kartta idle + Person listesi.
  2. Mesafe ölçümü (robot hareketsiz).
  3. Puanları elle değiştirme (+, 100→50→0→sil; iki 100 → good, iki 0 → bad; ekran animasyonu; Reset).
  4. Koridor testi. Hazırlık: 2–3 m boş alan, uzunluk 1.5–2 m, STOP hazır, denemeler arası ≥6 s. Senaryolar:
     - A yol veren (durur ya da kenara çekilir): WAIT→I GO, 100 (geçse 50);
     - B yol vermeyen (yürümeye devam eder): robot bekler, WAIT→YOU GO, 0;
     - C bad olmuş kişi: kısa durup geçer, WAIT→I GO + orta parmak.
  5. Sonuç okuma: kutular, ortalama, log nedenleri, CSV.
- **Koridor öncesi kontrol listesi:** yerde çalıştır (masada değil); kablo çıkık; telefon ekranı açık (kilitlenirse robot durur); Yield behaviour açık.
- **Yerel test:**
  - `python test_encounter.py c:/Users/<kullanıcı>/Downloads/duckiebot-teleop/duckiebot-teleop`;
  - `python test_person_display.py <repo>/server`;
  - `python test_route_follow.py <repo>`;
  - `python -m py_compile duckie_teleop_server.py encounter.py yield_policy.py person_display.py route_follow.py`.
- **SD yedek:**
  - Yönetici PowerShell'de: `powershell -ExecutionPolicy Bypass -File "C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop\sdcard\backup_card.ps1"`. Ya da `Start-Process powershell.exe -Verb RunAs ...` ile başlatılıp UAC'ta "Evet".
  - İlerleme: `tail C:/Users/<kullanıcı>/robo_yedek_2026-12-09.img.gz.log`.
  - Yedek sırasında kart çıkarılmaz, pencere kapatılmaz, PC uykuya alınmaz.
  - Windows "biçimlendir" sorarsa İptal.

## 7. Kullanıcı tercihleri

- Türkçe, kısa mesajlar yazıyor ("şimdi bak", "başlat", "1 metre"). Yanıtların Türkçe, adım adım ve sade olmasını istiyor.
- Büyük özelliklerde önce md planı ve detaylı anlatım istiyor, onaylayınca kod.
- Kararları kendisi veriyor ve yanlış yorumu hemen düzeltiyor (5 karşılaşma örneği).
- Telefondan kullanıyor (Samsung Galaxy A54 tarayıcısı). PC de Galaxy hotspot'unda.
- Robotun internete bağlı olmasını istiyor (test kolaylığı). Tercih Galaxy; ana plan robotun kendi hotspot'u.
- Asistanın uymaya devam ettiği kurallar:
  - robotla WSL üzerinden betik dosyalarıyla çalış;
  - şifreleri (robot, iPhone, Galaxy, hotspot) dosyaya ya da memory'ye yazma;
  - PC'nin Wi-Fi'ını kendin değiştirme;
  - deploy'lar `hri.env`'e ve `/data/hri` galerisine dokunmaz;
  - ext4 SD karta Windows'tan yazma;
  - robotu kullanıcının onayı olmadan hareket ettirme;
  - etik notlarını ver (yüz tanıma, bad hareketi).
- Kişi kayıtlarını sıfırlatıp yeniden tanınmak gibi pratik test akışlarını tercih ediyor.

## 8. Açık işler (14:49 itibarıyla)

- **SD kart yedeği sürüyor:** `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz`, 7 MB/s, ~2.5 saat tahmini.
  - Bitince (log'da DONE/FAILED) sonuç kullanıcıya bildirilecek.
  - Teklif edilen sonraki adım: yedek üzerinden dosya sistemi sağlamlık kontrolü (karta dokunmadan). sha256 alınıp alınmadığı belirsiz.
- **Pil şarj olmuyor:** input 0.02 V. Kullanıcıdan port/kablo/adaptör bilgisi ya da fotoğraf bekleniyor. Robot kapalı (pil bitmiş olabilir), SD kart PC'de.
- **Sonra:** kartı robota geri tak, pili ≥%50'ye kadar şarj et, robotu aç. Robot Galaxy'ye otomatik bağlanmalı; IP değişmiş olabilir, gerekirse kabloyla kontrol.
- **Koridor testi tekrarı** (senaryo A, Person-1 = kullanıcı): kullanıcı "başlat" diyince 1.5 m / 0.3 hız. Ardından B ve C senaryoları.
- **Motorların dönmemesi** düşük pil teşhisiyle açıklandı; pil dolunca doğrulanmalı.
- **Wi-Fi geri dönüş servisi** (`hri-wifi-return.sh` + kurulum): classifier reddetti. Kullanıcı açık onay verirse kurulacak; aksi hâlde her düşüşte kabloyla `nmcli con up`.
- **Robottaki kişi verisi:** galeride yalnız Person-1 (kullanıcı), puan yok, yield açık. Eski kayıtların yedeği `/data/hri/backup-20261209-075847`'de; istenirse geri yüklenecek.
- **Kalibrasyon:** mesafe kalibrasyonu yapıldı (FACE_A/FACE_B). ENGAGE_M 1.5'in sahada doğrulanması ve opsiyonel ikinci kişi/oturarak ölçüm kaldı.
- **Eski opsiyonel işler:**
  - 1 m düz drift-trim testi;
  - yeni kodu SD imajına yazma (artık yalnız ağ deploy'u; block-patch kullanılmayacak);
  - repo commit;
  - `docs/YAPILACAKLAR.md` güncelleme (hâlâ "SD 2 ve 8 Aralık'ta yazıldı" diyor);
  - kullanıcı isterse chicken-hri ana planına dönüş.
