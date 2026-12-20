# Depo haritası: duckiebot-teleop

Depo: `C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop` (Windows dizüstü). Robot: Duckietown DB21M, Jetson Nano, L4T R32.4.4, Ubuntu 18.04, hostname `chicken`, Duckietown `daffy` (ROS Noetic, `ros` ve `duckiebot-interface` konteynerleri). Sunucu `duckiebot-interface` konteynerinin içinde `/tmp/duckie_teleop/` altından çalışır, `:8888` portunu dinler.
Bu dosya 2026-12-10'da depo okunarak hazırlandı; depoda hiçbir dosya değiştirilmedi.

---

## 1. Dizin yapısı

```
duckiebot-teleop/
├── README.md                 İngilizce genel tanıtım: klavyeyle sürme, watchdog, CLI, self-test, Face ID, sorun giderme
├── LICENSE                   MIT
├── .gitignore                __pycache__, config.env, models/*.onnx|*.caffemodel, offline/ hariç tutulur
├── .gitattributes            *.sh/*.py/sdcard/* LF, sdcard/*.ps1 CRLF, *.caffemodel binary
├── config.example.env        Dizüstü launcher ayar örneği (IFACE, CON_NAME, LOCAL_IP, BOT_IP, BOT_USER, SSH_HOST, PORT)
├── install.sh                Linux dizüstü kurulumu: ~/.local/bin/duckie-teleop, ~/.local/share/duckie-teleop/, config.env, isteğe bağlı SSH anahtarı
├── bin/
│   └── duckie-teleop         Linux dizüstü launcher (start|stop|status|ssh): nmcli ile Ethernet, robota scp, konteynerde sunucuyu başlatır
├── docs/                     (Türkçe, git'te izlenmiyor)
│   ├── KURULUM_PLANI.md      SD kart yedek/yama akışı, açılış servisi, yüz tespiti yöntem kararı (2 Ara 2026)
│   ├── YAPILACAKLAR.md       İlk açılış kontrol listesi, Face ID v2 notları, RAM optimizasyonu, sonraki işler
│   └── HRI_YOL_VERME_PLANI.md  "Kim önce geçer" yol verme deneyi planı (9 Ara 2026 onaylı): puanlama, durum makinesi, güvenlik
├── server/
│   ├── duckie_teleop_server.py  Ana sunucu (3050 satır): HTTP + gömülü HTML/JS arayüz + ROS köprüsü + yüz/rota/HRI bağlantıları
│   ├── route_follow.py       Odometri ile waypoint rotası sürme (RouteFollower) + isimli rota deposu (RouteStore)
│   ├── odometry.py           ROS'suz odometri: enkoder tikleri + IMU gyro -> (x, y, heading); gyro işareti/bias öğrenme
│   ├── encounter.py          HRI karşılaşma durum makinesi (EncounterManager): dur, tanı, gözle, kim geçer
│   ├── yield_policy.py       Kişi başı yol verme defteri (YieldBook): son 5 puan, sınıf, good/bad etiketi
│   ├── face_detection.py     ROS'suz yüz tespiti (FaceDetector): YuNet (varsayılan) veya res10 SSD yedek
│   ├── face_identity.py      Tek atış yüz tanıma: SFace embedding (FaceEmbedder), galeri (FaceGallery), kalite kontrolleri
│   ├── person_display.py     Robotun 128x44 OLED ekranı için kareler (PersonDisplay): kişi adı, good/bad animasyonu, WAIT/YOU GO/I GO
│   ├── link_display.py       OLED'de ayrı sayfa (5): arayüz adresi + QR kodu, adres değişince yeniden çizilir (LinkDisplay)
│   ├── qr_code.py            Bağımlılıksız QR kodlayıcı (byte mod, sürüm 1-6, L/M)
│   ├── voice_clips.py        Telefon sesi: gömülü MP3'ler ("Lütfen, siz geçin." / "Bekleyin lütfen, ben geçeceğim." / 12-20 "Teşekkürler, yol verdiğiniz için." ve İngilizceleri *_en), GET /sound/<ad>.mp3
│   ├── ui_lang_en.py         Sayfanın İngilizcesi (Ayarlar → Dil): tam metinler, şablonlar, KEEP; sayfaya JSON olarak gömülür
│   └── __pycache__/          derlenmiş dosyalar (gitignore)
├── models/                   (gitignore; tools/fetch_models.sh ile indirilir)
│   ├── deploy.prototxt                              res10 SSD tanımı
│   ├── res10_300x300_ssd_iter_140000_fp16.caffemodel  res10 yüz dedektörü (~5 MB, yedek)
│   ├── face_detection_yunet_2022mar_cv42.onnx       YuNet, OpenCV 4.2 için dönüştürülmüş (~0.3 MB, varsayılan dedektör)
│   └── face_recognition_sface_2021dec.onnx          SFace yüz tanıma (~37 MB)
├── offline/wheels/           (gitignore) opencv_python_headless-4.5.5.64 aarch64 wheel: konteynerde cv2 yoksa internetsiz kurulum için
├── sdcard/                   SD kart imajı hazırlama + robotta açılışta çalışan dosyalar (bkz. bölüm 10)
│   ├── backup_card.ps1       Kartın salt-okunur tam yedeği (.img.gz + .sha256), Windows yönetici
│   ├── prepare_image.sh      WSL'de imajı aç/bağla/incele/kur/yama çıkar (alt komutlar)
│   ├── blockhash.py          1 MiB blok SHA-1 parmak izi ve değişen blok yaması
│   ├── write_patch.ps1       Yalnızca değişen blokları fiziksel karta yazar ve doğrular, Windows yönetici
│   ├── duckie-hri-setup.service  systemd birimi: her açılışta hri-setup.sh
│   ├── hri-setup.sh          Robot host'unda açılış betiği: dosyaları konteynere kopyala, cv2, self-test, sunucuyu başlat
│   ├── hri.env               hri-setup.sh ayarları (robotta /home/duckie/duckie_teleop/hri.env)
│   ├── hri-test.sh           Robotta doğrudan çalışan self-test sarmalayıcı
│   ├── hri-hotspot.sh        Robotun kendi Wi-Fi hotspot'u (<hostname>-hri, 10.42.0.1) aç/kapa/durum
│   └── hri-ethernet          NetworkManager keyfile: eth0 = 192.168.77.2/24, never-default
├── tools/                    Dizüstü araçları + konteyner içi self-test (bkz. bölüm 10)
│   ├── deploy_to_robot.sh    Kod + modelleri kabloyla robota kopyala, sunucuyu yeniden başlat
│   ├── run_selftest.sh       Dizüstünden host kontrolleri + konteyner içi sensör testleri
│   ├── duckie_selftest.py    Konteyner içi test seti: topics camera tof encoders imu wheels leds button display face faceid
│   ├── fetch_models.sh       Modelleri indir, SHA256 doğrula, YuNet'i cv42'ye dönüştür
│   ├── onnx_legacy_slice.py  ONNX Slice girişlerini attribute'a çevirir (OpenCV 4.2 uyumu; `pip install onnx` gerekir)
│   ├── test_ui_lang.py       İngilizce tablolar tutarlı mı; robotun her Türkçe mesajı sayfanın çeviricisinden (node) Türkçe harf kalmadan geçiyor mu
│   ├── test_route_turns.py   Robotsuz U dönüşü (iki zemin modeli; biri 12-19 gece robot kaydına uydurulmuş), dönüşte sapma, döngü, tanımak için yaklaşma ve fark etme alt sınırı testleri; 12-20: pivot sonrası bekleme, trim öğrenme gecikmesi, döngüde/STOP'ta trim kaydı
│   ├── test_odometry.py      12-20: boşluklu IMU'da odometri (zaman damgası, yamuk, enkoder köprüsü) ve gerçek odometriyle koridor (gerçek konum çizgide mi, trim kaydı)
│   ├── test_display_hold.py  OLED: İyi/Kötü animasyonunun karşılaşmadan sonraki ek süresi
│   ├── test_face_offline.py  Dizüstünde yüz tespiti testi (dosya veya --webcam)
│   ├── test_face_id_offline.py  Yüz tanıma kalibrasyonu (--matrix, --enroll)
│   └── bench_face_id.py      LFW üzerinde tanıma benchmark'ı (eşik taraması, yunet/res10)
└── troubleshooting/
    └── 50-r8169-pm.rules     Realtek r8169 Ethernet D3cold kilitlenmesine karşı udev kuralı (Linux dizüstü)
```

Depoda otomatik test klasörü yok (yalnızca `__pycache__`). Belgelerde geçen `ram-revert.sh` ve `ram-orig-policies.txt` depoda değil, yalnızca robotta (`~/duckie_teleop/`).

---

## 2. Sunucu mimarisi (`server/duckie_teleop_server.py`)

Yalnızca Python stdlib + `rospy` (+ isteğe bağlı `numpy`, `cv2`, `PIL`). Tek dosyada:

| Parça | Satır (yaklaşık) | Görev |
|---|---|---|
| Sabitler / env okuma | 35–82 | Port, bind, yüz/ID/auto-enroll/ekran ayarları, koridor sınırları (0.5–3.0 m), `HEALTH_URL` |
| `HTML_PAGE` | 84–1984 | Gömülü tek sayfa arayüz (CSS + HTML + JS) |
| Sistem bilgisi: `_local_system`, `_health_to_system`, `get_system_info` | 1985–2101 | device-health (`http://127.0.0.1:8085/`) cevabını sadeleştirir; ulaşılamazsa `/proc`, `/sys` yedeği; 2 s önbellek |
| `class TeleopState` | 2104–2748 | Tüm durum: ROS node `web_teleop_server`, publisher/subscriber'lar, watchdog, odometri, rota, yüz döngüsü, galeri, HRI, ekran |
| `read_calibration` / `save_calibration` | 2753–2782 | `odometry.json` (gyro_sign, trim) |
| `route_file_path()` | 2785 | `ROUTE_FILE` env, yoksa `/data/hri/routes.json` (yazılabilirse), yoksa kod yanında |
| `read_kinematics()` | 2795 | `/data/config/calibrations/kinematics/<vehicle>.yaml` veya `default.yaml` (radius, baseline; varsayılan 0.0318 / 0.1) |
| `ThreadedHTTPServer`, `TeleopHandler` | 2811–3021 | HTTP uç noktaları (bölüm 3) |
| `main()` | 3024 | `TeleopState` + sunucu, SIGINT/SIGTERM'de tekerleri durdurur |

`TeleopState` öne çıkanlar:
- **Watchdog**: `WATCHDOG_TIMEOUT = 0.45` s içinde yeni `/cmd` gelmezse tekerlere 0 yayınlar. Tarayıcı hareket sürerken 120 ms'de bir heartbeat gönderir; `blur` ve `visibilitychange` olaylarında durdurur.
- **Yüz döngüsü** (`_face_loop`): `FACE_HZ` hızında son JPEG'i çözer, tespit eder, IoU ile iz (track) tutar, döngü başına en çok bir yüz embed eder (`_recognize_one`), otomatik kayıt (`_auto_enroll`, `Person-1..5`), `faces` JSON'unu ROS'a yayınlar, ekranı günceller. `FACE_ON_DEMAND=1` ise yalnızca sayfa açıkken / topic'e abone varken / ekran veya yol verme açıkken çalışır (`_wants_faces`).
- **Kayıt** (`enroll_face`): 5 iyi kare (en az 3), 8 s zaman aşımı; tek baskın yüz, kalite (yaw, keskinlik, göz arası) kontrolü; aynı yüz başka kodla kayıtlıysa reddeder.
- **Silme** (`delete_face`): galeriden ve YieldBook'tan siler.
- **HRI**: galeri varsa `YieldBook` + `EncounterManager` kurulur; `RouteFollower`'a `gate=self._hri_gate` verilir.
- **Ekran** (`_start_display`): `person_display.PersonDisplay` karelerini `DisplayFragment` (id `hri_person`, REGION_BODY, z=200, ttl=2) olarak yayınlar.
- **Önemli bağımlılık**: `odometry` ve `route_follow` importları try içinde değil, yani zorunlu. Yüz, tanıma, HRI ve ekran ise hata olursa kapanıp loglanır.

### Diğer server modülleri

| Modül | Ana sınıf/fonksiyon | Özet |
|---|---|---|
| `route_follow.py` | `RouteFollower(get_pose, reset_pose, set_wheels, stop_wheels, get_tof, client_alive, trim, on_trim, gate)`: `start(points, speed, loop)`, `stop`, `pause`, `resume`, `active`, `status`, `step`, `trace`; `RouteStore(path)`: `list/save/delete`; `clean_points` | 20 Hz; büyük hatada yerinde dönme (dış teker ileri, 0,45–0,62; açı değişmezse ek itme en çok 0,85; bir dönüş tek yönde biter, 150°'den büyük dönüşler sola), pure pursuit (LOOKAHEAD 0.12 m), gyro sönümleme, sürüklenme trim'i öğrenme (çalışma sonunda kaydedilir; 12-20: döngüde her tur ve STOP'ta da, sürüş başlarken 0,6 s öğrenmez, çizgi kapısı 5 cm; pivottan sonra yön durana kadar en çok 0,5 s bekler). Güvenlik: sayfa 1.5 s yoklamazsa (`CLIENT_TIMEOUT_S`) duraklar, ToF < 0.15 m ileri gitmez, 4 s ilerleme yoksa duraklar ("Takıldı", `resume` ile tekrar dener), STOP (`why: st`) rotayı bitirir; 12-19'dan beri sürüş tuşu rotayı duraklatır (elle devralma), `resume` ile devam. `state_now()` durumu kilit altında okur; `pause(message, stop_wheels)`. En çok 200 nokta, ±10 m, 900 s (loop 4 saat). Gate "slow" iken hız 0.2. Rota deposu en çok 20 rota, isim ≤ 24 karakter. |
| `odometry.py` | `Odometry(radius, baseline, gyro_sign)`: `reset`, `on_ticks`, `on_gyro(gz, now, stamp)`, `state(now)` | Mesafe enkoderden (135 tik/tur), heading gyro'dan; durağanken bias öğrenir ve heading'i dondurur; gyro işaretini gerçek dönüşlerden öğrenir. 12-20: gyro IMU damgasıyla ve yamukla entegre edilir; örnek gecikince yön ve dönüş hızı enkoderlerle köprülenir. Çerçeve: başlangıç (0,0), +y'ye bakıyor. |
| `encounter.py` | `EncounterManager(book, get_faces, get_tof, get_travel, clock, log_path, known)`: `gate(now, turning)` -> `("drive"|"hold"|"slow"|"pause", msg)`, `display_state`, `brief`, `status` | Durumlar: idle -> stop -> (go | observe -> let_pass/pass). 12-19: tanınmayan yüz `identify_m`'den uzaktaysa idle'da "slow" (tanımak için yaklaşma, `brief()['approach']`); robota yürüyen kişide hemen stop. 12-20: yaklaşma herkese (tanınan kişi de) `identify_m`'ye (durma mesafesi) kadar; `_went_sideways` duruş anındaki yüz yerini de kullanır. ENGAGE_M 1.5 m, yol bandı görüntü genişliğinin %20–80'i, en az 1 s duruş, ID bekleme 2 s, gözlem en çok 4 s, karşılaşma en çok 20 s (sonra pause), aynı kişi için 6 s cooldown. Mesafe yüz kutusu yüksekliğinden (FACE_A/FACE_B), yakında ToF. Her karşılaşmayı `encounters.jsonl`'e yazar, YieldBook'a puan işler. ROS yok, saat dışarıdan (test edilebilir). |
| `yield_policy.py` | `YieldBook(path)`: `klass`, `label`, `summary`, `listing`, `record`, `set_score`, `set_enabled`, `remove`, `reset`; `classify`; `default_book_path` | Puanlar 100/50/0, pencere 5, en az 2 karşılaşma; ≥60 yielder/good, ≤40 non_yielder/bad, arası mixed, az veri new. Atomik JSON yazma. |
| `face_detection.py` | `FaceDetector(model_dir, conf, threads, backend)`: `decode`, `detect(jpeg)`, `detect_image(img)`; `.backend`, `.opencv_version` | `FACE_DETECTOR` env (auto/yunet/res10). YuNet 320x240 (~85 ms Nano'da), 5 landmark (`lm`); res10 300x300 (~300 ms). Yüzler normalize x,y,w,h,conf; büyükten küçüğe sıralı. Diske hiçbir şey yazmaz. |
| `face_identity.py` | `FaceEmbedder(model_dir)`: `align`, `crop`, `embed`; `FaceGallery(path, threshold, margin, max_people)`: `enroll`, `enroll_many`, `match`, `mean_similarities`, `remove`, `listing`, `count`, `sample_count`, `valid_code`; `face_quality`, `enroll_quality_problem`, `default_gallery_path`; `GalleryFull` | SFace 128-d, landmark'lı 5 nokta hizalama (FaceRecognizerSF ile aynı). Eşik 0.45 kosinüs, fark payı 0.05, en çok 5 kişi × 5 örnek, kod regex `^[A-Za-z0-9_-]{1,16}$` (isim yasak). Galeri formatı `hri-face-gallery-2`. |
| `person_display.py` | `PersonDisplay(publish, label_of, encounter)`: `update(faces)`, `current`, `step`, `loop`; `render_frame` | 4 FPS, 128x44 mono kare (PIL). good -> OK eli + parıltı, bad -> orta parmak, etiketsiz -> düz yüz, tanınmayan -> soru işareti. Karşılaşmada WAIT (yanıp sönen dur işareti) / YOU GO / I GO. |

---

## 3. HTTP uç noktaları (`TeleopHandler`)

| Yöntem | Yol | Amaç |
|---|---|---|
| GET | `/` (veya `/?...`) | Gömülü HTML arayüz |
| GET | `/status` (`?hidden=1`) | Ana durum JSON'u: `face`, `vehicle`, cmd/exec teker değerleri, `tof_m`, `has_camera`, `odom`, `route`, `hri` (brief). Yan etkileri: `last_poll` (rota sürebilsin), gyro işaretini kaydeder; `hidden=1` yoksa `last_view` (yüz on-demand). Launcher'ın sağlık kontrolü de budur. |
| GET | `/stream` (`?t=...` yalnızca cache kırar) | MJPEG kamera akışı (`multipart/x-mixed-replace`), en çok ~15 FPS |
| GET | `/faces/gallery` | Galeri: `enabled`, `error`, `people` (kod, slot, örnek sayısı, aligned, label, score), `max`, `display`. `deploy_to_robot.sh` hazır olup olmadığını buradan anlar. |
| GET | `/route/trace` | Son rota izinin kayıtları (`t,i,x,y,theta,err,mode,left,right,trim`) |
| GET | `/route/list` | Kayıtlı rotalar |
| GET | `/hri/status` | Yol verme durumu + kişi tablosu (kapalıysa `available: false` + sebep) |
| GET | `/hri/log.csv` | `encounters.jsonl`'in CSV'si (sütunlar: time, person, class, score_before, seen_at_m, person_did, encounter_score, robot, seconds, safety_stop, score_after, label_after) |
| GET | `/system` | Batarya + CPU/RAM/disk/sıcaklık/GPU/JetPack/uptime (device-health veya yerel yedek) |
| POST | `/cmd` | `{"left","right"}` (-1..1 aralığına kırpılır) teker komutu; aktif rota varsa önce rotayı durdurur |
| POST | `/odom/reset` | Odometriyi sıfırla |
| POST | `/route/start` | `{"points":[[x,y],...], "speed":0.3}` ile rotayı başlat |
| POST | `/route/stop` | Rotayı durdur |
| POST | `/route/pause` | Rotayı duraklat |
| POST | `/route/resume` | Rotaya devam |
| POST | `/route/save` | `{"name","points"}` rotayı robota kaydet |
| POST | `/route/delete` | `{"name"}` kayıtlı rotayı sil |
| POST | `/hri/corridor` | `{"length":0.5–3.0, "speed"}` koridor modu: `[[0,L],[0,0]]` döngülü rota |
| POST | `/hri/enable` | `{"enabled": true/false}` yol verme davranışını aç/kapa |
| POST | `/hri/score` | `{"code","index","score": 100/50/0/null}` bir kutunun puanını elle değiştir |
| POST | `/hri/reset` | `{"code"?}` puanları sıfırla (kod yoksa herkes) |
| POST | `/faces/enroll` | `{"code"}` 5 kareyle kayıt (bloklayan, ~2–8 s) |
| POST | `/faces/delete` | `{"code"}` katılımcıyı sil (geri çekilme) |

Not: `docs/HRI_YOL_VERME_PLANI.md` bölüm 9'daki `/hri/config` uç noktası kodda yok; gerçekte `/hri/enable`, `/hri/score`, `/hri/reset` ve `/hri/corridor` var. Kimlik doğrulama yok: ağa erişen herkes sürebilir.

---

## 4. ROS konuları

`<veh>` = `VEHICLE_NAME` env, yoksa `socket.gethostname()` (robotta `chicken`). Node adı: `web_teleop_server` (anonymous).

| Yön | Konu | Tip | Kullanım |
|---|---|---|---|
| Yayın | `/<veh>/wheels_driver_node/wheels_cmd` | `duckietown_msgs/WheelsCmdStamped` | Teker komutu (teleop, rota, watchdog stop) |
| Yayın | `/<veh>/face_detector/faces` | `std_msgs/String` (JSON `{"t", "faces":[{x,y,w,h,conf,lm?,id?,sim?}]}`) | Yüz tespiti/tanıma sonucu |
| Yayın | `/<veh>/display_driver_node/fragments` | `duckietown_msgs/DisplayFragment` | OLED ekran karesi (FACE_DISPLAY=1 ve galeri varken) |
| Abone | `/<veh>/wheels_driver_node/wheels_cmd_executed` | `WheelsCmdStamped` | HUD'da uygulanan teker hızları |
| Abone | `/<veh>/camera_node/image/compressed` | `sensor_msgs/CompressedImage` | MJPEG akışı + yüz girdisi |
| Abone | `/<veh>/front_center_tof_driver_node/range` | `sensor_msgs/Range` | Ön ToF (0–5 m geçerli) |
| Abone | `/<veh>/left_wheel_encoder_node/tick`, `/<veh>/right_wheel_encoder_node/tick` | `duckietown_msgs/WheelEncoderStamped` | Odometri mesafesi |
| Abone | `/<veh>/imu_node/data` | `sensor_msgs/Imu` | Odometri heading (gyro z) |

`tools/duckie_selftest.py` konu adlarını çalışırken ROS'tan bulur (sonek eşleme); LED, buton ve ekran konularını da test eder. YAPILACAKLAR.md'ye göre RAM optimizasyonundan sonra `wheels_cmd`'e yalnız teleop yayın yapıyor; LED servisi (`led_emitter_node`) durdurulduğu için self-test'te `leds` FAIL beklenir.

---

## 5. Yapılandırma / env değişkenleri

### Sunucu (konteyner içinde, `hri-setup.sh` `docker exec -e` ile geçirir)

| Değişken | Varsayılan | Anlam |
|---|---|---|
| `TELEOP_PORT` | 8888 | HTTP portu |
| `TELEOP_BIND` | 0.0.0.0 | Dinleme adresi (hri.env'de 0.0.0.0 = Ethernet + hotspot; `192.168.77.2` = yalnızca kablo) |
| `VEHICLE_NAME` | hostname | ROS namespace |
| `FACE_DETECT` | 1 | Yüz tespiti aç/kapa |
| `FACE_MODEL_DIR` | `<kod>/models` | Model klasörü |
| `FACE_DETECTOR` | auto | (face_detection.py) yunet/res10 seçimi |
| `FACE_HZ` | 4 | Tespit/s |
| `FACE_THREADS` | 2 | OpenCV thread sayısı |
| `FACE_ON_DEMAND` | 1 | Yalnızca ihtiyaç varken tespit |
| `FACE_ID` | 1 | Yüz tanıma aç/kapa |
| `FACE_ID_THRESHOLD` | 0.45 | Kosinüs eşiği |
| `FACE_ID_REFRESH_S` | 4 | Tanınmış yüzü yeniden kontrol aralığı |
| `FACE_AUTO_ENROLL` | 1 | Tanınmayan yüzleri otomatik `Person-N` olarak kaydet |
| `FACE_GALLERY` | `/data/hri/face_gallery.json` | Galeri yolu |
| `FACE_DISPLAY` | 1 | OLED kişi ekranı |
| `LINK_DISPLAY` | 1 | OLED adres + QR sayfası (sayfa 5) |
| `HEALTH_URL` | `http://127.0.0.1:8085/` | Duckietown device-health servisi |
| `ROUTE_FILE` | `/data/hri/routes.json` | Rota dosyası (`odometry.json` aynı klasöre yazılır) |
| `MALLOC_ARENA_MAX=2`, `OPENBLAS_NUM_THREADS=1` | | hri-setup.sh RAM için verir |

### Robot host'u: `/home/duckie/duckie_teleop/hri.env` (kaynağı `sdcard/hri.env`)
`AUTOSTART_TELEOP=1`, `TELEOP_BIND=0.0.0.0`, `TELEOP_PORT=8888`, `FACE_DETECT=1`, `FACE_ID=1`, `FACE_ID_THRESHOLD=0.45`, `FACE_HZ=4`, `FACE_THREADS=2`, `FACE_ON_DEMAND=1`, `FACE_AUTO_ENROLL=1`, `RUN_SELFTEST=1`. hri-setup.sh ayrıca `CONTAINER=duckiebot-interface` ve `HRI_QUICK` (1 = self-test atla; deploy aracı kullanır) okur. `prepare_image.sh install` var olan `hri.env`'nin üzerine yazmaz; `deploy_to_robot.sh` ona hiç dokunmaz.

### Diğer
- `hri-hotspot.sh`: `HOTSPOT_SSID` (varsayılan `<hostname>-hri`, yani `chicken-hri`), adres 10.42.0.1/24.
- `prepare_image.sh`: `GZ` (varsayılan `/mnt/c/Users/<kullanıcı>/robo_yedek.img.gz`), `WORK` (`/var/tmp/duckie-sd`), `PATCH_DIR` (`/mnt/c/Users/<kullanıcı>/duckie_sd_patch`), `CARD_SIZE` (63864569856).
- Dizüstü launcher, `run_selftest.sh` ve `deploy_to_robot.sh`: `~/.config/duckie-teleop/config.env` (`IFACE`, `CON_NAME=duckiebot-eth`, `LOCAL_IP=192.168.77.1/24`, `BOT_IP=192.168.77.2`, `BOT_USER=duckie`, `SSH_HOST=duckie`, `PORT=8888`).

### Gizli bilgiler (değerler buraya kopyalanmadı)
- Robotun `duckie` kullanıcı şifresi depoda yok; SSH'de sorulur. `install.sh` `~/.ssh/id_ed25519_duckie` anahtarı ve `~/.ssh/config` içinde `Host duckie` girdisi oluşturabilir.
- Hotspot şifresi depoda yok: `hri-hotspot.sh on [şifre]` verilen ya da rastgele üretilen şifreyi konsola basar ve robotta NetworkManager bağlantısında (`hri-hotspot`, `/etc/NetworkManager/system-connections/` altında, root) saklar.
- `sdcard/hri-ethernet` şifre içermez (kablolu, statik IP).

---

## 6. Arayüz sekmeleri (gömülü HTML)

Başlık her sekmede görünür: robot adı, batarya rozeti, bağlantı rozeti, üstte STOP. Sekme seçimi adres hash'inde (`#route` gibi) tutulur; telefonda sekmeler alt uygulama çubuğuna dönüşür. Klavye (WASD/oklar, Space, +/-, Q/E) her sekmede çalışır. Kamera kutusu yalnızca `drive` ve `faces` sekmelerinde açılır (`CAMERA_TABS`). Durum yoklaması 400 ms, Route sekmesinde 200 ms; `/system` 2 s'de bir.

| Sekme (id) | İçerik |
|---|---|
| **Drive** (`tab-drive`) | Kamera + yüz kutusu overlay (`faceOverlay`), HUD (Left/Right Wheel, Front ToF, Faces), D-pad, hız kaydırıcı (0.15–0.80, varsayılan 0.35), STOP (Space) |
| **Route** (`tab-route`) | Rota kartı (Start/Pause, Add points / Draw, Undo, Clear; hazır şekiller Square, Triangle, Circle, Out & back, Figure 8; Shape size 0.3–2.0 m; Route speed 0.15–0.50); Map kartı (canvas, X/Y/Heading/Distance, Reset position, Clear trail); **Who goes first** HRI kartı (`hriCard`: Yield behaviour aç/kapa, Start corridor + Corridor length 0.5–3.0 m, kişi başı 5 puan kutusu, son karşılaşmalar, Download log (CSV), Reset scores); Saved routes (isim + Save, liste) |
| **Faces** (`tab-faces`) | Kamera + Face ID kartı: katılımcı kodu + Enroll, kayıtlı kişi listesi (× ile sil, label/score, gerekirse "re-enroll") |
| **System** (`tab-system`) | Battery & System: Battery %, Power/şarj, Time Left, Battery Temp, CPU, CPU Temp, RAM, disk, GPU vb. (`/system`) |

---

## 7. Veri dosyaları

Robotta `/data` host'a bağlı kalıcı alandır (`/data/hri/` yeniden başlatmalarda korunur). Yazılabilir değilse dosyalar kod klasörüne (`/tmp/duckie_teleop/`) düşer ve konteyner yeniden yaratılınca kaybolur.

| Dosya | Yazan | İçerik |
|---|---|---|
| `/data/hri/face_gallery.json` | `face_identity.FaceGallery` | `{"format":"hri-face-gallery-2","model","note","people":{code:{"enrolled","aligned","slot","samples":[[128 float]...]}}}`: yalnızca embedding + takma kod, görüntü yok |
| `/data/hri/yield_history.json` | `yield_policy.YieldBook` (galeri ile aynı klasör) | `{"enabled", "people":{code:{"scores":[...≤5],"encounters":n}}, "saved"}` |
| `/data/hri/encounters.jsonl` | `encounter.EncounterManager` | Karşılaşma başına bir JSON satırı (CSV sütunlarıyla aynı alanlar) |
| `/data/hri/routes.json` | `route_follow.RouteStore` | `{"isim": [[x,y],...]}` (en çok 20 rota) |
| `/data/hri/odometry.json` | `save_calibration` | `{"gyro_sign": ±1, "trim": float}` |
| `/data/config/calibrations/kinematics/<veh>.yaml` | Duckietown (yalnızca okunur) | `radius`, `baseline` |
| `/home/duckie/duckie_teleop/hri-setup.log` (veya `hri-setup-<user>.log`) | hri-setup.sh | Açılış logu |
| `/home/duckie/duckie_teleop/selftest-boot.log` | hri-setup.sh | Açılıştaki motorsuz self-test çıktısı |
| `/tmp/duckie_teleop.log` (konteyner içinde) | sunucu stdout/stderr | Sunucu logu (`docker exec duckiebot-interface cat /tmp/duckie_teleop.log`) |
| Dizüstü: `C:\Users\<kullanıcı>\robo_yedek.img.gz` (+ `.sha256`) | backup_card.ps1 | 2 Ara 2026 kart yedeği; kartı eski hâline döndürmek için |
| Dizüstü: `C:\Users\<kullanıcı>\duckie_sd_patch\{blocks.bin,index.csv}` | prepare_image.sh diff | Karta yazılacak blok yaması |

---

## 8. Kurulum ve başlatma akışı

### A. Robotta kalıcı kurulum (SD kart yolu, ana yol)
1. `sdcard/backup_card.ps1` ile kartın yedeği alındı.
2. WSL'de `sdcard/prepare_image.sh unpack → extend → hash → mount → inspect → install → umount → diff`. `install` şunları yapar:
   - `server/*.py` + `tools/duckie_selftest.py` → `/home/duckie/duckie_teleop/`
   - `hri-setup.sh`, `hri-test.sh` (0755); `hri.env` (yalnızca yoksa); `models/*` → `models/`; `offline/wheels/*.whl` → `wheels/`; tüm deponun kopyası → `src/`
   - `duckie-hri-setup.service` → `/etc/systemd/system/` ve `multi-user.target.wants` symlink'i
   - `hri-ethernet` → `/etc/NetworkManager/system-connections/hri-ethernet` (root, 0600)
3. Windows yönetici PowerShell: `sdcard\write_patch.ps1 -Check`, sonra `-Apply` (yalnızca değişen 1 MiB bloklar; 2 Ara'da 118, 8 Ara'da 124 blok yazıldı).

### B. Her açılışta
`duckie-hri-setup.service` (After=docker.service, Type=simple, Restart=no) → `/bin/bash /home/duckie/duckie_teleop/hri-setup.sh` (root olarak):
1. Docker'ı bekler (en çok 5 dk); `ros` ve `duckiebot-interface` çalışmıyorsa başlatır.
2. `~/duckie_teleop/*.py` ve `models/` → konteynerde `/tmp/duckie_teleop/`.
3. `import cv2, numpy` başarısızsa karttaki wheel'i `pip3 install --no-deps --no-index` ile kurar (robotta OpenCV 4.2 zaten var).
4. `camera_node/image/compressed` konusu görünene kadar bekler (en çok 3 dk).
5. `RUN_SELFTEST=1` ise `duckie_selftest.py topics camera tof encoders imu leds button display face faceid` → `selftest-boot.log`.
6. `AUTOSTART_TELEOP=1` ise ve sunucu çalışmıyorsa (`pgrep -f '[p]ython3 /tmp/duckie_teleop.*server.py'`): `TELEOP_BIND` 0.0.0.0 değilse o IP gelene kadar bekler, sonra env'lerle `docker exec -d ... python3 /tmp/duckie_teleop/duckie_teleop_server.py > /tmp/duckie_teleop.log`.

Erişim: kablo `http://192.168.77.2:8888` (dizüstü Ethernet'i elle 192.168.77.1/24, ağ geçidi boş). Robot hotspot'u `http://10.42.0.1:8888` (`chicken-hri`). Başka bir hotspot'a bağlıysa o ağdaki robot IP'si (TELEOP_BIND=0.0.0.0 olduğu için).

### C. Kodu sonradan güncellemek (kart çıkarmadan)
`bash tools/deploy_to_robot.sh` (Git Bash/WSL/Linux): `server/*.py`, `duckie_selftest.py`, `hri-setup.sh`, `hri-test.sh` → `~/duckie_teleop/`; modelleri yalnızca SHA256 farklıysa gönderir; sunucuyu `pkill` ile durdurur, `HRI_QUICK=1 setsid nohup bash hri-setup.sh` ile yeniden başlatır; `/faces/gallery` cevap verene kadar 90 s bekler. `hri.env`'ye ve `/data/hri`'ye dokunmaz. Varsayılan hedef `BOT_IP=192.168.77.2`; başka IP için `config.env` ya da env ile `BOT_IP` verilmeli.

### D. Eski / Linux dizüstü yolu
`install.sh` + `duckie-teleop start`: nmcli `duckiebot-eth` profili, ping, `/status` kontrolü; sunucu yoksa `duckie_teleop_server.py`, `face_detection.py`, `face_identity.py` ve modelleri `~/duckie_teleop/`'a scp eder, `docker cp ~/duckie_teleop/. duckiebot-interface:/tmp/duckie_teleop/` yapar ve sunucuyu başlatır.
**Dikkat:** `install.sh` ve `bin/duckie-teleop` yalnızca bu 3 .py dosyasını taşıyor. Sunucu `odometry` ve `route_follow`'u zorunlu import ediyor (`encounter`, `yield_policy`, `person_display` ise isteğe bağlı). SD kartlı robotta `~/duckie_teleop/` bu dosyaları zaten içerdiği için çalışır, ama temiz bir robotta bu yol sunucuyu başlatamaz. Güncel yol `deploy_to_robot.sh`.

---

## 9. (Ek) Önemli notlar / tuzaklar
- Hareket testleri (`wheels --motion`) yalnızca robot kutu üstündeyken, tekerlekler havadayken yapılmalı. Robottaki butona uzun basmak robotu kapatabilir.
- Sol teker zayıf (rota takibinde biliniyor), trim öğrenmesi bunu telafi ediyor.
- RAM optimizasyonu (8 Ara): 8 Duckietown konteyneri durduruldu (car-interface, rosbridge-websocket, dashboard, portainer, code-api, files-api, device-online, device-proxy), zram açık. Geri almak için robotta `bash ~/duckie_teleop/ram-revert.sh`.
- Etik: otomatik kayıt kameranın önüne gelen herkesin embedding'ini saklar; kapatmak için `FACE_AUTO_ENROLL=0`.
- Çalışma ağacında `bin/duckie-teleop` exec bitini kaybetmiş (100755 → 100644, Windows checkout).

---

## 10. sdcard/ ve tools/ betikleri

### sdcard/

| Betik | Ne yapar | Ne zaman |
|---|---|---|
| `backup_card.ps1` | Kartı salt-okunur açıp tüm diski `.img.gz` + `.sha256` olarak yedekler; disk boyutu 63864569856 ve SD/USB/MMC değilse durur; var olan dosyanın üzerine yazmaz; en az 25 GB boş alan ister | Karta yazmadan önce, yönetici PowerShell |
| `prepare_image.sh <adım>` | `unpack` (gz → seyrek img + SHA doğrulama), `extend` (kart boyutuna sıfırla doldur), `hash`, `mount` (APP ext4 loop), `inspect` (L4T, hostname, konteynerler, cv2), `install` (yükü kur, servisi etkinleştir), `umount` (+ `e2fsck -fn`), `diff` (yama), `clean` (img'yi sil) | Kartı yeniden yamalamak gerektiğinde, WSL root: `wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/.../sdcard/prepare_image.sh <adım>` |
| `blockhash.py` | `hash IMG HASHFILE` / `diff IMG HASHFILE OUTDIR`: 1 MiB blok SHA-1, değişenleri `blocks.bin` + `index.csv` olarak çıkarır | prepare_image.sh içinden |
| `write_patch.ps1 -Check / -Apply` | Hedef blokların karttaki hali yedekle aynı mı kontrol eder, sonra yazar ve geri okuyarak doğrular; `-DiskNumber` (varsayılan 1), `-TargetFile` test modu | Yama hazır olunca, yönetici PowerShell |
| `duckie-hri-setup.service` | systemd birimi, açılışta hri-setup.sh'ı çalıştırır | Kartta kurulu; `systemctl status duckie-hri-setup.service` |
| `hri-setup.sh` | Açılış kurulumu (bölüm 8B); idempotent | Her açılışta otomatik; deploy aracı `HRI_QUICK=1` ile yeniden çalıştırır |
| `hri.env` | hri-setup.sh ayarları | Robotta düzenlenir, sonra yeniden başlat veya deploy et |
| `hri-test.sh [host] [testler] [--interactive] [--motion]` | Robotta host kontrolleri (model, L4T, RAM, disk, eth0/wlan0, servis, konteynerler, cv2/numpy/rospy, sunucu çalışıyor mu) + konteyner içi `duckie_selftest.py` | Robota SSH ile girildiğinde veya dizüstü yokken |
| `hri-hotspot.sh on [şifre] / off / status` | wlan0'da AP modunda `<hostname>-hri` hotspot'u (WPA2, kanal 6, 10.42.0.1/24, autoconnect öncelik 100); `sudo -n` ister | Kablosuz erişim gerektiğinde. Not: hotspot açıkken wlan0 kayıtlı Wi-Fi ağlarına bağlanmaz |
| `hri-ethernet` | eth0'a statik 192.168.77.2/24 veren NM keyfile (never-default, may-fail) | prepare_image.sh install ile kurulur; geri almak için dosyayı silmek yeterli |

### tools/

| Betik | Ne yapar | Ne zaman |
|---|---|---|
| `deploy_to_robot.sh [--no-restart]` | Kod + modelleri kabloyla gönderir, sunucuyu yeniden başlatır (bölüm 8C) | Kod değişikliğinden sonra (ana güncelleme yolu) |
| `run_selftest.sh [host] [testler] [--interactive] [--motion]` | Dizüstünden SSH ile host kontrolleri; test dosyalarını kopyalayıp konteynerde `duckie_selftest.py` çalıştırır | Robotun sağlığını dizüstünden kontrol ederken |
| `duckie_selftest.py` | Konteyner içi testler: `topics camera tof encoders imu wheels leds button display face faceid`; `wheels` yalnızca `--motion` ile sürer ve her zaman stop ile biter; `faceid` galeriyi değiştirmez | run_selftest.sh, hri-test.sh ve açılış tarafından |
| `fetch_models.sh` | deploy.prototxt, res10, SFace, YuNet indirir + SHA256 doğrular; YuNet'ten `_cv42.onnx` üretir | Temiz klonda `models/` boşken (install.sh gerekirse çağırır) |
| `onnx_legacy_slice.py SRC DST` | ONNX Slice (opset 10+) → opset-9 attribute biçimi | fetch_models.sh içinden; yeni bir ONNX modeli OpenCV 4.2'ye taşırken |
| `test_face_offline.py img... / --webcam [--conf]` | Dizüstünde yüz tespiti | Dedektörü robotsuz denerken |
| `test_face_id_offline.py --matrix ... / --enroll P01 ref probe...` | Benzerlik matrisi ve tek atış kayıt denemesi; hiçbir şey kaydetmez | Eşik kalibrasyonu |
| `bench_face_id.py <lfw_funneled> [--trials] [--pipelines yunet,res10]` | LFW üzerinde doğruluk / karışma / yabancı kabul oranları, eşik taraması | Tanıma yöntemini veya eşiği değiştirince |

---

## 11. Git durumu

Dal: `main` @ `396fe5e` (upstream / remote tanımlı değil). Tek commit var. Bunun üzerindeki bütün HRI/yüz/rota/sdcard çalışması commit'lenmemiş: `duckie_teleop_server.py` için +2639 satır diff, yeni modüller ve klasörler untracked.

`git log --oneline -n 30`:
```
396fe5e Initial commit: Duckiebot plug-and-play web teleop
```

`git status --short`:
```
 M .gitignore
 M README.md
 M bin/duckie-teleop
 M install.sh
 M server/duckie_teleop_server.py
?? .gitattributes
?? docs/
?? models/
?? sdcard/
?? server/encounter.py
?? server/face_detection.py
?? server/face_identity.py
?? server/odometry.py
?? server/person_display.py
?? server/route_follow.py
?? server/yield_policy.py
?? tools/
```
(`models/` untracked görünse de içindeki `.onnx` ve `.caffemodel` dosyaları gitignore'da; yalnızca `deploy.prototxt` eklenebilir. `offline/` tamamen gitignore'da. `git diff --stat`: 5 dosya, +2573 / −129.)
