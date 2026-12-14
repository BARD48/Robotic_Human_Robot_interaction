# Bölüm s1 — Teleop + yüz tespiti/tanıma + SD kart yaması (transcript: s1_teleop.txt)

Kapsam: transcript fiilen yalnızca **2026-12-02** tarihini kapsıyor (15:51 → 22:14 başlık saatleri). 12-03/12-04'e ait mesaj bu dosyada yok.

**Saat notu:** Transcript başlıklarındaki saatler UTC görünüyor; araç çıktılarındaki yerel saat (Türkiye, UTC+3) 3 saat ileride. Örn. başlık 18:33 = kart yazımı yerel 21:33 (`docs/YAPILACAKLAR.md` "21:33'te yazıldı" diyor); başlık 17:43 = yerel 20:43. Aşağıda başlık saati verilir, gerekirse yerel saat parantez içinde "(yerel …)".

Repo: `C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop` (git; bu bölümde **hiçbir şey commit edilmedi**).
Ders/proje: AID 466 HRI dönem projesi, öneri PDF'i `C:\Users\<kullanıcı>\Downloads\AID466_Proposal_Murat_Dinc_Baha_Ozsoy.pdf`, başlık "This Time, I Will Wait" (History-Aware Yielding with a Low-Cost Mobile Robot). Ekip: Murat Dinç ve Baha Özsoy.

---

## 1. Zaman çizelgesi

- **2026-12-02 15:51** — Kullanıcı (öneri PDF'i ekli): yedekleme bitince Duckiebot'a face detection ve ilgili gereksinimler kurulacak; yedek "10'da" (22:00) bitecek gibi, kontrol et; HRI dersi sunumu var, klavyeyle hareket (teleop) kodu mevcut; şimdi araştırma/planlama, sonra "mini SSD"ye ve Duckiebot özelliklerine göre kurulum.
  - Asistan durumu inceledi: 59.5 GB SD kart takılı (Disk 1, `\\.\PhysicalDrive1`), başka bir Claude oturumu yedeği yürütüyor/izliyor (`yedek.log`, betik `yedekle.ps1`, çıktı `C:\Users\<kullanıcı>\robo_yedek.img.gz`).
  - Repo okundu: `README.md`, `install.sh`, `config.example.env`, `bin/duckie-teleop`, `troubleshooting/50-r8169-pm.rules`, `server/duckie_teleop_server.py`.
  - Web araştırması (Duckiebot DB21M/DB21J, daffy, OpenCV).
  - OpenCV res10 SSD yüz modeli indirildi (`models/deploy.prototxt`, `models/res10_300x300_ssd_iter_140000_fp16.caffemodel`), `server/face_detection.py` yazıldı.
- **15:54** — Kullanıcı (araya): "ve sensorler sistemlerin her biri için test kodu da yaz". Yüz tespiti lena.jpg'de 1 yüz (conf 0.998, 62 ms), fruits.jpg'de 0 yüz.
- **15:55** — `tools/duckie_selftest.py`, `tools/run_selftest.sh`, `tools/fetch_models.sh`, `tools/test_face_offline.py` yazıldı; sahte ROS (mock rospy) ile self-test: topics/camera/face PASS, wheels SKIP.
- **15:57–15:58** — git'te dokunulmamış dosyaların "M" görünmesi incelendi (mode değişikliği), `.gitattributes` eklendi (LF sabit). `docs/KURULUM_PLANI.md` (Türkçe plan, ekip arkadaşıyla paylaşım için) yazıldı, README'ye bölüm eklendi. Proje hafızası yazıldı: `C:\Users\<kullanıcı>\.claude\projects\c--Users-<kullanıcı>-Downloads-duckiebot-teleop\memory\hri-duckiebot-project.md` + `MEMORY.md`.
  - Rapor: yedek 18:56 (yerel) %13.5, ~4 MB/s, tahmini bitiş ~22:25. Öneri metni Arduino robot anlatıyor, elde Duckiebot var (uyumsuzluk). Yüz tespiti için OpenCV DNN seçildi.
- **15:59** — Kullanıcı: "kurulum sadece ssd karta yapılacak sonrasında ssd kartı robota takacağım" → kurulum SD kart dizüstündeyken karta yapılacak.
- **16:00–16:01** — WSL kontrol (Ubuntu-24.04 + docker-desktop, WSL 2.7.3.0); aarch64 OpenCV wheel indirildi (pip SOCKS proxy hatası → curl + SHA256 doğrulama).
- **16:01–16:04** — Teleop arayüzüne yüz kutusu overlay'i ve 4. HUD istatistiği "Faces" eklendi (`ui-consistency:adjusting` skill süreciyle); sunucuya tespit thread'i + ROS topic; launcher yeni klasör düzenine (`/tmp/duckie_teleop/`) geçirildi; headless Chrome ile ekran görüntüsü kontrolü; `TELEOP_BIND` env eklendi.
- **16:05–16:09** — Açılış servisi dosyaları (`sdcard/hri-setup.sh`, `sdcard/hri.env`, `sdcard/duckie-hri-setup.service`), imaj hazırlama (`sdcard/prepare_image.sh`, `sdcard/blockhash.py`) ve Windows yama yazıcısı (`sdcard/write_patch.ps1`) yazıldı; sahte kart imajında uçtan uca prova (36 blok yaması, beklenen hash ile birebir; kurcalanmış kart reddedildi); sahte docker ile açılış betiği provası.
- **16:09–16:12** — UI değişikliği ayrı denetçi ajanla doğrulandı (kalibrasyon kopyası + gerçek sayfa), 3 bulgu düzeltildi. Plan belgesi bölüm 4–5 "önce karta kur, sonra robota tak" akışına göre yeniden yazıldı. `offline/` gitignore'a eklendi. Rapor: yedek 19:09 (yerel) %18.5, bitiş ~22:30.
- **17:07** — Bağlam sıkıştırma (compact summary).
- **17:43 (yerel 20:43)** — Kullanıcı: "yedek ne kadar kaldı". Yedek **yerel 20:37'de bitmiş** (2 sa 14 dk), `robo_yedek.img.gz` 12,530,918,255 bayt (~11.67 GB), `robo_yedek.img.gz.sha256` oluşmuş. `prepare_image.sh unpack` arka planda başlatıldı.
- **17:45** — Yedek 63,861,073,920 bayt okumuş; kart 63,864,569,856 bayt → sonda ~3.3 MB (3414 KiB) yedekte yok. Plan belgesinde blok sayısı geçici olarak 60903 yapıldı (sonra 60906'ya geri alındı).
- **17:49** — Kullanıcı: "tamam devam et, bitince haber ver".
- **17:55** — unpack bitti (548 s, 116 MB/s), SHA-256 eşleşti (`OK: image matches the card backup`). `hash` 60903 blok.
- **17:57–18:00** — `mount` "no ext4 partition found" verdi → GPT tablosu imaj kısalığı yüzünden okunamıyor; son kısmın APP bölümünün sonu olduğu ve boş olduğu doğrulandı; `prepare_image.sh`'e `extend` adımı eklendi (imaj sıfırlarla kart boyutuna tamamlanıyor). Yeniden hash: **60906 blok**; APP `/dev/loop0p1` bağlandı.
- **18:00–18:03** — Salt-okunur inceleme (`inspect` + scratchpad `inspect2..5.sh`): robot DB21M, Jetson Nano, L4T R32.4.4, Ubuntu 18.04.5, hostname `chicken`; OpenCV 4.2 (dnn dahil) `duckiebot-interface` imaj katmanında mevcut; robotta sabit Ethernet IP **yok**, sadece Wi-Fi profilleri; NetworkManager eth0'ı yönetiyor (DHCP). WSL boşta kapanıp mount düşüyordu → `wsl ... sleep 14400` arka plan işlemi.
  - Karar: karta `sdcard/hri-ethernet` NetworkManager profili eklendi (eth0 → 192.168.77.2/24, never-default).
- **18:03–18:05** — `install` → `umount` (e2fsck temiz) → `diff`: 68 blok (68 MiB). Yamanın kartın doldurulmuş son kısmına ve APP öncesi bölümlere dokunmadığı doğrulandı.
- **18:06** — Plan belgesi bulgularla güncellendi; hafıza güncellendi. Kullanıcıdan karta yazma onayı istendi.
- **18:11** — Kullanıcı: "karta kodlar da mı yazılacak sistemi kontrol eden test kodlarını da istiyorum" → `sdcard/hri-test.sh` (robotta tek komutla test) + `~/duckie_teleop/src/` (tüm kaynak kopyası) eklendi; sahte docker ile denendi; `src/` izinleri (777) düzeltildi.
- **18:14** — Yama yeniden: **118 blok (118 MiB)**, fsck temiz, hepsi APP içinde.
- **18:15** — Öneri PDF'i okundu (bölüm 5.2): yol verme kararı/geçmiş mantığı henüz yazılmadı; iki seçenek sunuldu (kartı şimdi yaz / önce kontrolcüyü yaz).
- **18:32** — Kullanıcı: "Kartı şimdi yazmak (önerim)… bunu yaz".
- **18:33–18:34 (yerel 21:33)** — `write_patch.ps1 -Apply` UAC ile yönetici olarak çalıştırıldı; ön-durum kontrolü geçti, 118 blok yazıldı ve geri okunarak doğrulandı, 16 saniye. Log: `C:\Users\<kullanıcı>\duckie_sd_patch\write.log`.
  - Kullanıcıya talimat: kartı robota tak, Ethernet kablosu, dizüstü Ethernet elle 192.168.77.1/255.255.255.0 (ağ geçidi boş), robotu aç, 2–3 dk sonra `http://192.168.77.2:8888`.
- **18:46** — Kullanıcı: ilk açılış kontrol maddelerini "yapılacaklar olarak kaydet" → `docs/YAPILACAKLAR.md` oluşturuldu.
- **18:55** — Kullanıcı: "dst diye bir şey var mı" → dts (Duckietown Shell) açıklandı; robot için gerekmiyor. Kullanıcı: "mini ssd de var mı onu sormuştum" → imajda arandı, **kartta dts yok** (gerekmiyor da).
- **18:59–19:01** — Kullanıcı: "tamam dizüstüne kur" → WSL Ubuntu-24.04'e `pipx` + `duckietown-shell 6.2.27` kuruldu (`/home/<kullanıcı>/.local/bin/dts`). İlk çalıştırma etkileşimli (dağıtım seçimi: daffy) → kullanıcı kendisi yapmalı.
  - Aynı yanıtta "one shot face detection" iki anlamı açıklandı: (1) single-shot tespit zaten var (res10 SSD); (2) tek örnekten yüz tanıma yok, öneri ve etik açısından engeller var.
- **19:07** — Kullanıcı: tek örnekten yüz tanımayı "yapalım, bunun için etik izni aldık".
- **19:08–19:13** — Kalıcı depolama araştırıldı (`duckiebot-interface` bind'ları: `/data:/data:rw`, `/tmp:/tmp:rw`, avahi socket; Network host, Privileged True). WSL'de Python 3.8 + OpenCV 4.2.0.34 + numpy 1.17.4 test ortamı (`~/cv42/.venv`, uv ile). OpenFace `nn4.small2.v1.t7` denendi → Obama/Biden karıştı → **SFace** (`face_recognition_sface_2021dec.onnx`) seçildi. `server/face_identity.py`, `tools/test_face_id_offline.py` yazıldı; sunucuya Face ID entegrasyonu + HTTP uç noktaları.
- **19:13–19:21** — UI: "Face ID" kayıt paneli + kutulara kimlik etiketi (`ui-consistency` süreci, kalibre edilmiş ayrı denetçi, 2 tur). `duckie_selftest.py`'ye `faceid` testi; `hri-setup.sh`, `hri.env`, `bin/duckie-teleop`, `tools/run_selftest.sh`, `install.sh` güncellendi; yeni `tools/deploy_to_robot.sh`. Statik kontroller (bash -n, CRLF yok, py_compile 3.8, `node --check` JS). Sunucu uçtan uca test 19/19 PASS. README, YAPILACAKLAR, hafıza güncellendi ("sadece tespit" kuralı kaldırıldı → "face recognition added with ethics approval (no images stored)").
- **19:22** — Rapor: Face ID eklendi ama **robotta yok** (kart daha önce yazıldı); robot açılınca kabloyla `bash tools/deploy_to_robot.sh` ile gidecek.
- **22:13–22:14** — WSL'i açık tutan `sleep 14400` işlemi bitti; imaj o an bağlı değildi, etkisi yok. Açılmış imaj (`/var/tmp/duckie-sd/robo.img`) WSL'de duruyor; robot sorunsuz açılınca `clean` ile silinecek.

---

## 2. Donanım ve ağ

**Robot**
- Duckiebot **DB21M**, `robot_type: duckiebot`, `robot_hardware: jetson_nano`, `robot_configuration: DB21M` (kaynak: imajdaki `/data/config/robot_hardware`, `robot_configuration`). (İlk tahmin DB21J'ydi; imajdan DB21M olduğu kesinleşti.)
- Hostname / vehicle adı: **`chicken`**. Kullanıcı: `duckie` (uid/gid 1000:1000, `/home/duckie`).
- Jetson Nano 2 GB mı 4 GB mı: bu bölümde **belirlenmedi** (ilk açılışta `hri-test.sh host` / `run_selftest.sh host` gösterecek).
- L4T **R32.4.4** (GCID 23942405, BOARD t210ref, aarch64, 2020-10-16), **Ubuntu 18.04.5 LTS**.
- Disk: APP bölümünde 59G'nin ~29G'si kullanılıyor/boş (`disk : 29G 59G`; asistan "29 GB boş yer var" dedi).
- Yazılım: Duckietown **daffy**, ROS Noetic Docker konteynerlerinde: `ros` ve `duckiebot-interface` (host network). `duckiebot-interface`: Privileged, bind'lar `/data:/data:rw`, `/tmp:/tmp:rw`, `/var/run/avahi-daemon/socket`.
- `duckiebot-interface` içinde **OpenCV 4.2** (python3-opencv, py3.8; `libopencv_core.so.4.2.0`, `libopencv_dnn.so.4.2.0`) zaten var → indirilen wheel sadece yedek.
- Konteyner Python'u 3.8.
- Sensörler/alt sistemler (self-test kapsamı): kamera, ön ToF (Range), tekerlek enkoderleri, IMU, tekerlek motorları, LED'ler (`led_emitter_node/set_pattern` ChangePattern servisi), buton, ekran (OLED display). LED/buton/ekran topic adları gerçek robotta doğrulanmadı.
- Hız: Duckiebot'ta hız m/s olarak verilmiyor; önerideki 0.15 m/s sınırı enkoderle ölçülüp eşlenmeli (açık).

**SD kart ("mini SSD")**
- Kullanıcının "mini SSD"/"ssd kart" dediği şey robotun **microSD kartı** (SDXC, 64 GB, Windows'ta Disk 1, BusType SD, tam boyut **63,864,569,856 bayt** = 60906 × 1 MiB blok).
- GPT, 14 bölümlü Jetson L4T düzeni; ana Linux bölümü **APP** (ext4, loop offset 14,680,064 = sektör 28672; 15,588,347 × 4K blok). GPT PMBR boyut uyuşmazlığı imaj kısa olduğu için görüldü.
- Kart okuyucu: dahili SD okuyucu; `wsl --mount` desteklemiyor (HCS 0x8007000f). Ham yazma/okuma ~4–8 MB/s (59 GB'ı baştan yazmak 4 saatten fazla).
- Diğer disk: Disk 0 NVMe `SSDPR-PX600-1K0-80` (1 TB, dizüstü sistem diski). C:'de ~95–99 GB boş vardı.

**Yedek**
- `C:\Users\<kullanıcı>\robo_yedek.img.gz` (12,530,918,255 bayt) + `C:\Users\<kullanıcı>\robo_yedek.img.gz.sha256`: sıkıştırılmamış imaj SHA256 `6605a026eae74f45898835fd6253eeb7f00a3e0d84f4eedba979a3b22ee05993`, 63,861,073,920 bayt.
- Yedek kartın son 3,495,936 baytını (3414 KiB) içermiyor (Windows disk geometrisine yuvarlama). O alan APP bölümünün sonu + yedek GPT; boş olduğu doğrulandı.
- Yedek betiği başka bir Claude oturumundaydı: `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\yedekle.ps1` (+ `yedek.log`, `mount.log`). Yerel 18:23'te başladı, 20:37'de bitti.

**Ağ**
- Teleop varsayımı: robot Ethernet `192.168.77.2`, dizüstü `192.168.77.1/24` (`bin/duckie-teleop`: `LOCAL_IP="${LOCAL_IP:-192.168.77.1/24}"`, `BOT_IP="${BOT_IP:-192.168.77.2}"`).
- Bulgu: imajda sabit Ethernet IP **yoktu**; NetworkManager eth0'ı yönetiyor ve kablo takılınca DHCP deniyor; sadece Wi-Fi profilleri vardı (SSID'ler kayıtlı; parolalar imajdaki `/etc/NetworkManager/system-connections/` dosyalarında — burada kopyalanmadı). Network config'te `192.168.0.0/16` geçiyor.
- Çözüm: karta `sdcard/hri-ethernet` profili kuruldu → `/etc/NetworkManager/system-connections/hri-ethernet` (root, 0600), NM 1.10 keyfile, `id=hri-ethernet`, uuid `56eab14f-7086-4c2f-8c52-b46e120efc2a`, `address1=192.168.77.2/24` on eth0, **never-default** (Wi-Fi varsayılan rota/internet olarak kalır). Geri almak: dosyayı sil. Yan etki: robot kabloyla bir router'a takılırsa DHCP yerine bu sabit adresi kullanır.
- Dizüstü tarafı (Windows): Ayarlar → Ağ → Ethernet → IP ataması → Elle: IP `192.168.77.1`, maske `255.255.255.0`, ağ geçidi boş.
- Teleop UI adresi: `http://192.168.77.2:8888`. Bu bölümde `TELEOP_BIND=192.168.77.2` (sadece kablo; Wi-Fi'deki başkaları süremesin).
- Not (repo şimdiki hâli, bu bölümden sonra değişmiş): `sdcard/hri.env` artık `TELEOP_BIND=0.0.0.0` ve robot hotspot `http://10.42.0.1:8888` (`hri-hotspot.sh`) diyor — bu s1 transcriptinde yok, sonraki bölümlerden.
- Dizüstünde sistem genelinde SOCKS proxy ayarı var (pip'i bozuyor).

**Güç/kablo**: Bu bölümde güç/batarya bilgisi yok. Kablo: dizüstü ↔ robot Ethernet kablosu (doğrudan).

---

## 3. Yazılım / özellikler

### 3.1 Mevcut teleop (başlangıç durumu)
- `server/duckie_teleop_server.py`: kendi kendine yeten web teleop sunucusu (http.server, rospy). Klavye `W/A/S/D` / ok tuşları (keydown/keyup), güvenlik watchdog'u, canlı kamera, ön ToF mesafe HUD'ı. ROS: `WheelsCmdStamped` yayınlar, `CompressedImage` ve `Range` dinler. Namespace: `VEHICLE_NAME` env veya hostname.
- Env: `TELEOP_PORT` (varsayılan 8888), watchdog sabiti.
- Endpoint'ler (transcriptte görülen): `/` (sayfa), `/status` (JSON: vehicle, cmd_left/right, exec_left/right, tof_m, has_camera, face…), `/cmd` (POST; örn. `{"ok": true, "left": 0.3, "right": 0.3}`).
- `bin/duckie-teleop`: Linux dizüstü launcher (NetworkManager/nmcli ile Ethernet IP ayarı, ssh/scp, sunucuyu robota kopyalayıp konteynerde başlatır, tarayıcı açar). `install.sh` → `~/.config/duckie-teleop/config.env`; seçenekler `BOT_IP`, `LOCAL_IP`, `BOT_USER`, `IFACE`, `PORT` (`config.example.env`). `troubleshooting/50-r8169-pm.rules` mevcut.
- Windows'ta `duckie-teleop` çalışmaz (Linux istiyor) → ekip arkadaşının Linux makinesi veya elle IP + Git Bash ssh önerildi.

### 3.2 Yüz tespiti (face detection)
- `server/face_detection.py` (yeni, ROS'suz): `FaceDetector(model_dir, conf_threshold=0.5)`, `detect(jpeg_bytes)` → `(faces, latency_s)`; faces `[{x,y,w,h,conf}]` normalize, alana göre sıralı. Sabitler: `PROTOTXT="deploy.prototxt"`, `WEIGHTS="res10_300x300_ssd_iter_140000_fp16.caffemodel"`, giriş 300×300, MEAN_BGR (104,177,123). cv2 yoksa `IMPORT_ERROR`, constructor RuntimeError. Kareler sadece bellekte işlenir, diske yazılmaz.
- Model: OpenCV DNN res10 SSD (fp16 caffemodel, ~5 MB, CPU). SHA256: `deploy.prototxt` `dcd661dc48fc9de0a341db1f666a2164ea63a67265c7f779bc12d6b3f2fa67e9`; caffemodel `510ffd2471bd81e3fcc88a5beb4eae4fb445ccf8333ebc54e7302b83f4158a76`.
- Sunucu entegrasyonu (`duckie_teleop_server.py`): env `FACE_DETECT` (vars. "1"), `FACE_MODEL_DIR` (vars. `HERE/models`), `FACE_HZ` (vars. 4), `FACE_STALE_S=1.0`; `std_msgs/String` import; `_face_loop` thread'i `frame_cond` bekler, tespit eder, JSON'u **`/{vehicle}/face_detector/faces`** topic'ine yayınlar (robotta `/chicken/face_detector/faces`). `get_status()` → `"face": {"enabled","error","fresh","faces","latency_ms"}` (bayatsa faces boş). Model yoksa sunucu yine başlar, hata `/status`'ta görünür.
- UI: `.camera-overlay` canvas (`<canvas id="faceOverlay">`, absolute, inset 0, pointer-events none) `.camera-box` içinde; `.hud` `repeat(4,1fr)`; 4. `.stat` "Faces" (`faceVal`). JS `faceLive = face.enabled && face.fresh`, değilse "--"; `drawFaces()` object-fit: contain letterbox hesaplar, renk `--ok` CSS değişkeninden, font `'600 0.75rem'` + body font, lineWidth 2, bağlantı kopunca temizler.
- `TELEOP_BIND` env (vars. `0.0.0.0`) — sunucu `(BIND, PORT)`'a bağlanır.
- Performans (dizüstü, mock): ~14–62 ms/kare. Jetson'da ölçülmedi (bu bölümde).
- Not: repo şu an `FACE_DETECTOR` (auto/YuNet), `FACE_THREADS`, `FACE_ON_DEMAND`, `FACE_AUTO_ENROLL`, `FACE_DISPLAY`, `HEALTH_URL`, `/route/*`, `/hri/*`, `/odom/reset`, `/system` gibi şeyler içeriyor — bunlar s1'de **yok**, sonraki bölümlerden.

### 3.3 Tek örnekten yüz tanıma (Face ID, one-shot recognition)
- Kullanıcı etik izin aldığını söyledi (19:07) → ayrı ve kapatılabilir modül.
- `server/face_identity.py` (yeni): içinde `EMBED_DIM`, `FaceEmbedder`, `FaceGallery`, `default_gallery_path` (selftest import'undan). Model: **SFace** `models/face_recognition_sface_2021dec.onnx` (38,696,353 bayt, SHA256 `0ba9fbfa01b5270c96627c4ef784da859931e02f04419c829e83484087c34e79`, kaynak opencv_zoo). OpenCV 4.2'de yüklenebiliyor. Embedding 128 boyut ("128 sayılık yüz imzası"). Yüzler hizalanmadan kırpılıyor (OpenCV 4.2 hizalamayı desteklemiyor).
- Eşik: kosinüs benzerliği **0.45** (`FACE_ID_THRESHOLD`; varsayılan `face_identity.DEFAULT_THRESHOLD`).
- Galeri: robotta **`/data/hri/face_gallery.json`** (konteynerde `/data` host'a bind → yeniden başlatmada kalır). Sadece embedding + katılımcı kodu; fotoğraf saklanmaz. Env `FACE_GALLERY` ile değiştirilebilir (repo'da görülen ad).
- Env: `FACE_ID=1` (0 = tanıma kapalı, tespit sürer) — `hri.env`'e eklendi.
- Kurallar: katılımcı kodu 1–16 karakter harf/rakam/`-`/`_` (isim gibi kodlar reddedilir: "Use a participant code: 1-16 letters, digits, - or _ (no names)."); kare içinde iki yüz veya hiç yüz yoksa kayıt reddedilir; × ile katılımcı tamamen silinir (çalışmadan çekilme).
- UI: arayüzün altında "Face ID" paneli (katılımcı kodu input, Enroll butonu, kayıtlı liste + sil); tanınan yüz kutusunda `P07 68%` gibi etiket; input'a yazarken sürüş tuşları bloklanır; sil onay penceresi açıkken bırakılan sürüş tuşunun robotu sürmeye devam ettirmesi hatası düzeltildi. Panel hata metni tema kırmızısı (~3.9:1 kontrast, düşük).
- `/status` face kayıtlarına `id` ve `sim` alanları eklendi (örn. `{'x':…, 'conf':1.0, 'id': None, 'sim': 0.0}`); tanınan kod `/chicken/face_detector/faces` topic'ine de yazılıyor (yol verme kontrolcüsü defteri koda göre tutabilir).
- HTTP uç noktaları: transcript sadece "HTTP uç noktalarını ekliyorum" diyor; adlar transcriptte geçmiyor. Repo'da şu an görülen: `GET /faces/gallery`, `POST /faces/enroll`, `POST /faces/delete` (belirsiz: s1'de tam bu adlarla eklendiği varsayımı).
- Test aracı: `tools/test_face_id_offline.py` (`--matrix img1 img2 …` benzerlik matrisi). Test görselleri Wikimedia kamu malı portreler (obama1/2, biden1/2, harris1, messi — messi "face too small").
- Self-test: `duckie_selftest.py`'ye `faceid` testi (galeri yolu, katılımcı sayısı, embedding ms/yüz; galeriye dokunmuyor).
- Kopyalama noktaları güncellendi: `bin/duckie-teleop` (`for f in duckie_teleop_server.py face_detection.py face_identity.py`), `tools/run_selftest.sh` (scp listesi), `install.sh`, `sdcard/hri-setup.sh`.
- `tools/fetch_models.sh` SFace'i de indirip doğruluyor; `.gitignore`'a `models/*.onnx`.
- **Durum: robotta yok** — kart Face ID'den önce yazıldı. `tools/deploy_to_robot.sh` ile gönderilecek.

### 3.4 Self-test araçları
- `tools/duckie_selftest.py` (konteyner içinde çalışır): testler `topics camera tof encoders imu wheels leds button display face faceid` (varsayılan: hepsi). Topic'ler çalışma anında `find_topic(suffixes, type_hint)` ile bulunur; `Sampler` sınıfı hız ölçer. Bayraklar: `--motion` (wheels için şart; robot kutu üstünde tekerlekler havada), `--interactive`, `--model-dir` (vars. `/tmp/duckie_teleop/models`), `-v`. Özet PASS/WARN/FAIL/SKIP; FAIL varsa exit 1. LED: `/{VEH}/led_emitter_node/set_pattern` (ChangePattern). face testi `sys.path`'e kendi dizini + `../server` ekler.
- `tools/run_selftest.sh` (dizüstü, ssh): `host` = salt-okunur host kontrolleri (model, L4T, OS, RAM, swap, disk, nvpmodel, konteynerler, konteynerde cv2/numpy/rospy sürümleri); argümansız = host + tüm sensör testleri (motorsuz); test adları verilebilir; dosyaları konteynere kopyalayıp `ssh -t … docker exec -it` ile çalıştırır.
- `tools/test_face_offline.py`: robotsuz, görsel dosyaları veya `--webcam` ile tespit.
- `tools/fetch_models.sh`: curl + sha256 doğrulama.
- `sdcard/hri-test.sh` (robotta, karta kuruldu): `~/duckie_teleop/hri-test.sh host` (Jetson, disk, konteynerler, OpenCV, ağ), `~/duckie_teleop/hri-test.sh` (+ kamera, ToF, enkoder, IMU, LED, buton, ekran, yüz testleri, motorsuz), `~/duckie_teleop/hri-test.sh wheels --motion` (motor testi). `host` modunda kopyalama/test yok.

### 3.5 Açılış servisi (robot tarafı, karta kurulu)
- `sdcard/duckie-hri-setup.service`: `After=docker.service network.target`, `ExecStart=/bin/bash /home/duckie/duckie_teleop/hri-setup.sh`, `WantedBy=multi-user.target` (imajda offline etkinleştirildi: `multi-user.target.wants` symlink).
- `sdcard/hri-setup.sh` (her açılışta, idempotent, log `~/duckie_teleop/hri-setup.log`):
  1. Docker'ı bekler (60×5 s).
  2. `ros` ve `duckiebot-interface` konteynerlerini bekler, duruyorsa başlatır (12×5 s).
  3. Dosyaları `docker cp` ile `duckiebot-interface:/tmp/duckie_teleop` içine kopyalar (sunucu, detektör, (sonra) face_identity, selftest, modeller).
  4. `import cv2, numpy` başarısızsa karttaki wheel'i `pip3 install --no-deps --no-index` ile kurar (yedek: `python3 -m pip`, sonra zipfile ile site-packages'a açma).
  5. Kamera topic'ini bekler (36 deneme).
  6. `RUN_SELFTEST=1` ise motorsuz self-test → `~/duckie_teleop/selftest-boot.log` (rc=$? yakalanır).
  7. `AUTOSTART_TELEOP=1` ve teleop çalışmıyorsa (`pgrep -f 'python3 /tmp/duckie_teleop.*server.py'`), `TELEOP_BIND` IP'si `ip -4 addr`'da görünene kadar 10 s'de bir bekler, sonra `docker exec -d` ile `TELEOP_PORT`, `TELEOP_BIND`, `FACE_DETECT` (sonra `FACE_ID` vb.) env'leriyle sunucuyu başlatır.
- `sdcard/hri.env` (robotta `/home/duckie/duckie_teleop/hri.env`; kurulum mevcut hri.env'i korur): s1 sonunda `AUTOSTART_TELEOP=1`, `TELEOP_BIND=192.168.77.2`, `TELEOP_PORT=8888`, `FACE_DETECT=1`, `RUN_SELFTEST=1`, `FACE_ID=1`, (eşik 0.45).
- Robotta kurulu düzen: `/home/duckie/duckie_teleop/` (sahip 1000:1000): `hri-setup.sh`, `hri-test.sh`, `hri.env`, `duckie_teleop_server.py`, `face_detection.py`, `duckie_selftest.py`, `models/`, `wheels/` (OpenCV wheel), `src/` (tüm repo kaynağı; `.git`, `offline`, `*.caffemodel`, `__pycache__` hariç).
- Konteyner içi çalışma dizini: `/tmp/duckie_teleop/` (`python3 /tmp/duckie_teleop/duckie_teleop_server.py`).

### 3.6 Launcher/kurulum değişiklikleri
- `bin/duckie-teleop`: `REMOTE_DIR=/home/${BOT_USER}/duckie_teleop`; `LOCAL_PY_DIR`/`LOCAL_MODEL_DIR` share dir (`~/.local/share/duckie-teleop`) veya repo düzeni; scp ile .py'ler + `models/*` (açık `if` korumaları); uzakta `docker exec duckiebot-interface mkdir -p /tmp/duckie_teleop`, `docker cp "${REMOTE_DIR}/." duckiebot-interface:/tmp/duckie_teleop/`, sonra `python3 /tmp/duckie_teleop/duckie_teleop_server.py`. Durdurma: `pkill -f "python3 /tmp/duckie_teleop.*server.py"`.
- `install.sh`: sunucu .py'lerini SHARE_DIR'e kopyalar; model yoksa `tools/fetch_models.sh`; modelleri `SHARE_DIR/models`'a.
- `tools/deploy_to_robot.sh` (yeni, 19:17): dizüstü → robot kablo üzerinden kod + modelleri kopyalar, teleop UI'yi yeniden başlatır; Git Bash/WSL/Linux; `--no-restart` = sadece kopyala; robotun `hri.env`'ine ve `/data/hri`'ye dokunmaz. Config `~/.config/duckie-teleop/config.env`, `BOT_IP` vars. 192.168.77.2, `BOT_USER` duckie.

### 3.7 SD kart yama hattı (offline kurulum)
- `sdcard/blockhash.py`: BLOCK=1 MiB. `hash IMG HASHFILE` (20 baytlık SHA-1 özetleri), `diff IMG HASHFILE OUTDIR` → `blocks.bin` + `index.csv` (offset,length,orig_sha1,new_sha1).
- `sdcard/prepare_image.sh` (WSL'de root): varsayılanlar `GZ=/mnt/c/Users/<kullanıcı>/robo_yedek.img.gz`, `WORK=/var/tmp/duckie-sd`, `PATCH_DIR=/mnt/c/Users/<kullanıcı>/duckie_sd_patch`. Adımlar: `unpack` (.sha256 gerekli; `gzip -dc | dd conv=sparse`; sha256 doğrula) → `extend` (imajı kart boyutuna sıfırla doldur; sonradan eklendi) → `hash` (imaj bağlı değilken) → `mount` (`app_part`: APP etiketli ya da en büyük ext4; `losetup -P`) → `inspect` (salt-okunur rapor) → `install` (payload + chown + unit + symlink + `hri-ethernet` profili; `src/` izin düzeltmesi) → `umount` (sync, umount, `e2fsck -fn`, `losetup -d`) → `diff` → `clean`. Hata korumaları: "image is attached; run umount first", "image is not the card size: run extend first", "run mount first".
- `sdcard/write_patch.ps1` (Windows, yönetici): parametreler `-Check`, `-Apply`, `-DiskNumber 1`, `-PatchDir C:\Users\<kullanıcı>\duckie_sd_patch`, `-ExpectedSize 63864569856`, `-TargetFile` (test modu: fiziksel disk yerine imaj dosyası). Boyut eşleşmezse veya BusType SD/USB/MMC değilse reddeder; yazmadan önce her hedef bloğun `orig_sha1`'ini kartta doğrular (farklıysa "REFUSED… NOT writing"); `FILE_FLAG_WRITE_THROUGH` ile yazar, geri okuyup `new_sha1` doğrular.
- Gerçek sonuç: 118 blok (118 MiB), max offset 46,051,360,768; doldurulmuş kuyrukta (≥63,860,375,552) 0, APP öncesinde (<14,680,064) 0 blok. Yazım 16 s, hepsi doğrulandı.
- Offline OpenCV wheel: `offline/wheels/opencv_python_headless-4.5.5.64-cp36-abi3-manylinux_2_17_aarch64.manylinux2014_aarch64.whl` (26,701,886 bayt, SHA256 `567a54c1919bcf5b3d20a9830e3c511e57134de8def286ce137c3544a892f98c`), `--no-deps` ile (ROS numpy'ye dokunmaz). `offline/` gitignore'da.

### 3.8 Belgeler
- `docs/KURULUM_PLANI.md` (Türkçe): 1 mevcut durum; 2 öneriyle uyumsuzluk (Arduino vs Duckiebot, hız sınırı eşleme, LED/ekran sinyalleri, sadece tespit + onam cümlesi); 3 yöntem seçimi (tespit sadece yardımcı log sinyali); 4 SD-kart-önce 11 adımlık tablo (hash 60906), güvenlik kilitleri, disk/temizlik, açılış sonrası kullanım; 5 dosya tablosu + doğrulananlar/doğrulanmayanlar; 6 açık sorular.
- `docs/YAPILACAKLAR.md` (işaretlenebilir liste): ilk açılış kontrolleri (Ethernet 192.168.77.2, açılış servisi, LED/buton/ekran topic adları) + komutlar; ping/`ip -4 addr show eth0` teşhisi; yedekle geri dönüş notu; tüm sensör testi; motor testi; yol verme kontrolcüsü; WSL imajını silme; sonra Face ID robota gönderme/test/eşik ayarı adımları.
- `README.md`: "Self-tests and face detection" bölümü (+ Face ID güncellemesi).
- `.gitattributes`: `*.sh`, `*.py`, `bin/*`, `*.prototxt` → `text eol=lf`; `*.caffemodel binary` (sonra bir satır daha eklendi, muhtemelen `sdcard/hri-ethernet` için — belirsiz).
- `.gitignore` eklemeleri: `models/*.caffemodel`, `offline/`, `models/*.onnx` (önce `models/*.t7`, sonra değiştirildi).

### 3.9 dts (Duckietown Shell)
- Dizüstünde WSL Ubuntu-24.04'e kuruldu: `pipx` 1.4.3, `duckietown-shell 6.2.27` (Python 3.12.3), `/home/<kullanıcı>/.local/bin/dts`. `dts --version` yok; `dts version` ilk çalıştırmada etkileşimli dağıtım seçimi istiyor → kullanıcı Ubuntu terminalinde `dts` yazıp **daffy** seçmeli (yapıldığı bu bölümde görülmüyor).
- Kartta/robotta dts yok, gerekmiyor (imajda arandı, doğrulama dosyalarıyla teyit edildi).
- Faydalı komutlar: `dts duckiebot calibrate_kinematics chicken` (tekerlek kalibrasyonu), kamera kalibrasyonu, dashboard.
- **Uyarı: `dts init_sd_card` bu kartta çalıştırılmamalı** (kartı sıfırdan yazar).
- WSL'de ayrıca `uv`/`uvx` mevcut; test ortamı `~/cv42/.venv` (Python 3.8, opencv-python-headless 4.2.0.34, numpy 1.17.4).

---

## 4. Kararlar ve gerekçeleri

- **Yüz tespiti yöntemi: OpenCV DNN res10 SSD (CPU, ~5 MB).** Ek kütüphane gerekmiyor. Reddedilenler: Haar; jetson-inference/TensorRT (GB'larca indirme, 2 GB Nano'da RAM yetmeyebilir); MediaPipe (aarch64 py3.8 build yok).
- **Tespit deneydeki kararı vermez, sadece log sinyali** (ön-kayıtlı protokol korunur). Kamera kuralı: kimlik tanıma yok, kare kaydı yok — başlangıçta. Onam formuna "kamera görüntüsü robotta anlık işlenir, kaydedilmez" cümlesi önerildi.
- **Kurulum SD karta yapılacak (kullanıcı kararı, 15:59)**, robot çalışmazken. Windows ext4 yazamıyor, `wsl --mount` SD okuyucuyu desteklemiyor → **yedek imajın içine kurulum + sadece değişen blokları karta yazma** (59 GB'ı yeniden yazmak 4+ saat sürerdi). Konteyner tarafı kurulum açılış servisine bırakıldı.
- **Yama yazıcısı güvenlik kilitleri**: kart yedekten farklıysa yazmayı reddet; boyut/bus kontrolü; geri okuma doğrulaması. Yedek doğrulanmadan karta hiçbir şey yazılmaz; yedek okurken karta dokunulmaz.
- **OpenCV wheel 4.5.5.64 cp36-abi3 `--no-deps`**: py3.8 aarch64 ile uyumlu, ROS numpy'ye dokunmaz; sadece `import cv2` başarısızsa kurulur. Sonradan konteynerde OpenCV 4.2 olduğu görüldü → wheel sadece yedek.
- **Teleop sadece Ethernet IP'sine bağlanır (`TELEOP_BIND=192.168.77.2`)** ki Wi-Fi'deki başkaları robotu süremesin (s1 kararı; repo'da sonra 0.0.0.0'a değişmiş).
- **Karta sabit Ethernet profili eklendi** (robotta sabit IP yoktu; teleop 192.168.77.2 varsayıyor). never-default → Wi-Fi/internet bozulmaz. Asistan "istemezseniz yazmadan önce çıkarırım" dedi; kullanıcı itiraz etmedi, yazıldı.
- **Test kodları da karta** (kullanıcı isteği 18:11): `hri-test.sh` + `src/` kaynak kopyası.
- **Kartı şimdi yaz, yol verme kontrolcüsünü sonra scp ile ekle** (kullanıcı seçimi 18:32; asistanın önerisi). Alternatif (önce kontrolcüyü yazıp yamaya eklemek) reddedildi.
- **Face ID eklendi** (kullanıcı 19:07: "etiksel izni aldık"). Asistan önce öneri 5.2 "kamerayla kimlik tanıma yok" ve çalışma için gereksizlik gerekçesiyle uyarmıştı; kullanıcı etik onayla devam istedi. Ayrı ve kapatılabilir modül (`FACE_ID=0`), sadece katılımcı kodu (isim yok), fotoğraf yok, sadece embedding, silme desteği.
- **SFace > OpenFace**: OpenFace (nn4.small2.v1) Obama/Biden'ı karıştırdı (farklı kişi 0.71'e kadar, aynı kişi 0.75–0.90); SFace aynı kişi 0.67–0.68, farklı kişi ≤0.32 → eşik 0.45. SFace OpenCV 4.2'de yüklenebiliyor.
- **Galeri `/data/hri/`'de**: `duckiebot-interface`'te `/data` host'a bind'lı → yeniden başlatmada kalıcı.
- **dts robota değil dizüstüne** (Duckietown'da standart). Kullanıcı dizüstüne kurulmasını istedi.
- **ToF ile otomatik varış algılama** önerildi ama protokolü değiştirir → sadece ayrı koşul ya da manuel olayları doğrulayan log olarak (karar kullanıcıda, açık).
- Commit yapılmadı (kullanıcı istemedi).

---

## 5. Sorunlar ve çözümler

- argparse `nargs="*"` + `choices` eski Python'da boş listeyi reddediyor → elle doğrulama.
- face testi repo düzeninde `face_detection`'ı bulamadı → `sys.path`'e `../server`.
- wheels testi SKIP kontrolünden önce `duckietown_msgs` import ediyordu → import kontrol sonrasına taşındı.
- `pip download` "Missing dependencies for SOCKS support" (sistem SOCKS proxy) → PyPI JSON'dan URL alıp curl ile indirme + resmi SHA256 doğrulama.
- Python ile sunucu dosyası düzenleme cp1252 decode hatası → `encoding='utf-8'`.
- Python heredoc ile write_patch.ps1 düzenlemede `\P` kaçış hatası → Edit aracı.
- Heredoc ile Türkçe belge yazımında unicodeescape hatası (`\U…` yol) → bölümü scratchpad dosyasına yazıp birleştirme / Edit aracı.
- Git Bash WSL yolunu bozdu (`C:/Program Files/Git/mnt/c/...`) → WSL'i PowerShell'den `wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/...` ile çağırma.
- Sahte docker yanlış argüman okuyup sahte "hepsi başarılı" verdi → `shift 3`.
- git'te dokunulmamış dosyalar "M" → Windows checkout'tan mode değişikliği (100755→100644, core.fileMode true, autocrlf true), içerik değil; `.gitattributes` ile LF sabitlendi.
- `set -e` altında `[ -f ] && …` döngü sonunda riskli → açık `if`.
- Tespit bir kez hata verip sonra başarılı olursa hata durumu kalıyordu → başarıda `face_error=None`.
- UI denetçisinin 3 bulgusu: `face.fresh` yoktu (bayat kutular), faceVal tooltip'i, canvas fontu → düzeltildi (inset+100% bilerek korundu).
- Plan belgesi blok sayısı tahmin (60911) → 60906 → (yedek boyutuyla) 60903 → extend sonrası tekrar 60906.
- **Yedek kartın son 3.3 MB'ını içermiyor** → GPT okunamadı, `mount` "no ext4 partition found". Kök neden: yedek betiği Windows disk geometrisine yuvarladı; eksik kısım APP bölümünün sonu + yedek GPT. Boş olduğu doğrulandı → `extend` adımı (sıfırla doldurma) eklendi.
- Önceki başarısız denemeden kalan loop aygıtı → `losetup -D`.
- **WSL boşta kapanıp mount düşüyor** → arka planda `wsl -d Ubuntu-24.04 -u root -- sleep 14400` (22:13'te bitti).
- `bash -c '...'` içinde parantez/`$` kaçış sorunları (PowerShell üzerinden) → komutları scratchpad'de `.sh` dosyalarına yazıp çalıştırma (inspect2..5.sh, tailcheck.sh, find_dts.sh, binds.sh).
- `src/` izinleri Windows'tan 777 geldi → prepare_image.sh'te düzeltildi; ancak doğrulama komutu (`stat: missing operand`) hata verdi → **imajda/kartta doğrulanmadı** (açık).
- Robotta sabit Ethernet IP yok → `hri-ethernet` NM profili.
- PowerShell'de `tail` yok → `Select-Object -Last`.
- `python3` Windows'ta Store alias'ı → `python` (Python314) veya `py -3.12`.
- `dts --version` tanınmıyor; `dts version` etkileşimli ekran yüzünden takıldı → kullanıcının ilk çalıştırmayı kendi terminalinde yapması gerekiyor (açık).
- Face ID UI: sil onay penceresi açıkken bırakılan sürüş tuşu robotu sürmeye devam ettirebiliyordu (güvenlik) → düzeltildi; silinemeyen kayıtta "X was not enrolled." hatası; `updateFaceIdFromStatus(face)` pollStatus'tan çağrılıyor.
- Laptop'ta cv2 yok (Windows Python) → WSL'de `~/cv42/.venv` ortamı.

---

## 6. Prosedürler / komutlar

**WSL çağırma (Windows PowerShell'den):**
```
wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/Users/<kullanıcı>/Downloads/duckiebot-teleop/duckiebot-teleop/sdcard/prepare_image.sh <adım>
```
Karmaşık komutları önce bir `.sh` dosyasına yazıp öyle çalıştır (inline `bash -c` kaçışları bozuluyor). Mount süresince WSL'i açık tut: `wsl -d Ubuntu-24.04 -u root -- sleep 14400` (arka planda).

**SD kart yama hattı (sırayla):**
1. Yedek doğrula: logda `DONE` + `SHA256:`; `robo_yedek.img.gz.sha256` mevcut; (opsiyonel) `gzip -t /c/Users/<kullanıcı>/robo_yedek.img.gz && echo OK`.
2. `prepare_image.sh unpack` → `OK: image matches the card backup`.
3. `prepare_image.sh extend` → kart boyutuna (63,864,569,856).
4. `prepare_image.sh hash` → `60906 blocks hashed -> /var/tmp/duckie-sd/orig.sha1`.
5. `prepare_image.sh mount` → `/dev/loop0p1` at `/var/tmp/duckie-sd/mnt`.
6. `prepare_image.sh inspect` (salt-okunur).
7. `prepare_image.sh install`.
8. `prepare_image.sh umount` (e2fsck -fn temiz olmalı).
9. `prepare_image.sh diff` → `C:\Users\<kullanıcı>\duckie_sd_patch` (`blocks.bin`, `index.csv`).
10. Yönetici PowerShell:
```
cd C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop
powershell -ExecutionPolicy Bypass -File .\sdcard\write_patch.ps1 -Check
powershell -ExecutionPolicy Bypass -File .\sdcard\write_patch.ps1 -Apply
```
   (Asistan oturumu yönetici değil → `Start-Process powershell.exe -Verb RunAs` + `Start-Transcript` ile `C:\Users\<kullanıcı>\duckie_sd_patch\write.log`; kullanıcı UAC'de "Evet" der.)
11. `prepare_image.sh clean` (robot sorunsuz açılınca; açılmış imaj ~60 GB'a kadar yer kaplayabilir).
- Yama yeri kontrolü: `Import-Csv C:\Users\<kullanıcı>\duckie_sd_patch\index.csv` → offset ≥ 63860375552 (doldurulmuş kuyruk) ve < 14680064 (APP öncesi) sayıları 0 olmalı.
- Test modu: `write_patch.ps1 -Apply -PatchDir <dir> -TargetFile <img>`.
- Geri dönüş: `robo_yedek.img.gz` kartı eski hâline döndürür (SHA256 dosyası yanında).

**İlk açılış (kullanıcı tarafı):** kartı robota tak → Ethernet kablosu → dizüstü Ethernet elle `192.168.77.1/255.255.255.0`, ağ geçidi boş → robotu aç → 2–3 dk → `http://192.168.77.2:8888`. Açılmazsa: `ping 192.168.77.2`; geçmezse robota Wi-Fi'den bağlanıp `ip -4 addr show eth0`.

**Robotta test:**
```
ssh duckie@192.168.77.2
~/duckie_teleop/hri-test.sh host      # sistem kontrolü
~/duckie_teleop/hri-test.sh           # tüm sensör testleri (motorsuz)
~/duckie_teleop/hri-test.sh wheels --motion   # robot kutu üstünde, tekerlekler havada
```
Loglar: `~/duckie_teleop/selftest-boot.log`, `~/duckie_teleop/hri-setup.log`.

**Dizüstünden test/deploy:**
- `tools/run_selftest.sh host` / `tools/run_selftest.sh` / `tools/run_selftest.sh camera tof`.
- `bash tools/deploy_to_robot.sh` (kod + modeller → robot, teleop restart); `--no-restart`.
- `bash tools/fetch_models.sh` (modelleri indir + sha256).
- Robotsuz yüz testi: `py -3.12 -I tools/test_face_offline.py img.jpg` veya `--webcam`.
- Face ID offline (WSL, OpenCV 4.2 ortamı): `~/cv42/.venv/bin/python -I tools/test_face_id_offline.py --matrix a.jpg b.jpg …`.

**Mock testleri (scratchpad, eski oturum `fec8d811706b484a/0f0839ba-...`):** sahte rospy/sensor_msgs/std_msgs/duckietown_msgs paketleri (`mock`, `mock2`, `mock3` — mock3'te kamera `$MOCK_IMG_FILE`'daki görseli yayınlıyor), `mock_setup.sh` (sahte docker ile hri-setup provası), `mock_hritest.sh`, `rehearse.sh` (sahte kart imajı), `test_server_faceid.py` (19 test), `checks.sh` (bash -n, CRLF, py_compile). Örn.: `TELEOP_PORT=8898 PYTHONPATH="$M" FACE_MODEL_DIR=... py -3.12 server/duckie_teleop_server.py` sonra `curl -s localhost:8898/status`.
- Sayfa JS sözdizimi: HTML_PAGE'den `<script>` çıkarıp `node --check page.js` (Windows node: `C:\Program Files\nodejs\node.exe`).
- UI ekran görüntüsü: headless Chrome `--headless=new --screenshot`.

**dts (WSL):**
```
sudo apt install pipx ; pipx ensurepath ; pipx install duckietown-shell
dts            # ilk açılış: daffy seç
dts version
```

---

## 7. Kullanıcı tercihleri

- Türkçe yazıyor (yazım hatalı, kısa mesajlar); yanıtlar Türkçe isteniyor.
- "Mini SSD"/"ssd kart" = robotun microSD kartı.
- Kurulumu karta yapıp kartı robota takmak istiyor (robota canlı bağlanmadan).
- Her sensör/sistem için test kodu istiyor ve test kodlarının da karta/robota gitmesini istiyor.
- Önemli talimatları/kontrol listelerini dosyaya "yapılacaklar olarak kaydet" diyor → `docs/YAPILACAKLAR.md` gibi işaretlenebilir listeler.
- Asistanın önerisini aynen kopyalayıp "bunu yaz/yap" diyerek onaylıyor (yanıttan alıntı yapıştırıyor).
- Uzun işlerde "devam et, bitince haber ver" — otonom ilerleme, kritik noktada (karta ham yazma) onay sorulmasını kabul ediyor.
- Riskli/geri dönüşsüz adımlarda (karta yazma) asistan onay istedi; UAC onayını kullanıcı veriyor.
- Commit istenmedi; asistan commit etmedi.
- Etik izin aldıklarını belirtti; yüz tanıma istiyor.
- Ekip arkadaşı (Linux makinesi olabilir); plan belgeleri ikisi için.

---

## 8. Açık işler (bu bölüm sonunda)

- **Robotun ilk açılışı denenmedi**: Ethernet profili 192.168.77.2 alıyor mu, `duckie-hri-setup.service` çalışıyor mu, `http://192.168.77.2:8888` açılıyor mu, LED/buton/ekran topic adları doğru mu.
- Jetson Nano RAM'i (2 GB / 4 GB) bilinmiyor.
- Tüm sensör testi ve motor testi (`--motion`, robot kutu üstünde) robotta çalıştırılmadı.
- **Face ID robotta yok**: robot açılınca `bash tools/deploy_to_robot.sh`; Jetson'da yüz başına süre ve gerçek kamerada başarı ölçülmeli; eşik 0.45 sadece 5 resmi portreyle denendi → birkaç gönüllüyle gerçek ışık/açıda kalibrasyon gerekli. UI tarayıcıda tıklanarak denenmedi (sadece kod incelemesi + `node --check`). Hata metni kontrastı ~3.9:1.
- Yüz tespiti/arayüz de gerçek robotta hiç çalışmadı (sadece mock).
- `src/` izin düzeltmesi imajda doğrulanmadı.
- **Yol verme kontrolcüsü yazılmadı**: A/B/C politikaları, bekleme defteri (W_H, W_R; C koşulunda `|(W_H + w_H(a)) − (W_R + w_R(a))|` minimizasyonu; <0.5 s farkta sırayla öncelik, ilk eşitlikte insan; defter koşullar arasında sıfırlanır; koşul başına 8 karşılaşma), durum makinesi (yaklaş, dur, karar ver, sinyal ver, yol ver/geç, boşalt, defteri güncelle), deneyci paneli ("geldi"/"boşaldı" tuşları, acil durdurma, katılımcı kodu, CSV log). Plan: robot ayağa kalkınca scp ile eklemek.
- Öneri/protokol ve onam formu güncellenmeli: platform (Arduino → Duckiebot) ve bütçe bölümleri; 0.15 m/s hız sınırının enkoderle eşlenmesi; "kamerayla kimlik tanıma yok" satırı Face ID + etik onayla uyumlu hale getirilmeli; kamera işleme cümlesi.
- ToF ile otomatik varış algılama kararı (ayrı koşul / sadece log) kullanıcıda.
- dts ilk çalıştırma (daffy seçimi) kullanıcı tarafından yapılmalı; `dts init_sd_card` asla bu kartta çalıştırılmamalı. İsteğe bağlı: `dts duckiebot calibrate_kinematics chicken`.
- WSL'deki açılmış imaj `/var/tmp/duckie-sd/` robot sorunsuz açılınca `prepare_image.sh clean` ile silinmeli.
- Açık sorular (KURULUM_PLANI): face detection sadece log mu canlı demo mu; etik başvurusu kamera işlemeyi kapsıyor mu (kullanıcı sonra etik izni olduğunu söyledi).
- Hiçbir şey commit edilmedi (git status: M `.gitignore`, `README.md`, `bin/duckie-teleop`, `install.sh`, `server/duckie_teleop_server.py`; ?? `.gitattributes`, `docs/`, `models/`, `sdcard/`, `server/face_detection.py`, `server/face_identity.py`, `tools/`).
