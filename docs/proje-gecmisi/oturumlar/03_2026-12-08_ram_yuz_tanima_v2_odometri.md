# Parça s2_2 — 2026-12-08 13:29 → 14:54 (kamera/RAM, yüz tanıma v2, otomatik kayıt, mapping 1. adım)

Kaynak: düzleştirilmiş transcript s2_2.txt. Repo: `C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop`.
O oturumun scratchpad'i (yardımcı betikler/testler orada, kalıcı DEĞİL): `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\`.
Tam transcript: `C:\Users\<kullanıcı>\.claude\projects\c--Users-<kullanıcı>-Desktop-ssd-robo\bf3a286a-5358-429f-8f91-5c5d01507822.jsonl`.

## 1. Zaman çizelgesi

- 2026-12-08 13:29 — Kullanıcı: "kamera tarayıcıda gözükmüyor, RAM çok yüksek; nedenine bak, raporla". Teşhis: robotta kamera 30 fps, PC'ye 15.6 fps MJPEG geliyordu; sorun sayfada yeniden bağlanma kodu olmamasıydı (deploy sırasında teleop iki kez yeniden başlatılınca `/stream` kopuyor, geri gelmiyordu). RAM: 1971 MB toplam, ~%70 kullanım, 832 MB disk swap; dockerd 464 MB (90 s sabit, sızıntı yok).
- 13:32 — `duckie_teleop_server.py`'ye stream reconnect (2 s'de bir "Waiting for camera stream..." + yeniden deneme), sunucu geri gelince akışı açma, sekme gizlenip açılınca yeniden açma, `/stream?t=…` kabul eklendi. Testler (`test_face_logic.py`, `test_system.py`, JS kontrol) ALL OK; WSL üzerinden deploy edildi ("teleop up after ~24 s"). Kullanıcıya F5 gerektiği söylendi.
- 13:34 — RAM raporu + öneriler (konteyner durdurma / dockerd-robot reboot); onay beklendi.
- 13:35 — Kullanıcı: "rami optimize edilmesi için gereken tüm adımları uygula". 8 konteyner durduruldu (restart=no), zram açıldı, teleop'a `MALLOC_ARENA_MAX=2`, `OPENBLAS_NUM_THREADS=1` eklendi (`sdcard/hri-setup.sh`), robot reboot edildi (`wsl_ram_apply.sh` arka planda).
- 13:41 — Kullanıcı "ben giriş yaptım devam edebilirsin" (belirsiz: robota/PC'ye giriş). Robot ping+SSH açık, teleop portu 8888 kapalı (açılış öz-testi sürüyordu).
- 13:44 — "şimdi bağlanmayı dene": uptime 4 dk, `duckie-hri-setup.service` active, yalnız `ros`, `duckiebot-interface`, `device-health` çalışıyor; zram 4 cihaz, disk swap 0.
- 13:45 — "projeyi çalıştır, tarayıcı kısmını göremiyorum": `wsl_wait_teleop.sh` ile teleop beklenip `http://192.168.77.2:8888/` tarayıcıda açıldı (13:46). Teleop reboot komutundan 428 s sonra geldi.
- 13:47 — RAM sonucu raporlandı (önce/sonra tablosu, bkz. §3). `docs/YAPILACAKLAR.md`'ye RAM bölümü, memory'ye `robot-ram-optimisation.md` eklendi.
- 13:50 — Kullanıcı: "face recognition ekle ve test et, iyi olsun, max 5 kişi". Mevcut SFace + 5 kişi altyapısı vardı; hizalama yoktu. YuNet (landmark'lı dedektör) robot OpenCV 4.2'ye uyarlanıp eklendi, 5 noktalı hizalama, çok kareli kayıt, kalite kapısı, takip yumuşatma; LFW benchmark.
- 14:14 — Yüz tanıma v2 raporu: robot üzerinde LFW, 5 kişi: doğru %61.9 → %99.1, karıştırma %0.5 → %0, yabancı kabul %0.5 → %0. Tespit ~82 ms/kare, 4 Hz. Eski "P00" kaydı hizalamasız → UI'da "P00 · re-enroll".
- 14:14 — Kullanıcı: "bulduğu kişileri etiketlesin, renk renk görelim". Kişi başı kalıcı renk slotu + renkli kutu/etiket eklendi, deploy (14:18).
- 14:21 — Kullanıcı: "kimseyi eklememe gerek kalmadan etiketler gözüksün". Asistan anonim takip etiketleri ("Person 1…") yapmaya başladı → 14:22 kullanıcı kesti: "hayır yüzleri kaydetsin fakat ben eklememe gerek kalmasın ve isim eklemeyim face recognition olsun". → Otomatik kayıt (auto-enroll, `Person-N`) uygulandı.
- 14:23–14:36 — Auto-enroll yazıldı, eşikler canlı veriye göre kalibre edildi (göz arası, keskinlik), track-swap testi, top-up, kopya birleştirme (merge guard) eklendi; birkaç kez deploy + canlı izleme.
- 14:38 — Rapor: laboratuvardaki 3 kişi otomatik kaydedildi, aynı anda 3 renkle etiketlendi (Person-1 turuncu, Person-2 pembe, Person-4 camgöbeği). Person-3/Person-4 muhtemel kopya. Etik notu verildi.
- 14:38 — Kullanıcı: "mapping sistemi yap: robotun hangi şekli gideceğini önceden kendim belirleyeyim, otomatik gitsin; önce planla, adım adım ekle, test edebilelim; tarayıcı arayüzünü daha friendly yap".
- 14:39 — Asistan: lidar yok → SLAM yok; "mapping" = tarayıcıda zemin planına rota çizmek + enkoder/IMU odometrisiyle izlemek. Robot topic/tipleri ve kinematik kalibrasyonu okundu. `ui-consistency:finding-patterns` skill'i ile UI checklist'i (`ui_checklist_route.md`, scratchpad) yazıldı.
- 14:40 — AskUserQuestion: Düzen = "Sekmeler (Önerilen)"; Rota çizimi = "İkisi de" (nokta tıklama + hazır şekiller VE serbest çizim).
- 14:43 — `server/odometry.py` yazıldı, sentetik testler (gerçek bug düzeltildi) ALL OK.
- 14:44 — Odometri sunucuya bağlandı (`/status` içinde `odom`, POST `/odom/reset`).
- 14:46 — Context compact oldu.
- 14:47–14:51 — Sekmeli UI (Drive / Route / Faces / System) + Route haritası yazıldı; mock sunucu (127.0.0.1:8899) ile headless Chrome ekran görüntüleriyle doğrulandı; map-box sıfır yükseklik hatası düzeltildi.
- 14:52 — Tüm testler geçti, robota deploy: "Odometry on (wheel radius 0.0318 m, baseline 0.1 m, encoders + gyro)". Dururken 9 s konum kayması yok.
- 14:53 — Kullanıcıya 1. adım test talimatı verildi (bkz. §8). `ui-consistency:verifying` ile 2 ayrı ajan başlatıldı (biri kalibrasyon/planted kopya, biri gerçek sayfa).
- 14:54 — Kalibrasyon ajanı raporu geldi (planted farkı buldu + 3 küçük gerçek sorun). Gerçek sayfa kontrolü hâlâ sürüyordu; asistan raporu bekleyip hepsini tek seferde düzeltmeye karar verdi. (Parça burada bitiyor.)

## 2. Donanım ve ağ

- Robot: Duckietown Duckiebot DB21M, hostname/vehicle `chicken`, Jetson Nano 2 GB (MemTotal 2019176 kB ≈ 1971 MB), CPU-only (CUDA yok), ROS Noetic, Docker 19.03 (eski).
- Bu parçada robot IP'si: `192.168.77.2` (teleop `http://192.168.77.2:8888`, SSH port 22, kullanıcı `duckie`). Bağlantı LAN üzerinden WSL'den (fiziksel bağlantı türü: belirsiz — önceki özet "SSH over LAN through WSL" diyor).
- Robot saati yanlış: robot logları `Jun 08 … -05:00` (2026-06-08) gösteriyor, PC tarihi 2026-12-08.
- Kamera: 640x480, 30 Hz, ~41 KiB/kare; balıkgözü lens. nvargus-daemon + GPU belleği ~130 MB.
- ToF: `front_center_tof_driver_node/range` 12.8 Hz.
- Enkoderler: `/chicken/left_wheel_encoder_node/tick`, `/chicken/right_wheel_encoder_node/tick` (`duckietown_msgs/WheelEncoderStamped`), 135 tick/tur, incremental (enkoder düğümü tick işaretini komut yönünden veriyor).
- IMU: `/chicken/imu_node/data` (`sensor_msgs/Imu`), jiroskop z heading için.
- Kinematik kalibrasyon dosyası: `/data/config/calibrations/kinematics/chicken.yaml` — radius 0.0318, baseline 0.1, trim 0.012, gain 1, k 27.
- Pil (RAM optimizasyonu sonrası okunur oldu): %21, şarj oluyor, cell 3.72 V, input 4.9 V, akım 2.85 A (13:47 ölçümü).
- Robotun küçük ekranına bilgi yazan 3 servis (~60 MB) dokunulmadan bırakıldı (kapatılırsa ekrandaki IP/pil gider).
- Robotta 13 eski geliştirme konteyneri (duckiebot-development imajları, `modest_banach`, `naughty_nobel`, `beautiful_bohr` vb.) duruyor; RAM kullanmıyor, bilerek dokunulmadı.
- SD kart: bu parçadaki hiçbir değişiklik SD kart imajına yazılmadı (yalnız canlı robotta). WSL'deki `robo.img` artık docker/systemd durumu açısından kartla eşleşmiyor (memory notu).
- Wi-Fi/hotspot: bu parçada konuşulmadı.

## 3. Yazılım / özellikler

### 3.1 Kamera stream yeniden bağlanma (server/duckie_teleop_server.py, JS)
- `openStream`, `showCamWaiting`, `camImg.onerror` retry (2 s), `serverDown`; placeholder "Waiting for camera stream...".
- Gizli sekme: poll'lar `/status?hidden=1` gönderir → yüz tespiti on-demand duraklar; `/stream?t=…` (cache-buster) route'u kabul.
- Sonradan (sekmeli UI ile) `cameraWanted()`: kamera yalnız Drive ve Faces sekmelerinde açık; diğer sekmelerde stream kapanır ve tespit duraklar.

### 3.2 RAM optimizasyonu (robotta, kalıcı, reboot sonrası doğrulandı)
- Durdurulan + `restart=no`: `car-interface`, `rosbridge-websocket`, `dashboard`, `portainer`, `code-api`, `files-api`, `device-online`, `device-proxy`. Çalışanlar: `ros`, `duckiebot-interface`, `device-health`.
- zram: `nvzramconfig` (JetPack varsayılanı) etkin, 4 × 246 MB.
- Teleop env: `MALLOC_ARENA_MAX=2`, `OPENBLAS_NUM_THREADS=1` (`sdcard/hri-setup.sh` satır ~115, `docker exec -d -e ...`).
- Uygulayan betik: scratchpad `robot_ram_apply.sh` (robotta çalışır; orijinal restart politikalarını `ram-orig-policies.txt`'e kaydeder). Geri alma: robotta `bash ~/duckie_teleop/ram-revert.sh`.
- Sonuç: dockerd 456 → 96 MB; SD swap 848 MB → 0; zram ~100 MB; toplam ihtiyaç (RAM+swap) ~2120 → ~1330 MB; konteyner 11 → 3; boş RAM ~622 MB. Panel RAM% sadece %70 → %68 (swap'taki süreçler artık RAM'de).
- Yan etkiler: LED servisi (`led_emitter_node`, car-interface içinde) kapandı → boot öz-testinde `leds` FAIL (beklenen). `kinematics_node` (car-interface) artık `wheels_cmd` yayınlamıyor → teleop tek yayıncı (eski "robot yürümüyor" sorununun olası nedeni ortadan kalktı; doğrulanmadı).
- Belgelendi: `docs/YAPILACAKLAR.md` "## RAM optimizasyonu (8 Aralık, robotta uygulandı)"; memory `robot-ram-optimisation.md`.

### 3.3 Yüz tanıma v2
- Dedektör `server/face_detection.py`: backend'ler `_Res10` (fallback, Caffe res10 SSD) ve `_YuNet`; `YUNET="face_detection_yunet_2022mar_cv42.onnx"`, `YUNET_SIZE=(320,240)` letterbox, `_yunet_priors`, NMS 0.3, conf 0.8; genişlik decode'unda variance[0] (OpenCV FaceDetectorYN tuhaflığı). `FaceDetector(model_dir, conf_threshold=None, threads=None, backend=None)`; env `FACE_DETECTOR` = auto/yunet/res10. Yüzler `"lm"` (10 normalize değer: gözler, burun, ağız köşeleri) taşır. Canlı ~82–88 ms/kare (res10 ~300 ms); CPU tek çekirdeğin %118'i → %75'i.
- Model: `models/face_detection_yunet_2022mar_cv42.onnx` (yeni; robotta `~/duckie_teleop/models`). Orijinal yunet_2022mar sha256 `50ef07f702a31741ca46a4c0d947773b64143b9362780237bf0d427d6c79bab7`. Dönüştürücü `tools/onnx_legacy_slice.py` (Slice input'larını attribute'a taşır; `pip install onnx` gerekir). `tools/fetch_models.sh` YuNet'i indirip dönüştürür (dönüştürülmüş dosyada checksum yok).
- Tanıma `server/face_identity.py`: SFace (`face_recognition_sface_2021dec.onnx`), `SFACE_TEMPLATE`, `_landmarks_px`, `_similarity_transform` (Umeyama), `FaceEmbedder.align`, hizalı `embed` — OpenCV 4.7 FaceRecognizerSF ile birebir aynı vektör (cos 1.0000, doğrulandı). `face_quality` (eye_px, yaw, sharp), `enroll_quality_problem`.
  - Sabitler: `MIN_EYE_PX 12`, `ENROLL_MIN_EYE_PX 14`, `ENROLL_MAX_YAW 0.30`, `ENROLL_MIN_SHARP 40.0` (Laplacian varyansı, yüz kutusunun kendi piksellerinde), `DEFAULT_THRESHOLD` 0.45, margin 0.05, `MAX_SAMPLES 5`.
  - Galeri `/data/hri/face_gallery.json`, format `hri-face-gallery-2`, kişi başı `enrolled`, `aligned`, `slot`, `samples`; `_free_slot`, `enroll_many(code, vecs, aligned=True)`, `mean_similarities`, `sample_count`; max 5 kişi; "Full (5/5 enrolled): delete a participant first."
- Sunucu (`duckie_teleop_server.py`): `numpy` import (try/except); `FACE_HZ` varsayılan 4; `FACE_ID_MAX_YAW` (yan yüzler tanımaya girmez, yaw skip 0.45), `TRACK_EMB_DECAY` (IoU takip, `acc` embedding yumuşatma), `ENROLL_SAMPLES 5`, `ENROLL_MIN_SAMPLES 3`, `ENROLL_DOMINANCE 2.5` (birden çok yüzde açıkça en yakın olan kaydedilir), `ENROLL_TIMEOUT_S 8`. `enroll_face` çok kareli (~3 s, 5 kare); aynı yüz ikinci koda kaydedilemez ("This face is already enrolled as …").
- UI: kayıt ipucu "One face in view, looking at the camera, then Enroll (takes about 3 s)…"; hizalamasız eski kayıtlar çipte "· re-enroll".
- Endpoint'ler: `/faces/enroll`, `/faces/delete` (POST, `{code}`), `/faces/gallery` (GET; people: code, samples, enrolled, aligned, slot), `/status` (face: enabled, paused, faces, latency_ms, …), `/system`, `/stream`.
- Benchmark: `tools/bench_face_id.py` (LFW; `--scale` ile uzak yüz simülasyonu). Robot üzerinde LFW 5 kişi: %99.1 doğru / %0 karıştırma / %0 yabancı. Uçtan uca (gerçek modeller, sunucu kodu): 25/25 doğru, 40 yabancıdan 0 yanlış kabul. Scale 0.45 / göz ~15 px, 5 örnek: %99.4 doğru, %0 yabancı.

### 3.4 Renkli kişi etiketleri
- JS `drawFaces`: tanınan kişi → kendi renginde kutu + etiket `kod NN%` (ör. `P00 71%`); tanınmayan → gri "Unknown". `PERSON_COLORS=['#f59e0b','#ec4899','#a78bfa','#22d3ee','#a3e635']` (turuncu, pembe, mor, camgöbeği, yeşil); `personSlot`/`personColor`; Face ID çiplerinde renk noktası (lejant).
- Slot robotta galeride kalıcı; silmede diğerleri değişmez, boşalan slot sonraki yeni kişiye.

### 3.5 Otomatik kayıt (auto-enroll)
- Env `FACE_AUTO_ENROLL` (varsayılan 1; `sdcard/hri-setup.sh` satır 27 ve `-e FACE_AUTO_ENROLL=…`, `sdcard/hri.env` satır 22). 0 → yalnız Enroll butonu kişi ekler.
- Sabitler: `AUTO_SAMPLES 5` (~2.5 s), `AUTO_SAMPLE_S 0.5`, `AUTO_CONSISTENCY 0.45` (her örnek, diğerlerinin ortalamasına karşı — leave-one-out; tutarsız örnek atılır), `AUTO_PREFIX "Person-"`, `AUTO_MERGE_SIM 0.40` (aynı kişi başka mesafeden gelirse yeni kod açılmaz, mevcut kayda eklenir; aynı karede görünen başka kişiyle birleştirilmez), `TOPUP_SIM 0.5` (iyi eşleşen kişinin örnekleri 5'e kadar tamamlanır).
- Metotlar: `_collecting`, `_next_auto_code`, `_auto_enroll(cand, exclude)`, `_recognize_one` (auto-collect, merge, top-up), `self._max_samples`.
- Kalite koşulu: göz arası ≥14 px (~2–2.5 m'den yakın), |yaw| ≤0.3, keskinlik ≥40. 5 kişi dolunca yeni yüzler "Unknown"; çipteki × ile silinir.
- UI ipucu: "New faces are saved by themselves (Person-1 to 5)...".
- Canlı durum (14:36): galeri 4/5 (Person-1..4); Person-3 ≈ Person-4 (benzerlik 0.45, aynı kişi uzak/yakın; merge guard eklenmeden önce oluştu). "P00" eski kaydı bir noktada galeriden çıkmış (14:24 deploy'da 0/5) — nasıl silindiği belirsiz.
- Belgelendi: `docs/YAPILACAKLAR.md` "## Yüz tanıma v2 (8 Aralık, robotta çalışıyor; SD karta henüz yazılmadı)" + otomatik kayıt + etik maddeleri.

### 3.6 Mapping 1. adım: odometri + sekmeli arayüz
- `server/odometry.py` (yeni): `Odometry(radius, baseline, gyro_sign=None, use_gyro=True)`; `reset()`, `on_ticks(side, ticks, resolution=135, now=None)`, `on_gyro(gz, now=None)`, `_step`, `_decay`, `state()` → `{ok, x, y, theta, v, w, distance, source, gyro, gyro_sign}`. Sabitler `STILL_S=0.4`, `GYRO_FRESH_S=0.3`, `SIGN_LEARN_RAD=0.6`. Başlangıç (0,0), +y yönü (θ=π/2). Jiroskop biası dururken öğrenilir, dururken heading dondurulur; jiroskop işareti enkoder uyumundan öğrenilir (ilk yeterli dönüşe kadar `source` = "encoders", `gyro_sign` None; sonra "encoders + gyro").
- Sunucu: guarded import `WheelEncoderStamped`, `Imu`; `read_kinematics(vehicle)` yaml'ı okur (yoksa 0.0318/0.1); enkoder ve IMU subscriber'ları; `get_status` → `"odom"`; POST `/odom/reset`. Başlangıç logu: "Odometry on (wheel radius 0.0318 m, baseline 0.1 m, encoders + gyro)".
- UI (`HTML_PAGE`): header'da başlık + vehicle, pil çipi (normalde yeşil nokta), bağlantı rozeti, her sekmede kırmızı STOP; Space her yerde durdurur; WASD/oklar Route sekmesinde de çalışır. Sekmeler `tabbtn-drive/route/faces/system`, paneller `tab-drive` vb. (`section.tab-panel`, `role="tabpanel"`), URL hash `#route` vb.
  - Drive: kamera, tekerlek/ToF HUD, yön tuşları, hız slider.
  - Route: `mapCanvas` (`.map-box`, 4:3, metre ızgarası etiketli, auto-fit), ok şeklinde robot + mavi iz, yeşil başlangıç noktası; X, Y, heading, mesafe, hız, odometri kaynağı; "Reset position", "Clear trail"; `odomMsg`/`showOdomMsg()`; sağ üstte "encoders only" / "encoders + gyro".
  - Faces: kamera kutusu buraya taşınır + Face ID kartı. System: pil ve sistem.
- Robotta doğrulama: `/status?hidden=1` → `odom` ok=True, 9 s boyunca x=y=0, theta 1.5708 (kayma yok); sayfa `tabbtn-route`/`mapCanvas` içeriyor.

## 4. Kararlar ve gerekçeleri

- Kamera sorunu robot değil sayfa kaynaklı → robota dokunmadan sayfaya reconnect eklendi.
- RAM: dockerd şişkinliği (3 konteyner docker.sock'u sürekli sorguluyor: code-api, device-online, portainer; dashboard "unhealthy", health check timeout) → teleop'un kullanmadığı 8 konteyner kapatıldı; önce teleop'un ROS topic'leri ve öz-test bağımlılıkları kontrol edildi. Geri alınabilir yapıldı (politikalar kaydedildi + revert betiği). Reboot dockerd belleğini boşaltmak ve kurulumun açılışa dayanıklılığını kanıtlamak için yapıldı.
- Dokunulmayanlar: 13 dev konteyneri (içlerinde birinin kodu olabilir), ekran servisleri (ekrandaki IP/pil gider).
- Yüz tanımada asıl doğruluk kaybı hizalamasızlıktı → landmark veren YuNet seçildi. 2023mar OpenCV 4.2'de yüklenmiyor; 2022mar ONNX'i Slice dönüşümüyle uyarlandı (OpenCV'nin resmi koduyla birebir doğrulandıktan sonra kabul).
- Kayıt eşiği bilerek ≥14 px göz arası: robot kamerasında küçük yüzler farklı kişileri fazla benzetiyor.
- Keskinlik yüz kutusunun kendi çözünürlüğünde ölçülür (112x112'ye büyütmek uzak yüzü bulanık gösteriyordu).
- Kullanıcı isteği "kimseyi eklemeden, isim yazmadan, ama gerçek face recognition" → anonim track etiketi reddedildi, auto-enroll `Person-N` seçildi. Etik: auto-enroll izin vermemiş kişilerin yüz vektörünü (görüntüyü değil) saklar; projenin etik onayının kapsayıp kapsamadığını kullanıcı kontrol etmeli; kapsamıyorsa `FACE_AUTO_ENROLL=0`.
- Mapping: lidar yok → SLAM yerine tarayıcıda çizilen rota + enkoder/jiroskop odometrisi. Kullanıcı seçimi: sekmeli düzen; rota çizimi hem nokta/hazır şekil hem serbest çizim ("İkisi de").
- Adım adım ilerleme (kullanıcı istedi): 1) odometri + yeni UI, 2) rota editörü, 3) otonom takip, 4) kalibrasyon.
- UI doğrulama ayrı ajanla (yazar kendi işini doğrulamaz), önce planted farklı kopya ile kalibrasyon; düzeltmeler gerçek sayfa raporu gelince tek seferde yapılacak (kontrol sırasında sayfa değişmesin diye).
- Deploy'lar robottaki `hri.env` ve `/data/hri` (galeri) dosyalarına asla dokunmaz.

## 5. Sorunlar ve çözümler

- Kamera görünmüyor → teleop restart'ında MJPEG kopuyor, reconnect yok → JS reconnect + `/stream?t=` (çözüldü; açık sekme F5 ister).
- Boşta CPU yüksek görünüyor → açık/görünür tarayıcı sekmesi poll ediyor → hidden-tab desteği; "gizli sekme tespiti durdurur mu" PC kontrolü kullanıcının görünür sekmesi yüzünden FAIL (beklenen, 7/6 geçti).
- RAM yüksek → dockerd 464 MB + idle Duckietown servisleri swap'ta → §3.2 (çözüldü).
- Reboot sonrası teleop geç geliyor (~7 dk) → açılışta konteynerler + `duckie_selftest.py` (timeout 150, `selftest-boot.log`) önce koşuyor (sorun değil, bilgi).
- `leds` öz-test FAIL → car-interface kapalı (beklenen, açık bırakıldı).
- Ekranda 2 kişi ama 0 yüz (res10) → res10 yalnız karşıdan bakan yüzleri yakalıyor → YuNet.
- YuNet 2023mar OpenCV 4.2'de "LOAD FAILED … getMatFromTensor" (boş tensor) → 2022mar denendi: "Required argument "starts" not found" (opset-10 Slice) → `onnx_legacy_slice.py` ile 3 Slice node dönüştürüldü (çözüldü).
- OpenCV 4.2 ilk forward'da şekli kilitliyor → her giriş boyutu için ayrı net.
- WSL venv'de OpenCV 5 Caffe desteği yok → `opencv-python-headless==4.10.0.84`, `numpy<2.3` sabitlendi.
- LFW klasöründe `pairs.txt` vb. dosyalar → bench yalnız dizinleri alıyor.
- YuNet kutu genişliği FaceDetectorYN'den 5.13 px sapıyordu → genişlikte variance[0] kullanımı → 0.01 px (VALIDATION OK).
- `MAX_SAMPLES` `_recognize_one` içinde görünmüyor → `self._max_samples`.
- Keskinlik eşiği 25 (büyütülmüş kırpıntıda) robot yüzlerini reddediyordu (≈4.5) → native kutuda ölçüm, eşik 40 (robot yüzleri 70–190, hareket bulanık ~35).
- Kayıt göz eşiği 20 canlıda çok sıkı (canlı yüzler 11–18 px) → 14.
- Tutarlılık: ikili ≥0.5 aynı kişiyi reddediyordu → leave-one-out ≥0.45, tek aykırı örnek atılır; track swap (3+2 karışık) reddediliyor (test edildi).
- Aynı kişi farklı mesafede yeni kod alıyordu (Person-3/Person-4) → merge guard 0.40 + aynı karede görünenleri hariç tutma. Mevcut kopya galeride hâlâ duruyor (açık: kullanıcı Person-3'ü silebilir ya da galeriyi temizleyebilir).
- Odometri: başlangıçta "hareket" penceresi jiroskop biasını entegre ediyordu ve durunca jiroskop kuyruğu sonraki harekete taşınıyordu → `_last_motion = float("-inf")`, dururken `_gyro_used = _gyro_theta` (çözüldü). Test tarafı: açı sarması (`ad()` helper), yuvarlama toleransları.
- Route haritası sıfır yükseklik (flex-wrap içinde aspect-ratio) → `.map-box { width: 100%; }`; ızgara etiketleri kırpılıyordu → sığmayan etiket çizilmiyor.
- Patch sırasında sed/heredoc kaçış hataları → Python replace veya Edit aracı.
- Git Bash'ten `wsl.exe -e bash /mnt/...` yolu `C:/Program Files/Git/mnt/...`'e çevrildi → WSL komutlarını PowerShell'den çalıştır.
- Mock UI sayfayı yalnız açılışta okuyor → değişiklikten sonra mock yeniden başlatılmalı.
- UI kalibrasyon ajanının bulduğu (gerçek sayfada da olan) sorunlar — AÇIK: (1) Route mesaj yollarının 2/3'ü `showOdomMsg()` yerine elle (`renderOdom()`, `clearOdom()`); (2) harita ızgara fontu `0.7rem` sayfada başka yerde yok (face overlay `600 0.75rem`); (3) `.map-card`, `.map-card .stat` kuralları `.faceid-card, .sys-card` / `.sys-card .stat` kurallarının birebir tekrarı. Ayrıca planted fark: `.map-box` sabit `#0b1220` renk (planted kopyada; gerçek sayfa `var(--bg)`). Değerlendirilemeyen: tab bar klavye/ok tuşu, focus stili yok.

## 6. Prosedürler / komutlar

- Robotla iletişim WSL'den, betik dosyalarıyla (PowerShell'de inline ssh yok): `wsl -- bash /mnt/c/.../scratchpad/robot_run.sh /mnt/c/.../scratchpad/<robot_script>.sh`. `robot_run.sh`: geçici askpass (parola dosyaya yazılmaz, çıkışta silinir), uzak betiği geçici dosyaya koyup `</dev/null` ile çalıştırır. Robot parolası askpass betiklerinde geçiyor — buraya kopyalanmadı.
- Dosya kopyalama: `robot_put.sh <remote_dir> <local files/dirs...>` (scp -r, geçici askpass), host `duckie@192.168.77.2`.
- Deploy: `robot_deploy_face.sh robot_restart.sh` — `server/*.py` (duckie_teleop_server.py, face_detection.py, face_identity.py, odometry.py), `tools/duckie_selftest.py`, `sdcard/hri-setup.sh`, `sdcard/hri-test.sh` → robot `~/duckie_teleop`; `robot_restart.sh` eski teleop'u durdurur, yeniden başlatır, Face/listening/Odometry loglarını ve `/status` face+odom'u basar ("teleop up after ~18–26 s"). `wsl_auto_deploy.sh` = deploy + `pc_watch_auto.py` (40 s canlı etiket/galeri izleme) + `robot_autolog.sh`. Hiçbir deploy `hri.env` veya `/data/hri`'ye dokunmaz.
- Teleop container içinde başlatma (hri-setup.sh): `docker exec -d -e TELEOP_PORT -e TELEOP_BIND -e FACE_DETECT -e FACE_ID -e FACE_ID_THRESHOLD -e FACE_HZ -e FACE_THREADS -e FACE_ON_DEMAND -e FACE_AUTO_ENROLL -e MALLOC_ARENA_MAX=2 -e OPENBLAS_NUM_THREADS=1 duckiebot-interface bash -c "… exec python3 /tmp/duckie_teleop/duckie_teleop_server.py"`. Boot: systemd `duckie-hri-setup.service` → `~/duckie_teleop/hri-setup.sh` (log `hri-setup.log`, öz-test `selftest-boot.log`: `duckie_selftest.py topics camera tof encoders imu leds button display face faceid`).
- Robot durum kontrolü: `robot_boot_state.sh` (uptime, servis, `hri-setup.log`, `docker ps`, teleop süreci), `robot_selftest_log.sh`, `robot_inspect.sh` (konteyner envanteri), `robot_hrienv.sh`, `robot_gallery_sim.sh`/`robot_gallery_sim2.sh` (galeri kişiler arası benzerlik, `docker exec -i duckiebot-interface python3`).
- Erişilebilirlik: `wsl_ping.sh` (ping + 22 + 8888 port); teleop bekle + tarayıcı aç: `wsl_wait_teleop.sh; if ($LASTEXITCODE -eq 0) { Start-Process "http://192.168.77.2:8888/" }`.
- PC tarafı kontroller: `pc_check.py` (7 kontrol: sayfa, hidden-tab/reconnect kodu, `/system`, stream, galeri, tespit, gizli sekme), `pc_live.py`, `pc_cam.py`; Python'da proxy kapat: `urllib.request.build_opener(ProxyHandler({}))`.
- Testler (scratchpad): `test_face_logic.py`, `test_auto_real.py`, `test_e2e_real.py` (LFW), `test_odometry.py`, `validate_vs_opencv.py` (OpenCV 4.7 venv), `test_system.py`; toplu: PowerShell'den `wsl.exe -e bash /mnt/c/.../scratchpad/wsl_tests_all.sh`; `wsl_validate.sh`. JS sözdizimi: HTML_PAGE'den `<script>` çıkarıp `node --check`.
- WSL ortamı: `/var/tmp/facebench/venv` (OpenCV 4.10, onnx), `/var/tmp/facebench/venv47` (OpenCV 4.7), LFW `/var/tmp/facebench/lfw_funneled`, modeller `/var/tmp/facebench/models`.
- Benchmark: `tools/bench_face_id.py` (`--scale`), WSL runner `wsl_bench.sh`, `wsl_bench_scale.sh`; robotta küçük LFW alt kümesi `~/facebench` (sonra silinmesi planlandı — silindi mi belirsiz).
- UI önizleme: `mock_ui.py <repo> <scratchpad>` → `http://127.0.0.1:8899/` (`MOCK_STEP=1` ile poll başına hareket); headless Chrome ekran görüntüsü PowerShell'den: `chrome.exe --headless=new --disable-gpu --no-proxy-server --user-data-dir=<scratchpad>\chrome-prof --window-size=820,1150 --virtual-time-budget=4000 --screenshot=<png> http://127.0.0.1:8899/#route` (Git Bash'ten başarısız oldu).
- RAM geri alma: robotta `bash ~/duckie_teleop/ram-revert.sh`.
- Auto-enroll kapatma: robottaki `hri.env`'e `FACE_AUTO_ENROLL=0`.
- Eski kaydı yenileme: kod kutusuna aynı kodu yazıp Enroll (eski hizalamasız örnekler değişir).

## 7. Kullanıcı tercihleri

- Türkçe, kısa ve doğrudan istekler (yazım hataları normal); asistan Türkçe yanıt veriyor, sonuç + tablo + "sizden gereken" formatında raporluyor.
- Robotla her şey WSL üzerinden yapılsın, kontroller PC'den de yapılsın ("vls üzerinden yap sistemi ve gerekli kontrolleri pc üzerinden de sağla").
- "Tüm adımları uygula" dediğinde onay beklemeden uygulamayı istiyor; önemli/riskli işlerde önce rapor + öneri bekliyor (RAM'de önce rapor istedi).
- Tarayıcıda çalışır hâlde görmek istiyor; asistanın sayfayı açması beklendi.
- Yüz tanımada buton/isim girmek istemiyor: tamamen otomatik kayıt + tanıma; renkli etiketler.
- Büyük özelliklerde önce plan, sonra adım adım, her adımı kendisi test edebileceği şekilde; arayüz "friendly" olsun; sekmeli düzen.
- Kalıcı kısıtlar (önceki oturumlardan): robot parolası yalnız geçici askpass ile, hiçbir dosyaya/memory'ye yazılmaz; ext4 SD karta Windows'tan doğrudan yazılmaz, yalnız doğrulanmış block-patch pipeline; deploy `hri.env` ve `/data/hri`'ye dokunmaz; lab'daki insanları rızasız manuel kaydetmek yok (auto-enroll kullanıcı isteğiyle, etik notu verildi).

## 8. Açık işler (parça sonunda)

- UI verifying: gerçek sayfa kontrol ajanının raporu bekleniyordu; sonra kalibrasyon ajanının bulduğu 3 sorun (showOdomMsg yolları, 0.7rem font, `.map-card` CSS tekrarı) + gerçek rapordakiler tek seferde düzeltilecek.
- Mapping 1. adım kullanıcı testi: robot zeminde, `http://192.168.77.2:8888/#route` (F5), Reset position, WASD ile ~1 m düz + 90° sola + biraz daha; iz gerçek yolla uyuşuyor mu, başa dönünce konum ~0 mı; sonuca göre ölçek (radius/baseline) ayarı. Jiroskop işareti ilk yeterli dönüşte öğrenilecek.
- 2. adım: rota editörü — nokta ekleme/sürükleme, hazır şekiller (kare, üçgen, daire, çizgi, 8), serbest çizim + sadeleştirme, boyut ayarı, rotaların robotta saklanması.
- 3. adım: otonom takip — dön-sonra-git + heading düzeltmesi, Start/Pause/STOP, ToF engel duraklatma, heartbeat stop; önce tekerlekler havada, sonra zeminde 50 cm kare.
- 4. adım: kalibrasyon (1 m düz, 360° dönüş).
- Galerideki Person-3/Person-4 muhtemel kopya (sil veya galeriyi temizle) — kullanıcı kararı.
- Etik: projenin etik onayının auto-enroll'u kapsayıp kapsamadığını kullanıcı kontrol etmeli.
- Gerçek kişilerle (balıkgözü kamera, uzak yüzler) tanıma doğrulaması (YAPILACAKLAR'da).
- Eski "robot yürümüyor" sorunu: tekerlekler havada hareket testi hâlâ yapılmadı (kinematics_node çakışması artık yok).
- Bu parçadaki tüm değişiklikler (RAM, yüz v2, auto-enroll, renkler, odometri, sekmeli UI) SD kart imajına yazılmadı; repo commit edilmedi; tam yedek seçimi beklemede.
- Robottaki `~/facebench` LFW alt kümesinin silinmesi (belirsiz).
