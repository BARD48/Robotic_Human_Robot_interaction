# 03 — Özellikler (ne yapıyor, nerede, nasıl geldi)

Her özellik için: amaç, dosyalar, önemli sabitler/env'ler, durum. Uç noktaların tam listesi ve mimari: `02_kod_haritasi.md`.

## 1. Web teleop (başlangıç kodu)
- `server/duckie_teleop_server.py`: stdlib HTTP sunucusu + `rospy`, gömülü tek sayfa arayüz (`HTML_PAGE`). WASD/oklar, Space = STOP, watchdog 0,45 s (tarayıcı hareket sırasında 120 ms'de bir heartbeat; sekme gizlenince/odak kaybolunca durur).
- `POST /cmd {"left","right"}` → `/chicken/wheels_driver_node/wheels_cmd`. MJPEG `/stream`, durum `/status`.
- İlk repo commit'i `396fe5e` yalnız bunu içeriyor; sonraki her şey commit'lenmemiş.

## 2. Açılış servisi ve kurulum (2026-12-02)
- `sdcard/duckie-hri-setup.service` → `sdcard/hri-setup.sh` her açılışta: Docker'ı ve konteynerleri bekler → `~/duckie_teleop/*.py` + `models/` dosyalarını `duckiebot-interface:/tmp/duckie_teleop/` içine kopyalar → cv2 yoksa offline wheel kurar → kamera topic'ini bekler → `RUN_SELFTEST=1` ise motorsuz öz-test (`selftest-boot.log`) → teleop'u env'lerle `docker exec -d` ile başlatır.
- Ayarlar robottaki `/home/duckie/duckie_teleop/hri.env` (kaynak `sdcard/hri.env`). `HRI_QUICK=1` öz-testi atlar (deploy için).
- 12-08 düzeltmesi: `pgrep` kendi komut satırını eşleştirip sunucuyu hiç başlatmıyordu → `'[p]ython3 /tmp/duckie_teleop.*server.py'`.
- Öz-test: `tools/duckie_selftest.py` (topics camera tof encoders imu wheels leds button display face faceid; `wheels` yalnız `--motion` ile). Sarmalayıcılar: robotta `~/duckie_teleop/hri-test.sh`, dizüstünden `tools/run_selftest.sh`.

## 3. Yüz tespiti ve tanıma
- **v1 (12-02):** OpenCV DNN res10 SSD (`face_detection.py`), SFace tanıma (`face_identity.py`, 128-d, kosinüs eşiği 0.45), galeri `/data/hri/face_gallery.json` (yalnız embedding + takma kod, fotoğraf yok), Face ID paneli (kod + Enroll, × ile sil). OpenFace denendi, Obama/Biden'ı karıştırdığı için bırakıldı.
- **12-08 sabah:** robotta OpenCV 4.2 `deploy.prototxt` içindeki `clip: 1`'i tanımıyordu → kodda geçici prototxt kopyasıyla temizleniyor. En çok 5 kişi (`MAX_PEOPLE`, `GalleryFull`). On-demand tespit (sayfa ya da abone yoksa durur), IoU takibi, döngü başına ≤1 embedding, SFace tembel yükleme. Gizli sekmede stream kapanır (boşta CPU %116 → %2).
- **v2 (12-08 öğleden sonra):** YuNet dedektörü (`face_detection_yunet_2022mar_cv42.onnx`, OpenCV 4.2 için `tools/onnx_legacy_slice.py` ile dönüştürüldü, 320x240, ~85 ms/kare, 5 landmark) + 5 noktalı hizalama (FaceRecognizerSF ile birebir). Çok kareli kayıt (5 kare ~3 s), kalite kapısı (göz arası ≥14 px, |yaw| ≤0.30, keskinlik ≥40). LFW'de (robotta) doğru eşleşme %61,9 → %99,1, yabancı kabul %0. `FACE_DETECTOR=auto|yunet|res10`.
- **Renkli etiketler:** kişi başı kalıcı renk slotu (`PERSON_COLORS`), tanınmayan gri "Unknown".
- **Otomatik kayıt (`FACE_AUTO_ENROLL=1`):** kullanıcı isim/buton istemedi → tanınmayan, kaliteli yüzler `Person-N` olarak kendiliğinden kaydedilir (5 örnek, tutarlılık 0.45, aynı kişi farklı mesafede ise birleştirme 0.40, örnek tamamlama 0.5). 5/5 dolunca yeni yüzler "Unknown". **Etik:** rıza vermemiş kişilerin yüz vektörünü saklar; etik onay kapsamı kullanıcı tarafından kontrol edilmeli; kapatmak için `FACE_AUTO_ENROLL=0`. 12-10'da robot açılışta yabancıları kaydetti, galeri 5/5 doldu.
- Mesafe tahmini (HRI için, 12-09 kalibrasyonu): d = 0.137/h − 0.40 (h = yüz kutusu yüksekliği, normalize). Tanıma ~1,5 m'ye kadar güvenilir; 2 m'de yüz görülür ama tanınmaz.

## 4. Battery & System paneli (12-08)
- `GET /system`: device-health (`http://127.0.0.1:8085/`) verisinden pil (yüzde, şarj, kalan süre, hücre/giriş gerilimi, akım, sıcaklık), CPU/RAM/disk/GPU/sıcaklık, JetPack, uptime. device-health yoksa `/proc`/`/sys` yedeği. 2 s önbellek.
- System sekmesinde gösterilir; başlıkta pil çipi. Pil okunamazsa "No battery detected."
- Not: device-health pil kartıyla konuşamazsa `present:false` döner (12-08 sabah, 12-08 16:26, 12-10'da görüldü).

## 5. Odometri (12-08) — `server/odometry.py`
- Mesafe enkoderden, heading jiroskoptan (sürekli entegrasyon), dururken bias öğrenme ve heading dondurma. Jiroskop işareti yalnız gerçek dönüşte öğrenilir (havadaki tekerlekten yanlış öğrenme hatası 12-08'de düzeltildi) ve `/data/hri/odometry.json`'a kaydedilir (doğru değer +1).
- Çerçeve: başlangıç (0,0), robot +y'ye bakıyor. `/status` → `odom` (x, y, theta, v, w, distance, source, raw{left,right,gyro}). `POST /odom/reset`.

## 6. Sekmeli ve açık temalı arayüz
- 12-08: sekmeler Drive / Route / Faces / System (URL hash'i ile), her sekmede STOP. Kamera yalnız Drive ve Faces'te açık (`CAMERA_TABS`).
- 12-09 sabah: açık tema, mobil uyumlu (telefonda alt sekme çubuğu, 44 px dokunma alanları, harita üstte), logo. Kontrast denetimi sonrası renkler koyulaştırıldı.
- Arayüz değişiklikleri `ui-consistency` sürecinden (finding-patterns → adjusting/implementing → ayrı ajanla verifying) geçirildi.

## 7. Rota editörü ve otonom takip (12-08 akşam) — `server/route_follow.py`
- Haritada nokta ekle/sürükle/sil, serbest çizim (RDP sadeleştirme), hazır şekiller (Square, Triangle, Circle, Out & back, Figure 8), boyut ve hız ayarı, rotaları robotta kaydetme (`/data/hri/routes.json`, ≤20 rota).
- Takipçi 20 Hz: büyük hatada pivot (iç teker 0; sol teker geri gidemediği için), sürüşte pure pursuit (0.12 m ileri bakış), jiroskop damping, öğrenen ve kalıcı trim (`odometry.json`, son okunan −0.075).
- Güvenlik: sayfa 1,5 s yoklamazsa duraklar; ToF <15 cm ileri sürüşü engeller; 4 s ilerleme yoksa hata ("Are the wheels on the floor?"); herhangi bir `/cmd` rotayı bitirir; normal rota 900 s, koridor 3600 s.
- Canlı doğrulama zayıf: yalnız 12–13 cm düz rotalar başarıldı (önde engel vardı); robot sola kayıyor. Tam şekil zeminde başarıyla sürülmedi.

## 8. OLED kişi ekranı (12-09) — `server/person_display.py`
- 4 fps, 128x44 mono kareler (PIL), `display_driver_node/fragments`'e `DisplayFragment` (REGION_BODY, z=200, ttl=2) olarak yayınlanır. Yalnız ekranın ana sayfasında görünür.
- Kişi adı + etikete göre animasyon: good → OK eli + parıltı; bad → orta parmak açılıp kapanıyor (kullanıcı isteği; etik notu verildi); etiketsiz → düz yüz; tanınmayan → "?". Karşılaşma sırasında WAIT (yanıp sönen dur işareti) / YOU GO / I GO.
- Etiket önce elle (Faces'te Good/Bad, `/faces/label`) idi; HRI ile kaldırıldı, artık yol verme puanından otomatik geliyor. `FACE_DISPLAY=0` kapatır.
- Hatalar: mono8 `step` sürücüde `width*8` olmalı (`mono8_to_imgmsg` kullan); robottaki PIL 9.5 dar `rounded_rectangle`'da çöküyordu (`_rrect`).

## 9. HRI "Who goes first" — yol verme (12-09) — `server/encounter.py`, `server/yield_policy.py`
- Plan: `docs/HRI_YOL_VERME_PLANI.md` (kullanıcı onaylı). Not: plandaki `/hri/config` kodda yok.
- **Kullanıcının kuralları:** robot her karşılaşmada önce durur (≥1 s, bad kişide de); hep yol veren kişiye robot yol verir; hep yol vermeyen kişide robot durup geçer; yol veren beklerse robot hemen geçer; koridor modunda test.
- **Puanlama (kullanıcı düzeltmesiyle):** her karşılaşma ayrı puanlanır: 100 = açıkça yol verdi (durdu ya da yana çekildi), 50 = geç kaldı / 0,8 m'den yakında durdu, 0 = yol vermedi. Son 5'in ortalaması: ≥60 → yielder/**good**, ≤40 → non_yielder/**bad**, arası mixed/new; en az 2 karşılaşma. Puanlar sayfadan elle değiştirilebilir (kutuya dokun: 100→50→0→sil, "+" 100 ekler).
- **Durum makinesi:** idle → stop (≥1 s, tanıma ≤2 s) → go (bad kişi) ya da observe (≤4 s) → let_pass / pass. ENGAGE 1,5 m, yol bandı görüntü genişliğinin %20–80'i, karşılaşma ≤20 s, aynı kişi için 6 s cooldown. Uzakta yüzle tanı, yakında ToF ile mesafe. Yana çıkan kişi 100, ortada kaybolan puansız, yanından geçip giden 0. Tanınmayan kişi loglanır, puanlanmaz.
- **Koridor:** `POST /hri/corridor {"length":0.5–3.0,"speed"}` → robot bulunduğu yerden ileri gider, geri döner, STOP'a kadar tekrarlar.
- Veriler: `/data/hri/yield_history.json`, `/data/hri/encounters.jsonl`, `GET /hri/log.csv`. Sayfada Route sekmesinde "Who goes first" kartı.
- Simülasyon testleri geçti (`test_encounter.py`, eski scratchpad). **Gerçek robotta hiç puanlanmış bir karşılaşma yok:** 12-09 14:01'deki ilk koridor denemesi, robot ~0,7 m gidip WAIT'ten sonra tekerlekler dönmediği için 10 s'de hatayla bitti (pil %15).

## 10. Wi-Fi
- `sdcard/hri-hotspot.sh` (12-08): robotun kendi AP'si `chicken-hri`. Test için telefon hotspot'ları (`hri-internet`, `hri-galaxy`) eklendi. Ayrıntı: `01_proje_ve_donanim.md` ve `04_prosedurler.md` §8.

## 11. Araçlar
- `tools/deploy_to_robot.sh` (kod güncelleme), `tools/fetch_models.sh` (model indir + doğrula + YuNet dönüştür), `tools/bench_face_id.py` (LFW benchmark), `tools/test_face_offline.py`, `tools/test_face_id_offline.py`.
- `sdcard/backup_card.ps1` (salt okuma tam yedek, 12-09), `sdcard/prepare_image.sh` + `blockhash.py` + `write_patch.ps1` (blok yaması; artık kullanılmaz).
- Eski oturumların test/mock/robot betikleri yalnız geçici scratchpad'de: `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\` (silinmiş olabilir; repo'da değiller).
