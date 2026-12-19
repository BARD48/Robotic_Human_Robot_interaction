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
- **12-19 toparlama:** arayüzün tamamı Türkçe. Sekmeler: Sürüş, Görev, Kişiler, Rota, Test, Sistem, Ayarlar.
  - Rota sekmesindeki "Who goes first" kartı kaldırıldı; aynı işler Görev ve Kişiler sekmelerinde var.
  - Faces sekmesi **Kişiler** oldu: yüz kaydı ve 5 karşılaşma puanları tek kartta ("Kişiler ve Puanlar").
  - Görev sekmesi: solda "Otonom Sürüş" kartı (plan + Otonom Sürüşü Başlat / Tam Ekran / Elle Devral / STOP) ve "Operatör Modu" kartı; sağda kamera, Canlı Görev Akışı, Bildirimler. Eski mod düğmesi kaldırıldı. "Düz Trim Sıfırla" Test sekmesine taşındı.
  - Robotun rota mesajları da Türkçe (`route_follow.py`).
- **Otonom Sürüş ekranı (12-19)** — `#auOverlay`, operatör ekranının parçalarıyla:
  - tam ekran kamera;
  - üstte tek kelime durum: HAZIR, İLERLİYOR, DURDU, BEKLİYOR, SİZ GEÇİN (mavi), BEN GEÇİYORUM, ELLE SÜRÜŞ, DURAKLATILDI, ENGEL, TAMAMLANDI, DURDURULDU, HATA;
  - ilerleme çubuğu, 7 karşılaşma adımı, kişi ve mesafe.
  - Düğmeler: Otonoma Al (O), Elle Devral (H), Telefon Sesi (V), Sesi Dene (T), STOP (Boşluk), Ekranı Kapat (Esc). Ekranı kapatmak çalışan görevi durdurmaz.
  - **Devralma kuralı** (`TeleopState.drive_cmd`): rota sürerken bir yön tuşu/ped komutu rotayı **duraklatır** (bitirmez) ve tuş robotu sürer. Duraklamışken tuşlar yalnızca sürer, plan saklanır. "Otonoma Al" `/route/resume` ile robotun o anki yerinden devam eder. STOP (`why: st`) ya da rota sürerken gelen bir dur komutu rotayı bitirir. Testler: `tools/test_drive_cmd.py` "takeover" satırları.
  - "Elle Devral" düğmesi `/route/pause {"why":"hand"}` gönderir; mesaj "Elle devralındı…" ile başlar, sayfa bunu ELLE SÜRÜŞ diye gösterir.
  - Pencereden çıkmak (blur) yalnızca tuşların sürdüğünü durdurur, otonom görevi bitirmez; sayfa gizlenirse (ekran kapanır) görev yine durur.
- **Telefon sesi (12-19)** — `server/voice_clips.py`, `GET /sound/you_go.mp3` ve `/sound/i_go.mp3`:
  - Klipler: "Lütfen, siz geçin." ve "Bekleyin lütfen, ben geçeceğim.". Ses tr-TR-EmelNeural, edge-tts ile üretildi, base64 olarak gömülü.
  - Karşılaşma durumu yield_good/let_pass olunca "siz geçin", pass/go olunca "ben geçeceğim" bir kez çalar. Canlı akış testinde de çalar.
  - Telefon sesi yalnızca bir dokunuştan sonra açar: Otonom Sürüşü Başlat, Operatör Modunu Başlat, Sesi Dene ya da Telefon Sesi düğmesi sesi açar (WebAudio, iOS için sessiz açılış sesi).
  - **İkinci sürüm (12-19 akşam, kullanıcı: "telefondan ses çıkmıyor"):** muhtemel neden, iPhone'un sessiz anahtarının Web Audio'yu susturması (sayfa yine "çalındı" diyordu). Klipler artık medya öğesi (`<audio>`) olarak çalar; medya sessiz anahtarından etkilenmez. Dokunuş içinde başlatılıp durdurulan öğe sonra kendi başına çalabilir. iOS 17+ için `navigator.audioSession.type = 'playback'`. Web Audio yalnızca yedek yol.
  - İzin: ses izni yokken sayfanın üstünde "Telefon sesi için izin gerekiyor" bandı (`#voiceBanner`) ve iki ses düğmesinde "Sesi Aç" yazar. Sesi Aç sayfada üretilen kısa bir iki tonlu sinyal çalar (dosya yok), "Şimdi Değil" bandı bu sayfa için gizler. Sayfadaki ilk dokunuş ya da tuş da sesi sessizce açar.
  - Gerçek telefonda henüz denenmedi.
  - Açık/kapalı tercihi tarayıcıda saklanır (`voiceOn`, varsayılan açık). Test sekmesinde 6. grup iki klibi çalar.

## 7. Rota editörü ve otonom takip (12-08 akşam) — `server/route_follow.py`
- Haritada nokta ekle/sürükle/sil, serbest çizim (RDP sadeleştirme), hazır şekiller (Square, Triangle, Circle, Out & back, Figure 8), boyut ve hız ayarı, rotaları robotta kaydetme (`/data/hri/routes.json`, ≤20 rota).
- Takipçi 20 Hz: büyük hatada pivot (iç teker 0; sol teker geri gidemediği için), sürüşte pure pursuit (0.12 m ileri bakış), jiroskop damping, öğrenen ve kalıcı trim (`odometry.json`, son okunan −0.075).
- Güvenlik: sayfa 1,5 s yoklamazsa duraklar; ToF <15 cm ileri sürüşü engeller; 4 s ilerleme yoksa duraklar (12-19'a kadar hata veriyordu); STOP rotayı bitirir, bir sürüş tuşu 12-19'dan beri rotayı duraklatır (Otonom Sürüş ekranına bakın); normal rota 900 s, döngülü sürüş 4 saat (12-19'a kadar 3600 s).
- Canlı doğrulama zayıf: yalnız 12–13 cm düz rotalar başarıldı (önde engel vardı); robot sola kayıyor. Tam şekil zeminde başarıyla sürülmedi.
- **Dönüş ve döngü düzeltmesi (12-19, robot kaydından):** robotta 1 m ileri-geri sürüş ilk U dönüşünde takılıp "4 s ilerleyemedi" hatasıyla bitti. Kayıtta dış teker komutu dönüş ilerledikçe 0,50'den 0,40'a düşüyor, robot da 0,40'ta tamamen duruyordu; arada açı 0,1–0,2 s değişmiyordu (takılıp sekme).
  - Pivotta dış teker artık 0,45–0,62 (`TURN_MIN`/`TURN_MAX`). Açı 0,25 s değişmezse komut her seferinde 0,05 artar, en çok +0,25, toplam en çok 0,85 (`TURN_KICK_*`, `TURN_CMD_MAX`). Robot döndükçe bu ek güç yeniden azalır.
  - Bir pivot bitene kadar aynı yöne döner (±180°'de yön değiştirmez; hedefi geçerse de geri dönmez). 150°'den büyük dönüşler her zaman sola: güçlü sağ teker iter (`U_TURN_LEFT_RAD`). Hiçbir teker geri sürülmez.
  - 4 s ilerleme olmazsa rota bitmez, **duraklar** ("Takıldı: … Otonoma Al ile tekrar dener.").
  - Döngülü sürüş (Otonom Sürüş) STOP'a kadar, en çok 4 saat (`MAX_LOOP_RUN_S`). Görev planında tek yönlü "Düz Git" kaldırıldı: İleri-Geri ve Kayıtlı Rota artık hep döngülü (kayıtlı rota son noktadan ilk noktaya döner; `/route/start` `loop` alır). Test sekmesindeki düz yürüme testleri tek yönlü kaldı.
  - Robotsuz test: `tools/test_route_turns.py` (zayıf sol teker, 0,47 altında duran pivot, %15 takılma). Aynı benzetimde eski kod yaklaşık 18,8. saniyede hatayla bitiyor (robotta 18,3. saniye); yeni kod 120 s'de 4 tur atıyor.
  - **Fazla dönme (12-19 akşam, kullanıcı: "dönüşleri biraz fazla alıyor"):** robot kaydına uydurulmuş, sensör (0,1 s) ve motor (0,12 s) gecikmeli modelde U dönüşü ~30° fazla dönüyordu; ardından ikinci bir düzeltme pivotu (kimi zaman zayıf sol tekerle sağa) geliyordu: tur başına 4 pivot. Şimdi pivot, yumuşatılmış dönüş hızı × 0,25 s kadar erken biter (en çok 18°, `TURN_LEAD_*`), hedefe 45°'den yakında ek itme bırakılır, pivottan sonra tekerler 0,15 s durur (`TURN_SETTLE_S`). Modelde tur başına 2 pivot, hiç sağa pivot yok, dönüş yolu gidiş yolundan ortalama ~2,5 cm sapıyor. Tek tekerli pivot gövdeyi ~10 cm yana kaydırır (teker aralığı); bu fark dönüş yolunun ilk ~0,5 m'sinde kapanır.
  - **Dönüşte sapma (12-19 gece, kullanıcı: "dönerken sapması fazla ve rotadan çok kaçıyor"; robot kaydından):** kayıtta pivot hedefe ~20-27° kala bitiyordu (gerçekte durunca yalnız 2-5° daha dönüyor; 0,25 s / 18° erken bitirme bir modelden gelmişti), pivot uzak noktaya göre yönleniyordu ve tek teker üzerindeki dönüş robotu 12-14 cm sola kaydırıyordu. Sürerken robot en fazla ~0,5 rad/s dönebildiği için bu fark bir bacağın neredeyse tamamında kapanıyordu. Şimdi: pivot sürüşün hedefine (0,35 m ilerideki nokta, robotun o anki yerinden) yönelir; erken bitirme 0,05 s (en çok 5°), bitiş eşiği 4°; trim yalnız robot çizgideyken (3 cm) öğrenir. İleri-Geri gibi yalnız U dönüşlü rotalarda her bacak çizginin 6 cm sağından sürülür (`PIVOT_SHIFT_M` 0,12 / 2): pivot robotu tam dönüş bacağının çizgisine bırakır, geri yay kalmaz; gidiş ve dönüş 12 cm aralıklı iki paralel çizgidir. Kayda uydurulmuş modelde kendi çizgisinden sapma ortalama 3,3-4,6 cm'den 0,2-0,7 cm'ye, %90'da 10-13 cm'den 1-2 cm'ye indi. Test: `tools/test_route_turns.py` (eski kodda bu kontroller düşüyor). Yedek: `Downloads/duckiebot-teleop/yedek_2026-12-19_donus_sapma_oncesi`.

## 8. OLED kişi ekranı (12-09) — `server/person_display.py`
- 4 fps, 128x44 mono kareler (PIL), `display_driver_node/fragments`'e `DisplayFragment` (REGION_BODY, z=200, ttl=2) olarak yayınlanır. Yalnız ekranın ana sayfasında görünür.
- Kişi adı + etikete göre animasyon: good → OK eli + parıltı; bad → orta parmak açılıp kapanıyor (kullanıcı isteği; etik notu verildi); etiketsiz → düz yüz; tanınmayan → "?". Karşılaşma sırasında WAIT (yanıp sönen dur işareti) / YOU GO / I GO.
- Etiket önce elle (Faces'te Good/Bad, `/faces/label`) idi; HRI ile kaldırıldı, artık yol verme puanından otomatik geliyor. `FACE_DISPLAY=0` kapatır.
- **Animasyon ek süresi (12-19 akşam, kullanıcı isteği):** İyi ya da Kötü etiketli kişiyle karşılaşma bitince OLED'deki animasyon `display_hold_s` (Ayarlar: "Ekran animasyonu ek süresi", varsayılan 5 s, 0–10) kadar daha sürer; etiket bu karşılaşmayla yeni gelmiş olabilir. Başka tanınan kişi görünürse ekran ona geçer. Test: `tools/test_display_hold.py`.
- Hatalar: mono8 `step` sürücüde `width*8` olmalı (`mono8_to_imgmsg` kullan); robottaki PIL 9.5 dar `rounded_rectangle`'da çöküyordu (`_rrect`).
- **Adres ve QR sayfası (12-19)** — `server/link_display.py`, `server/qr_code.py`:
  - OLED'in kendi sayfasında (sayfa 5) arayüzün adresi ve onun QR kodu gösterilir. Örnek: `http://<iPhone ağı IP>:8888`.
  - Robotun üstündeki düğmeye kısa basmak sayfaları sırayla gezer: ana sayfa → ToF → adres sayfası.
  - Adres 2 s'de bir okunur: önce Wi-Fi (`wlan0`), yoksa kablo (`eth0`). Adres değişince sayfa yeniden çizilir, yani hotspot ya da DHCP değişince ekran da kendiliğinden değişir.
  - Sayfa iki parça olarak yayınlanır: header (`hri_link_header`) ve body (`hri_link_body`). İkisi de z=250, ttl=8. Bu sayfada pil ve ağ simgelerinin üstünü örter; sayfa noktaları kalır.
  - Robotta QR kütüphanesi yok; `qr_code.py` bağımlılıksız bir kodlayıcıdır (byte mod, sürüm 1–6, L/M). `qrcode` kütüphanesiyle aynı sürüm, düzeltme seviyesi ve maske verildiğinde bit bit aynı çıktıyı verir; OpenCV ile çözüldü.
  - Adres `GET /mission/status` içinde `link_url` olarak da görünür. `LINK_DISPLAY=0` sayfayı kapatır.

## 9. HRI "Who goes first" — yol verme (12-09) — `server/encounter.py`, `server/yield_policy.py`
- Plan: `docs/HRI_YOL_VERME_PLANI.md` (kullanıcı onaylı). Not: plandaki `/hri/config` kodda yok.
- **Kullanıcının kuralları:** robot her karşılaşmada önce durur (≥1 s, bad kişide de); hep yol veren kişiye robot yol verir; hep yol vermeyen kişide robot durup geçer; yol veren beklerse robot hemen geçer; koridor modunda test.
- **Puanlama (kullanıcı düzeltmesiyle):** her karşılaşma ayrı puanlanır: 100 = açıkça yol verdi (durdu ya da yana çekildi), 50 = geç kaldı / 0,8 m'den yakında durdu, 0 = yol vermedi. Son 5'in ortalaması: ≥60 → yielder/**good**, ≤40 → non_yielder/**bad**, arası mixed/new; en az 2 karşılaşma. Puanlar sayfadan elle değiştirilebilir (kutuya dokun: 100→50→0→sil, "+" 100 ekler).
- **Durum makinesi:** idle → stop (≥1 s, tanıma ≤2 s) → go (bad kişi) ya da observe (≤4 s) → let_pass / pass. ENGAGE 1,5 m, yol bandı görüntü genişliğinin %20–80'i, karşılaşma ≤20 s, aynı kişi için 6 s cooldown. Uzakta yüzle tanı, yakında ToF ile mesafe. Yana çıkan kişi 100, ortada kaybolan puansız, yanından geçip giden 0. Tanınmayan kişi loglanır, puanlanmaz.
- **Etiket kuralı (12-19 akşam, kullanıcı isteği):** etiket 5 değil **3 karşılaşmadan** sonra; son karşılaşmaların (varsayılan 5) **ortalaması 0,5 ve üstüyse İyi, altıysa Kötü** (2/3, 2/4 İyi; 1/3 Kötü). Puanlama etiketten sonra da sürer (`update_score_after_label` artık varsayılan açık). İyi kişi robot yol verirken güvenlik mesafesine girerse 0 alır, yoksa +1; Kötü kişi kırmızı geçişte yolu kapatırsa 0, kapatmazsa +1.
  - Robotta kayıtlı ayar dosyası sürümsüzse yükleme bir kez 3 / 0,5 / açık değerlerini yazar (`mission_config.VERSION = 2`); bir sonraki kayıt sürümü yazar, sonra elle değişen değer korunur.
  - Kişi satırında ortalama da görünür ("2/3 yol verdi · ort 0.67").
- **Tanımak için yaklaşma (12-19, kullanıcı isteği):** robot tanımadığı kişiyi 1,9 m'de durup bekliyordu, oysa yüz tanıma bu kamerada ancak ~1,2 m'den yakında çalışıyor (yüz ≥40 px, göz arası ≥12 px).
  - Artık fark etme mesafesinde (`engage_m`, 2 m) görülen ama henüz tanınmayan bir yüz karşılaşma başlatmaz: gate `"slow"` döner, robot `encounter_speed` ile yaklaşır. Kişi tanınınca ya da robot `identify_m`'ye (yeni ayar "Tanıma mesafesi", 1,0 m, 0,5–2,0) gelince durur ve karşılaşma başlar. Tanınan kişide 2 m'de hemen durur (eskisi gibi).
  - Robota doğru yürüyen kişiye yaklaşılmaz, hemen durulur (yüz büyümesi, robotun kendi yolu çıkarılmış: `_walking_in_before`). Yoksa kişiye tepki için yer kalmıyor: bu kural olmadan gerçekçi testte 372'de 12 yanlış karar çıktı, kuralla 0.
  - Sayfada: bildirim "Kişi görüldü — tanımak için yaklaşıyor", durum etiketi "KİŞİ GÖRÜLDÜ · TANIMAK İÇİN YAKLAŞIYOR" (`hri.approach`), Otonom Sürüş ekranında "YAKLAŞIYOR". Bir iki kaçan tespitte yaklaşma sürer (1,5 s).
  - **Fark etme mesafesi alt sınırı (12-19 gece, kullanıcı isteği):** robotta plan `engage_m`'yi 1,0 m yapmıştı (= `identify_m`): kişi ancak 1 m'de görülüp hemen duruluyordu, yaklaşma hiç olmuyordu. Artık yüz her zaman `identify_m` + 0,5 m'den fark edilir (`ENGAGE_OVER_ID_M`); ayar ve plan kaydırıcısı en az 1,5 m; 1,5 m ve altında kayıtlı eski ayar bir kez 1,8 m'ye çıkar (`mission_config` VERSION 3).
  - Testler: `tools/test_route_turns.py` (yaklaşma 9 kontrol), `test_yield_decision.py` 372/372. Yüzün ancak 1,2 m'den yakında tanındığı bir deneme kopyasında: 371 doğru, 0 yanlış, 1 puansız (robot yaklaşırken kişi görüş alanından çıktı).
- **Koridor:** `POST /hri/corridor {"length":0.5–3.0,"speed"}` → robot bulunduğu yerden ileri gider, geri döner, STOP'a kadar tekrarlar.
- Veriler: `/data/hri/yield_history.json`, `/data/hri/encounters.jsonl`, `GET /hri/log.csv`. Sayfada Route sekmesinde "Who goes first" kartı vardı; 12-19'da kaldırıldı (Görev ve Kişiler sekmeleri).
- Simülasyon testleri geçti (`test_encounter.py`, eski scratchpad). **Gerçek robotta hiç puanlanmış bir karşılaşma yok:** 12-09 14:01'deki ilk koridor denemesi, robot ~0,7 m gidip WAIT'ten sonra tekerlekler dönmediği için 10 s'de hatayla bitti (pil %15).

## 10. Wi-Fi
- `sdcard/hri-hotspot.sh` (12-08): robotun kendi AP'si `chicken-hri`. Test için telefon hotspot'ları (`hri-internet`, `hri-galaxy`) eklendi. Ayrıntı: `01_proje_ve_donanim.md` ve `04_prosedurler.md` §8.

## 11. Araçlar
- `tools/deploy_to_robot.sh` (kod güncelleme), `tools/fetch_models.sh` (model indir + doğrula + YuNet dönüştür), `tools/bench_face_id.py` (LFW benchmark), `tools/test_face_offline.py`, `tools/test_face_id_offline.py`.
- `sdcard/backup_card.ps1` (salt okuma tam yedek, 12-09), `sdcard/prepare_image.sh` + `blockhash.py` + `write_patch.ps1` (blok yaması; artık kullanılmaz).
- Eski oturumların test/mock/robot betikleri yalnız geçici scratchpad'de: `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\` (silinmiş olabilir; repo'da değiller).
