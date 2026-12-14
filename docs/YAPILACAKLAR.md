# Yapılacaklar

Durum: SD kart 2 Aralık 2026'da yazıldı (118 blok), 8 Aralık 2026'da güncellendi (124 blok, doğrulandı): yüz tanıma ve "Battery & System" paneli de kartta. Robotun ilk açılışı henüz denenmedi.

## İlk açılış kontrolleri

Hazırlık: kartı robota takın, Ethernet kablosunu bağlayın, dizüstünün Ethernet'ine elle `192.168.77.1 / 255.255.255.0` verin (ağ geçidi boş), robotu açıp 2–3 dakika bekleyin.

- [ ] **Ethernet profili `192.168.77.2` adresini alıyor mu?**
  - Dizüstünden: `ping 192.168.77.2`
  - Ping geçmezse robota Wi-Fi'den bağlanıp bakın: `ip -4 addr show eth0`
- [ ] **Açılış servisi çalışıyor mu?**
  - `ssh duckie@192.168.77.2`
  - `systemctl status duckie-hri-setup.service`
  - Log: `~/duckie_teleop/hri-setup.log` ve `~/duckie_teleop/selftest-boot.log`
  - Tarayıcıda `http://192.168.77.2:8888` açılıyor mu, yüz kutuları görünüyor mu?
- [ ] **Şarj ve sistem bilgisi geliyor mu?** Sayfanın altındaki "Battery & System" paneli.
  - Batarya yüzdesi, şarj durumu, CPU/RAM/disk dolu mu? Ham veri: `http://192.168.77.2:8888/system`
  - Panel "device-health service is not answering" derse robotta: `docker ps | grep device-health` ve `curl -s localhost:8085/battery/info`
  - "No battery detected" derse bataryanın USB veri kablosu Jetson'a takılı mı bakın.
- [ ] **LED, buton ve ekran topic adları doğru mu?**
  - `~/duckie_teleop/hri-test.sh leds button display --interactive`
- [ ] Sayfa açılmazsa ya da bir test FAIL verirse çıktıları Claude'a iletin.
- [ ] Tüm sensörler: `~/duckie_teleop/hri-test.sh` (motorsuz)
- [ ] Motor testi: robot kutu üstünde, tekerlekler havadayken `~/duckie_teleop/hri-test.sh wheels --motion`

Bir şey ters giderse `C:\Users\<kullanıcı>\robo_yedek.img.gz` kartı eski hâline döndürür.

## Yüz tanımayı robota eklemek (ilk açılıştan sonra)

8 Aralık güncellemesiyle yüz tanıma kod ve modeliyle birlikte kartta; aşağıdaki gönderme adımı sadece kodu sonradan değiştirirseniz gerekir:

- [ ] Git Bash'te, proje klasöründe: `bash tools/deploy_to_robot.sh`
  - Kodları ve SFace modelini (~37 MB) kopyalar, teleop'u yeniden başlatır. Robottaki `hri.env` ayarlarına ve kayıtlı yüzlere dokunmaz.
  - Şifre sorarsa: robotun `duckie` kullanıcı şifresi.
- [ ] Test: `ssh duckie@192.168.77.2` ve `~/duckie_teleop/hri-test.sh faceid --interactive`
- [ ] Arayüzde dene: `http://192.168.77.2:8888` → Face ID paneline kod yaz (`P01`), tek kişi kameraya baksın, **Enroll**. Sonra kutunun üstünde `P01` görünmeli.
- [ ] **Eşiği gerçek koşullarda ayarla:** birkaç gönüllüyle deney odasının ışığında kaydet, farklı açı ve mesafelerden dene. Yanlış eşleşme olursa `hri.env`'de `FACE_ID_THRESHOLD`'u yükselt (örneğin 0.50); tanımıyorsa düşür (örneğin 0.40).
- [ ] Onam formu: "yüz imzası (fotoğraf değil) katılımcı koduyla robotta saklanır, istenince silinir" cümlesi etik onaydaki metinle uyumlu mu?
- [ ] Çalışma bitince ya da katılımcı çekilince: arayüzde × ile sil (galeri: robotta `/data/hri/face_gallery.json`).

## Yüz tanıma v2 (8 Aralık, robotta çalışıyor; SD karta henüz yazılmadı)

- Dedektör: YuNet 2022mar (OpenCV 4.2 için `tools/onnx_legacy_slice.py` ile dönüştürüldü), 320x240,
  canlıda ~83 ms/kare (res10: ~300 ms), 4 Hz. Yüz başına 5 nokta verir; yoksa res10'a düşer.
- Tanıma: SFace, OpenCV FaceRecognizerSF ile birebir aynı 5 noktalı hizalama (doğrulandı: aynı vektör).
- Kayıt: 5 iyi kare (~3 s); yakın, karşıdan bakan ve net yüz ister; aynı kişiyi ikinci koda kaydetmez.
- Takip: her yüzün son vektörleri birlikte eşlenir (isim kare kare oynamaz); yandan yüzler atlanır.
- LFW ölçümü, robotta (OpenCV 4.2), eşik 0.45, 5 kişi x 5 fotoğraf: %99.1 doğru, %0 karışma,
  %0 yabancı kabul. Eski yöntem (res10 + kırpma, 1 fotoğraf): %61.9 doğru.
  Yeniden ölçmek: `python tools/bench_face_id.py <lfw_funneled>`.
- Eski yöntemle yapılmış kayıtlar arayüzde "re-enroll" görünür: aynı kodla tekrar Enroll yeter.
- Otomatik kayıt (FACE_AUTO_ENROLL=1, varsayılan): tanınmayan, yakın (göz arası >= 14 px), karşıdan
  bakan ve net bir yüzden ~2.5 s'de 5 tutarlı örnek -> Person-N olarak kaydedilir, renk alır. Aynı kişi
  başka mesafeden gelirse (ortalama benzerlik >= 0.40) yeni kod açılmaz, örnekler ona eklenir; o an
  ekranda başka yüz olarak tanınan kişiyle birleştirilmez. 5 dolunca yeni yüzler "Unknown".
- Az örnekli kişiye iyi eşleşmede (>= 0.5) 5'e kadar örnek eklenir.
- Etik: otomatik kayıt kameranın önüne gelen herkesin yüz vektörünü saklar (görüntü değil). Etik onayın
  bunu kapsadığını kontrol et; kapsamıyorsa hri.env'de FACE_AUTO_ENROLL=0.
- [ ] Gerçek katılımcılarla robot kamerasında doğrulama (LFW iyi ışıklı fotoğraflar; balıkgözü kamera
      ve uzak yüzlerde oran düşebilir).

## RAM optimizasyonu (8 Aralık, robotta uygulandı)

- Durduruldu ve açılışta başlamaz (restart=no): car-interface, rosbridge-websocket, dashboard,
  portainer, code-api, files-api, device-online, device-proxy. Çalışanlar: ros, duckiebot-interface, device-health.
- zram açıldı (`nvzramconfig`, JetPack varsayılanı): 4 x 246 MB sıkıştırılmış takas, SD karttaki swap yerine.
- Teleop `MALLOC_ARENA_MAX=2` ve `OPENBLAS_NUM_THREADS=1` ile başlar (hri-setup.sh).
- Sonuç: dockerd 456 MB -> 96 MB; SD swap kullanımı 848 MB -> 0 (zram ~100 MB).
- Yan etki: LED desen servisi (`led_emitter_node`, car-interface) yok, öz-testte `leds` FAIL. Teleop LED kullanmaz.
- Yan etki (olumlu): `wheels_cmd` konusuna artık yalnız teleop yayın yapıyor (kinematics_node çakışması yok).
- Geri almak: robotta `bash ~/duckie_teleop/ram-revert.sh` (eski politikalar `ram-orig-policies.txt` içinde).

## Sonra

- [ ] Yol verme kontrolcüsünü yazmak:
  - A/B/C politikaları ve bekleme defteri (öneri bölüm 5.2)
  - "geldi" / "boşaldı" tuşlu deneyci paneli ve acil durdurma
  - CSV log
  - Bekleme defteri tanınan katılımcı koduna (`id`) göre tutulabilir; böylece robot aynı kişiyi sonraki karşılaşmalarda da hatırlar.
  - Robota kabloyla `tools/deploy_to_robot.sh` ile eklenecek, kartı çıkarmak gerekmiyor.
- [ ] Robot sorunsuz açılınca WSL'deki açılmış imajı silmek: `prepare_image.sh clean`
