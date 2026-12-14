# Duckiebot: Yüz Tespiti + Sensör Testleri Kurulum Planı

AID 466 HRI projesi ("This Time, I Will Wait") için. Hazırlanma: 2 Aralık 2026.

## 1. Mevcut durum

| Konu | Durum |
|---|---|
| SD kart yedeği | `C:\Users\<kullanıcı>\robo_yedek.img.gz` dosyasına ham imaj alınıyor, ~4 MB/s. Tahmini bitiş **~22:25**. Bittiğinde logda `DONE` ve SHA256 yazacak, yanında `robo_yedek.img.gz.sha256` oluşacak. |
| Donanım (çıkarım) | 64 GB kart (59.5 GiB), 14 bölümlü Jetson L4T düzeni, yani **DB21J + Jetson Nano** (2 GB mu 4 GB mı, ilk açılışta `run_selftest.sh host` söyleyecek). |
| Yazılım | Duckietown **daffy**: ROS Noetic, `ros` ve `duckiebot-interface` Docker konteynerleri. Klavye teleop (`duckie-teleop`) çalışıyor. |
| Sensörler | Kamera (IMX219), ön ToF, iki tekerlek enkoderi, IMU, RGB LED'ler; DB21 serisinde üst buton ve küçük ekran da var. |

> **Varsayım:** "mini SSD" derken robotun **microSD kartını** (şu an yedeklenen 64 GB kart) kastettiğinizi varsaydım. Ayrı bir USB SSD'ye geçiş planlıyorsanız plan değişir (Jetson Nano'yu SSD'den başlatmak ek ayar ister).

## 2. Öneriyle uyumsuzluk: önce bunu düzeltin

Öneri (§5.2, §10) **Arduino tabanlı 2WD çizgi izleyen robot** anlatıyor; elimizdeki platform Duckiebot. Final raporda şunlar güncellenmeli:

- **Platform:** Jetson Nano, kamera, ToF, enkoder, IMU, LED. Arduino, motor sürücü kartı ve satın alma bütçesi artık geçersiz.
- **Hız sınırı 0.15 m/s:** Duckiebot tekerlek komutları m/s değil, normalize değer (teleop'ta 0.15–0.80). Enkoderle gerçek hız ölçülüp 0.15 m/s'ye karşılık gelen komut değeri bulunmalı (`wheels` testi tik sayısını veriyor).
- **Sinyaller:** "Robot geçiyor / Robot bekliyor" için LED renkleri (ör. kırmızı/yeşil) ve varsa üst ekran kullanılabilir. Tüm koşullarda aynı sinyal kuralı korunmalı.
- **Kamera:** Öneri "kamera tabanlı kimlik tanıma yok" diyor. Yüz **tespiti** (yüz var mı, nerede) kimlik tanıma değildir; bu çizgiyi koruyun (embedding/kimlik yok, kare kaydı yok). Onam formuna "kamera görüntüsü robotta anlık işlenir, kaydedilmez" cümlesi eklenmeli.

## 3. Yüz tespiti: yöntem kararı

**Seçilen: OpenCV DNN + res10 SSD yüz modeli (CPU, ~5 MB).**

| Seçenek | Neden seçilmedi / seçildi |
|---|---|
| **OpenCV DNN res10 SSD** | Seçildi. Ek kütüphane yok (yalnızca `cv2` + `numpy`), model 5 MB, Haar'dan çok daha sağlam. Dizüstünde 30–60 ms/kare; Nano CPU'da birkaç FPS bekleniyor, robotta ölçülecek. |
| Haar cascade | Yan profilde ve kötü ışıkta zayıf; yedek seçenek. |
| jetson-inference (TensorRT, GPU) | Hızlı ama birkaç GB'lık konteyner çekmek gerekir; 2 GB RAM'li Nano'da Duckietown konteynerleriyle birlikte sıkışır. Gerekirse sonraki adım. |
| MediaPipe | Jetson/aarch64 + Python 3.8 için resmi paket yok. |

**Çalışmadaki rolü (öneri):** Yüz tespiti, deney koşulundaki kararı **vermez**. Öneride insan varış/geçiş olaylarını deneyci elle giriyor; bunu değiştirmek ön-kayıtlı protokolü değiştirir. Tespit sonucu yalnızca **ek log sinyali** olarak kaydedilir (manuel olaylarla karşılaştırma, katılımcının robota bakıp bakmadığı). İleride otomatik varış tespiti istenirse bu ayrı bir koşul olarak tartışılmalı.

## 4. Kurulum: önce SD karta (dizüstünde), sonra robota tak

Windows, robot kartındaki Linux (ext4) bölümüne doğrudan yazamıyor. `wsl --mount` SD okuyucuyu desteklemiyor; saat 18:21'deki deneme bu yüzden başarısız oldu. Bu yüzden kurulum **yedek imajın içine** yapılıyor ve karta yalnızca **değişen 1 MiB'lik bloklar** geri yazılıyor (provada ~36 MiB). 59.5 GB'ı baştan yazmak bu okuyucuyla 4 saati geçerdi.

Robot kapalıyken Docker konteynerlerine kurulum yapılamaz. Bu yüzden karta bir **açılış servisi** (`duckie-hri-setup.service`) konuyor. Robot her açıldığında bu servis:
- dosyaları `duckiebot-interface` konteynerine kopyalıyor,
- `import cv2` başarısızsa OpenCV'yi karttaki paketten **internetsiz** kuruyor,
- motorsuz self-test çalıştırıp logluyor,
- teleop arayüzünü **yalnızca Ethernet IP'sinde** (`192.168.77.2:8888`) başlatıyor.

Her adımın kontrol noktası geçilmeden sonrakine geçmeyin. WSL adımları PowerShell'den şöyle çalışır:
`wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/Users/<kullanıcı>/Downloads/duckiebot-teleop/duckiebot-teleop/sdcard/prepare_image.sh <adım>`

| # | Adım | Komut | Kontrol noktası |
|---|---|---|---|
| 1 | Yedeğin bitmesini bekle | yedek logu | Logda `DONE` ve `SHA256:` satırı, yanında `robo_yedek.img.gz.sha256` (2 Ara 20:37'de bitti) |
| 2 | İmajı aç | `unpack` | `OK: image matches the card backup` (SHA-256 kartla aynı) |
| 2b | İmajı kart boyutuna tamamla | `extend` | `Image padded from 63861073920 to 63864569856 bytes`. Yedek, kartın son 3.3 MiB'ını okumamış (Windows disk geometrisi yuvarlaması). O alan APP ext4'ün son blok grubunda ve **tamamen boş** olduğu doğrulandı. |
| 3 | Blok parmak izleri | `hash` | `60906 blocks hashed` |
| 4 | APP bölümünü bağla | `mount` | `Mounted /dev/loop0p1`. WSL boşta kapanınca bağlantı düşer: adımlar boyunca arka planda `wsl -d Ubuntu-24.04 -u root -- sleep 14400` açık tutun. |
| 5 | **Robotu tanı (salt-okunur)** | `inspect` | Bulunan: DB21M, Jetson Nano, L4T R32.4.4, Ubuntu 18.04, robot adı `chicken`, 29 GB boş. `duckiebot-interface` içinde **OpenCV 4.2 (dnn dahil) zaten var**, paket yedekte kalır. **Ethernet'te sabit IP yoktu** (yalnızca Wi-Fi DHCP profilleri). |
| 6 | Yükü kur | `install` | Dosyalar `duckie` sahipliğinde, servis etkin, `hri-ethernet` profili eth0'a `192.168.77.2/24` veriyor (Wi-Fi varsayılan yol olarak kalır) |
| 7 | Ayır + fsck | `umount` | e2fsck hatasız |
| 8 | Yamayı çıkar | `diff` | `68 changed blocks (68 MiB)`, hepsi APP içinde, kartın sonuna ve açılış bölümlerine dokunmuyor. Çıktı `C:\Users\<kullanıcı>\duckie_sd_patch` |
| 9 | Kartı kontrol et (yazmaz) | **Yönetici** PowerShell: `sdcard\write_patch.ps1 -Check` | `Check OK: card matches the backup` |
| 10 | Karta yaz | `sdcard\write_patch.ps1 -Apply` | `DONE: all N blocks written and verified` |
| 11 | Kartı robota tak, aç | Ethernet kablosu bağlı | 2–3 dk sonra `http://192.168.77.2:8888` açılır, yüz kutuları görünür |

Güvenlik kilitleri (provada denendi):
- `write_patch.ps1` disk 63 864 569 856 bayt değilse veya SD/USB değilse hiçbir şey yapmıyor.
- Karttaki herhangi bir hedef blok yedekten farklıysa (kart yedekten sonra kullanıldıysa) **yazmayı reddediyor**.
- Yazdıktan sonra her bloğu geri okuyup doğruluyor.
- Bir şey ters giderse yedek imaj (`robo_yedek.img.gz`) kartı eski hâline döndürür.

Disk alanı: açılmış imaj WSL'in sanal diskinde duruyor. Seyrek dosya olduğu için yalnızca dolu kısım yer kaplar. İş bitince `clean` adımıyla silin. WSL sanal diski kendiliğinden küçülmez; yer gerekirse `wsl --shutdown` sonrası `diskpart` ile `compact vdisk` yapılabilir.

### Robot açıldıktan sonra

- Açılış logları robotta: `/home/duckie/duckie_teleop/hri-setup.log` ve `selftest-boot.log` (`ssh duckie@192.168.77.2`).
- Elle testler (dizüstünden, Git Bash): `tools/run_selftest.sh host` ve `tools/run_selftest.sh --interactive`.
- Motor testi için robot **kutu üstünde, tekerlekler havada** olmalı: `tools/run_selftest.sh wheels --motion`.
- Butona **uzun basmayın**: robotu kapatabilir.
- Ayarlar: `/home/duckie/duckie_teleop/hri.env` (`AUTOSTART_TELEOP`, `TELEOP_BIND`, `FACE_DETECT`, `RUN_SELFTEST`).
- Windows'tan bağlanmak için dizüstünün Ethernet'ine elle `192.168.77.1 / 255.255.255.0` verin (ağ geçidi boş).

## 5. Yazılan dosyalar

| Dosya | Ne yapar |
|---|---|
| `server/duckie_teleop_server.py` | Teleop arayüzü + **yüz kutuları** (kamera üstünde) + HUD'da "Faces" + `/<robot>/face_detector/faces` ROS topic'i. OpenCV/model yoksa eskisi gibi çalışır. `TELEOP_BIND` ile tek adrese bağlanır. |
| `server/face_detection.py` | ROS'suz yüz tespiti çekirdeği; robotta ve dizüstünde aynı kod. |
| `models/` + `tools/fetch_models.sh` | res10 model dosyaları, SHA256 doğrulamalı indirme. |
| `offline/wheels/` | aarch64 OpenCV 4.5.5 paketi (PyPI SHA256 doğrulandı), internetsiz kurulum için. |
| `tools/duckie_selftest.py` | Konteyner içinde çalışan test seti: `topics camera tof encoders imu wheels leds button display face`. Topic adlarını ROS'tan kendisi bulur. |
| `tools/run_selftest.sh` | Dizüstünden tek komut: sistem kontrolü + dosya kopyalama + testler. |
| `tools/test_face_offline.py` | Robotsuz test: `python tools/test_face_offline.py foto.jpg` veya `--webcam`. |
| `sdcard/prepare_image.sh`, `sdcard/blockhash.py` | İmajı açma, bağlama, inceleme, kurma, yama çıkarma (WSL). |
| `sdcard/write_patch.ps1` | Yalnızca değişen blokları karta yazar ve doğrular (Windows, yönetici). |
| `sdcard/hri-setup.sh`, `hri.env`, `duckie-hri-setup.service` | Robotta her açılışta çalışan kurulum. |

Doğrulananlar:
- Yüz modeli örnek fotoğrafta 1 yüz buldu (güven 0.998), yüzsüz fotoğrafta 0 buldu.
- Teleop sunucusu sahte ROS ile çalıştı: yüz kutusu arayüzde doğru yerde, watchdog çalışıyor, model yokken sunucu yine açılıyor.
- Kart akışının tamamı 300 MB'lık sahte bir Jetson imajında prova edildi. Yazılan sonuç beklenen imajla birebir aynı çıktı, kurcalanmış "kart" reddedildi.
- Açılış betiği sahte docker ile denendi: OpenCV yok → kur → test → teleop yolu çalıştı.

Doğrulanmayanlar:
- **Gerçek kartta ve robotta henüz hiçbir şey çalışmadı.**
- LED servis adı ve buton/ekran topic adları ilk açılışta görülecek.
- `hri-ethernet` profili robotta henüz denenmedi. Robotu Ethernet'le bir router'a takarsanız DHCP yerine bu sabit IP'yi alır. Geri almak için `/etc/NetworkManager/system-connections/hri-ethernet` dosyasını silin.

## 6. Açık sorular

- Jetson Nano 2 GB mı 4 GB mı? (ilk açılışta `tools/run_selftest.sh host` söyleyecek; 2 GB ise GPU'lu seçeneklerden uzak durulmalı.)
- Yüz tespiti yalnızca log sinyali mi olacak, yoksa sunumda canlı demo olarak da mı gösterilecek?
- Etik kurul başvurusu kamera işlemeyi içeriyor mu? İçermiyorsa güncellenmeli.
