# 01 — Proje ve donanım

## Proje
- **Amaç:** AID 466 (HRI) dönem projesi, ekip Baha Özsoy + Murat Dinç. Önerinin adı: "This Time, I Will Wait" (History-Aware Yielding with a Low-Cost Mobile Robot). Robot, karşılaştığı kişilerin geçmişte yol verip vermediğini hatırlar ve ona göre ya yol verir ya da geçer.
- **Gerçekleşen sistem:** Duckiebot üzerinde çalışan, tarayıcıdan kullanılan tek bir web uygulaması (`server/duckie_teleop_server.py`, port 8888):
  - klavye/telefonla sürme + canlı kamera,
  - yüz tespiti (YuNet) + tek örnekten yüz tanıma (SFace), otomatik kişi kaydı (`Person-1..5`),
  - pil ve sistem paneli,
  - odometri (enkoder + jiroskop), çizilen rotayı otonom takip, kayıtlı rotalar,
  - HRI "Who goes first" yol verme davranışı + koridor deneyi modu, puan defteri, CSV log,
  - robotun OLED ekranında kişi adı + good/bad animasyonu, WAIT / YOU GO / I GO.
- Öneri metni Arduino robot anlatıyor; protokol/onam formu Duckiebot'a ve yüz tanımaya göre güncellenmeli (açık iş).

## Robot
| Özellik | Değer |
|---|---|
| Model | Duckietown Duckiebot **DB21M** (`/data/config/robot_configuration`) |
| Bilgisayar | NVIDIA Jetson Nano **2 GB** (MemTotal ≈ 1971 MB), CPU-only kullanılıyor (CUDA yok/kullanılmıyor) |
| OS | JetPack 4.4.1 / L4T R32.4.4, Ubuntu 18.04.5, host Python 3.6 |
| Yazılım | Duckietown **daffy** v4.1.0, ROS Noetic Docker konteynerlerinde (`ros`, `duckiebot-interface`, `device-health`); konteyner Python 3.8, OpenCV 4.2.0 |
| Hostname / ROS namespace | `chicken` (`/chicken/...`) |
| Kullanıcı | `duckie` (uid 1000), şifre Duckietown varsayılanı (dokümana yazılmaz) |
| Kamera | 640x480, 30 Hz, balıkgözü; `camera_node/image/compressed` |
| Ön ToF | `front_center_tof_driver_node/range`, ~12,8 Hz |
| Enkoderler | `left/right_wheel_encoder_node/tick`, 135 tick/tur |
| IMU | `imu_node/data` (jiroskop z heading için) |
| Kinematik | `/data/config/calibrations/kinematics/chicken.yaml`: radius 0.0318, baseline 0.1, trim 0.012 (trim kullanılmıyor; komutlar doğrudan wheel driver'a gidiyor) |
| Motor sürücü | HATv3, PCA9685 PWM çipi I2C bus 1. Notlarda iki adres geçiyor: 12-08 PWM okuması **0x60**'ta yapıldı; `i2cdetect`'te 0x40 ve 0x42 de görünüyor. Sol motor pwm ch8 (in1 ch10, in2 ch9), sağ motor pwm ch13 (yön GPIO). I2C'de 0x3c = OLED |
| OLED | ssd1306 128x64, `display_driver_node`, `DisplayFragment` (gövde bölgesi 128x44, maks 5 fps) |
| Pil | DuckieBattery, USB veri bağlantısı `/dev/ttyACM0`. Görülen USB kimlikleri: `16d0:0557` (12-08 akşamı ve 12-10, eski gövde) ve `04d8:ecb7` (12-08 sabahı notu). `device-health` (port 8085) okur. **Motor gücü pilden gelir.** |
| Wi-Fi | USB Realtek `0bda:c811` (wlan0), AP+client aynı kanalda destekli, txpower 12 dBm (kısa menzil) |
| Bilinen donanım sorunu | Sol tekerlek zayıf/sürtünmeli: geri gitmiyor, ileri için ~3× komut istiyor; robot sola kayar. Yazılım pivot dönüş ve öğrenen trim ile telafi ediyor |
| Saat | Robot saati yanlış (CST, bazen 2026-06 tarihli loglar) |

### 2026-12-10: SD kart başka gövdede
SD kart 12-10'da başka bir Duckiebot gövdesine takıldı. Aynı hostname (`chicken`) ve aynı kablo IP'si ile açılıyor, ama Wi-Fi MAC farklı olduğu için telefon hotspot'unda farklı IP alıyor (<Galaxy ağı IP>). Eth MAC: eski gövde `<MAC>`, yeni gövde `<MAC>`. Yeni gövdede pil kartı USB'de hiç görünmüyor ve tekerlekler dönmüyor (bkz. 08_acik_isler).

### RAM durumu (2026-12-08'den beri, robotta kalıcı)
- Durdurulan + `restart=no` konteynerler: `car-interface`, `rosbridge-websocket`, `dashboard`, `portainer`, `code-api`, `files-api`, `device-online`, `device-proxy`. Çalışanlar: `ros`, `duckiebot-interface`, `device-health`.
- zram açık (`nvzramconfig`, 4 × 246 MB). Teleop `MALLOC_ARENA_MAX=2`, `OPENBLAS_NUM_THREADS=1` ile başlar.
- Sonuç: dockerd 456 → 96 MB, SD swap 848 MB → 0.
- Yan etkiler: LED servisi (car-interface içinde) kapalı, açılış öz-testinde `leds` FAIL beklenir; `wheels_cmd`'e yalnız teleop yayın yapar (kinematics_node çakışması yok).
- Geri alma: robotta `bash ~/duckie_teleop/ram-revert.sh`. 13 eski geliştirme konteyneri bilerek bırakıldı.

## SD kart ("mini SSD")
| Özellik | Değer |
|---|---|
| Kart | 64 GB microSDXC, tam boyut **63 864 569 856** bayt (60906 × 1 MiB) |
| PC'de | Disk 1, BusType SD, `\\.\PhysicalDrive1`; dahili PCIe BayHubTech okuyucu (`wsl --mount` çalışmaz, ~4–8 MB/s) |
| Düzen | GPT, 14 bölüm (Jetson L4T); ana bölüm APP ext4, bayt ofseti 14 680 064 |
| Tam yedek (geçerli tek yedek) | `C:\Users\<kullanıcı>\robo_yedek.img.gz` (12 530 918 255 B, 2026-12-02, SHA256 `6605a026eae74f45898835fd6253eeb7f00a3e0d84f4eedba979a3b22ee05993`, `.sha256` dosyası yanında). Kartın son ~3,3 MB'ı (boş APP sonu + yedek GPT) bu yedekte yok |
| Yarım yedek | `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz` (4,2 GB, %15,6'da kaldı, **kullanılamaz**, silinmedi) |
| Karta yazılanlar | 2026-12-02 118 blok (ilk kurulum: açılış servisi, teleop, yüz tespiti, test araçları, `hri-ethernet`), 2026-12-08 124 blok (Face ID + Battery & System paneli). Sonraki tüm değişiklikler robota ağ üzerinden deploy edildi; kart artık blok yamasıyla yazılmaz |
| WSL imajı | `/var/tmp/duckie-sd/robo.img` (WSL Ubuntu-24.04), kartla artık eşleşmiyor; silinebilir (`prepare_image.sh clean`) |

## Ağ
| Bağlantı | Ayrıntı |
|---|---|
| Kablo | PC Ethernet `192.168.77.1/24` (elle, ağ geçidi yok) ↔ robot eth0 `192.168.77.2/24` (NM `hri-ethernet`, never-default). UI `http://192.168.77.2:8888` |
| Robot kendi AP'si (ana plan) | NM `hri-hotspot`, SSID `chicken-hri`, WPA2, kanal 6, `10.42.0.1/24`, NM dnsmasq DHCP. Öncelik 50 (test döneminde yedek). Yönetim: `~/duckie_teleop/hri-hotspot.sh on|off|status` |
| Test: Samsung | NM `hri-galaxy`, SSID `<Galaxy hotspot adı>`, öncelik 250 (tercih). Robot <Galaxy ağı IP> (12-09, eski gövde) / <Galaxy ağı IP> (12-10, yeni gövde). PC de bu ağda |
| Test: iPhone | NM `hri-internet`, SSID `<iPhone hotspot adı>` (kıvrık ’), öncelik 200. Robot <iPhone ağı IP> |
| Davranış | Robot bir kez `chicken-hri`'ye düşerse telefon geri gelince kendiliğinden dönmez → kabloyla `sudo nmcli con up hri-galaxy`. Kalıcı geri dönüş servisi kurulmadı (izin reddedildi, kullanıcı onayı bekliyor) |
| Sunucu bağlanma | `TELEOP_BIND=0.0.0.0` (kablo + Wi-Fi). Kimlik doğrulama yok: aynı ağdaki herkes robotu sürebilir |
| Reddedilen | eduroam (802.1X, istemci izolasyonu) |

Şifreler yalnız robotun NetworkManager dosyalarında; hiçbir dokümana yazılmaz.

## Dizüstü
Windows 11, NVMe 1 TB (Disk 0), Ethernet "Ethernet" (Realtek GbE), Python 3.14 (`python`/`py`), Node (`C:\Program Files\nodejs\node.exe`), 7-Zip, OpenSSH. WSL `Ubuntu-24.04` (mirrored networking; dts 6.2.27 kurulu, ilk açılışta daffy seçimi kullanıcıya kaldı; `dts init_sd_card` bu kartta **asla** çalıştırılmamalı). Sistem genelinde SOCKS proxy var.
