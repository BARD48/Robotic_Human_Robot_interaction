# Bölüm s3 — 2026-12-10 oturumu (bugün)

## 1. Zaman çizelgesi
- 2026-12-10 ~11:03 — Kullanıcı önceki ssd_robo sohbetinin kapandığını söyledi; kaldığı yer bulundu.
  - Önceki oturum 2026-12-09 14:49'da SD kartın tam yedeği alınırken bitmişti.
  - Yedek `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz` 2026-12-09 18:30'da %15,6'da (10/63,9 GB, 4 MB/s) durmuş; PC o sırada kapanmış/yeniden başlamış. Dosya 4,2 GB, **yarım ve kullanılamaz**; silinmedi.
  - Sağlam tam yedek hâlâ yalnızca `C:\Users\<kullanıcı>\robo_yedek.img.gz` (2026-12-02).
- ~11:10 — Kart robota geri takıldı, Ethernet bağlandı. Robot açıldı (ping 192.168.77.2 OK).
  - Teleop sunucusu (:8888) açılışta birkaç dakika geç geldi (yüz modeli yükleniyor).
- Pil okunamadı: device-health (:8085/battery) `present: false`, log: `No battery found` / `'NoneType' object has no attribute 'group'`.
  - Pil kartı USB'de görünüyordu (`16d0:0557 MCS`, `/dev/ttyACM0`) ama veri göndermiyordu (6 sn ham okuma: boş).
  - `docker restart device-health` sonucu değiştirmedi.
- Kullanıcı: "araç hareket etmiyor".
  - Teşhis: I2C 0x40 (HAT) var, `wheels_driver_node` çalışıyor, `/chicken/wheels_driver_node/wheels_cmd` yayıncısı teleop sunucusu.
  - 0,6 sn yerinde dönme testi (`POST /cmd {"left":0.4,"right":-0.4}`): enkoder sayaçları değişmedi.
- Kullanıcı bir kablo taktı → robot yeniden başladı (yani robot o kablodan besleniyordu, pilden değil). Test yine başarısız.
- Kullanıcı SD kartı **başka bir Duckiebot gövdesine** taktı ("yeni robot").
  - Aynı hostname `chicken`, kablo IP'si 192.168.77.2.
  - Bu gövdede pil kartı USB'de hiç yok (lsusb'de 16d0 yok, ttyACM yok).
  - `wheels_cmd_executed` 0.5/-0.5 gösterdi, yani sürücü komutu uyguladı; buna rağmen enkoderler 0. **Sonuç: yazılım sağlam, motorlara güç gitmiyor (donanım/besleme).** Kullanıcı da "tekerleklere güç gitmiyor" diye doğruladı.
- Kullanıcı: "kamera URL'de görünmüyor".
  - Kamera sağlamdı: `camera_node` 30 Hz, `/stream` 3 sn'de ~1,9 MB verdi.
  - Sebep: yeni gövdenin Wi-Fi MAC'i farklı olduğu için Galaxy hotspot'ta yeni IP aldı: **<Galaxy ağı IP>** (eski <Galaxy ağı IP> artık ölü). Kullanıcı yeni adresle kamerayı gördü.
- Son tekerlek testi (robot 19 dk açık): yine dönmedi, pil yine görünmüyor. Açık sorun.
- Kullanıcı bu md dokümantasyonunu istedi.

## 2. Donanım ve ağ
- SD kart şu an "yeni" gövdede. Eski gövde: pil boşalmıştı (2026-12-09'da %12, şarj olmuyordu, input_voltage 0,02 V).
- Robotun aktif bağlantıları (2026-12-10): `hri-ethernet` (eth0 192.168.77.2/24), `hri-galaxy` (wlan0, SSID `<Galaxy hotspot adı>`, <Galaxy ağı IP>).
- PC: Ethernet 192.168.77.1/24; PC Wi-Fi da Galaxy hotspot'ta.
- Robot saati senkron değil (internet yok/NTP yok gibi davranıyor; log zamanları CST).

## 3. Yazılım / özellikler
- Değişiklik yok. Yalnızca `docker restart device-health` yapıldı.
- Açılışta auto-enroll (otomatik yüz kaydı) kameranın önünden geçen kişileri kaydetti: galeri 5/5 doldu (Person-1..5). Person-1 kullanıcıydı (2026-12-09), 2–5 yabancılar olabilir. Kullanıcıya silmeyi önerdik, yanıt yok.

## 4. Kararlar ve gerekçeleri
- Yarım yedek silinmedi (kullanıcının onayı olmadan dosya silinmiyor).
- Tam kart yedeği yerine, 2026-12-02'den beri değişen dosyaların (`/data/hri/*`, ayarlar) kablo üzerinden kopyalanması önerildi (hızlı). Tam yedek 4 MB/s ile ~4,5 saat sürüyor; PC uzun süre açık kalacaksa yapılacak.
- Motor sorunu için yazılımda değişiklik yapılmadı; kanıt donanımı gösteriyor.

## 5. Sorunlar ve çözümler
| Sorun | Kök neden | Durum |
|---|---|---|
| Yedek %15,6'da kaldı | PC kapandı / yeniden başladı | Açık; yeniden alınmadı |
| Pil okunamıyor | Eski gövde: pil kartı veri göndermiyor (pil boş?). Yeni gövde: pil kartı USB'ye bağlı değil | Açık (donanım) |
| Tekerlekler dönmüyor (iki gövdede) | Komut sürücüye ulaşıyor (`wheels_cmd_executed` doğru) ama motorlara güç yok; robot pil yerine adaptörden besleniyor olabilir | Açık (donanım) |
| Kamera sayfada yok | Robot Wi-Fi IP'si değişti (.161 → .100) | Çözüldü |

## 6. Prosedürler / komutlar (bu oturumda kullanılan)
- Robot betik çalıştırma: `wsl.exe -- bash robot_run.sh <script.sh>` (ayrıntı: prosedürler dosyası).
- Pil: `python3 -c 'urllib → http://127.0.0.1:8085/battery'` (robotta curl yok!).
- Tekerlek testi: `POST http://127.0.0.1:8888/cmd {"left":0.4,"right":-0.4}` 0,6 sn döngüyle, sonra 0/0; önce/sonra `GET /status?hidden=1` → `odom.raw.left/right`.
- Sürücünün uyguladığı komut: `docker exec duckiebot-interface /entrypoint.sh timeout 6 rostopic echo /chicken/wheels_driver_node/wheels_cmd_executed` (ros konteynerinde duckietown_msgs olmadığı için orada çalışmıyor).
- Kamera hızı: `docker exec duckiebot-interface /entrypoint.sh timeout 6 rostopic hz /chicken/camera_node/image/compressed`.
- Robot IP'si: kabloyla bağlanıp `ip -4 -br addr`, `nmcli -t -f NAME,DEVICE con show --active`.

## 7. Kullanıcı tercihleri
- Türkçe, kısa mesajlar yazıyor ("tekrar dene", "bak"). Robot başında; komutları sohbetten veriyor, denemeleri asistan uzaktan yapıyor.
- "İlk başta ping at": önce bağlantıyı doğrula.

## 8. Açık işler
1. Robotun güç beslemesi: pil bağlanıp şarj edilmeli, robot pille çalışmalı; sonra tekerlek testi + pil okuması tekrar.
2. Yüz galerisi 5/5 dolu (yabancılar olabilir): testten önce Person-2..5 silinmeli mi, kullanıcıya soruldu.
3. Koridor/yol verme deneyi (2026-12-09'da başlamıştı) tekrar yapılacak.
4. SD kartın güncel yedeği yok (yarım dosya `robo_yedek_2026-12-09.img.gz` silinebilir).
5. Wi-Fi geri dönüş servisi (`hri-wifi-return`) kurulmadı, onay bekliyor.
