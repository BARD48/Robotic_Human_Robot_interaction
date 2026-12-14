# 05 — Kararlar ve sorunlar

## Kararlar (neden böyle?)

| Karar | Gerekçe / kim verdi |
|---|---|
| İlk kurulum SD karta, kart PC'deyken yapıldı (yedek imaja kur → değişen 1 MiB blokları yaz) | Kullanıcı kararı (12-02). Windows ext4 yazamıyor, `wsl --mount` PCIe okuyucuyu desteklemiyor, 59 GB'ı baştan yazmak 4+ saat |
| Kart robotta açıldıktan sonra blok yaması **yok**; güncelleme yalnız ağ deploy'u | Yama, kartın imajla aynı olduğunu varsayar; kart artık değişti, yazmak bozar |
| Yüz tespiti OpenCV DNN (önce res10, sonra YuNet), CPU | Ek kütüphane yok; TensorRT/jetson-inference 2 GB RAM'e sığmayabilir; MediaPipe'ın aarch64 py3.8 build'i yok |
| Yüz tanıma SFace (OpenFace değil) | OpenFace farklı kişileri karıştırdı; SFace OpenCV 4.2'de yükleniyor |
| Yüz tanıma eklendi | Kullanıcı etik izin aldıklarını söyledi (12-02). Ayrı ve kapatılabilir (`FACE_ID=0`), yalnız takma kod, fotoğraf yok, silme var |
| En çok 5 kişi | Kullanıcı ("max 5 kişi"). 5'ten fazla kayıt varsa kimse sessizce silinmez |
| Otomatik kayıt `Person-N` | Kullanıcı: isim yazmak/buton istemedi ama gerçek tanıma istedi (anonim iz etiketi reddedildi) |
| Tespit 2 thread, on-demand | Diğer çekirdekler ROS, kamera ve tekerleklere kalsın |
| RAM için 8 Duckietown konteyneri durduruldu | Kullanıcı "tüm adımları uygula" dedi (12-08); teleop'un ihtiyacı yalnız ros, duckiebot-interface, device-health. Geri alınabilir |
| "Mapping" = çizilen rota + odometri (SLAM değil) | Lidar yok. Kullanıcı seçimi: sekmeli arayüz, hem nokta/şekil hem serbest çizim |
| Pivot dönüşler (iç teker 0) | Sol teker geri gidemiyor |
| Öğrenen ve kalıcı trim | Robot sola kayıyor; `chicken.yaml` trim'i uygulanmıyor çünkü komutlar doğrudan wheel driver'a gidiyor |
| Wi-Fi: ana plan robotun kendi AP'si `chicken-hri` | Kullanıcı (12-08). eduroam reddedildi (802.1X, cihazlar birbirini görmüyor) |
| Testte robot telefon hotspot'unda (önce iPhone, sonra tercih Samsung) | Kullanıcı testte robotta internet istedi (12-09) |
| `TELEOP_BIND=0.0.0.0` | Wi-Fi'dan erişim için; `hri.env`'e dokunmama kuralının tek istisnası (yedek `hri.env.bak-wifi`) |
| HRI: her karşılaşma ayrı puanlanır, son 5'in ortalaması | Kullanıcı açıkça düzeltti ("hayır 5 karşılaşmada ayrı ayrı puanlasın"); "5'te 3" ve "hepsi aynı" yorumları reddedildi |
| Yol veren beklerse robot hemen geçer | Kullanıcı; plandaki "AFTER YOU, 5 s bekle" reddedildi |
| good/bad etiketi puandan otomatik | Kullanıcı; puan elle düzenlenebilir. Elle Good/Bad butonları kaldırıldı |
| Ortada kaybolan kişi puansız, yana çıkan 100 | Plan: belirsiz sinyal puanı etkilemez |
| Mesafe modeli d = A/h + B | Basit K/h ölçümle uyuşmadı (1 m'yi 1,66 m sanıyordu) |
| Robot onaysız hareket etmez; koridor yalnız "başlat" ile | Güvenlik ve deney geçerliliği (kullanıcı robotun önündeyken başlatmak yanlış deneme olurdu) |
| Yedek yavaş olsa da yarıda kesilmez | Güvenli yedek daha önemli |
| Robot şifresi yalnız geçici askpass dosyasında; Wi-Fi şifreleri yalnız robotta | Kullanıcı ve güvenlik |
| Robotla WSL + betik dosyası | Kullanıcı isteği (PowerShell inline ssh komutları bozuyordu) |

## Sorunlar → kök neden → çözüm

| Tarih | Sorun | Kök neden | Durum |
|---|---|---|---|
| 12-02 | Yedekten imaj bağlanamadı ("no ext4 partition") | Yedek Win32 disk boyutuyla alınmış, son 3,3 MB (yedek GPT) eksik | `prepare_image.sh extend` ile sıfırla doldurma |
| 12-02 | Robotta sabit Ethernet IP yok | Yalnız Wi-Fi profilleri vardı | `hri-ethernet` NM profili (192.168.77.2) |
| 12-08 | Teleop açılışta başlamıyor | `pgrep` kendi komutunu eşleştiriyordu | `[p]ython3` kalıbı |
| 12-08 | Yüz tespiti robotta yüklenmiyor | OpenCV 4.2 `clip: 1` alanını tanımıyor | Kodda prototxt temizleme |
| 12-08 | YuNet OpenCV 4.2'de yüklenmiyor | 2023mar boş tensor; 2022mar opset-10 Slice | `tools/onnx_legacy_slice.py` |
| 12-08 | Boşta CPU %116 | Arka plandaki tarayıcı sekmesi poll ediyordu | Gizli sekmede stream kapanır, `/status?hidden=1` |
| 12-08 | Kamera sayfada görünmüyor | Teleop yeniden başlayınca MJPEG kopuyor, yeniden bağlanma yoktu | JS reconnect, `/stream?t=` |
| 12-08 | RAM %70+, 848 MB SD swap | dockerd şişmesi, boşta Duckietown servisleri | 8 konteyner durduruldu, zram |
| 12-08 | Aynı kişi iki kod aldı (Person-3/4) | Farklı mesafede yeni kayıt | Birleştirme koruması 0.40 |
| 12-08 16:26 | Robot hareket etmiyor | Pil okunamıyor, PWM sinyali doğru ama tekerlek dönmüyor → motor güç hattı | Kullanıcının fiziksel müdahalesinden sonra (16:39) pil %98 okundu, robot hareket etti; kök neden belirsiz |
| 12-08 | Rota izlenmiyor, yerinde sallanma | Jiroskop işareti tekerlekler havadayken ters öğrenildi; jiroskop örnekleri düşüyordu | İşaret yalnız gerçek dönüşte + kalıcı; sürekli entegrasyon |
| 12-08 | Robot sola kayıyor | Sol tekerlek sürtünmesi/zayıflığı (donanım) | Pure pursuit + öğrenen trim; donanım temizliği önerildi (açık) |
| 12-09 | OLED "bad callback" | mono8 `step` yanlış | `mono8_to_imgmsg` |
| 12-09 | PIL 9.5 `rounded_rectangle` çökmesi | Dar kutuda yarıçap | `_rrect` |
| 12-09 | HRI denetim bulguları (cooldown atlama, timeout'ta kaybolan puan, asılı WAIT, kaybolan kişiye hep 100, çift dokunma, hatalı isteğe yanıt yok, silinen kişinin geri gelmesi, koridorun 900 s'de durması) | — | Hepsi düzeltildi, testler eklendi |
| 12-09 | Yanlış mesafe (robot ~0,9 m'de duruyordu) | K/h modeli | Kalibrasyon: FACE_A 0.137, FACE_B −0.40 |
| 12-09 | Robot telefon hotspot'undan düşüp `chicken-hri`'ye geçti, dönmedi | NM davranışı; Galaxy'de "Activation: failed" | Kabloyla `nmcli con up`; kalıcı servis izin sınıflandırıcısınca reddedildi (açık) |
| 12-09 | Wi-Fi'dan SSH yine kabloya gidiyordu | `ROBOT_IP` WSL'e geçmiyordu | `WSLENV=ROBOT_IP/u` |
| 12-09 14:02 | Koridor 10 s'de "no progress for 4 s" | Komut gidiyor, enkoder sabit; pil %15 | Açık (pil) |
| 12-09 | Pil şarj olmuyor | Giriş gerilimi 0,02 V: kablo yanlış girişte ya da kablo/adaptör enerji vermiyor | Açık |
| 12-09 | Tam yedek %15,6'da kaldı | PC kapandı/yeniden başladı | Açık |
| 12-10 | İki farklı gövdede tekerlekler dönmüyor | `wheels_cmd_executed` komutu gösteriyor, enkoder sabit, pil kartı veri vermiyor/USB'de yok → motorlara güç yok | Açık (donanım) |
| 12-10 | Kamera sayfada görünmüyor | Kart yeni gövdede, Wi-Fi IP .161 → .100 | Çözüldü (yeni adres) |
| sürekli | PowerShell inline ssh bozuluyor; Git Bash WSL yollarını bozuyor; heredoc kaçışları | — | Betik dosyası + WSL |
