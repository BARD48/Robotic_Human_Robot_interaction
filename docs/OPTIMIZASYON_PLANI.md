# Robot Optimizasyon Planı — açılışı hızlandırma, yükü ve güç tüketimini azaltma

Robot: Duckiebot DB21M "chicken" (Jetson Nano **2GB**, 4 çekirdek, 2 GB RAM)
Hazırlanma: 13 Aralık 2026. Aynı gün uygulandı; neyin uygulandığı ve neyin bilerek yapılmadığı en sondaki **"9. Uygulananlar"** bölümünde.

Kurallar:
- Her adımda projenin çalışan hâli korunur.
- Her değişikliğin bir geri alma betiği olur.
- Her aşamadan sonra aynı ölçüm tekrarlanır; bir sonraki aşamaya ancak bundan sonra geçilir.

---

## 1. Bugünkü durum (13 Aralık'ta robotta ölçüldü)

### 1.1 Açılış: güç verildiği andan sayfa açılana kadar yaklaşık 5 dk 50 sn

| Saniye | Ne oluyor | Süre |
|---|---|---|
| 0 → 31 | Çekirdek, ağ, temel servisler | 31 sn |
| 31 → 158 | **Docker hazırlanıyor**. 61–131 sn arasında 70 sn boşta bekliyor, sonra container'ları yüklemek 26 sn sürüyor. | **127 sn** |
| 158 → 178 | hri-setup container'ları bekliyor (sabit `sleep`'ler) | 20 sn |
| 178 → 241 | Dosyalar ve modeller container'a kopyalanıyor, OpenCV kontrol ediliyor. Bu her açılışta tekrarlanıyor. | **63 sn** |
| 241 → 256 | Kameranın yayına başlaması bekleniyor | 15 sn |
| 256 → 339 | **Açılış öz-testi** (kamera, ToF, IMU, yüz modelleri…) | **83 sn** |
| 339 → 349 | Teleop sunucusu başlıyor, sayfa açılıyor | 10 sn |

Ek bulgular:
- `dt_init.service` 13 dakika sonra hâlâ "running" durumundaydı. Bu yüzden sistem açılışı hiçbir zaman "bitti" olarak işaretlenmiyor (`multi-user.target` bekliyor).
- Çekirdek `quiet` ile açılıyor. HDMI ekranında NVIDIA logosundan sonra neredeyse hiçbir şey yazmıyor, robot arkada açılsa da ekran "takılmış" gibi görünüyor.

### 1.2 Robot boştayken CPU (sayfa açık, görev beklemede)

Yük ortalaması 6.4, toplam CPU yaklaşık %58. 4 çekirdeğin 2'den fazlası sürekli dolu.

| Süreç | CPU | Not |
|---|---|---|
| **device-health** (Duckietown pil servisi) | **~%100 (bir çekirdeğin tamamı)** | Pil sürücüsünde bekleme yapmayan bir döngü var (`parsed is None: continue`). Sadece pil yüzdesini okumak için bir çekirdeği yiyor. |
| Teleop sunucusu (bizim proje) | %65–83 | Çoğu yüz algılama (YuNet, 4 Hz) ve tanıma |
| nvargus-daemon + kamera düğümü | %16–22 | Kamera **640×480 @ 30 fps** çalışıyor, oysa yüz algılama saniyede 4 kare kullanıyor |
| Diğer ROS sürücüleri (IMU, ToF, ekran, encoder'lar, 3 ekran çizici, 2 HTTP API düğümü) | ~%25 toplam | Ekran çiziciler ve HTTP API düğümleri bu projede kullanılmıyor |

### 1.3 Bellek, disk, güç modu

- **RAM:** 1.57 GB / 2 GB dolu, yaklaşık 340 MB boş, 250 MB swap kullanılıyor. Container'ların payı:
  - duckiebot-interface 635 MB (teleop dahil)
  - ros 99 MB
  - dockerd 90 MB
- **Docker:**
  - 24 container var, yalnızca 3'ü çalışıyor. 13 tanesi eski geliştirme container'ı ve birinin kodu olabilir.
  - 88 imaj var; **9.2 GB'ı kullanılmıyor**.
  - Docker ağdan **parolasız (TCP 2375)** komut kabul ediyor.
- **Güç modu:** MAXN (10 W), 4 çekirdek 1.48 GHz, fan kapalı.
- **Gereksiz host servisleri:**
  - snapd (yüklü hiç snap yok)
  - ModemManager, whoopsie, apport, kerneloops
  - bluetooth, spice-vdagent, rpcbind/nfs, ubuntu-fan, gpsd, pppd-dns, udisks2
  - apt-daily zamanlayıcıları, anacron

### 1.4 Güç sorunuyla bağlantısı

Bugünkü ani kapanmaların asıl nedeni pilin boot modunda kalmasıydı; bu düzeldi. Ama yük de önemli:
- Açılışta Docker, üç container, dosya kopyalama ve öz-test **aynı anda** en yüksek akımı çekiyor.
- Boştayken bile 2+ çekirdek dolu.

Bu yükü azaltmak `soctherm: OC ALARM` riskini ve pil tüketimini doğrudan düşürür.

---

## 2. Hedefler

Aşağıdaki değerler tahmindir; her aşamada ölçülerek doğrulanacak.

| | Bugün | Aşama 1 sonrası | Aşama 2 sonrası | Aşama 3 sonrası | + Aşama 4 (bilgisayarda işleme) |
|---|---|---|---|---|---|
| Açılıştan sayfaya | ~5 dk 50 sn | ~2 dk 30 sn | ~2 dk | ~1 dk–1 dk 30 sn | aynı |
| Boştaki CPU (4 çekirdekten) | ~%58 | ~%30–35 | ~%20–25 | ~%20 | ~%8–12 |
| Kullanılan RAM | 1.57 GB | ~1.45 GB | ~1.1–1.2 GB | ~1.0 GB | ~0.9 GB |
| Güç ayarı | yok | yok | **Güç profili seçimi** (Performans / Dengeli / Tasarruf) | aynı | aynı |

---

## 3. Aşama 0 — Güvence ve ölçüm (risk yok, ~1 saat)

0.1 **SD kartın tam yedeği.** Mevcut `sdcard/backup_card.ps1` düzeniyle alınır. Bütün aşamaların güvencesi budur.

0.2 **Proje klasörünü git'e almak.** Şu an sürüm kontrolü yok. Her aşama ayrı bir commit olur ve geri dönüş kolaylaşır.

0.3 **Ölçüm betiği:** `tools/perf_baseline.sh`. Her aşamadan sonra aynı ölçümleri alır:
- açılış zaman çizelgesi (hri-setup günlüğü ve Docker günlüğünden)
- 10 sn ortalama CPU, süreç bazında
- RAM ve swap
- CPU sıcaklığı
- **gerçek güç tüketimi:** Şarj kablosu çıkarılınca pilin bildirdiği gerilim × akım = Watt. Pil artık okunuyor, bunu ilk kez ölçebiliriz.

0.4 **Adil karşılaştırma testi.** "Başka robotta, başka SD kartla ekran hemen açıldı" gözleminde iki şey birden değişti: robot da kart da. Hangisinin etkili olduğunu ayırmak için:
- **bizim kartı** diğer robota takın, ya da
- diğer kartı bu robota takın.

---

## 4. Aşama 1 — Hızlı kazanımlar (düşük risk, proje kodu değişmez, ~1 gün)

Her madde ayrı ayrı uygulanır ve geri alınabilir. Hepsi için tek bir `opt-revert.sh` yazılır.

### 1.1 device-health'in bir çekirdeği yemesini durdurmak
- **Geçici çözüm:** `docker update --cpus 0.2 device-health`. Pil okunmaya devam eder, CPU tavanı %20 olur.
- **Kalıcı çözüm:** Aşama 2.1 (pili kendimiz okumak).
- **Kazanç:** yaklaşık **1 çekirdek**. Tek başına en büyük güç tasarrufu bu.

### 1.2 Açılış öz-testini açılış yolundan çıkarmak
- Teleop **önce** başlar. Öz-test ondan sonra düşük öncelikle (`nice`) arka planda çalışır, ya da hiç otomatik çalışmaz ve System sekmesinde "Öz-test çalıştır" düğmesiyle çalıştırılır.
- **Kazanç:** ~83 sn ve açılışın en yoğun anındaki ek akım.

### 1.3 hri-setup'ı akıllandırmak
- Dosyalar yalnızca **değiştiyse** kopyalanır. Bir parmak izi (sha256) dosyası tutulur; aynıysa kopyalama ve OpenCV kontrolü atlanır.
- Sabit `sleep`'ler yerine "hazır mı?" kontrolleri kullanılır.
- Kamera beklemesi yalnızca gerektiği kadar yapılır.
- **Kazanç:** ~60–75 sn.

### 1.4 Docker'ı temizlemek — **onayınız gerekiyor**
- Çalışmayan 21 container ve kullanılmayan imajlar (9.2 GB) silinir. Docker açılışta bunları tek tek yüklediği için açılış kısalır (bugün 127 sn).
- 13 eski geliştirme container'ı birinin kodunu içerebilir. Silmeden önce `/data/backup/`'a arşivlenir, ya da ekibe sorulur.
- **Parolasız TCP 2375 portu** kapatılır; Docker yalnızca robotun içinden kullanılır. Bu güvenlik için de doğru olan.
  - Dikkat: `dts` araçları, örneğin pil yazılımı güncelleme, bu portu kullanıyor.
  - Bu yüzden bir `dts-on` / `dts-off` betiği eklenir; port gerektiğinde açılır.
- **Kazanç:** tahminen 40–80 sn ve 9 GB disk. Kesin süre ölçülecek.

### 1.5 `dt_init`'in bitmemesi
- Neyi beklediği bulunur ve düzeltilir. Açılış "bitti" olarak işaretlenir.
- **Dokunulmayacak kısım:** HUT kartını açık tutan GPIO 149 satırı. Bu kısım kesinlikle korunur.

### 1.6 Gereksiz host servislerini kapatmak
- Kapatılacaklar: snapd, ModemManager, whoopsie, apport, kerneloops, spice-vdagent(d), rpcbind/nfs, ubuntu-fan, gpsd.socket, pppd-dns, udisks2, apt-daily zamanlayıcıları, motd-news.
- Bluetooth: kullanmıyorsanız kapatılır.
- Kapatma `systemctl disable`/`mask` ile yapılır; liste geri alma betiğinde tutulur.
- **Kazanç:** birkaç saniye açılış, 50–100 MB RAM, arka planda daha az disk yazma.

### 1.7 Kamerayı 30 fps'den 15 fps'e indirmek
- Yüz algılama saniyede 4 kare kullanıyor; 15 fps önizleme de akıcı görünür.
- **Kazanç:** nvargus ve kamera düğümünde ~%8–10 CPU, Wi-Fi'de yarı yarıya daha az veri.
- Hareket testleriyle (yaklaşma/uzaklaşma) doğrulanır.

### 1.8 Ekranın "takılmış" görünmemesi
- **Yöntem 1:** Açılış ayarından `quiet` kaldırılır (`/boot/extlinux/extlinux.conf`, önce yedeklenir). Ekranda açılış adımları görünür.
- **Yöntem 2:** hri-setup her adımı (Docker hazır, teleop başlıyor, adres…) HDMI ekranına ve robotun küçük ekranına yazar.

### 1.9 (İsteğe bağlı) SD karta yazmayı azaltmak
- Sistem günlükleri RAM'de tutulur (journald `Storage=volatile`).
- Ani kapanmalarda kartın bozulma riski azalır.
- Bedeli: yeniden başlatınca eski günlükler kaybolur.

**Aşama 1 sonunda:** ölçüm (Aşama 0.3) ve projenin tam testi (öz-test, Mission akışı, hareket testi, sürüş).

---

## 5. Aşama 2 — Projeyi hafifletmek (orta risk, kademeli, ~2–3 gün)

### 2.1 Pili kendimiz okumak, device-health'i kapatmak
- Teleop sunucusuna küçük bir pil okuyucu eklenir. Duckietown sürücüsüyle aynı protokolü kullanır:
  - USB seri port `/dev/ttyACM0`, 9600 baud
  - `??` → bilgi, sonra düzenli veri satırları
- Fark: zaman aşımlı okuma yapar, saniyede 1 kez okur, boşta döngü yok.
- Boot modu algısı da buraya taşınır. Pil boot modundayken port bırakılır, böylece `dts` güncellemesi engellenmez.
- Sonra device-health container'ı kapatılır.
- **Kazanç:** ~1 çekirdek (1.1 kalıcı hâle gelir), bir container daha az, açılış daha kısa.

### 2.2 Sadece gereken ROS sürücüleri
- Yeni bir `hri_drivers.launch` dosyası yazılır. Sadece şunları başlatır:
  - kamera, tekerlek sürücüsü, 2 encoder, ToF, IMU, LED sürücüsü, ekran sürücüsü, düğme
- Atılacaklar:
  - `robot_state_publisher`
  - `robot_http_api` ve `ros_http_api`
  - 3 ekran çizici (sağlık, ağ, robot bilgisi)
  - joystick
- Robotun küçük ekranında IP ve pil bilgisi yine görünsün diye bunu bizim `person_display` çizer.
- ROS çekirdeği (`roscore`) aynı container içinde çalıştırılır ve **`ros` container'ı kapatılır**.
- **Kazanç:** ~%10–15 CPU, 200–300 MB RAM, bir container daha az.

### 2.3 Kendi imajımız: kopyalama yok, çökünce kendini yeniden başlatsın
- Mevcut duckiebot-interface imajının üstüne **`hri-robot:local`** imajı oluşturulur. İçinde sunucu, modeller ve `hri_drivers.launch` hazır bulunur.
- Açılışta `docker cp` ve `docker exec` yapılmaz; container doğrudan doğru sırayla başlar.
- Bugün teleop çökerse **kimse yeniden başlatmıyor**. Yeni yapıda bir süpervizör ya da restart politikası bunu otomatik yapar.
- Güncelleme (deploy) yine bir komutla yapılır. Eski imaj etiketli tutulur, geri dönüş tek komut.

### 2.4 Yüz işlemeyi ucuzlatmak
- **JPEG'i küçük çözmek:** Kare doğrudan 320×240 olarak açılır (`cv2.IMREAD_REDUCED_COLOR_2`), çünkü YuNet zaten küçük görüntüyle çalışıyor. Açma ve küçültme maliyeti yaklaşık %60 düşer.
- **Uyarlamalı hız:** 5 sn yüz görülmezse 2 Hz, yüz varken 4–5 Hz.
- **Tanıma:** Aynı kişiyi her karede tanımak yerine takip edilen her yüz için bir kez tanıma yapılır. Mevcut önbellek kontrol edilip gerekirse sıkılaştırılır.
- **Kazanç:** teleop'un %65–83'lük yükünden tahminen %25–40 daha az.
- Hareket testleri (60'lık simülasyon setleri) değişmeden geçmeli.

### 2.5 Güç profilleri — **güç tüketimini ayarlayabilmek için**

System sekmesine bir "Güç profili" seçimi eklenir:

| Profil | CPU | Kamera | Yüz | Kullanım |
|---|---|---|---|---|
| **Performans** | MAXN, 4 çekirdek, 1.48 GHz | 15 fps | 4–5 Hz | Deney sırasında |
| **Dengeli** | 4 çekirdek, en fazla ~1.2 GHz | 15 fps | 3 Hz | Günlük kullanım |
| **Tasarruf** | 5 W modu (2 çekirdek, 918 MHz) | 10 fps | 2 Hz | Bekleme, sergileme, düşük pil |

- Seçim robota kaydedilir.
- **Açılış her zaman Tasarruf profiliyle başlar,** teleop ayağa kalkınca seçilen profile geçer. Açılıştaki akım tepesi düşer.
- Ekranda anlık güç tüketimi (W) ve "bu profille tahmini kalan süre" gösterilir. Değerler pilin gerilim ve akımından hesaplanır.
- Pil %20'nin altına düşünce kendiliğinden Tasarruf'a geçer; bu davranış kapatılabilir.
- **Teknik not:** CPU ayarları host'ta `nvpmodel` ve sysfs (`cpu*/online`, `scaling_max_freq`) ile yapılır. Bunun için küçük bir host yardımcı servisi ya da ayrıcalıklı container'dan sysfs yazımı kullanılır. Her ikisi de geri alınabilir.

**Aşama 2 sonunda:** ölçüm ve tam test. Özellikle Mission akışı, yol verme kararları, sürüş ve pil göstergesi.

---

## 6. Aşama 3 — Docker'sız çalışma (yüksek etki, yüksek risk; karar Aşama 2 ölçümünden sonra)

### Neden doğrudan "Docker'ı kaldırıp her şeyi robota kurmak" önerilmiyor
- Robotun işletim sistemi **Ubuntu 18.04**.
- Duckietown sürücülerinin dayandığı **ROS Noetic** ise Ubuntu 20.04 için yapılmış ve şu an container'ın içinde çalışıyor.
- Noetic'i 18.04'e kurmak kaynaktan derleme demek: günler süren, kırılgan bir iş. Kamera, motor ve sensör sürücüleri de yeniden kurulmalı.

### Önerilen yol: aynı ortamı Docker motoru olmadan çalıştırmak
1. Aşama 2.3'teki imajın dosya sistemi diske çıkarılır (`/opt/hri-rootfs`, ~2.6 GB; diskte 29 GB boş).
2. Bir systemd servisi bu ortamı **chroot** (ya da `systemd-nspawn`) ile doğrudan başlatır:
   - `/dev`, `/sys`, `/proc`, `/tmp`, `/data` bağlanır
   - host ağı kullanılır
3. Açılışta `docker.service` ve `containerd` hiç başlatılmaz. Kurulu kalırlar: geri dönüş ve `dts` araçları için gerektiğinde açılırlar.

**Kazanç:**
- Docker'ın açılıştaki ~127 sn'si tamamen gider. Aşama 1.4 temizliğinden sonra kalan kısım da gider.
- ~120–150 MB RAM (dockerd, containerd, shim süreçleri)
- Biraz CPU

**Riskler:**
- **Kamera:** Docker'ın NVIDIA çalışma ortamı kamera ve GPU kütüphanelerini container'a kendisi bağlıyor. Bunların elle aynen kurulması gerekir. Asıl risk bu; kamera açılmazsa bu aşama durdurulur.
- `dts` araçları Docker ister; bu iş için geçici açma betiği kullanılır.

**Geri dönüş:** `hri.env` içinde `RUNTIME=docker|chroot`. Tek satır değiştirip yeniden başlatınca eski düzen geri gelir.

---

## 7. Aşama 4 — Ağır işi bilgisayarda yapmak (sizin önerdiğiniz; Aşama 1–3'ten bağımsız)

### Ne taşınır, ne robotta kalır

| Bilgisayara taşınır | Robotta kalır (Wi-Fi kopsa bile güvenli olması için) |
|---|---|
| Yüz algılama (YuNet) | Motor kontrolü, ToF ile acil durma |
| Yüz tanıma: yüz vektörünün çıkarılması | Odometri, rota takibi |
| İstenirse daha büyük ve daha doğru modeller | Karşılaşma (encounter) karar mantığı ve puanlama |
| | **Yüz galerisi ve eşleştirme.** Kişisel veri robotta kalır; bilgisayar yalnızca vektör yollar. Robot 5 kişilik galeriyle karşılaştırır, bu çok ucuz. |

### Nasıl çalışır
1. Bilgisayarda `tools/pc_face_worker.py` çalışır. Robotun zaten var olan `/stream` görüntü akışını okur. Robot görüntüyü yeniden sıkıştırmadığı için robota ek yük yoktur.
2. Bilgisayar saniyede 10–15 kare işleyebilir (robot bugün 4). Sonucu her karenin zaman damgasıyla robota yollar (`POST /faces/external`).
   - Daha sık ölçüm, yaklaşma/uzaklaşma kestirimini de iyileştirir.
3. **Yedek mod:** Bilgisayardan 0.5 sn'den eski sonuç geliyorsa robot kendi algılayıcısına düşük hızda (2 Hz) döner. Robot hiçbir zaman kör kalmaz. Ekranda "Yüz işleme: bilgisayar / robot" yazar.
4. **Güvenlik:** Robot yalnızca `hri.env`'de tanımlı anahtarı taşıyan istekleri kabul eder.

**Kazanç:** Robotta yaklaşık 0.7 çekirdek daha boşalır; boştaki CPU %8–12'ye iner. Pil süresi uzar.

**Bedeli:**
- Deney sırasında bilgisayarın aynı Wi-Fi'de açık olması gerekir.
- Wi-Fi gecikmesi tipik 50–150 ms; bugünkü 250 ms'lik ölçüm aralığından küçük.
- Kurulumda bir parça daha olur.

**Öneri:** Önce Aşama 1–2. Ölçümler robotun hâlâ zorlandığını gösterirse ya da daha doğru yüz tanıma istenirse Aşama 4. Robot yedek modu sayesinde her iki şekilde de çalışır.

---

## 8. Sıra, onaylar ve test

**Önerilen sıra:**
1. Aşama 0
2. Aşama 1
3. Ölçüm
4. Aşama 2.1 + 2.5 (pil okuyucu + güç profilleri)
5. Aşama 2.2–2.4
6. Ölçüm
7. Aşama 3 ve/veya 4 için karar

**Sizin onayınızı gerektiren adımlar:**
- 1.4: eski container ve imajların silinmesi (önce arşivlenecek), TCP 2375'in kapatılması
- 1.6: servislerin kapatılması (bluetooth kullanıyor musunuz?)
- 1.8: açılış ayarının (`extlinux.conf`) değiştirilmesi
- Aşama 3: Docker'ın açılışta devre dışı bırakılması
- Aşama 4: bilgisayarda işleme düzeni

**Her aşamadan sonra çalıştırılacak test listesi:**
- açılış öz-testi
- System sekmesi (pil + sistem)
- Mission akışının 7 adımı
- Hareket Anlama Testi
- yüz tanıma (galeri)
- operatör modu
- tekerlekler havadayken kısa sürüş testi
- açılış süresi ve CPU/güç ölçümü

Bir test bozulursa o aşamanın geri alma betiği çalıştırılır.

---

## 9. Uygulananlar (13 Aralık 2026) ve ölçülen sonuç

Kullanıcının kararı: yüz algılama ve tanıma **robotta kalıyor** (Aşama 4 yok); diğer optimizasyonlar uygulandı.

### Ölçüm

Robot şarjda, sayfa açıkken (2 istemci), aynı `tools/perf_report.sh` ile ölçüldü.

| | Önce | Sonra |
|---|---|---|
| Güç verildikten sayfa açılana kadar | 349 sn (5 dk 49 sn) | **218 sn (3 dk 38 sn)** |
| Docker hazır | 157. sn | 122. sn |
| Teleop başlatma | 339. sn | 140. sn |
| Toplam CPU (4 çekirdek) | ~%32 | **~%22** (1224 MHz'de) |
| Teleop sunucusu | ~%62 | ~%40 |
| Kamera servisi (nvargus) | ~%17 | ~%9 |
| Kullanılabilir RAM / swap | 379 MB / 327 MB | **689 MB / 43 MB** |

Not: device-health normalde %1–2 CPU kullanıyor. Pil boot modunda ya da hatalıyken ise sürücüsü boş döngüye girip **bir çekirdeğin tamamını** yiyordu; bugünkü ilk ölçümdeki %100 buydu.

### Değişen dosyalar (proje)
- `server/battery_reader.py` (yeni): Pili USB seri porttan kendisi okur; 1 sn zaman aşımlı, boş döngü yok. device-health çalışıyorsa porta dokunmaz. Boot modunu algılar.
- `server/power_profile.py` (yeni): Performance / Balanced (varsayılan) / Saver profilleri; çekirdek sayısı, en yüksek CPU saati ve yüz algılama hızını ayarlar. Pil %20 ve altına düşünce otomatik Saver'a geçer; bu kapatılabilir. Seçim `/data/hri/power_profile.json`'da tutulur.
- `server/duckie_teleop_server.py`:
  - `/system` artık pili, CPU yüzdesini ve GPU bilgisini doğrudan okuyor; pilden çekilen gücü (W) de veriyor.
  - Yeni uç noktalar: `GET`/`POST /power`.
  - Yüz algılama, 4 sn kimse görülmezse profilin boşta hızına iniyor (Balanced'da 2 Hz); yüz görülünce hemen tam hıza dönüyor.
  - System sekmesine **Energy profile** kartı eklendi.
- `sdcard/hri-setup.sh`:
  - Dosyalar ortak `/tmp`'ye doğrudan kopyalanıyor.
  - OpenCV kontrolü container başına bir kez yapılıyor.
  - **Teleop öz-testten önce başlıyor** ve çökerse 3 sn içinde kendini yeniden başlatan bir döngüde çalışıyor; denendi, 7 sn'de geri geldi.
  - Öz-test arkadan, düşük öncelikle çalışıyor.
  - İlerleme HDMI ekranına (`tty1`) da yazılıyor.
- `sdcard/opt-apply.sh`, `sdcard/opt-revert.sh`, `sdcard/opt_patch_launch.py`, `sdcard/hri-docker-tcp.sh`, `tools/perf_report.sh` (yeni).

### Robotta değişenler (`opt-apply.sh`, geri alma: `sudo bash ~/duckie_teleop/opt-revert.sh`)
- device-health durduruldu (`restart=no`).
- Kapatılan servisler: snapd, ModemManager (pilin seri portunu yokluyordu), whoopsie, kerneloops, apport, spice-vdagent, rpcbind/nfs, ubuntu-fan, gpsd, pppd-dns, udisks2, apt-daily/motd/anacron zamanlayıcıları. Liste `~/duckie_teleop/opt-backup/services.disabled` dosyasında.
- Kamera 30 → **15 fps**. Kapatılan ROS düğümleri: sağlık ve robot-bilgi ekran çizicileri, robot HTTP API. Bu düğümler `HRI_DT_EXTRAS=true` ile geri açılabilir; orijinal dosyalar container içinde `*.hri-orig` olarak duruyor.
- Etiketsiz, hiçbir şeyin kullanmadığı Docker ara imajları silindi (59 MB). **Etiketli imajlara ve 13 geliştirme container'ına dokunulmadı.**
- Docker'ın parolasız TCP 2375 portu kapatıldı. `dts` gerektiğinde, örneğin pil yazılımı güncellemesi için: `sudo bash ~/duckie_teleop/hri-docker-tcp.sh on`, iş bitince `off`. Docker yeniden başlar, teleop da kendiliğinden geri gelir.

### Bilerek yapılmayanlar
- **Aşama 3 (Docker'sız çalışma):** Pil tüketimine etkisi küçük (dockerd boşta ~%1). Kamera kütüphaneleri NVIDIA çalışma ortamına bağlı olduğu için kırılma riski yüksek.
- **`ros` container'ını kaldırmak / kendi imajımız:** ~1–2 % CPU ve ~100 MB kazanç için ROS çekirdeğinin kararlılığını riske atmaya değmez. "Çökünce yeniden başlama" kazancı, hri-setup'taki döngüyle zaten alındı.
- **Açılış ayarı (`extlinux.conf`):** Değiştirilmedi. Bunun yerine hri-setup ilerlemeyi HDMI ekranına yazıyor.
- **`dt_init`:** Arızalı değil. Robotun düğmesiyle kapanma gibi tetikleyicileri bilerek sürekli çalıştırıyor; dokunulmadı.

### Açık kalanlar
- **Gerçek güç ölçümü:** Şarj kablosu çıkarılınca System sekmesi "Draw x.x W" gösterecek. Üç profil bu şekilde karşılaştırılmalı.
- **Pilin boot moduna geçme nedeni:** Kesin değil. İki şüpheli kaldırıldı: device-health'in portu açıp kapatan hata döngüsü ve ModemManager'ın port yoklaması. Pil kartının, portu kapatıldığında bir kez sıfırlandığı görüldü (robot kapanmadı).

## 10. Sürüş tuşlarında takılma (13 Aralık 2026)

**Belirti:** İleri/geri tuşu bırakılınca robot bazen bir süre daha gidiyordu; bazen de tuş "takılı" kalıyordu.

### Neden
- Sayfa, tuş basılıyken her 120 ms'de bir komut gönderiyordu: cevabı beklemeden ve her seferinde yeni bir TCP bağlantısıyla. Telefon hotspot'unda tek tek istekler 200–250 ms gecikebiliyor (ölçüm: ortanca 38 ms, p99 ~190 ms; robotun içinden aynı istek ~6 ms). Ayrı bağlantılardaki komutlar robota **sırasız** ulaşabiliyor: tuş bırakınca giden "dur"dan **sonra** eski bir "ileri" gelince robot yeniden kalkıyor, 0.45 s'lik bekçi (watchdog) durdurana kadar gidiyordu.
- Odak bir metin kutusuna geçtiyse tuşu bırakma olayı yok sayılıyordu. O tuş sayfada basılı kalıyor, robot gitmeye devam ediyordu.
- W ile ↑ (aynı yön) birlikte basılıyken biri bırakılınca, diğeri hâlâ basılı olduğu hâlde robot duruyor, tuş tekrarıyla yeniden kalkıyordu (kesik kesik gidiş).

### Düzeltme (`server/duckie_teleop_server.py`)
- **Sıra numarası:** Her komut sayfa kimliği + artan numara taşıyor. Robot, aynı sayfadan daha yeni bir komut almışsa geç gelen eskisini atıyor (`TeleopState.drive_cmd`; kontrol ve motor yayını tek kilit altında, iki komut birbirini geçemez). Numarasız eski sayfalar eskisi gibi çalışır.
- **Açık kalan bağlantı:** `/cmd` ve `/status` HTTP/1.1 keep-alive ile aynı bağlantıyı kullanıyor, Nagle kapalı. Diğer tüm yanıtlar bağlantıyı eskisi gibi kapatıyor.
- **Sayfa:** Değişiklik (tuşa basma/bırakma, STOP) anında gidiyor. Canlı tutma ("heartbeat") 100 ms'de bir, ama bir önceki cevap gelmeden yenisi gönderilmiyor (200 ms'den uzun takılan istek beklenmiyor; aynı anda en fazla 3 istek). "Dur" 100 ms içinde onaylanmazsa başka bağlantıdan tekrar gidiyor, onaylanana kadar (en fazla 3 s). Tuş bırakma her durumda işleniyor; tuşlar tek tek (W ve ↑ ayrı) izleniyor. Rota/görev başlatırken tuşlar "dur" göndermeden bırakılıyor (`driveQuiet`).
- Bekçi süresi değişmedi: 0.45 s.

### Test
- `tools/test_drive_cmd.py` (dizüstünde, ROS'suz; gerçek sunucu kodu): 14/14 geçti. Eşzamanlı 40 istekte uygulanan komutlar hep artan sırada; geç gelen eski komut uygulanmıyor. Yerel gecikme: ortanca 4.0 → 2.5 ms, p95 26 → 4 ms.
- Tarayıcı testi (başsız Chrome, sahte robot, kötü Wi-Fi taklidi: isteklerin %12'si 120–300 ms, %3'ü 400–700 ms gecikmeli). Her çalıştırmada 10 bas-bırak (8 normal, 1 metin kutusunda bırakma, 1 W+↑):

| | Eski sayfa (4 çalıştırma) | Yeni sayfa (5 çalıştırma) |
|---|---|---|
| Bıraktıktan sonra ek hareket, ortanca / p90 / en kötü | 75 / 505 / 510 ms | 40 / 175 / 275 ms |
| 200 ms'den uzun ek hareket | 15/32 bırakış | 1/40 bırakış |
| Metin kutusunda bırakınca | ~905 ms (sonraki tuşa kadar) | 15–345 ms |
| Sonraki bas-bırak (W+↑) | ~2.7 s: metin kutusunda bırakılan S hâlâ basılı sayıldığı için test sonunda **hâlâ geri gidiyor** | 45–65 ms |
| Basılıyken bekçinin kestiği an | 4 | 0 |
| Gönderilen komut (çalıştırma başına) | 121 | 77 |

Not: Edge'in başsız modu sayfayı test ortasında "gizli" sayıp zamanlayıcıları ve ağı kısıyor; testler bu yüzden Chrome ile yapıldı.

### Robotta (14 Aralık 2026, kablo, yalnızca sıfır hızlı komutlar)
- Yüklendi, teleop yeniden başlatıldı. `/cmd` 60 komut tek bağlantıda; eski numara atılıyor (`stale: true`), yeni ve numarasız kabul ediliyor; bozuk istek 400 + bağlantı kapanıyor; sayfa, `/system` ve kamera akışı normal.
- PC'den kabloyla gecikme: her komuta yeni bağlantı (eski yol) ortanca 22 / en kötü 89 ms → açık bağlantı (yeni yol) ortanca 3.8 / en kötü 21 ms.

## 11. Sol teker kendi kendine dönmeye devam ediyor (14 Aralık 2026)

**Kanıt (robotun sürüş kaydı, `GET /drive/log`):** Her W bırakışında robot "dur" komutunu aldı ve motor sürücüsü (`wheels_cmd_executed`) 0/0 uyguladığını bildirdi; yine de sol kodlayıcı saymaya devam etti (sol 9548 → 17234 tık, sağ 945 → 4750). Çekirdek günlüğünde motorların PWM çipine (I2C 0x40) yazma zaman aşımları var (`i2c transfer timed out addr: 0x40`, 18 dakikada 6 kez; IMU 0x68 ve 0x70'te de hata).

**Neden sadece sol teker:** HUT v3'te sol motorun yön pinleri de PWM çipinde (I2C); sürücü "dur"da sol motoru "geri yön + hız 0" yapıyor, yani motoru durduran tek şey hız kanalına 0 yazmak. O yazma kaybolursa sol teker son hızında döner. Sağ motorun yön pinleri GPIO'da; "dur"da ikisi de HIGH (fren) olduğu için hız yazması kaybolsa da durur. Sürücü (`Adafruit_PWM_Servo_Driver`) yazmanın başarısını denetlemiyor; aynı I2C hattını LED, ToF, ekran ve IMU sürücüleri de kullanıyor.

**Yazılım düzeltmesi (`server/duckie_teleop_server.py`, `_guard_step`):**
- Her duruştan sonra sıfır 0.15 / 0.4 / 0.8 / 1.5 / 3 s'de yeniden gönderiliyor (sürücü her mesajda üç pini de baştan yazıyor, kaybolan yazma böylece düzeliyor).
- Robot durmuş olmalıyken kodlayıcı bir tekerin döndüğünü görürse (duruştan 0.5 s sonra, son 0.3 s içinde tık) sıfır hemen, en sık 0.2 s'de bir yeniden gönderiliyor. Sayı `/status` → `wheel_guard`'da, olaylar `/drive/log`'da (`guard`).
- Sürüş komutu varken nöbet hiç yazmıyor; kontrol ve yayın aynı kilit altında, yeni bir komutu geçemez.
- Tuş bırakılınca LED'ler artık yalnızca yanıyorsa kapatılıyor: LED'ler de motorlarla aynı PWM çipinde, her duruşta gereksiz ~120 I2C yazması "dur" ile yarışıyordu.
- Yüklendiği anda nöbet gerçek bir olay yakaladı: yeniden başlarken sol teker dönüyordu, iki kez sıfır gönderildi, durdu.

**Donanım tarafı (açık):** I2C hatalarının kaynağı yazılım değil; HUT'un yerine tam oturması, motor kablolarının sağlamlığı ve güç (daha önce görülen `soctherm OC alarm`) kontrol edilmeli. Nöbet hatayı düzeltir ama hattı onarmaz.
