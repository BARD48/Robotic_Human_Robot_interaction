# Proje geçmişi — buradan başla

Bu klasör, 2026-12-02 ile 2026-12-10 arasında Claude Code ile yapılan sohbetlerin parçalara ayrılmış ve özetlenmiş hâlidir. Amaç: bu projeye yeni gelen bir yapay zekanın (ya da insanın) sohbet geçmişini okumadan projeye hâkim olması.

## Tek paragrafta proje
Baha Özsoy ve Murat Dinç'in AID 466 (HRI) dönem projesi: "This Time, I Will Wait". Bir Duckietown **Duckiebot DB21M** (Jetson Nano 2 GB, hostname `chicken`) karşılaştığı kişileri yüzünden tanır, her kişinin geçmişte yol verip vermediğini puanlar ve ona göre yol verir ya da geçer. Tüm sistem robotta çalışan tek bir Python web sunucusudur (`server/duckie_teleop_server.py`, port 8888). Tarayıcıdan ya da telefondan sürme, kamera, yüz tanıma, otomatik kişi kaydı, pil/sistem paneli, odometri, çizilen rotayı otonom takip, koridor deneyi, puan defteri ve robotun OLED ekranında kişi animasyonları içerir. Kod `duckiebot-interface` Docker konteynerinde çalışır ve açılışta `duckie-hri-setup.service` tarafından başlatılır.

## Şu an (2026-12-10)
- Yazılım robotta çalışıyor ama **tekerlekler dönmüyor: motorlara güç gitmiyor** (pil/kablo sorunu, iki gövdede de). Yazılımın sağlam olduğu kanıtlandı. Ayrıntı ve ipucu: `08_acik_isler_ve_son_durum.md`.
- SD kart ikinci bir gövdede. Robot: kablo `http://192.168.77.2:8888`, Samsung hotspot `http://<Galaxy ağı IP>:8888` (IP değişebilir).
- Gerçek robotta henüz hiç puanlanmış yol verme karşılaşması yok.
- Repo commit'lenmemiş, SD kartın güncel yedeği yok.

## Dosyalar
| Dosya | Ne zaman oku |
|---|---|
| `07_kullanici_ve_calisma_kurallari.md` | **İlk önce.** Kullanıcıyla nasıl çalışılır, kesin kurallar (şifreler, Wi-Fi, SD kart, robotu hareket ettirme) |
| `08_acik_isler_ve_son_durum.md` | Ne yapılacağını görmek için |
| `01_proje_ve_donanim.md` | Robot, SD kart, ağ, IP'ler, RAM ayarı |
| `02_kod_haritasi.md` | Dizin yapısı, sunucu mimarisi, tüm HTTP uç noktaları, ROS konuları, env değişkenleri, veri dosyaları, açılış akışı |
| `03_ozellikler.md` | Her özelliğin amacı, dosyası, sabitleri, durumu (yüz tanıma, rota, HRI, OLED…) |
| `04_prosedurler.md` | Robota bağlanma (WSL + betik), deploy, tekerlek testi, yedek, Wi-Fi komutları, koridor deneyi |
| `05_kararlar_ve_sorunlar.md` | Neden böyle yapıldı; karşılaşılan hatalar ve çözümleri |
| `06_zaman_cizelgesi.md` | Gün gün ne oldu |
| `oturumlar/` | Sohbet parçalarının ayrıntılı notları (8 bölüm: zaman çizelgesi, donanım, yazılım, kararlar, sorunlar, komutlar, tercihler, açık işler). Bir konunun tam ayrıntısı gerekince |

`oturumlar/` içeriği (tarih sırası; 01 ve 02 aynı gün paralel iki oturum):
- `01_2026-12-02_ve_12-08_yedek_ssh_sistem_paneli.md` — ilk yedek; 12-08 kart incelemesi, Battery & System paneli, ilk SSH, teleop/yüz tespiti düzeltmeleri, optimize yüz tespiti
- `02_2026-12-02_teleop_yuz_tespiti_sd_yamasi.md` — yüz tespiti, öz-testler, açılış servisi, SD yama hattı, karta ilk yazım, Face ID
- `03_2026-12-08_ram_yuz_tanima_v2_odometri.md` — kamera reconnect, RAM optimizasyonu, yüz tanıma v2, otomatik kayıt, odometri, sekmeli UI
- `04_2026-12-08_ve_12-09_rota_takibi_hotspot_acik_tema.md` — rota editörü + otonom takip, hotspot, motor/odometri hataları, açık tema, iPhone Wi-Fi
- `05_2026-12-09_oled_hri_yol_verme_koridor_pil.md` — OLED ekran, HRI yol verme, Samsung Wi-Fi, mesafe kalibrasyonu, ilk koridor denemesi, pil, yedek
- `06_2026-12-10_motor_gucu_kamera_ip.md` — bugün: motor gücü teşhisi, ikinci gövde, kamera/IP

## Diğer belgeler (repo'da)
- `docs/HRI_YOL_VERME_PLANI.md` — yol verme deneyinin onaylı planı (kural kaynağı)
- `docs/KURULUM_PLANI.md` — 12-02 kurulum planı (SD kart yolu; artık tarihsel)
- `docs/YAPILACAKLAR.md` — kontrol listesi (kısmen eski)
- `README.md` — İngilizce genel tanıtım

## Kaynaklar
- Ham sohbet kayıtları (JSONL): `C:\Users\<kullanıcı>\.claude\projects\c--Users-<kullanıcı>-Desktop-ssd-robo\` ve `C:\Users\<kullanıcı>\.claude\projects\c--Users-<kullanıcı>-Downloads-duckiebot-teleop\`.
- Claude'un kalıcı hafıza notları: `C:\Users\<kullanıcı>\.claude\projects\c--Users-<kullanıcı>-Desktop-ssd-robo\memory\`.
- Eski oturumların yardımcı betikleri ve testleri (geçici, silinmiş olabilir): `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\`.

Saat notu: oturum notlarındaki saatler sohbet kaydının saatleridir (UTC görünür, Türkiye saati +3); robot saati CST ve yanlış.
