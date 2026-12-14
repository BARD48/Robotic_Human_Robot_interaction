# 08 — Son durum (2026-12-10) ve açık işler

## Şu anki durum
- SD kart, 12-10'da takılan **ikinci Duckiebot gövdesinde**. Açık, kabloyla bağlı (192.168.77.2) ve Samsung hotspot'unda (<Galaxy ağı IP>).
- Yazılım çalışıyor: teleop sunucusu, kamera (30 Hz), yüz tanıma, odometri, HRI modülü (yield açık), OLED ekran.
- **Tekerlekler dönmüyor:** `/cmd` → `wheels_driver_node` → `wheels_cmd_executed` 0.5/−0.5 gösteriyor, I2C'de motor kartı görünüyor, ama enkoderler sabit. Bu gövdede pil kartı USB'de hiç yok (`lsusb`'de 16d0 yok, `/dev/ttyACM*` yok); `device-health` `present:false`. Önceki gövdede de pil kartı veri göndermiyordu.
- Yüz galerisi **5/5 dolu:** Person-1 = kullanıcı (12-09), Person-2..5 açılışta kameranın önünden geçen kişiler olabilir. Puan defterinde 3 kişi görünüyordu.
- SD kartın güncel yedeği yok; geçerli tek yedek 12-02 tarihli.

## Açık işler (öncelik sırasıyla)
1. **Motor gücü / pil (engelleyici).** Pil açık ve dolu olmalı, pilin kabloları hem Jetson'a hem en üstteki motor kartına takılı olmalı, robot pilden beslenmeli.
   - İpucu: 2026-12-08 16:26'da aynı belirti vardı (pil okunamıyor, PWM doğru, tekerlek dönmüyor); kullanıcının fiziksel müdahalesinden sonra 16:39'da pil %98 okundu ve robot hareket etti. Kök neden kaydedilmedi; kullanıcıya o gün ne yaptığını sor.
   - 12-09'da pil şarj olmuyordu (giriş 0,02 V): şarj kablosu/adaptör/giriş kontrol edilmeli.
   - Kablo takılırken robotun yeniden başlaması, robotun o sırada pilden değil doğrudan adaptörden beslendiğini gösteriyordu.
   - Düzelince: pil okuması (`/system`), sonra kısa tekerlek testi (04_prosedurler §5).
2. **Yüz galerisi:** testten önce Person-2..5 silinsin mi, kullanıcıya soruldu, yanıt yok. Silmeden önce `/data/hri` yedeği al.
3. **Koridor deneyi:** senaryo A (kullanıcı yol veren), sonra B (yol vermeyen) ve C (bad kişi). Hiç puanlanmış gerçek karşılaşma yok. `ENGAGE_M 1.5` sahada doğrulanmalı.
4. **SD kart yedeği:** tam yedek ~4,5 saat (PC uyumamalı) ya da kablo üzerinden yalnız `/data/hri/*`, `~/duckie_teleop/hri.env`, NM bağlantı dosyalarının (şifre içerir, kullanıcıya sor) kopyası. Yarım dosya `C:\Users\<kullanıcı>\robo_yedek_2026-12-09.img.gz` kullanıcı onayıyla silinebilir.
5. **Wi-Fi geri dönüş servisi** (`hri-wifi-return`: robot `chicken-hri`'ye düşerse ve bağlı istemci yoksa 2 dk'da bir telefona dönmeyi dener): Claude Code izin sınıflandırıcısı reddetti; yalnız kullanıcı açıkça onaylarsa.
6. **Rota takibi:** 1 m düz rotayı 2–3 kez sürerek trim yakınsatma, sonra Square zeminde. Sol tekerlek mekanik kontrol/temizlik.
7. **Repo:** hiçbir şey commit'lenmedi ve remote yok (tek kopya bu dizüstü + robottaki `~/duckie_teleop`). Kullanıcı isterse commit + remote.
8. **Kurulum yolu tuzağı:** `install.sh` ve `bin/duckie-teleop` yalnız 3 .py dosyası kopyalıyor; sunucu `odometry.py` ve `route_follow.py`'yi zorunlu import ediyor → temiz bir robotta bu yol başarısız olur. Güncel yol `tools/deploy_to_robot.sh`.
9. **Belgeler:** `docs/YAPILACAKLAR.md` eski ("SD 2 ve 8 Aralık'ta yazıldı" diyor); öneri/onam formu Duckiebot, yüz tanıma ve otomatik kayda göre güncellenmeli; plandaki `/hri/config` kodda yok.
10. Küçük işler: WSL imajını sil (`prepare_image.sh clean`), robottaki `~/facebench` LFW alt kümesi silindi mi kontrol et, `FACE_HZ` ile CPU azaltma (isteğe bağlı), tarayıcıda Route sekmesi klavye/focus erişilebilirliği.
11. Ana Wi-Fi planına dönüş (`chicken-hri`): kullanıcı isteyince (komut 04_prosedurler §8).
