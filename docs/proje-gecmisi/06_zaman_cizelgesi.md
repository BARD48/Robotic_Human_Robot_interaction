# 06 — Zaman çizelgesi (özet)

Saatler sohbet kayıtlarındaki saatlerdir (UTC görünür; Türkiye saati +3). Ayrıntı için `oturumlar/` klasörü.

## 2026-12-02 — Yedek ve ilk kurulum
- Kullanıcı SD kartın ("mini SSD") yedeğini istedi. `wsl --mount` PCIe okuyucuda çalışmadı → PowerShell ham okuma betiği. Yedek 2 sa 14 dk sürdü: `C:\Users\<kullanıcı>\robo_yedek.img.gz` (yerel 20:37).
- Paralel oturumda: yüz tespiti (res10), her sensör için öz-test kodu, açılış servisi, SD yama hattı (`prepare_image.sh`, `blockhash.py`, `write_patch.ps1`), sabit Ethernet profili. Kullanıcı kurulumun karta yapılmasını istedi.
- Yerel 21:33: karta 118 blok yazıldı ve doğrulandı.
- Tek örnekten yüz tanıma (SFace) eklendi (kullanıcı etik izin aldıklarını söyledi) — karta yazılmadı, sonra deploy edilecekti.
- Dizüstü WSL'e `dts` kuruldu.

## 2026-12-08 — Robot ilk kez açıldı; büyük özellik günü
- Kart Windows'tan salt-okunur incelendi (kendi ext4 okuyucusu). Battery & System paneli yazıldı; karta 124 blok yazıldı (Face ID + panel).
- Kart robota takıldı. Kabloyla SSH; kullanıcı WSL üzerinden çalışmayı istedi. Teleop açılış hatası (`pgrep`) ve yüz tespiti (`clip`) düzeltildi. Pil okunamıyordu.
- "Robot yürümüyor" teşhisi yarım kaldı (komut yolu sağlamdı).
- Yüz tespiti optimize edildi (2 Hz, on-demand, en çok 5 kişi).
- Kamera reconnect; RAM optimizasyonu (8 konteyner durdu, zram) + reboot.
- Yüz tanıma v2 (YuNet + hizalama, LFW %99,1), renkli etiketler, otomatik kayıt.
- Mapping 1. adım: odometri + sekmeli arayüz.
- Akşam: rota editörü + otonom takip; robot kendi hotspot'u `chicken-hri` (TELEOP_BIND=0.0.0.0).
- 16:26 robot hareket etmiyordu (pil okunamıyor, PWM doğru); 16:39 kullanıcı müdahalesinden sonra pil %98, robot hareket etti.
- Jiroskop işareti/odometri hataları düzeltildi; sola kayma için pure pursuit + öğrenen trim. Sol tekerlek zayıf (donanım).

## 2026-12-09 — Wi-Fi, OLED, HRI, ilk deneme, pil
- Sabah: açık tema mobil arayüz. Robot test için iPhone hotspot'una (`hri-internet`) bağlandı.
- OLED kişi ekranı (good/bad animasyonu) başlatıldı ve bitirildi.
- HRI yol verme planı (`docs/HRI_YOL_VERME_PLANI.md`) yazıldı, kullanıcı cevapladı ve puanlamayı düzeltti; `yield_policy.py`, `encounter.py`, koridor modu yazıldı, denetlendi, deploy edildi.
- Robot Samsung hotspot'una (`hri-galaxy`, <Galaxy ağı IP>) bağlandı. Mesafe kalibrasyonu (FACE_A/FACE_B).
- Kişiler sıfırlandı (yedek `/data/hri/backup-20261209-075847`), kullanıcı Person-1 oldu.
- 14:01 ilk koridor denemesi: robot ~0,7 m gitti, durdu, sonra tekerlekler dönmedi → 10 s'de hata. Pil %15 ve şarj olmuyordu (giriş 0,02 V).
- 14:17 robota ulaşılamadı (pil bitmiş olabilir). Kullanıcı SD kartı çıkardı; salt-okunur tam yedek başlatıldı (`sdcard/backup_card.ps1`). Oturum kapandı; yedek PC kapanınca %15,6'da kaldı.

## 2026-12-10 — Bugün
- Kart robota geri takıldı. Pil okunamıyor, tekerlekler dönmüyor (yazılım komutu motor sürücüsüne ulaştırıyor).
- Kullanıcı kartı başka bir gövdeye taktı: aynı sonuç, pil kartı USB'de yok. Sonuç: motorlara güç gitmiyor (donanım).
- Kamera "görünmüyor": yeni gövde Galaxy'de yeni IP aldı (<Galaxy ağı IP>). Çözüldü.
- Bu doküman seti yazıldı.
