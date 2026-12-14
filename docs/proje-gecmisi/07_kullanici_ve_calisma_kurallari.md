# 07 — Kullanıcı ve çalışma kuralları (yapay zeka için)

## Kullanıcı
- Ekip: Baha Özsoy ve Murat Dinç. Ders: AID 466 HRI dönem projesi. Öneri metni: "This Time, I Will Wait" (History-Aware Yielding with a Low-Cost Mobile Robot), PDF `C:\Users\<kullanıcı>\Downloads\AID466_Proposal_Murat_Dinc_Baha_Ozsoy.pdf`. Öneri Arduino robot anlatıyor, elde Duckiebot var (uyumsuzluk biliniyor).
- Türkçe, çok kısa ve yazım hatalı mesajlar yazar ("tekrar dene", "bak", "başlat", "vsl" = WSL). Yanıtlar **Türkçe**, sade, maddeli; teknik terim açıklanmalı.
- SD karta **"mini SSD" / "ssd kart"** der.
- Robotun başındadır; denemeleri asistan uzaktan yapar, kullanıcı fiziksel işleri (kablo, pil, kart) yapar. Telefonda Samsung Galaxy A54 tarayıcısı kullanır.
- İşin asistan tarafından yapılmasını ister ("sen çalıştır", "devam et, bitince haber ver"). İlerlemeyi sık sorar ("ne kadar kaldı", "eklendi mi"): somut durum ve teyit bekler.
- Büyük özelliklerde: **önce md planı**, onaydan sonra kod; adım adım ve her adımı kendisi test edebileceği şekilde. Yanlış yorumu hemen düzeltir (örn. "hayır 5 karşılaşmada ayrı ayrı puanlasın").
- Robotun internete bağlı olmasını ister (test için); kalıcı plan robotun kendi hotspot'u.
- "İlk başta ping at": önce bağlantıyı doğrula, sonra işe giriş.
- Commit istemedi; asistan commit etmedi.
- Etik izin aldıklarını söyledi (yüz tanıma için). Otomatik kaydın etik onayın kapsamında olup olmadığını kullanıcı kontrol etmeli.

## Kesin kurallar (önceki oturumlarda kullanıcıyla oturmuş)
1. **Robota WSL üzerinden, betik dosyasıyla** bağlan (bkz. 04_prosedurler §3). PowerShell inline ssh yok.
2. **Şifreleri** (robot `duckie` şifresi, iPhone/Galaxy hotspot şifreleri, chicken-hri şifresi) hiçbir dosyaya, hafızaya veya dokümana yazma. Robot şifresi yalnız geçici askpass dosyasında.
3. **PC'nin Wi-Fi'ını kendin değiştirme.**
4. **ext4 SD karta Windows'tan doğrudan yazma.** Blok-yama hattı artık da kullanılmaz (kart robotta açıldı). Kod güncellemesi = ağ deploy'u.
5. **Deploy'lar robottaki `hri.env`'e ve `/data/hri/`'ye dokunmaz.**
6. **Robotu kullanıcının onayı olmadan hareket ettirme.** Koridor yalnız "başlat" ile. Kısa teşhis amaçlı tekerlek darbeleri (≤0,6 s, düşük hız) yapıldıysa kullanıcıya söyle.
7. **Kullanıcının onayı olmadan dosya silme** (örn. yarım yedek dosyası duruyor).
8. Robotu kapatma gerekirse düzgün kapat (`sudo shutdown -h now` benzeri); ani güç kesilmesi SD kartı bozabilir. Pil %10 altında robot kendiliğinden kapanabilir.
9. Etik notlarını ver (yüz tanıma, otomatik kayıt, "bad" el hareketi animasyonu).
10. 13 eski geliştirme konteynerine (duckiebot-development imajları) dokunma; içlerinde birinin kodu olabilir. Robotun küçük ekran servislerine dokunma.
11. Kalıcı sistem servisi kurmak gibi işler (örn. `hri-wifi-return`) Claude Code izin sınıflandırıcısı tarafından reddedildi; kullanıcı açık onay vermeden kurma.

## Teknik tuzaklar
- PowerShell'de `&&` yok; Git Bash `/mnt/c/...` yollarını bozar → WSL betiklerini PowerShell'den ya da `wsl.exe -- bash <göreli yol>` ile çağır. WSL mount'u çağrılar arasında kaybolur (mount+install+umount+diff tek çağrıda).
- `ROBOT_IP` WSL'e `WSLENV=ROBOT_IP/u` olmadan geçmez.
- Robotta curl yok; `ros` konteynerinde duckietown mesaj tipleri yok.
- Windows'ta `python3` Store alias'ıdır → `python` / `py -3.12`; sistem genelinde SOCKS proxy var (pip ve urllib'i bozar → `ProxyHandler({})`, curl ile indir).
- Transcript saatleri UTC görünür, kullanıcı UTC+3 (Türkiye), robot saati CST ve yanlış (bazen 2026-06 tarihli).
