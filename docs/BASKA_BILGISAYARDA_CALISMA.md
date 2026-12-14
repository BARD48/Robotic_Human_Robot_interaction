# Başka bir bilgisayarda çalışmak: adım adım

Bu belge, projeyi yeni bir bilgisayarda sıfırdan açıp robota bağlanmak, kodu robota yüklemek ve testleri çalıştırmak için gereken her şeyi sırayla anlatır. Proje: **AID 466 HRI dönem projesi, "This Time, I Will Wait"**. Duckiebot DB21M (`chicken`, Jetson Nano) karşısına çıkan kişiyi tanır, yol verip vermediğini puanlar (+1 / 0) ve son 5 karşılaşmaya göre İyi/Kötü insan davranışı seçer.

> **Parolalar bu depoda yok, olmayacak.** Robotun `duckie` kullanıcı parolası ve Wi-Fi şifreleri ekipten sözlü alınır. Hiçbir dosyaya yazmayın, commit etmeyin.

---

## 1. Bilgisayarda gerekenler

| İşletim sistemi | Gerekenler |
|---|---|
| **Windows 10/11** (ekibin kullandığı) | Git ve Git Bash; **WSL Ubuntu** (`wsl --install -d Ubuntu`). WSL'de `ssh`, `scp`, `python3` olsun. Robota komutlar WSL'den gönderilir (bkz. 4. adım). İsteğe bağlı: Node.js (sayfanın JS sözdizimi kontrolü için). |
| **Linux** | `git`, `ssh`/`scp`, `python3`, NetworkManager (`nmcli`). `./install.sh` kablo bağlantısını ve SSH anahtarını kendisi kurar. |

WSL için önerilen ayar (Windows'ta `%UserProfile%\.wslconfig`): WSL'nin robota kablo ve Wi-Fi üzerinden doğrudan ulaşabilmesi için

```ini
[wsl2]
networkingMode=mirrored
```

Bilgisayardaki testler için yalnızca Python 3 yeterli (ek paket gerekmez). Yüz modellerini yeniden üretmek gerekirse `pip install onnx`.

## 2. Depoyu almak

```bash
git clone https://github.com/BARD48/Robotic_Human_Robot_interaction.git
cd Robotic_Human_Robot_interaction
bash tools/fetch_models.sh        # yüz modelleri (SFace ~37 MB, res10); sağlama toplamıyla doğrulanır
```

`models/face_detection_yunet_2022mar_cv42.onnx` (robotun OpenCV 4.2'sine uyarlanmış YuNet) depoda hazır gelir. Robotta modeller zaten yüklüdür; bu adım yalnızca modelleri robota yeniden göndermek ya da bilgisayarda yüz testi yapmak için gerekir.

## 3. Robota bağlanmak

### Kablo (her zaman çalışan yol)
- Robot: `192.168.77.2` (SD kartta sabit, `sdcard/hri-ethernet`).
- Bilgisayarın Ethernet'ine elle **`192.168.77.1`, maske `255.255.255.0`** verin (ağ geçidi boş). Windows: Ayarlar → Ağ → Ethernet → IP ataması → El ile. Linux: `./install.sh` bunu `duckiebot-eth` bağlantısıyla yapar.
- Web arayüzü: **http://192.168.77.2:8888**

### Wi-Fi
- Robot önce test telefonlarının hotspot'una bağlanır (NetworkManager bağlantıları `hri-galaxy` > `hri-internet`), yoksa kendi hotspot'unu açar: **`chicken-hri`**, robot `10.42.0.1`, arayüz **http://10.42.0.1:8888**.
- Telefon hotspot'unda robotun IP'si değişebilir. Kabloyla bağlanıp `bash tools/robot/run_on_robot.sh tools/robot/robot_status.sh` çalıştırın; ilk satır `wlan0` adresini gösterir.
- Ayrıntı ve geri dönüş komutları: [`proje-gecmisi/04_prosedurler.md`](proje-gecmisi/04_prosedurler.md) §8, `sdcard/hri-hotspot.sh`.

### SSH
- Kullanıcı `duckie`, parola: ekipten alın.
- Bir kez SSH anahtarı kurun, sonra parola sorulmaz (önerilir):
  ```bash
  ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_duckie -N ""
  ssh-copy-id -i ~/.ssh/id_ed25519_duckie.pub duckie@192.168.77.2
  ```
  ve `~/.ssh/config` dosyasına:
  ```
  Host 192.168.77.2 10.42.0.1
    User duckie
    IdentityFile ~/.ssh/id_ed25519_duckie
  ```
- Robotun sshd'si ilk yanıtı 10 saniyeden geç verebilir. Betikler bu yüzden `ConnectTimeout=40` kullanır.

## 4. Robotta komut çalıştırmak (`tools/robot/`)

Robotta çalışacak komutları **bir betik dosyasına** yazıp gönderin. Komutları PowerShell'den doğrudan `ssh` argümanı olarak vermeyin; tırnaklar bozulur. Windows'ta bu komutları **WSL içinden**, depo klasöründe çalıştırın (`wsl` → `cd /mnt/c/.../Robotic_Human_Robot_interaction`).

| Komut | Ne yapar |
|---|---|
| `bash tools/robot/run_on_robot.sh <betik.sh>` | Betiği robotta çalıştırır, çıktıyı gösterir. |
| `bash tools/robot/run_on_robot.sh tools/robot/robot_status.sh` | Robotun IP'leri; rota, karşılaşma, operatör modu ve test durumu; son 5 karşılaşma. |
| `bash tools/robot/deploy.sh` | Kodu (`server/*.py` ve robot betikleri) robota kopyalar, teleop sunucusunu yeniden başlatır (~10–20 s). `--no-restart`: yalnızca kopyalar. |
| `bash tools/robot/pull_traces.sh traces/` | Robottaki ham karşılaşma ve test izlerini indirir (6. adım). |
| `bash tools/deploy_to_robot.sh` | Eski yükleme yolu: kod ve **modeller** (yalnızca farklı olanlar). SSH anahtarı ister. |

Giriş sırası: **SSH anahtarı**, yoksa **`ROBOT_PASS`** ortam değişkeni, o da yoksa ssh parolayı sorar. Parolayı her seferinde yazmamak için yalnızca o terminal oturumunda:

```bash
read -rs ROBOT_PASS; export ROBOT_PASS      # parolayı yazın, Enter (ekrana çıkmaz, dosyaya yazılmaz)
```

Wi-Fi üzerinden: `ROBOT_IP=<robotun wlan0 adresi> bash tools/robot/deploy.sh`.
Windows'ta komutu PowerShell'den tek satırda WSL'e verirken değişkenin WSL'e geçmesi için `WSLENV` gerekir: `$env:ROBOT_IP="10.42.0.1"; $env:WSLENV="ROBOT_IP/u"; wsl bash tools/robot/deploy.sh`.

**Yüklemeden önce** robotun boşta olduğunu kontrol edin (`robot_status.sh`: `route: idle`, `hri: idle`). Yeniden başlatma, süren bir görevi ya da karşılaşmayı keser.

## 5. Bilgisayarda testler (robot gerekmez)

```bash
python tools/test_yield_rules.py        # 43 kontrol: puan, etiket, ayarlar, yüz büyümesi (looming), test tekrarı, iz dosyası
python tools/test_yield_decision.py     # gürültülü uçtan uca simülasyon: 31 senaryo (9'u masa başı yakın mesafe)
python tools/test_yield_decision.py --seeds 40 --miss 0.25 --jitter 0.06   # daha zor koşullar
python tools/test_drive_cmd.py          # sürüş komutlarının sırası / takılma
python -m py_compile server/*.py
```

Windows konsolunda Türkçe karakter hatası alırsanız önce `set PYTHONIOENCODING=utf-8` (PowerShell: `$env:PYTHONIOENCODING="utf-8"`).

Beklenen sonuç: `43 PASS / 0 FAIL`, simülasyonda `0 wrong`.

## 6. Gerçek verilerle kontrol (karşılaşma izleri)

Robot her gerçek karşılaşmayı `/data/hri/encounter_traces.jsonl`, her **Hareket Anlama Testi**ni `/data/hri/probe_traces.jsonl` dosyasına ham olarak yazar: yüz kutusunun boyu ve konumu, mesafe, robotun yolu, ToF ve bildirimler. Görüntü kaydedilmez.

```bash
bash tools/robot/pull_traces.sh traces/
python tools/replay_traces.py traces/traces_encounter.jsonl
python tools/replay_traces.py traces/traces_probe.jsonl --show 3     # 3. kaydın yüz boyu serisi
```

Her kayıt için robotun o anki kararı ile **şimdiki kodun** aynı veride verdiği karar yan yana yazılır. Kuralda bir değişikliği robota yüklemeden önce gerçek veride böyle deneyin. `traces/` klasörü katılımcı verisidir, **commit etmeyin** (`.gitignore`'da).

## 7. Robottaki veriler (depoda değil)

| Robotta | İçerik |
|---|---|
| `/data/hri/face_gallery.json` | Katılımcıların yüz vektörleri (yalnızca 128 sayı ve kod; fotoğraf yok) |
| `/data/hri/yield_history.json` | Kişi başına son karşılaşma puanları (+1 / 0) |
| `/data/hri/encounters.jsonl`, `*_traces.jsonl` | Karşılaşma kayıtları ve ham izler |
| `/data/hri/mission_config.json` | Mission sekmesindeki ayarlar |
| `~/duckie_teleop/hri.env` | Açılış ayarları (`sdcard/hri.env` örneği) |

Bunlar kişisel ve biyometrik veridir; GitHub'a konmaz. Yedek almak için kabloyla `scp -r duckie@192.168.77.2:/data/hri ./hri_yedek` kullanın ve yedeği şifreli bir yerde saklayın.

## 8. Kodun haritası

| Yer | Ne |
|---|---|
| `server/duckie_teleop_server.py` | Web sunucusu ve tek sayfalık arayüz (Drive, Mission ve diğer sekmeler), ROS bağlantısı |
| `server/encounter.py` | Bir karşılaşma: dur, tanı, gözle, puanla (+1 / 0), karar ver |
| `server/motion_est.py` | Yüz kutusundan mesafe, gürültüye dayanıklı hız, yüz büyümesi (looming) eşikleri |
| `server/yield_policy.py` | Puan defteri ve etiket (5 karşılaşmanın en az 3'ünde yol verdiyse İyi) |
| `server/motion_probe.py` | Hareket Anlama Testi: kayıt ve gerçek karşılaşma kuralıyla yeniden oynatma |
| `server/mission_config.py` | Arayüzden düzenlenen ayarlar |
| `server/route_follow.py`, `odometry.py`, `operator_mode.py` | Düz yürüme ve koridor, odometri, operatör sürüşü |
| `server/face_*.py`, `led_control.py`, `person_display.py`, `battery_reader.py`, `power_profile.py` | Yüz tespiti ve tanıma, LED, OLED, pil, enerji profilleri |
| `sdcard/` | Robot tarafı betikleri (açılış `hri-setup.sh`, hotspot, optimizasyon), SD kart imaj hattı |
| `tools/` | Testler, yükleme, öz-test, iz tekrar oynatma |
| `docs/` | Planlar ve kararlar (aşağıda) |

## 9. Belgeler: nereden okumalı

1. **Bu belge**: kurulum ve günlük iş akışı.
2. [`proje-gecmisi/00_BASLA_BURADAN.md`](proje-gecmisi/00_BASLA_BURADAN.md): projenin tüm geçmişi, donanım, kararlar, çalışma kuralları (12-10'a kadar).
3. [`MISSION_PLANI.md`](MISSION_PLANI.md): görev akışı. §8: yalnızca "yol verdi / vermedi" (14 Aralık). §9: yaklaşan kişiyi yüz büyümesiyle ayırma, ölçümler (14 Aralık).
4. [`OPTIMIZASYON_PLANI.md`](OPTIMIZASYON_PLANI.md): RAM ve enerji ayarları, sürüş tuşu takılması (§10), sol tekerin durmaması (§11).
5. [`HRI_YOL_VERME_PLANI.md`](HRI_YOL_VERME_PLANI.md), [`KURULUM_PLANI.md`](KURULUM_PLANI.md), [`YAPILACAKLAR.md`](YAPILACAKLAR.md).

Not: `proje-gecmisi/04_prosedurler.md` içindeki `robot_run.sh` (geçici klasörde duran eski betik) yerine artık depodaki `tools/robot/run_on_robot.sh` kullanılır.

## 10. Güvenlik kuralları (ekip)

- Parolalar ve Wi-Fi şifreleri hiçbir dosyada, commit'te ya da sohbet kaydında tutulmaz.
- Tekerleri döndüren testleri yalnızca robot havadayken (stand üstünde) ya da herkes haberdarken yapın. Bilgisayardaki testler ve `robot_status.sh` robotu hareket ettirmez.
- Ön ToF güvenlik kilidi (`safety_m`) ve sayfadaki STOP / `Space` her modda çalışır. Sayfa bağlantısı koparsa robot durur.
- Katılımcı verisi (`/data/hri`, `traces/`) depoya konmaz. Bir katılımcı çekilirse arayüzde × ile silinir.

## 11. Bilinen açık konular (14 Aralık 2026)

- **Sol teker:** PCA9685 (I2C 0x40) zaman aşımları yüzünden sol teker bazen dönmeye devam ediyordu. Yazılıma durdurma koruması eklendi. Donanım nedeni (HUT oturması, kablolar, güç) hâlâ açık. Bkz. `OPTIMIZASYON_PLANI.md` §11.
- **Yüz büyümesi kuralının gerçek kişilerle doğrulanması:** Hareket Anlama Testi ve gerçek karşılaşma izleri `replay_traces.py` ile incelenip eşikler gerekirse ayarlanacak (`MISSION_PLANI.md` §9).
- **IMU:** logda `IMU Comm Loss` uyarıları var (I2C).
