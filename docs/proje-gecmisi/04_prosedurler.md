# 04 — Prosedürler: robota bağlanma, deploy, test, yedek, Wi-Fi

Bu dosyadaki komutlar 2026-12-02 ile 2026-12-10 arasındaki oturumlarda gerçekten kullanıldı. Yollar kullanıcının Windows dizüstüsüne göredir.

## 1. Ortam

| Şey | Değer |
|---|---|
| Dizüstü | Windows 11, PowerShell 5.1 + Git Bash; WSL `Ubuntu-24.04` (mirrored networking, ssh var, **sshpass yok**) |
| Repo | `C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop` (git, tek commit, çoğu iş commit'lenmemiş) |
| Robot | `duckie@192.168.77.2` (kablo), hostname `chicken`, robot saati CST ve yanlış olabilir |
| Robotta olmayanlar | host'ta **curl yok** (python `urllib` kullan); `ros` konteynerinde `duckietown_msgs` yok (`rostopic echo` için `duckiebot-interface` kullan) |
| Teleop sunucusu | `duckiebot-interface` konteynerinde `python3 /tmp/duckie_teleop/duckie_teleop_server.py`, log `/tmp/duckie_teleop.log` (konteyner içi) |

## 2. Kabloyla bağlantı

- Dizüstü Ethernet sabit: `192.168.77.1/24`, ağ geçidi boş. Kurmak için (yönetici): `netsh interface ipv4 set address name="Ethernet" static 192.168.77.1 255.255.255.0`.
- Robot eth0: `192.168.77.2/24` (NetworkManager profili `hri-ethernet`, never-default). Bu adres hiç değişmez.
- Önce ping: `ping -n 1 -w 1500 192.168.77.2`. Robot açılışı ~1–2 dk; teleop açılış öz-testi yüzünden 2–7 dk sonra gelir.
- **PC'nin Wi-Fi'ını asla değiştirme** (oturumun interneti oradan gidiyor).

## 3. Robotta komut çalıştırma (WSL + betik dosyası)

Kural: uzak komutları **bir .sh dosyasına yaz**, WSL'den `robot_run.sh` ile gönder. PowerShell'den inline `ssh` kullanma (tırnaklar soyuluyor, BOM ekleniyor, `\r` bozuyor; kullanıcı bunu açıkça yasakladı).

`robot_run.sh` (eski oturum scratchpad'inde: `C:\Users\<kullanıcı>\AppData\Local\Temp\claude\ae4e6783a272f428\bf3a286a-5358-429f-8f91-5c5d01507822\scratchpad\robot_run.sh`; geçici klasör, silinmiş olabilir). Yaptığı:
- Şifreyi 0700 izinli geçici bir askpass dosyasına koyar, çıkışta siler (`SSH_ASKPASS`, `SSH_ASKPASS_REQUIRE=force`, `DISPLAY=none`). Şifre Duckietown varsayılanıdır; hiçbir kalıcı dosyaya/hafızaya yazılmaz.
- `ssh -o ConnectTimeout=40 -o StrictHostKeyChecking=accept-new -o NumberOfPasswordPrompts=1 -o PreferredAuthentications=password -o PubkeyAuthentication=no duckie@${ROBOT_IP:-192.168.77.2}`
- Uzakta: `f=$(mktemp); cat > "$f"; bash "$f" </dev/null` (betik içindeki `docker exec -i` stdin'i yutmasın diye), yerelde `tr -d '\r' < script`.

Kullanım:
```bash
# Git Bash'ten (scratchpad klasöründe)
timeout 90 wsl.exe -- bash robot_run.sh robot_status.sh
# Wi-Fi üzerinden (WSLENV şart, yoksa sessizce kabloya gider)
ROBOT_IP=<Galaxy ağı IP> WSLENV=ROBOT_IP/u wsl.exe -- bash robot_run.sh robot_status.sh
# IP seçme deseni
ip=<Galaxy ağı IP>; ping -n 1 -w 1000 192.168.77.2 | grep -q "TTL=" && ip=192.168.77.2
```
sshd banner'ı robot meşgulken 8 sn'den uzun sürebilir → ConnectTimeout≈40.

## 4. Sık kullanılan robot betik içerikleri

```bash
# Durum
uptime -p; docker ps --format '{{.Names}} {{.Status}}'
systemctl status duckie-hri-setup.service --no-pager; tail -n 20 ~/duckie_teleop/hri-setup.log
docker exec duckiebot-interface pgrep -af duckie_teleop
docker exec duckiebot-interface tail -n 15 /tmp/duckie_teleop.log
# Ağ
nmcli -t -f NAME,DEVICE con show --active; ip -4 -br addr; iw dev wlan0 link
# Pil (device-health)
python3 -c 'import urllib.request as u; print(u.urlopen("http://127.0.0.1:8085/battery",timeout=4).read()[:400])'
# veya teleop üzerinden: GET http://127.0.0.1:8888/system  -> battery{present,percentage,charging,current_a,input_voltage,cell_voltage}
# Motor kartı (PCA9685)
sudo -n i2cdetect -y -r 1 | grep "^40"      # 40 görünmeli
# Pil kartı USB'de mi
lsusb | grep -iE "16d0|04d8"; ls /dev/ttyACM*
# ROS (duckiebot-interface içinde)
docker exec duckiebot-interface /entrypoint.sh timeout 6 rostopic hz /chicken/camera_node/image/compressed
docker exec duckiebot-interface /entrypoint.sh timeout 6 rostopic echo /chicken/wheels_driver_node/wheels_cmd_executed
```

## 5. Tekerlek testi (robotu birkaç cm oynatır — kullanıcı bilsin)

```python
import json, time, urllib.request as u
B = "http://127.0.0.1:8888"
def get(p): return json.loads(u.urlopen(B + p, timeout=4).read())
def cmd(l, r): u.urlopen(u.Request(B + "/cmd", data=json.dumps({"left": l, "right": r}).encode(),
                       headers={"Content-Type": "application/json"}), timeout=3).read()
o0 = get("/status?hidden=1")["odom"]
try:
    t0 = time.time()
    while time.time() - t0 < 0.6: cmd(0.4, -0.4); time.sleep(0.1)   # watchdog 0.45 s, sürekli gönder
finally:
    for _ in range(3): cmd(0, 0); time.sleep(0.05)
print(o0, get("/status?hidden=1")["odom"])   # raw.left/right enkoder sayaçları değişmeli
```
Yorum: `wheels_cmd_executed` komutu gösteriyor ama enkoderler sabitse → yazılım sağlam, motorlara güç yok (pil/kablo). `rostopic pub` host'ta çalışmaz; `/cmd` API'sini kullan. Büyük hareket testleri yalnız tekerlekler havadayken veya kullanıcı onayıyla.

## 6. Kod deploy (kart robotta, ağ üzerinden) — tek geçerli güncelleme yolu

- Repo aracı: Git Bash'te `bash tools/deploy_to_robot.sh` (`--no-restart` = sadece kopyala). `server/*.py`, `tools/duckie_selftest.py`, `sdcard/hri-setup.sh`, `sdcard/hri-test.sh` → `~/duckie_teleop/`; modeller yalnız SHA256 farklıysa; sonra `pkill -f '[p]ython3 /tmp/duckie_teleop.*server.py'` + `HRI_QUICK=1 setsid nohup bash ~/duckie_teleop/hri-setup.sh`; `/faces/gallery` cevap verene kadar bekler. Varsayılan hedef 192.168.77.2 (`BOT_IP` ile değişir).
- Eski oturumların WSL eşdeğeri: `robot_deploy_face.sh robot_restart.sh` / `robot_hri_check.sh` (scratchpad'de; CR'leri temizleyerek kopyalar).
- **Deploy'lar robottaki `hri.env`'e ve `/data/hri/` (galeri, puanlar, rotalar) dosyalarına asla dokunmaz.**
- Deploy öncesi robot boşta mı bak (`GET /route/status`/`/hri/status`; koridor/rota çalışıyorsa bekle).
- Yerel kontroller: `python -m py_compile server/*.py`; `HTML_PAGE` içindeki `<script>`'i çıkarıp `node --check`; eski scratchpad testleri: `test_face_logic.py`, `test_system.py`, `test_odometry.py`, `test_route_follow.py`, `test_encounter.py`, `test_person_display.py`; mock arayüz `mock_ui.py <repo> <scratchpad>` → `http://127.0.0.1:8899/`, ekran görüntüsü headless Chrome (PowerShell'den).

## 7. SD kart

- **Kart bir kez robotta açıldıktan sonra karta blok yaması yazma.** `sdcard/prepare_image.sh` + `write_patch.ps1` hattı yalnız "kart, imajın alındığı hâliyle değişmemişse" geçerlidir (kart 2026-12-08'den beri defalarca açıldı). Güncelleme = §6 deploy.
- Yedek (salt okuma, yönetici PowerShell, ~4–7 MB/s → 64 GB için 2,5–4,5 saat; PC uyumamalı, kart çıkarılmamalı):
  `powershell -ExecutionPolicy Bypass -File "C:\Users\<kullanıcı>\Downloads\duckiebot-teleop\duckiebot-teleop\sdcard\backup_card.ps1"` → `C:\Users\<kullanıcı>\robo_yedek_<tarih>.img.gz` + `.log` (+ `.sha256`). İlerleme logda; sonda `DONE`/`FAILED`.
- Windows kart takılınca "biçimlendir" derse **İptal** (ext4'ü okuyamadığı için sorar).
- Kart PC'de Disk 1, BusType SD, boyut 63864569856; PCIe okuyucu olduğundan `wsl --mount` çalışmaz.
- Hızlı alternatif: kablo üzerinden yalnız `/data/hri/*` ve `~/duckie_teleop/hri.env` gibi değişen dosyaları kopyalamak.

## 8. Wi-Fi (robot)

NetworkManager bağlantıları ve öncelikleri: `hri-galaxy` 250 (Samsung "<Galaxy hotspot adı>", tercih) > `hri-internet` 200 ("<iPhone hotspot adı>", kıvrık ’) > `hri-hotspot` 50 (robotun kendi AP'si `chicken-hri`, 10.42.0.1/24). Şifreler yalnız robotun NM dosyalarında; **hiçbir dosyaya/hafızaya yazma**.
- Robotun telefon hotspot'undaki IP'si telefonun DHCP'sine bağlı ve değişir (12-09: <Galaxy ağı IP>; SD kart başka gövdeye takılınca 12-10: <Galaxy ağı IP>). Kamera/sayfa "görünmüyor" şikâyetinde önce kabloyla `ip -4 -br addr` bak.
- Robot bir kez `chicken-hri`'ye düşerse telefon geri gelse de kendiliğinden dönmez. Geri bağlamak (kabloyla): `sudo nmcli con up hri-galaxy ifname wlan0`.
- Ana plana (robotun kendi hotspot'u) dönüş: `sudo nmcli con down hri-galaxy; sudo nmcli con modify hri-galaxy connection.autoconnect no; sudo nmcli con down hri-internet; sudo nmcli con modify hri-internet connection.autoconnect no; sudo nmcli con modify hri-hotspot connection.autoconnect-priority 100; sudo nmcli con up hri-hotspot`. Yardımcı: `~/duckie_teleop/hri-hotspot.sh on|off|status`.
- Sayfa adresleri: kablo `http://192.168.77.2:8888`, Galaxy'de `http://<robot-ip>:8888`, kendi AP'de `http://10.42.0.1:8888`. Kamera yalnız Drive ve Faces sekmelerinde açılır.

## 9. RAM ayarı geri alma

Robotta `bash ~/duckie_teleop/ram-revert.sh` (2026-12-08'de durdurulan 8 konteyneri ve restart politikalarını geri getirir).

## 10. Kişi verisi

- Sıfırlama (eski scratchpad `robot_reset_people.sh`): önce `/data/hri/backup-<tarih>` yedeği, sonra her kişi için `POST /faces/delete {"code"}`, `POST /hri/reset {}`, `POST /hri/enable {"enabled":true}`. Yedek örneği: `/data/hri/backup-20261209-075847`.
- Otomatik kaydı kapatmak: robottaki `hri.env`'e `FACE_AUTO_ENROLL=0`, sonra teleop'u yeniden başlat.

## 11. Koridor (yol verme) deneyi

- Başlatma: `POST /hri/corridor {"length":1.5,"speed":0.3}` ya da sayfadaki Route → "Start corridor". **Yalnız kullanıcı "başlat" deyince**; kullanıcı robotun önündeyse önce ~3 m uzaklaşmasını iste.
- Hazırlık: robot yerde, kablo çıkık, telefon ekranı açık (sayfa 1,5 s yoklanmazsa robot durur), Yield behaviour açık, pil yeterli, denemeler arası ≥6 s.
- İzleme: `GET /status?hidden=1` (`route`, `hri`), `GET /route/trace`, `GET /hri/status`, `GET /hri/log.csv`.
