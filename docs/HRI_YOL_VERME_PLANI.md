# Yol verme deneyi: plan

Durum: onaylandı 9 Aralık 2026 (bölüm 4'teki kararlarla); yapılıyor.

## 1. Amaç

Robot yolda giderken karşısına bir insan çıkar. Robot her karşılaşmada önce durur, kişiyi tanır, sonra kimin yol vereceğine karar verir. Kararı o kişinin geçmişteki davranışına göre verir (karşılıklılık):

- **Kişi genelde yol veriyorsa** robot da ona yol verir: durur ve önce onun geçmesini bekler.
- **Kişi genelde yol vermiyorsa** robot artık beklemez: kısa duruşun ardından yoluna devam eder.
- **Kişi yeniyse ya da davranışı karışıksa** robot o anki davranışa bakar: kişi geçerse bekler, kişi beklerse robot geçer.

Her karşılaşma kaydedilir. Böylece kişinin "yol verme puanı" karşılaşmadan karşılaşmaya değişir. Kaba davranan biri sonra yol vermeye başlarsa robot da yeniden yol vermeye başlar.

## 2. Kullanılacak parçalar

Hepsi robotta zaten var.

| Parça | Ne için | Durum |
|---|---|---|
| Kamera + yüz algılama (YuNet, 4 Hz) | İnsanı uzaktan görmek, yüz kutusunun boyundan yaklaşık mesafe | Çalışıyor |
| Yüz tanıma (SFace, galeri 5 kişi) | Kim olduğunu bilmek: geçmişi kişiye bağlamak | Çalışıyor |
| Ön ToF sensörü | Yakın mesafe (bacaklar), yaklaşıyor mu duruyor mu | Çalışıyor |
| Rota takibi (Route sekmesi) | Robotun yürüdüğü yol; karşılaşmada durdurulup devam ettirilecek | Çalışıyor |
| Robot ekranı | Niyetini insana göstermek ("Bekliyorum", "Önce sen", "Geçiyorum") | Çalışıyor |
| Odometri | Robotun gerçekten durduğunu ve ne kadar ilerlediğini bilmek | Çalışıyor |

Yeni donanım gerekmiyor. Robotun LED'leri arızalı olduğu için niyet yalnızca ekrandan gösterilecek.

## 3. Bir karşılaşma adım adım

```
  YÜRÜYOR ──(önünde insan, ~1.5 m)──► DURUYOR ──► TANIYOR ──► KARAR
     ▲                                                          │
     │            ┌─────────────────────────────────────────────┤
     │            ▼                         ▼                    ▼
     │     "yol vermeyen"            "yol veren"          yeni / karışık
     │     1 s dur, sonra GEÇ        GÖZLE (3 s)           GÖZLE (3 s)
     │            │                 insan geçiyor → BEKLE  insan geçiyor → BEKLE
     │            │                 insan bekliyor →       insan bekliyor → GEÇ
     │            │                   hemen GEÇ
     │            ▼                         ▼                    ▼
     └──────── YOL AÇILDI ◄─────────────────┴────────────────────┘
               (kaydı yaz, puanı güncelle, rotaya devam)
```

1. **Yürüyor.** Robot rotasını izliyor. Yüz algılama sürekli çalışıyor.
2. **İnsan fark edildi.** Bir yüz yolun önünde, yani görüntünün orta bandında. Kutu boyuna göre yaklaşık 1.5 m'den yakınsa karşılaşma başlar.
3. **Durur (her zaman).** Tekerler durur, ekranda "WAIT" yazar. Bu duruş en az 1 saniye sürer. Kullanıcının istediği "robot her aşamada önce duracak" kuralı budur.
4. **Tanır.** Yüz galeride aranır; en çok ~1 s sürer. Tanınamazsa kişi "yeni" sayılır ve geçmişi olmadığı için o anki davranışa göre karar verilir.
5. **Karar.** Kişinin son karşılaşmalarına göre üç durum var (bölüm 4).
6. **Gözlem.** Robot insanın ne yaptığına bakar (bölüm 5):
   - **GEÇİYOR:** yaklaşmaya ya da yanından geçmeye devam ediyor.
   - **BEKLİYOR:** duruyor, geri çekiliyor ya da kenara açılıp bekliyor.
7. **Yol açıldı.** İnsan geçip gitti ya da robot geçti. Karşılaşma kaydedilir, puan güncellenir, robot rotasına döner.

İnsanın o karşılaşmadaki tercihi, robot durduktan sonraki ilk birkaç saniyede ne yaptığıdır: geçti mi, bekledi mi? Kayda bu yazılır.

## 4. Karar kuralı

Kararlar (9 Aralık 2026):
- Son 5 karşılaşmanın her biri ayrı puanlanır.
- Yol veren kişi beklerse robot hemen geçer.
- Good/Bad etiketi puandan otomatik çıkar; puanı sayfadan değiştirebilirsiniz.
- Koridor modu da var.

**Her karşılaşmanın puanı** (insanın o karşılaşmadaki davranışı):

| İnsan ne yaptı | Puan |
|---|---|
| Net yol verdi: uzakta durdu, geri çekildi ya da kenara açıldı | 100 |
| Geç yol verdi: biraz yaklaştıktan sonra ya da çok yakında (< 0.8 m) durdu | 50 |
| Yol vermedi: yaklaşmaya devam etti, geçti ya da robotun güvenlik durdurmasına sebep oldu | 0 |
| Belirsiz (sinyal yok) | puanlanmaz |

**Kişinin puanı** = son 5 karşılaşmanın puan ortalaması (0–100). 5'ten az karşılaşma varsa var olanların ortalaması alınır; en az 2 karşılaşma gerekir.

| Sınıf | Koşul | Etiket | Robot ne yapar |
|---|---|---|---|
| Yol veren | puan ≥ 60 | good | Durur, gözler ve ekranda "YOU GO" gösterir. İnsan geçiyorsa bekler; insan bekliyorsa robot **hemen** geçer. |
| Yol vermeyen | puan ≤ 40 | bad | 1 s durur, ekranda "I GO" gösterir ve beklemeden yavaşça geçer. Güvenlik durdurması her zaman açık. |
| Yeni / karışık | 2'den az karşılaşma ya da puan 41–59 | (yok) | Durur, 3 s gözler. İnsan geçiyorsa bekler, bekliyorsa robot geçer. |

**Puanı elle değiştirmek:** HRI kartında her kişinin son 5 karşılaşması ayrı kutular olarak görünür. Bir kutuya basınca puanı sırayla 100 → 50 → 0 → boş olur. Boş bir kutuya basmak yeni bir karşılaşma ekler. Robot bundan sonraki karşılaşmaları bu kutuların üzerine ekler; en eskisi düşer.

Örnek, bir kişi için:

| # | İnsan ne yaptı | Son 5 puan | Ortalama | Sınıf / etiket |
|---|---|---|---|---|
| 1 | Net yol verdi | 100 | (1 karşılaşma) | yeni |
| 2 | Geç yol verdi | 100, 50 | 75 | yol veren / good |
| 3 | Geçti | 100, 50, 0 | 50 | karışık |
| 4 | Geçti | 100, 50, 0, 0 | 38 | yol vermeyen / bad |
| 5 | Net yol verdi | 100, 50, 0, 0, 100 | 50 | karışık |
| 6 | Net yol verdi | 50, 0, 0, 100, 100 | 50 | karışık (en eski 100 düştü) |

## 5. İnsanın davranışını anlama

Robot durduktan sonraki gözlem penceresinde, varsayılan 3 s, iki tür sinyale bakılır:

- **Mesafe değişimi**
  - Uzakta: yüz kutusunun yüksekliğinden kabaca mesafe tahmini (mesafe ≈ k / kutu yüksekliği; k ölçümle bulunacak).
  - Yakında (~1 m'den yakın): ToF sensörü. Robot alçak olduğu için ToF bacakları görür.
- **Yana kayma:** yüzün görüntüde yolun önündeki orta banttan dışarı çıkması.

| Gözlem | Sonuç |
|---|---|
| Mesafe 0.2 m'den fazla azaldı ya da insan yanından geçti (önce yaklaştı, sonra görüntüden çıktı) | GEÇİYOR = yol vermedi |
| Mesafe sabit kaldı, arttı ya da insan yaklaşmadan kenara çekilip durdu | BEKLİYOR = yol verdi |
| İnsan hiç yaklaşmadan görüntünün kenarına doğru çıktı (son görüldüğü yer merkezden görüntü genişliğinin en az %25'i kadar uzakta) | Kenara açıldı sayılır: **100** ("stepped aside") |
| İnsan hiç yaklaşmadan görüntünün ortasında kayboldu (arkasını döndü ya da algılama kaçırdı) | Kayda "left the view" yazılır, **puanlanmaz** |
| Karşılaşma 20 sn'yi aştı | Robot durur (Resume beklenir); o ana kadar verilmiş puan (ör. üstüne yürüdü → 0) korunur, karar yoksa puanlanmaz |
| Karşılaşma sırasında kişi galeriden silindi | Kayda yazılır, puanlanmaz |
| Aynı kişi bekleme süresi (6 sn) dolmadan geri geldi, ilk anda tanınmasa bile | Karşılaşma sessizce iptal edilir, ikinci kez puanlanmaz |

"Yol vermeyen" sınıfında robot 1 s sonra hareket ettiği için gözlem hareket sırasında da sürer:
- İnsan kenara çekildi ya da durduysa: "yol verdi" yazılır.
- İnsan gelmeye devam etti ve güvenlik durdurması devreye girdiyse: "yol vermedi" yazılır.

Böylece "kötü" bir kişi düzelirse puanı da düzelir.

## 6. Robotun niyetini göstermesi

Ekran, gövde bölgesi (mevcut ekran altyapısı):

| Durum | Ekranda |
|---|---|
| Durdu, gözlüyor | İsim + "WAIT" + yanıp sönen dur işareti |
| Yol veriyor | İsim + "YOU GO" + etiket animasyonu |
| Geçiyor | İsim + "I GO" + etiket animasyonu (bad ise orta parmak) |
| Tanınmayan kişi | "Someone" + o anki durum |

Var olan Good/Bad etiketleri isteğe bağlı olarak puandan otomatik türetilebilir: yol veren = good, yol vermeyen = bad. Bunu sana bırakıyorum (bölüm 11, 2. soru).

## 7. Güvenlik

Bu kurallar karardan bağımsız, hep geçerli:

- **ToF 15 cm'nin altı:** robot hiçbir durumda ileri gitmez. "Geçiyorum" modunda da bu geçerli.
- **Karşılaşmada hız:** robot en çok 0.2 hızla ilerler (normal rota hızından yavaş).
- **STOP butonu ve Space:** her şeyi anında durdurur. Sayfa 1.5 s'den uzun yanıt vermezse rota kendiliğinden durur; mevcut kural korunuyor.
- **Sıkışma:** bir karşılaşma 20 s'den uzun sürerse robot durur ve sayfada uyarı gösterir.
- **Kapatma:** özellik açılıp kapatılabilir. Kapalıyken robot eskisi gibi yalnızca engelde durur.

## 8. Kayıt ve sayfa

**Kayıt dosyası:** `/data/hri/encounters.jsonl`, her karşılaşma bir satır:
- zaman, kişi kodu (ya da "unknown"), kişinin sınıfı ve puanı,
- ilk görülme mesafesi, insanın davranışı (geçti / bekledi / kenara açıldı / görüntüden çıktı),
- robotun kararı (bekledi / geçti), toplam süre, güvenlik durdurması oldu mu.

Kişi başı geçmiş: `/data/hri/yield_history.json`. Bir kişi silinince geçmişi de silinir; yüz etiketlerinde olduğu gibi.

**Sayfada yeni bir "HRI" kartı:** Route sekmesinde, haritanın altında.
- Aç/kapa anahtarı ve şu anki durum (YÜRÜYOR / DURDU / GÖZLÜYOR / YOL VERİYOR / GEÇİYOR).
- Kişi tablosu: kişi, karşılaşma sayısı, yol verme sayısı, puan, sınıf.
- Son 10 karşılaşma.
- "Geçmişi sıfırla" ve "Kaydı indir (CSV)" butonları.

## 9. Yazılım yapısı

Mevcut düzenle aynı: robot donanımı olmadan bilgisayarda test edilebilen saf modüller ve onları bağlayan sunucu.

| Dosya | İçerik |
|---|---|
| `server/yield_policy.py` (yeni) | Kişi geçmişi, puan, sınıflandırma, karar tablosu. Saf Python, dosyaya atomik yazma. |
| `server/encounter.py` (yeni) | Karşılaşma durum makinesi. Girdi: yüzler, ToF, zaman. Çıktı: "dur / bekle / geç" ve ekran durumu. Saat dışarıdan verilir; simülasyonla test edilir. |
| `server/route_follow.py` | Takipçiye bir "bekle" kapısı eklenir. Engel beklemesi gibi çalışır: rota iptal olmaz, robot durur, sonra kaldığı yerden devam eder. |
| `server/person_display.py` | WAIT / YOU GO / I GO kareleri. |
| `server/duckie_teleop_server.py` | Bağlantılar; `/hri/status`, `/hri/config`, `/hri/reset`, `/hri/log.csv` adresleri; HRI kartı. |

## 10. Aşamalar

Her aşamanın sonunda sen deneyebileceksin.

| Aşama | İş | Kabul ölçütü |
|---|---|---|
| 0. Ölçüm | Ayakta duran bir kişinin yüzü robot kamerasından kaç metrede algılanıyor ve tanınıyor? Kaç metrede kadrajdan çıkıyor? ToF bacakları hangi mesafede görüyor? | Sayılar bu dokümana yazılır; "1.5 m" gibi eşikler bunlara göre ayarlanır |
| 1. Karar + durum makinesi | `yield_policy.py`, `encounter.py` ve testleri. Senaryolar: bekleyen insan, geçen insan, düzelen insan, kaybolan insan, iki kişi | Simülasyon testlerinin hepsi geçer |
| 2. Robota bağlama | Rota takipçisine kapı; ToF/yüz akışı; ekran kareleri; kayıt dosyası | Tekerler havadayken: elle bir yüz gösterilince robot "durur", ekranda WAIT görünür, kayıt düşer |
| 3. Sayfa | HRI kartı: aç/kapa, durum, kişi tablosu, son karşılaşmalar, sıfırla, CSV | Telefonda ve masaüstünde düzgün; tasarım denetimi geçer |
| 4. Zemin denemesi | Tek kişiyle düz bir hat (Out & back rotası) | Kişi 2 kez bekleyince 3. karşılaşmada robot ona yol verir; kişi 3 kez geçince robot artık beklemeden geçer |
| 5. Ayar | Eşikler, gözlem süresi, hız; CSV ile sonuçların incelenmesi | Senin deney protokolüne göre |

## 11. Verilen kararlar

1. Yol veren kişi beklerse robot hemen geçer.
2. Good/Bad etiketi puandan otomatik çıkar (≥ 60 good, ≤ 40 bad). Puan elle değiştirilebilir.
3. Son 5 karşılaşmanın her biri ayrı puanlanır (100 / 50 / 0); kişinin puanı ortalamadır.
4. Hem rotalarda hem koridor modunda çalışır. Koridor modunda robot başlangıç noktası ile önündeki L metre arasında gidip gelir.

## 12. Riskler

- **Kamera alçakta.** Ayakta duran bir kişinin yüzü yakında kadraj dışına çıkabilir. Bu yüzden kişi uzaktan tanınacak, yakındaki davranış ToF ile ölçülecek. Aşama 0 bunu netleştirir. Yetmezse katılımcılar çömelebilir ya da robot bir masa üstünde kullanılabilir.
- **Uzakta tanıma.** 2 m'de yüz küçük kalabilir (en az 40 piksel gerekiyor). Tanıma zayıfsa kişi "yeni" sayılır ve karar o ana göre verilir; robot yine güvenli davranır.
- **Sol tekerin zayıflığı.** Rota takibinde biliniyor. Karşılaşmada robot zaten yavaş ve düz gittiği için kritik değil.
- **Etik.** Deney gerçek kişilerin yüzlerini ve davranışlarını kaydediyor. Katılımcılar önceden bilgilendirilmeli; kayıtlarda yalnızca kod (Person-N) var, görüntü yok.
