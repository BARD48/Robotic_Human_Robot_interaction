/**
 * İnsan–Robot Yol Verme Deneyi: Google Form + yanıt tablosu + "Skorlar" sayfası oluşturur.
 *
 * Kullanım (bir kez): script.google.com → Yeni proje → bu dosyayı yapıştır → "deneyFormunuOlustur" → Çalıştır
 * → Google izinlerini onayla. Bağlantılar "Yürütme günlüğü"ne yazılır.
 *
 * Form her aşamanın sonunda bir kez doldurulur (kişi başı 2 kez). "1. aşama" seçilirse ön bilgiler sayfası açılır.
 * Sorular robotun bu projedeki davranışlarına bağlıdır; olgu soruları (O1–O4) robot kayıtlarıyla karşılaştırılır:
 *   O1 yol verme sayısı ↔ robotun ölçtüğü yol verme   O2 duyulan mesaj ↔ robotun kararları
 *   O3 sınıf tahmini ↔ robotun etiketi                O4 değişimin fark edildiği karşılaşma ↔ etiketin döndüğü karşılaşma
 * Ölçek: 1 Kesinlikle katılmıyorum · 2 Katılmıyorum · 3 Kararsızım · 4 Katılıyorum · 5 Kesinlikle katılıyorum
 * Skorlar: ters maddeler (6, 9, 12) 6 − puan; alt ölçek = maddelerinin ortalaması (1–5); Genel = madde 1–12 ortalaması.
 */

var KARSILASMA_SAYISI = 5;   // her aşamadaki karşılaşma sayısı

var MADDELER = [
  'Robot beni fark ettiğini hareketiyle belli etti (yavaşladı ya da durdu).',   // 1  Algılama
  'Robot beni tanıdığını belli etti.',                                            // 2  Algılama
  'Robot yol verip vermediğimi doğru algıladı.',                                  // 3  Algılama
  'Robotun bana mı yol vereceğini yoksa önden mi geçeceğini erkenden anladım.',   // 4  Anlaşılırlık
  'Robotun sesli mesajı ne yapacağını açıkça anlattı.',                           // 5  Anlaşılırlık
  'Robotun ne yapacağını anlamakta zorlandım.',                                   // 6  Anlaşılırlık (ters)
  'Robotun kararları benim davranışıma uygundu.',                                 // 7  Uygunluk
  'Robotun ekranındaki yüz ifadesi davranışıma uygundu.',                         // 8  Uygunluk
  'Robotun kararları davranışımla çelişti.',                                      // 9  Uygunluk (ters)
  'Robot bana rahat bir mesafeden yaklaştı.',                                     // 10 Hareket
  'Robotun yavaşlaması ve durması zamanındaydı.',                                 // 11 Hareket
  'Robot gereğinden fazla yaklaştı ya da ani hareket etti.',                      // 12 Hareket (ters)
  'Robot önceki karşılaşmalarımızı hatırlıyor gibi davrandı.',                    // 13 Uyum
  'Davranışımı değiştirdiğimde robot da bana karşı davranışını değiştirdi.',     // 14 Uyum
  'Bu aşamada kendim gibi davrandım.'                                             // 15 Kontrol (doğallık)
];

function deneyFormunuOlustur() {
  var form = FormApp.create('İnsan–Robot Yol Verme Deneyi · Katılımcı Formu');
  form.setDescription(
    'Bu form her aşamanın sonunda bir kez doldurulur (toplam 2 kez, yaklaşık 3 dakika). ' +
    'Az önce robotla yaşadığınız karşılaşmaları düşünün; doğru ya da yanlış cevap yoktur. ' +
    'Adınızı yazmayın, size verilen katılımcı kodunu kullanın.');
  form.setCollectEmail(false);
  form.setAllowResponseEdits(false);
  form.setProgressBar(true);
  form.setShowLinkToRespondAgain(true);   // aynı kişi 2. aşamada tekrar doldurabilsin
  form.setConfirmationMessage('Teşekkürler! Lütfen deney sorumlusuna formu bitirdiğinizi söyleyin.');

  // --- Sayfa 1: kod ve aşama
  form.addTextItem()
    .setTitle('Katılımcı kodu')
    .setHelpText('Deney sorumlusunun verdiği kod (örnek: P07)')
    .setRequired(true)
    .setValidation(FormApp.createTextValidation()
      .requireTextMatchesPattern('^[Pp][0-9]{2,3}$')
      .setHelpText('Kodu P07 biçiminde yazın.')
      .build());
  var asama = form.addMultipleChoiceItem()
    .setTitle('Hangi aşamayı az önce tamamladınız?')
    .setRequired(true);

  // --- Sayfa 2: ön bilgiler (yalnızca 1. aşamadan sonra)
  var onBilgi = form.addPageBreakItem()
    .setTitle('Ön bilgiler')
    .setHelpText('Bu sayfa yalnızca bir kez doldurulur.');
  form.addTextItem()
    .setTitle('Yaşınız')
    .setRequired(true)
    .setValidation(FormApp.createTextValidation()
      .requireNumberBetween(16, 99)
      .setHelpText('Yaşınızı sayı olarak yazın.')
      .build());
  form.addMultipleChoiceItem()
    .setTitle('Cinsiyetiniz (isteğe bağlı)')
    .setChoiceValues(['Kadın', 'Erkek', 'Belirtmek istemiyorum'])
    .showOtherOption(true)
    .setRequired(false);
  form.addScaleItem()
    .setTitle('Robotlarla daha önce ne kadar etkileşiminiz oldu?')
    .setBounds(1, 5)
    .setLabels('Hiç', 'Çok fazla')
    .setRequired(true);

  // --- Sayfa 3: bu aşamada ne oldu (olgu soruları, robot kayıtlarıyla karşılaştırılır)
  var olgu = form.addPageBreakItem()
    .setTitle('Bu aşamada ne oldu?')
    .setHelpText('Az önce tamamladığınız ' + KARSILASMA_SAYISI + ' karşılaşmayı düşünün.');
  var sayilar = [];
  for (var k = 0; k <= KARSILASMA_SAYISI; k++) sayilar.push(String(k));
  form.addListItem()
    .setTitle('Bu aşamada robota kaç kez yol verdiniz?')
    .setChoiceValues(sayilar)
    .setRequired(true);
  form.addMultipleChoiceItem()
    .setTitle('Robot size çoğunlukla ne söyledi?')
    .setChoiceValues(['"Lütfen, siz geçin."', '"Bekleyin lütfen, ben geçeceğim."',
                      'İkisini de söyledi', 'Sesli bir mesaj duymadım'])
    .setRequired(true);
  form.addMultipleChoiceItem()
    .setTitle('Sizce robot sizi şu an nasıl görüyor?')
    .setChoiceValues(['Yol veren biri olarak (iyi)', 'Yol vermeyen biri olarak (kötü)',
                      'Henüz karar vermedi', 'Bilmiyorum'])
    .setRequired(true);
  var degisim = ['Değişmedi'];
  for (var j = 1; j <= KARSILASMA_SAYISI; j++) degisim.push(j + '. karşılaşmada');
  degisim.push('Fark etmedim');
  form.addMultipleChoiceItem()
    .setTitle('Bu aşamada robotun size karşı davranışı kaçıncı karşılaşmada değişti?')
    .setChoiceValues(degisim)
    .setRequired(true);

  // --- Sayfa 4: değerlendirme
  form.addPageBreakItem()
    .setTitle('Robotla karşılaşmalarınızı değerlendirin')
    .setHelpText('1 = Kesinlikle katılmıyorum · 2 = Katılmıyorum · 3 = Kararsızım · 4 = Katılıyorum · 5 = Kesinlikle katılıyorum');
  MADDELER.forEach(function (m, i) {
    form.addScaleItem()
      .setTitle((i + 1) + '. ' + m)
      .setBounds(1, 5)
      .setLabels('Kesinlikle katılmıyorum', 'Kesinlikle katılıyorum')
      .setRequired(true);
  });
  form.addParagraphTextItem()
    .setTitle('Robotun davranışında dikkatinizi çeken ya da sizi şaşırtan bir şey oldu mu? (isteğe bağlı)')
    .setRequired(false);

  // Aşama seçimine göre sayfa atlama
  asama.setChoices([
    asama.createChoice('1. aşama', onBilgi),
    asama.createChoice('2. aşama', olgu)
  ]);

  // --- Yanıt tablosu ve skor sayfası
  var ss = SpreadsheetApp.create('İnsan–Robot Yol Verme Deneyi · Yanıtlar');
  form.setDestination(FormApp.DestinationType.SPREADSHEET, ss.getId());
  SpreadsheetApp.flush();
  ss = SpreadsheetApp.openById(ss.getId());
  skorSayfasiKur_(ss);

  Logger.log('Formu doldurma bağlantısı: ' + form.getPublishedUrl());
  Logger.log('Formu düzenleme bağlantısı: ' + form.getEditUrl());
  Logger.log('Yanıt tablosu: ' + ss.getUrl());
}

/** Yanıt tablosuna "Skorlar" sayfasını kurar (var olanın üzerine yazar). */
function skorSayfasiKur_(ss) {
  // Formüller İngilizce ve virgül ayırıcıyla yazılır; Türkçe yerel ayarda (ayırıcı ";") ayrıştırma hatası
  // verirler. Bu yüzden tablo en_US yapılır: ondalıklar nokta olur, CSV ile SPSS/R'a temiz aktarılır.
  ss.setSpreadsheetLocale('en_US');
  SpreadsheetApp.flush();
  var yanit = ss.getSheets().filter(function (s) { return s.getFormUrl(); })[0];
  var sk = ss.getSheetByName('Skorlar') ||
           ss.getSheets().filter(function (s) { return !s.getFormUrl(); })[0] || ss.insertSheet();
  sk.setName('Skorlar');

  // Yanıt sütunları (formdaki sıra): A zaman, B kod, C aşama, D yaş, E cinsiyet, F deneyim,
  // G yol verme sayısı, H robot ne dedi, I sınıf tahmini, J değişim karşılaşması,
  // K..Y madde 1..15, Z açık uçlu.
  // Form her yeni yanıtta yanıt sayfasına satır ekler: doğrudan B2:B başvurusu B3:B, B4:B … diye kayar ve
  // boş satırlara bakar. INDIRECT("…") içindeki metin kaymaz.
  var on = "'" + yanit.getName().replace(/'/g, "''") + "'!";
  function c(k) { return 'INDIRECT("' + (on + k + '2:' + k).replace(/"/g, '""') + '")'; }
  function af(ifade) { return '=ARRAYFORMULA(IF(' + c('B') + '="","",' + ifade + '))'; }
  function ort(sutunlar) { return '(' + sutunlar.join('+') + ')/' + sutunlar.length; }
  var basliklar = ['Kod', 'Aşama', 'Yol verme sayısı (O1)', 'Robot ne dedi (O2)', 'Sınıf tahmini (O3)',
                   'Değişim fark edilen karşılaşma (O4)', 'Algılama', 'Anlaşılırlık', 'Uygunluk', 'Hareket',
                   'Uyum', 'Genel etkileşim', 'Doğallık (m15)'];
  var formuller = [
    af(c('B')), af(c('C')), af(c('G')), af(c('H')), af(c('I')), af(c('J')),
    af(ort([c('K'), c('L'), c('M')])),
    af(ort([c('N'), c('O'), '6-' + c('P')])),
    af(ort([c('Q'), c('R'), '6-' + c('S')])),
    af(ort([c('T'), c('U'), '6-' + c('V')])),
    af(ort([c('W'), c('X')])),
    af(ort([c('K'), c('L'), c('M'), c('N'), c('O'), '6-' + c('P'), c('Q'), c('R'), '6-' + c('S'),
            c('T'), c('U'), '6-' + c('V')])),
    af(c('Y'))
  ];
  sk.getRange(1, 1, 1, basliklar.length).setValues([basliklar]).setFontWeight('bold');
  sk.getRange(2, 1, 1, formuller.length).setFormulas([formuller]);
  sk.getRange('G2:L').setNumberFormat('0.00');
  sk.setFrozenRows(1);
  sk.getRange('G1').setNote('Madde 1–3: fark etme, tanıma, yol vermeyi doğru algılama');
  sk.getRange('H1').setNote('Madde 4, 5 ve 6 (ters: 6 − puan): kararın erken ve açık anlaşılması');
  sk.getRange('I1').setNote('Madde 7, 8 ve 9 (ters): robotun kararı ve OLED ifadesinin davranışa uygunluğu');
  sk.getRange('J1').setNote('Madde 10, 11 ve 12 (ters): yaklaşma mesafesi ve durma zamanlaması');
  sk.getRange('K1').setNote('Madde 13–14: robotun geçmişi hatırlaması ve davranış değişikliğine uyumu');
  sk.getRange('L1').setNote('Madde 1–12 ortalaması (ters maddeler çevrilmiş). 3 nötr; ≥3.5 olumlu; ≤2.5 olumsuz.');

  // Sütun sırası kontrolü
  if (yanit.getLastColumn() >= 25) {
    var h = yanit.getRange(1, 1, 1, yanit.getLastColumn()).getValues()[0];
    if (String(h[10]).indexOf('1. ') !== 0 || String(h[24]).indexOf('15. ') !== 0) {
      Logger.log('UYARI: yanıt sütunları beklenen sırada değil; Skorlar formüllerini kontrol edin.');
    }
  }
}
