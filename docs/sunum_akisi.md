# Grup 4 · Sınıf sunumu

**Konu 25 · Yaklaşık 8 dakika + teknik soru-cevap**

Sunuma şu soruyla başlayın. **Bir robot düz koridora sığıyorsa köşeyi de dönebilir mi?** Sınıftan tahmin alın ve aynı Ackermann'ın koridorunu canlı olarak genişletin. Ardından T-kavşakta yan görüşün yol vermeyi, dar köşede arka görüşün geri manevrayı nasıl mümkün kıldığını gösterin.

## Konuşmacılar ve canlı akış

Bu görev dağılımı rapordaki dört üye için bir öneridir. İsimleri ekipteki gerçek katkılara göre takas edebilirsiniz. Sunum süresi ayrıca bildirildiyse akışı ona göre kısaltın.

| Süre | Konuşmacı | Anlatım ve ekranda yapılacak |
|---|---|---|
| 0:00–1:15 | **Yiğit Sağım** · Problem ve amaç | **0** ile açın, ardından [görev haritasını](figures/dar_kose.svg) gösterin. “Robot yükü alacak, 90° köşeyi geçecek ve sınırlı enerjiyle teslim edecek. Hangi tasarımı seçmemiz gerektiğini ölçmek istedik.” Üç sürüşü ve teslimat başarısı, süre, tüketim metriklerini tanıtın. |
| 1:15–3:15 | **Yağızhan Burak Yakar** · Teori ve canlı genişlik deneyi | “Diferansiyel yerinde dönebilir, Mecanum yana kayabilir. Ackermann için $R_{min}=L/\tan\delta_{max}$ yaklaşık 0,90 m.” Lynch–Park'ın tekerlekli robot kinematiğini ve Snider'ın bisiklet modelini anın. **1** ile üç robotu 0,75 m'de çalıştırın. Genişliği değiştirmeden önce sınıfa sorun. “Aynı Ackermann 1,00 m'de teslim eder mi?” Aşağıdaki adımlarla tek değişkeni oynatın. |
| 3:15–5:15 | **Mehmet Berke Terzi** · Yöntem, mimari ve sensör | [Rapordaki yürütme akışını](proje_raporu.md#1-problem-kapsam-ve-sistem-mimarisi) bir cümlede anlatın. “Her 0,05 s'de hareketi hesaplıyoruz, gövde çarpışmasını ve enerjiyi denetliyoruz, sensör ışınını en yakın engele kadar izliyoruz.” Işın tabanlı algılama için Thrun–Burgard–Fox'u anın. **4** ile T-kavşakta hangi robotun yandan gelen aracı görüp yol vereceğini sınıfa sorun. **6** ile dar köşede arka sensörün geri manevrayı nasıl açtığını gösterin. |
| 5:15–8:00 | **Oğuzhan Malkoç** · Deney, sonuç ve sınırlar | **3**'ü **2×** çalıştırın. “1,00 m ve 120 mWh sabit. Yükü 25 kg yaparsak üçünden kaçı teslim eder?” Ardından **8** ile 540 koşuda 272 teslimatı ve 120 mWh, 0,75 m, 0 kg, ön sensör panelindeki iki noktayı gösterin. Geliştirme önerisi olarak gerçek bir araçta enerji tüketiminin ve motor torkunun ölçülmesini söyleyin. **Ö** ile projenin ana fikrini anlatıp bitirin. |

### Etkileşim, ilk tahminden ölçüme

1. **1** ile 0,75 m dar köşeyi çalıştırın. Ackermann 8,90 s'de durduğunda kesikli ayak izi ve duvarı işaret edin. Gövde çapı 0,56 m, fakat dönüş yayı iç köşeyi kesiyor.
2. **Koşulları değiştir** düğmesine basın. Panel 1. sahnenin Ackermann ayarıyla açılır. Sınıftan tahmin aldıktan sonra yalnızca **0,75 → 1,00 m** yapın. **Uygula → Başlat**. Ackermann **14,80 s**'de teslim eder. Sürüş, yük ve batarya ayarları korunur.
3. **4** ile T-kavşakta iki diferansiyel robotu birlikte başlatın. Araç sağ koldan **6,00 s**'de çıkar. Yalnız ön sensörlü robota **9,95 s**'de çarpar. Yan sensörlü robot aracı **8,05 s**'de algılar, yol verir ve **25,00 s**'de teslim eder.
4. **6** ile doğrudan 0,75 m dar köşeye dönün. Ön sensörlü Ackermann durur. Arka sensörlü Ackermann 4 yön değişimiyle **23,90 s**'de teslim eder. Sensör, robotun kullanabileceği manevrayı değiştirir. Direksiyon sınırı aynıdır.
5. **8**'de sınıfa “Bir saniyeye yakın kazanmak için ek enerji harcar mısınız?” diye sorun. Mecanum **16,15 s / 76,58 mWh**, diferansiyel **17,05 s / 70,05 mWh**. İkisi de aynı görevde Pareto sınırında.

**Süre 6 dakikaysa** dört konuşmacıyı koruyun. Açılışı 40 saniyeye indirin, canlı koşuları **2×** oynatın ve **1 → canlı değişiklik → 4 → 6 → 8** sırasını izleyin. **5** enerji, **7** ilk teslimattan sonraki boş dönüş sorusu gelirse hazır dursun.

### Teknik soru-cevapta görev paylaşımı

- **Yiğit:** 270 yerine neden 540 koşu var, hangi girdiler sabit, başarı ve süre nasıl tanımlandı?
- **Yağızhan:** Dingil mesafesi ve direksiyon sınırı dönüş yarıçapını nasıl belirler, diferansiyel ve Mecanum neden köşede farklı hareket eder?
- **Mehmet Berke:** Görüş ışınları, kör alan, arka sensörün geri manevrayı açması ve hareket/enerji denetiminin sırası.
- **Oğuzhan:** Batarya hesabı, Pareto baskınlığı, test sonuçları ve model sınırları. Her üye diğer üç başlığın birer cümlelik özetini de bilsin.

**Sunumdan önce** hocanın resmî takviminden haftayı ve grup listesini teyit edin. Sunum bilgisayarında komutu çalıştırıp **1 → Koşulları değiştir → 4 → 6 → 8** geçişini deneyin. İnternet bağlantısı olmasa da güncel [120 mWh Pareto görseli](figures/pareto_120mwh.png) ve [rapor](proje_raporu.md) yerelden açılabilir.

## Canlı demo

Proje klasöründe çalıştırın:

~~~powershell
python -m simulation --showcase
~~~

Sunum modu ilk ayarı hazır bekletir. Soldaki **Koşulları değiştir** düğmesi sürüş modeli, koridor genişliği, sensör düzeni, yük, batarya ve zamanlı engelin konumu ile çıkış zamanını düzenler. Enerji modeli açıkken **Gelişmiş enerji varsayımları** satırına tıklayınca taban güç (rapor: 6 W) ve sensör başına güç (rapor: 1,5 W) alanları açılır. Rapordan farklı bir değerle yapılan koşu başlıkta ve sonuç kartında turuncu “Rapor dışı varsayım” notuyla işaretlenir; 1–7 tuşları rapor varsayımına döner. Ondalık sayılar için virgül veya nokta kullanabilirsiniz. Engel koordinatlarında X soldan, Y alttan ölçülür. **Uygula** yeni koşuyu hazırlar. **Başlat** ile çalıştırın.

Pencere ekranı kaplayarak ve açılış ekranıyla başlar. **F11** tam ekrana geçer, **Esc** tam ekrandan çıkar. **0** açılış ekranını, **1–7** hazır senaryoları, **8** Pareto grafiğini, **9** sonuç haritasını, **Ö** özet ekranını açar. Soldaki **Koridor ve yük (1–3)**, **Sensörler ve manevra (4–6)** ve **Art arda teslimat (7)** başlıklarına tıklayarak grupları açıp kapatabilirsiniz. Sayı tuşları ilgili grubu da açar. Her hazır sahne kendi sunum haritasını yükler. **4** T-kavşakta, diğer sahneler dar köşe haritasında başlar. **H** ile açık sahnede haritayı değiştirebilirsiniz.

Yedi sahnede de robotlar yan yana aynı anda yola çıkar. Her haritanın altında sonuç, süre ve varsa enerji tüketimi ile kalan batarya görünür. Batarya çubuğunda mavi kısım hareketin, sarı kısım sensör ve işlemcinin harcadığı enerjidir. **Boşluk** başlatır veya duraklatır. **R** mevcut ayarlarla koşuyu başa alır. **1× → 2× → 4× → 8× → 0,5×** düğmesi ekrandaki oynatma hızını değiştirir. 7. sahne için **8×** kullanabilirsiniz. Ölçülen simülasyon süreleri aynı kalır.

Robot haritada sürüş tipine göre çizilir: diferansiyelde iki tekerlek, Ackermann'da dönen ön tekerlekler, Mecanum'da makaralı dört tekerlek. Çevresindeki kesikli daire, çarpışma denetiminde kullanılan 0,28 m yarıçaplı ayak izidir. Koşu bitince haritanın altında sonuç kartı çıkar: teslimat veya durma nedeni, süre, yol, varsa harcanan enerji, tepe tork, yön değişimi sayısı ya da algılama gecikmesi. Hazır bir senaryo değiştirilmeden bittiğinde **Ne görüyoruz?** notu o sahnenin dersini yazar: karşılaştırmalarda haritaların altında, tek robotlu sahnelerde haritanın sol üstündeki boş duvar bloğunda. Kartı ve kutuyu gizlemek için haritaya tıklayın. Aynı sürüş tipiyle yeni bir koşu başlatıldığında, biten önceki koşunun yolu soluk kesikli çizgiyle kalır; durduğu yer etiketlenir ve gösterge satırının sağında özeti yazar. **C** bu izi temizler. Pareto ve sonuç haritası her açılışta `results/batch_comparison.csv` dosyasından yeniden çizilir.

### Tüm hazır sahneler

Ana akışın dışında kalan sahneler, hoca ek bir karşılaştırma isterse kullanılabilir. Aşağıdaki süreler tüm sahneleri sırayla açan kısa turun referansıdır.

| Referans süre | Gösterilecek | Konuşma notu |
|---|---|---|
| 0:00–0:30 | **0** · Açılış ekranı: soru ve üç sürüş | “Aynı sanal tesiste hareket biçimi, sensör yerleşimi ve batarya bütçesini birlikte değerlendirdik.” |
| 0:30–1:10 | **1** · Dar koridor, üç sürüş birlikte | Üç robot 0,75 m koridorda aynı anda yola çıkıyor. Mecanum yana kayarak **16,15 s** ile birinci, diferansiyel yerinde dönerek **17,05 s** ile ikinci. Ackermann'ın dönüş yayı köşeye sığmıyor: **8,90 s**'de duruyor. “Peki koridor genişlerse?” |
| 1:10–1:45 | **2** · Geniş koridor, üç sürüş birlikte | 1,00 m'de üç robot da teslim ediyor. Ackermann hem en hızlı (**14,80 s**) hem en az enerjiyi harcayan (**78,37 mWh**). “Peki yük eklersek aynı bütçe yeter mi?” |
| 1:45–2:20 | **3** · Ağır yük, üç sürüş birlikte | **1,00 m**, **120 mWh** ve **ön + yan sensörler** sabit. Yük **0 → 25 kg**. Batarya sınırında önce Mecanum (**17,25 s**), sonra diferansiyel (**19,80 s**) duruyor. Ackermann **19,90 s**'de **0,42 mWh** payla teslim ediyor ve **4,34 N·m** ile en yüksek tepe torkunu istiyor. |
| 2:20–2:50 | **4** · T-kavşakta yandan gelen araç | Araç **6,00 s**'de sağ koldan çıkar. Sağ sensör **8,05 s**'de görür. Robot **7,75 s** bekler ve **25,00 s**'de teslim eder. Yalnız ön sensörlü robota **9,95 s**'de çarpar. |
| 2:50–3:20 | **5** · Sensörün enerji bedeli | Aynı Mecanum, aynı 10 kg, 100 mWh: yalnız ön sensörle teslim ediyor (**18,30 s, 96,27 mWh**); yan sensörler ve işlemcisi 4 W daha çekiyor, batarya **15,60 s**'de bitiyor. “Erken algılama bedelsiz değil.” |
| 3:20–3:55 | **6** · Arka sensör, Ackermann | 0,75 m'de arka sensörsüz Ackermann geri gidemiyor, **8,90 s**'de duruyor. Arka sensörlü aynı robot **4** kez yön değiştirerek dönüyor ve **23,90 s**'de teslim ediyor. “Sensör seçimi hareket kabiliyetini de değiştiriyor: ortak tasarım bu.” |
| 3:55–4:35 | **7** · İlk teslimattan sonra boş dönüş | “İlk yükü bıraktıktan sonra sıradaki yükü almak için kim daha hızlı geri döner?” **8×** ile oynatın ve **Boş dönüş** satırını gösterin. Ackermann U dönüşü yapmadan geri sürerek **11,65 s**'de yük alma noktasına döner. Mecanum **13,45 s**, diferansiyel **16,10 s** harcar. Üçü de iki teslimatı bitirir. Ackermann toplam **42,85 s** ile en hızlısıdır. |
| 4:35–5:05 | **8** · Pareto grafiği | 540 koşunun 272'si teslimatla bitti. 0,75 m ve 0 kg panelinde diferansiyel **17,05 s / 70,05 mWh**, Mecanum **16,15 s / 76,58 mWh**; ikisi de dolu işaretle sınırda. Kare işaretli turuncu nokta, arka sensörlü Ackermann'ın geri manevrayla yaptığı teslimat. |
| 5:05–5:30 | **9** · Sonuç haritası | 120 mWh'deki 180 koşu tek tabloda. Çerçeveli hücreler en hızlı teslimatı gösterir: 0,75 ve 0,9 m'de Mecanum, 1 m ve üstünde Ackermann. Ackermann dar köşede yalnız arka sensörlü düzenlerle teslim edebiliyor. “Tek bir satır her sütunda yeşil değil.” |
| 5:30–6:00 | **Ö** · Kapanış ve soru-cevap | Hangi sürüşü neden seçeceğimizi aşağıdaki kısa anlatımla açıklayın. |

### Özet ekranında söylenecekler

> Tek bir en iyi robot yok. Dar köşede yerinde dönmek yeterliyse diferansiyel, yana kaymak gerekiyorsa Mecanum seçeriz. Dönüşe alan varsa Ackermann durup yeniden yön almadan ilerleyebilir. Projenin ana fikri, sürüşü, sensörleri ve bataryayı göreve göre birlikte seçmek.

## Soru gelirse

- **Ackermann neden durdu?** Direksiyon ±15° ile sınırlı; en küçük dönüş yarıçapı 0,90 m. Sensörsüz veya yalnız ön sensörlü robot geri gitmeyi güvenli bulmuyor, yay köşeye sığmayınca duruyor. 6. sahne aynı robotun arka sensörle geri manevra yaptığını gösteriyor.
- **Geri manevra neden bu kadar uzun?** İleri-sol ve geri-sağ yaylar açgözlü seçiliyor, her yön değişiminde robot duruyor ve direksiyonu 60°/s ile çeviriyor. Daha iyi planlanmış bir manevra daha kısa sürebilir.
- **Tepe tork neyi gösteriyor?** Yuvarlanma ve 0,5 m/s² hızlanma kuvvetinin tahrik motorlarına bölünmüş hâli. Ackermann tek arka motorla, diferansiyel iki, Mecanum dört motorla çekiyor; aynı yükte motor seçimi buna göre değişir.
- **Neden bir robotu genel kazanan ilan etmediniz?** Dar koridorda Mecanum daha hızlı, diferansiyel daha az enerji harcıyor. Geniş köşede Ackermann süre ve enerji açısından öne çıkıyor. Ağır yük onu en yüksek tepe tork isteyen tasarım yapıyor. Bu sonuçlar seçilen koşullara bağlı.
- **Ackermann'ı tek başına ve canlı genişlik değişimiyle görebilir miyiz?** **1** → **Koşulları değiştir** → Ackermann ayarıyla çalıştırın. Ardından yalnız genişliği 1,00 m yapıp yeniden çalıştırın. Aynı robot **14,80 s**'de teslim ediyor ve 0,75 m koşusunun durduğu yer haritada etiketleniyor.
- **Yan sensörler neden süre–enerji Pareto'sunda öne çıkmıyor?** Toplu deneyde zamanlı engel kapalı; ek sensörün yalnız bedeli görünüyor. Maliyet ve kör açıyı da hedef sayan `pareto_codesign` sütununda ek sensörlü tasarımlar da sınırda.
- **Sensörler daha az güç çekseydi?** **5**'i seçin, **Koşulları değiştir** (ön + yan sensörlü Mecanum ile açılır) → **Gelişmiş enerji varsayımları** → sensör başına gücü 0,5 W yapıp çalıştırın: tek başına yetmiyor, batarya 17,65 s'de bitiyor. Taban gücü de 5 W yapınca teslim ediyor (18,30 s). Sonucun rapor varsayımı dışında olduğunu not edin.
- **100 / 120 mWh gerçek robot bataryası mı?** Koşuya ayrılan kullanılabilir simülasyon bütçesi. Sürüş verimleri, enerji katsayıları ve fiyatlar model varsayımları.
- **Fiyatlar nereden?** Karşılaştırma için seçilmiş yuvarlak varsayımlar: gövde 1100–1900 $, sensör 180 $, işlemci 120 $.

## Canlı demo açılmazsa

[Deney koşulları paneli](figures/sunum_kosullar.png) · [Mecanum yanal geçiş ekranı](figures/sunum_mecanum.png) · [Sol sensörün engeli algıladığı ekran](figures/sunum_sensor.png)

[Güncel 120 mWh Pareto görseli](figures/pareto_120mwh.png) · [Üç batarya bütçesinin PDF grafikleri](../results/batch_pareto.pdf) · [Proje raporu (PDF)](grup_04_proje_raporu.pdf) · [Proje raporu (Markdown)](proje_raporu.md)

Yedek ekran görüntüleri ilk modelden kalmadır; süre ve enerji değerleri güncel sonuçlardan farklıdır.
