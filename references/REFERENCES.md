# Araştırma Kaynakları ve Akademik Referanslar (`references/`)

Bu doküman, **Konu 25: Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı** projesinin teorik altyapısını oluşturan temel akademik kaynakları, her bir kaynağın projede hangi alt sistemin modellenmesinde kullanıldığını ve BibTeX atıf kayıtlarını içerir.

---

## 1. Temel Literatür Özeti ve Projeye Katkısı

1. **Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D. (2011).** *Introduction to Autonomous Mobile Robots* (2nd ed.). MIT Press.
   - **Projedeki Kullanımı:** Diferansiyel sürüş (*unicycle*) kinematiği, Ackermann yönlendirmeli araçların dönme merkezi (ICR) ve minimum dönüş yarıçapı ($R_{\min} = L / \tan\delta_{\max}$) kısıtları ile mesafe sensörlerinin ışın tabanlı (*beam-based*) algılama prensipleri bu referanstan uyarlanmıştır (`src/kinematics.py`, `src/sensors.py`).

2. **Lynch, K. M., & Park, F. C. (2017).** *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press.
   - **Projedeki Kullanımı:** Holonomik olmayan Pfaffian hız kısıtları ($A(q)\dot{q} = 0$), 45° açılı çevre makaralı Mecanum tekerleklerin ileri/ters kinematik Jakobiyen matrisi ve konfigürasyon uzayında engel şişirme (*C-space obstacle inflation*) temelli hareket planlama yöntemleri bu eserden alınmıştır (`src/kinematics.py`, `src/planner.py`).

3. **Censi, A. (2017).** "A Class of Co-Design Problems with Cyclic Constraints and Their Solution." *IEEE Robotics and Automation Letters (RA-L)*, 2(1), 96–103.
   - **Projedeki Kullanımı:** Projenin merkezindeki **döngüsel eş-tasarım kuplajı** (daha gelişmiş sensör ve çevik eyleyicinin ek kütle ve sürekli Watt çekişi yaratarak batarya bütçesini tüketmesi; buna karşılık kısıtlı sensör/hareketliliğin görev başarısını düşürmesi) Censi'nin kaynak-fonksiyon eş-tasarım formalizmine dayandırılmıştır (`src/energy_model.py`, `src/metrics.py`).

4. **Deb, K. (2001).** *Multi-Objective Optimization Using Evolutionary Algorithms*. John Wiley & Sons.
   - **Projedeki Kullanımı:** Birbiriyle çelişen amaç fonksiyonlarının (enerji tüketimi [Wh], etkin görev tamamlama süresi [s], kör nokta güvenlik ihlalleri, maliyet [$] ve görev başarısızlık oranı [%]) keyfi ağırlıklarla tek skora indirgenmesi yerine **Pareto Baskınlık (Pareto Dominance)** kriteriyle baskılanmayan sınırın çıkarılması bu çalışmaya dayanmaktadır (`src/metrics.py`, `run_experiments.py`).

5. **Coulter, R. C. (1992).** *Implementation of the Pure Pursuit Path Tracking Algorithm*. Carnegie Mellon University, Robotics Institute (CMU-RI-TR-92-01).
   - **Projedeki Kullanımı:** Ackermann yönlendirmeli platformun geometrik eğrilik takibi ($\delta = \arctan(2 L y_{\text{local}} / L_d^2)$) bu teknik rapordaki *Pure Pursuit* formülasyonu üzerine inşa edilmiş ve dar koridorlar için geri K-dönüşü durum makinesiyle genişletilmiştir (`src/planner.py`).

6. **Mei, Y., Lu, Y. H., Hu, Y. C., & Lee, C. S. G. (2004).** "Deployment of Mobile Robots with Energy and Timing Constraints." *IEEE Transactions on Robotics*, 22(3), 507–522.
   - **Projedeki Kullanımı:** Mobil robotlarda toplam gücün doğrusal/açısal hareket gücü, motor sürücü bekleme kayıpları ve yerleşik sensör/işlemci (*avionics*) sabit güç bileşenlerine ayrıştırılması ($P_{\text{toplam}} = P_{\text{hareket}} + P_{\text{sensör}} + P_{\text{hesaplama}}$) bu makaledeki elektromekanik güç modelini izlemektedir (`src/energy_model.py`).

---

## 2. BibTeX Kayıtları

```bibtex
@book{siegwart2011introduction,
  title     = {Introduction to Autonomous Mobile Robots},
  author    = {Siegwart, Roland and Nourbakhsh, Illah R. and Scaramuzza, Davide},
  edition   = {2nd},
  year      = {2011},
  publisher = {MIT Press}
}

@book{lynch2017modern,
  title     = {Modern Robotics: Mechanics, Planning, and Control},
  author    = {Lynch, Kevin M. and Park, Frank C.},
  year      = {2017},
  publisher = {Cambridge University Press}
}

@article{censi2017codesign,
  title   = {A Class of Co-Design Problems with Cyclic Constraints and Their Solution},
  author  = {Censi, Andrea},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {2},
  number  = {1},
  pages   = {96--103},
  year    = {2017}
}

@book{deb2001multi,
  title     = {Multi-Objective Optimization Using Evolutionary Algorithms},
  author    = {Deb, Kalyanmoy},
  year      = {2001},
  publisher = {John Wiley \& Sons}
}

@techreport{coulter1992purepursuit,
  title       = {Implementation of the Pure Pursuit Path Tracking Algorithm},
  author      = {Coulter, R. Craig},
  institution = {Robotics Institute, Carnegie Mellon University},
  number      = {CMU-RI-TR-92-01},
  year        = {1992}
}

@article{mei2006energy,
  title   = {Deployment of Mobile Robots with Energy and Timing Constraints},
  author  = {Mei, Yongguo and Lu, Yung-Hsiang and Hu, Y. Charlie and Lee, C. S. George},
  journal = {IEEE Transactions on Robotics},
  volume  = {22},
  number  = {3},
  pages   = {507--522},
  year    = {2006}
}
```
