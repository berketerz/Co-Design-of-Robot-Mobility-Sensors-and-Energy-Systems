# Kaynaklar ve projede kullanıldıkları yer

Bu liste [proje raporunun](../docs/proje_raporu.md) kaynakçasıyla aynıdır. Her kaynağın altında modelin hangi kısmına dayanak olduğu ve ilgili kod dosyası yazılıdır.

## Kullanılan kaynaklar

1. **Robot Tasarımı ve Uygulamaları 2026–2027 Grup Proje Kayıt Formu.** Proje Kataloğu konu 25 ve GitHub Rehberi.
   - Proje kapsamı, teslim düzeni ve depo klasörleri.

2. **Lynch, K. M. ve Park, F. C. (2017).** *Modern Robotics: Mechanics, Planning, and Control.* Cambridge University Press, Bölüm 13: Wheeled Mobile Robots.
   - Diferansiyel sürüşün tekerlek hızı dönüşümü ve X düzenindeki Mecanum tekerleklerin ileri/ters kinematiği.
   - Kod: `src/robot.py` (`DifferentialDrive`, `MecanumDrive`).

3. **Snider, J. M. (2009).** *Automatic Steering Methods for Autonomous Automobile Path Tracking.* Carnegie Mellon University, CMU-RI-TR-09-08, Bölüm 3.1.
   - Ackermann sürüşü için arka aksa bağlı kinematik bisiklet modeli ve minimum dönüş yarıçapı R = L / tan δ.
   - Kod: `src/robot.py` (`AckermannDrive`).

4. **Thrun, S., Burgard, W. ve Fox, D. (2005).** *Probabilistic Robotics.* MIT Press, Bölüm 6.3: Beam Models of Range Finders.
   - Sensör görüşünün ışın tabanlı modeli: her ışın en yakın duvar, engel veya sınırda kesilir.
   - Kod: `src/sensors.py`.

5. **MathWorks.** *Rolling Resistance* (sabit katsayı parametrelemesi).
   - Yuvarlanma direnci F = Crr · m · g; projede Crr = 0,035.
   - Kod: `src/energy.py` (`ROLLING_FORCE_PER_KG`).

6. **Oriental Motor.** *Motor Sizing Calculations.*
   - `src/energy.py` içindeki tepe tork hesabı: yuvarlanma ve hızlanma kuvveti, tekerlek yarıçapı, verim ve tahrik motoru sayısı (`EnergyBudget.peak_torque_nm`, raporun 4. bölümü).

7. **Deb, K., Pratap, A., Agarwal, S. ve Meyarivan, T. (2002).** A Fast and Elitist Multiobjective Genetic Algorithm: NSGA-II. *IEEE Transactions on Evolutionary Computation*, 6(2), 182–197. doi:10.1109/4235.996017
   - Pareto baskınlık tanımı: süre ve enerjide hiçbir koşu tarafından geçilmeyen teslimatlar.
   - Kod: `simulation/experiments.py`, `simulation/pareto_plot.py`.

## İleri okuma

Aşağıdaki kaynak raporda atıf almadı. Konunun "ortak tasarım" çerçevesini anlatırken arka plan olarak önerilir.

- **Censi, A. (2017).** A Class of Co-Design Problems With Cyclic Constraints and Their Solution. *IEEE Robotics and Automation Letters*, 2(1), 96–103.
  - Alt sistemlerin birbirini kısıtlaması: daha fazla sensör daha fazla güç ister, bu da batarya bütçesini daraltır.

## BibTeX

```bibtex
@book{lynch2017modern,
  author    = {Lynch, Kevin M. and Park, Frank C.},
  title     = {Modern Robotics: Mechanics, Planning, and Control},
  publisher = {Cambridge University Press},
  year      = {2017}
}

@techreport{snider2009automatic,
  author      = {Snider, Jarrod M.},
  title       = {Automatic Steering Methods for Autonomous Automobile Path Tracking},
  institution = {Carnegie Mellon University, Robotics Institute},
  number      = {CMU-RI-TR-09-08},
  year        = {2009}
}

@book{thrun2005probabilistic,
  author    = {Thrun, Sebastian and Burgard, Wolfram and Fox, Dieter},
  title     = {Probabilistic Robotics},
  publisher = {MIT Press},
  year      = {2005}
}

@article{deb2002nsga2,
  author  = {Deb, Kalyanmoy and Pratap, Amrit and Agarwal, Sameer and Meyarivan, T.},
  title   = {A Fast and Elitist Multiobjective Genetic Algorithm: {NSGA-II}},
  journal = {IEEE Transactions on Evolutionary Computation},
  volume  = {6},
  number  = {2},
  pages   = {182--197},
  year    = {2002},
  doi     = {10.1109/4235.996017}
}

@article{censi2017codesign,
  author  = {Censi, Andrea},
  title   = {A Class of Co-Design Problems With Cyclic Constraints and Their Solution},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {2},
  number  = {1},
  pages   = {96--103},
  year    = {2017}
}
```
