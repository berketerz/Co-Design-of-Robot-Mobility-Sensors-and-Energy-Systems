# Kaynaklar ve projede kullanıldıkları yer

Bu listenin numaraları [proje raporunun](../docs/proje_raporu.md#kaynakça) kaynakçasıyla eşleşir. Her kaynak için dayanak olduğu model, ilgili kod veya rapor bölümü belirtilir.

## Kullanılan kaynaklar

1. **Robot Tasarımı ve Uygulamaları 2026–2027 Grup Proje Kayıt Formu.** Proje Kataloğu konu 25 ve GitHub Rehberi.
   - Proje kapsamı, teslim düzeni ve depo klasörleri.

2. **Lynch, K. M. ve Park, F. C. (2017).** *Modern Robotics: Mechanics, Planning, and Control.* Cambridge University Press. [Bölüm 13, Wheeled Mobile Robots](https://modernrobotics.northwestern.edu/chapters/chapter13/).
   - Diferansiyel sürüşün tekerlek hızı dönüşümü ve X düzenindeki Mecanum tekerleklerin ileri/ters kinematiği.
   - Kod: `src/robot.py` (`DifferentialDrive`, `MecanumDrive`).

3. **Snider, J. M. (2009).** *Automatic Steering Methods for Autonomous Automobile Path Tracking.* Carnegie Mellon University, CMU-RI-TR-09-08. [Bölüm 3.1, Kinematic Bicycle Model](https://publications.ri.cmu.edu/storage/publications/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf#page=25).
   - Ackermann sürüşü için arka aksa bağlı kinematik bisiklet modeli ve minimum dönüş yarıçapı R = L / tan δ.
   - Kod: `src/robot.py` (`AckermannDrive`).

4. **Thrun, S., Burgard, W. ve Fox, D. (2005).** *Probabilistic Robotics.* MIT Press. [Bölüm 6.3, Beam Models of Range Finders](https://mitpress.mit.edu/9780262201629/probabilistic-robotics/).
   - Sensör görüşünün ışın tabanlı modeli: her ışın en yakın duvar, engel veya sınırda kesilir.
   - Kod: `src/sensors.py`.

5. **MathWorks.** [*Rolling Resistance*](https://www.mathworks.com/help/sdl/ref/rollingresistance.html), sabit katsayı yaklaşımı.
   - Model bağıntısı F = Crr · m · g. Crr = 0,035 proje için seçilen deney varsayımıdır.
   - Kod: `src/energy.py` (`ROLLING_FORCE_PER_KG`).

6. **Oriental Motor.** [*Motor Sizing Calculations*](https://www.orientalmotor.com/technology/motor-sizing-calculations.html).
   - Motor seçimi için yük torku, ivme torku ve hız. Simülasyonda bunlardan hareketle tepe tork tahmini yapılır (`EnergyBudget.peak_torque_nm`, raporun 4. bölümü).

7. **Deb, K., Pratap, A., Agarwal, S. ve Meyarivan, T. (2002).** A Fast and Elitist Multiobjective Genetic Algorithm: NSGA-II. *IEEE Transactions on Evolutionary Computation*, 6(2), 182–197. [DOI](https://doi.org/10.1109/4235.996017).
   - Pareto baskınlığı için teorik kaynak. Proje, test edilen sonlu kombinasyonları tarayıp başarılı koşuları ikili olarak karşılaştırır.
   - Kod: `simulation/experiments.py`, `simulation/pareto_plot.py`.

8. **Censi, A. (2017).** A Class of Co-Design Problems With Cyclic Constraints and Their Solution. *IEEE Robotics and Automation Letters*, 2(1), 96–103. [DOI](https://doi.org/10.1109/LRA.2016.2535127).
   - Ortak tasarım çerçevesi. Hareket kabiliyeti, algılama ve enerji bütçesi arasındaki bağımlılıkların birlikte değerlendirilmesine dayanak sağlar (raporun 1. bölümü).

9. **Kaveti, P., Giamou, M., Singh, H. ve Rosen, D. M. (2024).** OASIS: Optimal Arrangements for Sensing in SLAM. *IEEE International Conference on Robotics and Automation (ICRA)*, 13818–13824. [DOI](https://doi.org/10.1109/ICRA57147.2024.10611644).
   - Ayrık sensör yerleşimi adaylarını görev performansıyla değerlendirmeye yönelik bir araştırma örneği. OASIS, SLAM doğruluğunu ele alır. Projenin kendi ölçütleri nominal kör açı ve engeli ilk algılama süresidir (raporun 3. bölümü).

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
  year    = {2017},
  doi     = {10.1109/LRA.2016.2535127}
}

@inproceedings{kaveti2024oasis,
  author    = {Kaveti, Pushyami and Giamou, Matthew and Singh, Hanumant and Rosen, David M.},
  title     = {{OASIS}: Optimal Arrangements for Sensing in {SLAM}},
  booktitle = {IEEE International Conference on Robotics and Automation (ICRA)},
  pages     = {13818--13824},
  year      = {2024},
  doi       = {10.1109/ICRA57147.2024.10611644}
}
```
