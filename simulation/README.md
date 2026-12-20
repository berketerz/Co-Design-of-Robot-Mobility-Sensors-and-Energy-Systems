# Etkileşimli Eş-Tasarım Simülasyonu (`simulation/`)

Bu dizin, endüstriyel mobil robot eş-tasarım simülasyonunun gerçek zamanlı (60 FPS) Pygame başlatıcısını içerir.

## Çalıştırma

```bash
# Etkileşimli 60 FPS arayüzü başlatmak için (kök dizinden):
python simulation/run_simulation.py
# veya eşdeğer olarak:
python main.py
```

## Canlı Demonstrasyon Kontrolleri

- **`1` / `2` / `3`**: Hareketlilik mimarisini anlık değiştir (`DIFF_DRIVE` / `ACKERMANN` / `MECANUM`)
- **`S`**: Sensör paketini ve FoV konisini değiştir (`MINIMAL` 90° / `BALANCED` 180°+Arka / `FULL_360` 360°)
- **`P`**: Taşınan faydalı yükü değiştir (`0 kg` / `20 kg` / `50 kg`)
- **`L`**: Endüstriyel tesis yerleşimini değiştir (*Geniş Depo, Dar Koridorlar, Sıkışık Yükleme Alanı, Dinamik Kalabalık Tesis*)
- **`F`**: 2B ışın izlemeli (raycasting) FoV katmanını aç/kapat
- **`R`**: Bölümü sıfırla | **`SPACE`**: Duraklat / Devam et | **`ESC` / `Q`**: Çıkış
