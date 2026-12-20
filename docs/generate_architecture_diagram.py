"""
Yayın Kalitesinde (300 DPI) Sistem Mimarisi ve Kapalı-Çevrim Eş-Tasarım (Co-Design)
Blok Diyagramı Üreticisi.
Çıktılar:
  - assets/system_architecture.png
  - docs/system_architecture.png
"""

from pathlib import Path
import os
import tempfile

os.environ.setdefault("MPLCONFIGDIR", os.path.join(tempfile.gettempdir(), "mpl_codesign_arch"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch


def draw_box(
    ax: plt.Axes,
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    lines: list[str],
    header_color: str,
    fill_color: str = "#FFFFFF",
    border_color: str = "#CBD5E1",
    title_fontsize: float = 10.2,
    body_fontsize: float = 8.7,
) -> None:
    """Yuvarlatılmış köşeli, üst başlık şeritli modern mühendislik mimari bloğu çizer."""
    # Hafif gölge
    shadow = FancyBboxPatch(
        (x + 0.06, y - 0.07),
        w,
        h,
        boxstyle="round,pad=0.04,rounding_size=0.16",
        facecolor="#94A3B8",
        edgecolor="none",
        alpha=0.22,
        zorder=2,
    )
    ax.add_patch(shadow)

    # Ana kart gövdesi
    body = FancyBboxPatch(
        (x, y),
        w,
        h,
        boxstyle="round,pad=0.04,rounding_size=0.16",
        facecolor=fill_color,
        edgecolor=border_color,
        linewidth=1.5,
        zorder=3,
    )
    ax.add_patch(body)

    # Başlık şeridi
    hdr_h = min(0.62, h * 0.28)
    hdr = FancyBboxPatch(
        (x, y + h - hdr_h),
        w,
        hdr_h,
        boxstyle="round,pad=0.04,rounding_size=0.14",
        facecolor=header_color,
        edgecolor=header_color,
        linewidth=1.0,
        zorder=4,
    )
    ax.add_patch(hdr)

    ax.text(
        x + w / 2.0,
        y + h - hdr_h / 2.0,
        title,
        ha="center",
        va="center",
        fontsize=title_fontsize,
        fontweight="bold",
        color="white",
        zorder=5,
    )

    # İçerik satırları
    avail_h = h - hdr_h - 0.14
    n = max(1, len(lines))
    step = avail_h / n
    start_y = y + h - hdr_h - 0.12 - step * 0.42
    for idx, line in enumerate(lines):
        ax.text(
            x + 0.18,
            start_y - idx * step,
            line,
            ha="left",
            va="center",
            fontsize=body_fontsize,
            color="#1E293B",
            zorder=5,
        )


def draw_arrow(
    ax: plt.Axes,
    p1: tuple[float, float],
    p2: tuple[float, float],
    label: str = "",
    color: str = "#334155",
    rad: float = 0.0,
    label_offset: tuple[float, float] = (0.0, 0.0),
    lw: float = 1.8,
    ls: str = "-",
) -> None:
    """Etiketli yönlü bağlantı oku çizer."""
    arrow = FancyArrowPatch(
        p1,
        p2,
        connectionstyle=f"arc3,rad={rad}",
        arrowstyle="-|>,head_length=7,head_width=4.2",
        color=color,
        linewidth=lw,
        linestyle=ls,
        zorder=6,
    )
    ax.add_patch(arrow)
    if label:
        mx = 0.5 * (p1[0] + p2[0]) + label_offset[0]
        my = 0.5 * (p1[1] + p2[1]) + label_offset[1]
        ax.text(
            mx,
            my,
            label,
            ha="center",
            va="center",
            fontsize=8.1,
            fontweight="bold",
            color=color,
            bbox=dict(boxstyle="round,pad=0.18", fc="#F8FAFC", ec=color, lw=0.8, alpha=0.95),
            zorder=7,
        )


def generate_diagram() -> None:
    root = Path(__file__).resolve().parent.parent
    assets_dir = root / "assets"
    docs_dir = root / "docs"
    assets_dir.mkdir(parents=True, exist_ok=True)
    docs_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["Segoe UI", "DejaVu Sans", "Arial"],
    })

    fig, ax = plt.subplots(figsize=(15.0, 9.2), dpi=300)
    ax.set_xlim(0, 15.0)
    ax.set_ylim(0, 9.2)
    ax.axis("off")
    fig.patch.set_facecolor("#F8FAFC")

    # Ana Başlık
    ax.text(
        7.5,
        8.85,
        "SİSTEM MİMARİSİ VE KAPALI-ÇEVRİM EŞ-TASARIM (CO-DESIGN) ÇALIŞMA AKIŞI",
        ha="center",
        va="center",
        fontsize=14.5,
        fontweight="bold",
        color="#0F172A",
    )
    ax.text(
        7.5,
        8.50,
        "Konu 25: Robot Hareketliliği, Sensör Yerleşimi (FoV) ve Enerji Sistemlerinin Kuple Modellemesi",
        ha="center",
        va="center",
        fontsize=10.2,
        color="#475569",
    )

    # ÜST KATMAN: Eş-Tasarım Parametre Uzayı (src/config.py)
    draw_box(
        ax,
        x=0.45,
        y=6.85,
        w=14.1,
        h=1.35,
        title="1. EŞ-TASARIM PARAMETRE VE KONFİGÜRASYON KATMANI  (src/config.py)",
        lines=[
            "• Hareketlilik Seçimi (3):  Diferansiyel Sürüş (R_min=0, η=%82)   |   Ackermann Bisiklet (R_min=0.95m, η=%88)   |   Mecanum Holonomik (vy≠0, η=%62)",
            "• Sensör & Hesaplama (3):  MINIMAL (Ön 90° FoV, 12 W, $380)   |   BALANCED (Ön 180° + Arka 75°, 28 W, $1,200)   |   FULL_360 (360° LiDAR+GPU, 65 W, $2,950)",
            "• Görev & Bütçe Kısıtları:  Faydalı Yük = {0, 20, 50 kg}   |   Hızlı Şarj Görev Bataryası E_bat = 3.20 Wh   |   Fizik Zaman Adımı Δt = 0.05 s (20 Hz)",
        ],
        header_color="#1E3A8A",
        fill_color="#EFF6FF",
        border_color="#93C5FD",
        title_fontsize=10.4,
        body_fontsize=8.6,
    )

    # ORTA ÇERÇEVE: Kapalı-Çevrim Fizik ve Otonom Ajan Çekirdeği (src/robot.py)
    core_frame = FancyBboxPatch(
        (0.45, 2.35),
        14.1,
        4.05,
        boxstyle="round,pad=0.05,rounding_size=0.20",
        facecolor="#F1F5F9",
        edgecolor="#64748B",
        linewidth=1.6,
        linestyle="--",
        zorder=1,
    )
    ax.add_patch(core_frame)
    ax.text(
        7.5,
        6.22,
        "2. KAPALI-ÇEVRİM OTONOM ROBOT VE FİZİK ÇEKİRDEĞİ  (src/robot.py — 20 Hz Deterministik Döngü)",
        ha="center",
        va="center",
        fontsize=10.0,
        fontweight="bold",
        color="#334155",
        zorder=5,
    )

    # Orta Katmandaki 4 Alt Sistem Bloğu
    # Blok A: Endüstriyel Tesis Ortamı
    draw_box(
        ax,
        x=0.65,
        y=3.85,
        w=2.95,
        h=2.15,
        title="Endüstriyel Tesis Ortamı\n(src/environment.py)",
        lines=[
            "• 4 Tesis Haritası (24m × 16m)",
            "• Raflar ve Yanal Park Cepleri",
            "• Dinamik İşçiler & Paletler",
            "• AABB + Dairesel Çarpışma",
            "• Çok-İstasyonlu Görev Akışı",
        ],
        header_color="#0F766E",
        fill_color="#FFFFFF",
        border_color="#5EEAD4",
        title_fontsize=9.3,
        body_fontsize=8.2,
    )

    # Blok B: 2B Işın İzleme & FoV Algılama
    draw_box(
        ax,
        x=4.35,
        y=3.85,
        w=2.95,
        h=2.15,
        title="2B Raycast & Kör Nokta\n(src/sensors.py)",
        lines=[
            "• Vektörel Ray-AABB / Circle",
            "• Gerçek Duvar Oklüzyonu",
            "• Kısa Süreli Engel Belleği",
            "• FoV Dışı Kör Nokta Tespiti",
            "• Saha Kapsama Oranı (%)",
        ],
        header_color="#0284C7",
        fill_color="#FFFFFF",
        border_color="#7DD3FC",
        title_fontsize=9.3,
        body_fontsize=8.2,
    )

    # Blok C: Hareketlilik-Duyarlı Planlayıcı
    draw_box(
        ax,
        x=8.05,
        y=3.85,
        w=3.00,
        h=2.15,
        title="Hareketlilik-Duyarlı Planlama\n(src/planner.py)",
        lines=[
            "• Şişirilmiş Izgara 8-Yön A*",
            "• Yalnız Algılanan Engeller!",
            "• CPA Öngörülü Yol Verme",
            "• Ackermann İleri-Geri K-Dönüş",
            "• Mecanum Strafe & Diff Pivot",
        ],
        header_color="#6D28D9",
        fill_color="#FFFFFF",
        border_color="#C4B5FD",
        title_fontsize=9.3,
        body_fontsize=8.2,
    )

    # Blok D: Kinematik Motoru
    draw_box(
        ax,
        x=11.80,
        y=3.85,
        w=2.55,
        h=2.15,
        title="Kinematik Fizik\n(src/kinematics.py)",
        lines=[
            "• RK2 Poz Entegrasyonu",
            "• İvme & Direksiyon Hızı",
            "• Kuple Tekerlek Doyumu",
            "• R_min = L/tan(δ_max)",
            "• Durum: (x, y, θ, vx, vy, ω)",
        ],
        header_color="#4338CA",
        fill_color="#FFFFFF",
        border_color="#A5B4FC",
        title_fontsize=9.3,
        body_fontsize=8.2,
    )

    # Orta-Alt Şerit: Elektromekanik Enerji ve Batarya Sistemi
    draw_box(
        ax,
        x=3.55,
        y=2.82,
        w=8.35,
        h=0.80,
        title="ELEKTROMEKANİK GÜÇ, EYLEYİCİ TORKU VE BATARYA SİSTEMİ  (src/energy_model.py)",
        lines=[
            "P_toplam = P_çekiş(M_top, v, a, μ_r, η) + P_dönüş(ω, α) + P_sensör + P_GPU   |   SoC (%), Enerji (Wh), Tepe Tork (Nm)",
        ],
        header_color="#B45309",
        fill_color="#FFFBEB",
        border_color="#FCD34D",
        title_fontsize=9.0,
        body_fontsize=8.2,
    )

    # ALT KATMAN: İki Çıktı Kanalı (Etkileşimli Simülasyon vs Otomatik Pareto Paketi)
    draw_box(
        ax,
        x=0.45,
        y=0.32,
        w=6.80,
        h=1.65,
        title="3A. ETKİLEŞİMLİ CANLI SİMÜLASYON  (main.py & simulation/)",
        lines=[
            "• 60 FPS Pygame Endüstriyel Arayüz (src/visualizer.py)",
            "• Canlı Yarı-Saydam FoV Poligonu & Kör Nokta Tehlike Halkası",
            "• Gerçek Tekerlek/Direksiyon Açısı & 45° Mecanum Makara Çizimi",
            "• Klavye ile Anlık Eş-Tasarım Değişimi: [1/2/3], [S], [P], [L], [F]",
        ],
        header_color="#059669",
        fill_color="#ECFDF5",
        border_color="#6EE7B7",
        title_fontsize=9.8,
        body_fontsize=8.5,
    )

    draw_box(
        ax,
        x=7.75,
        y=0.32,
        w=6.80,
        h=1.65,
        title="3B. ÇOK AMAÇLI PARETO OPTİMİZASYONU  (run_experiments.py)",
        lines=[
            "• 9 Konfigürasyon × 4 Senaryo × 5 Tohum = 180 Başlıksız Fizik Koşusu",
            "• Çok Boyutlu Pareto Baskınlık Hesabı (src/metrics.py)",
            "• Nicel Veri Kaydı: codesign_results.csv & pareto_front.csv",
            "• 4 Adet 300 DPI Yayın Grafiği (results/plots/*.png)",
        ],
        header_color="#BE123C",
        fill_color="#FFF1F2",
        border_color="#FDA4AF",
        title_fontsize=9.8,
        body_fontsize=8.5,
    )

    # Bağlantı Okları
    # Üstten orta çekirdeğe
    draw_arrow(ax, (7.5, 6.82), (7.5, 6.40), label="Tasarım Vektörü (d)", color="#1E3A8A", label_offset=(1.15, 0.0))

    # Yatay kapalı çevrim akışı: Ortam -> Sensör -> Planlayıcı -> Kinematik
    draw_arrow(ax, (3.64, 4.90), (4.31, 4.90), label="Engel/Duvar", color="#0F766E", label_offset=(0.0, 0.36))
    draw_arrow(ax, (7.34, 4.90), (8.01, 4.90), label="Algılanan FoV", color="#0284C7", label_offset=(0.0, 0.36))
    draw_arrow(ax, (11.09, 4.90), (11.76, 4.90), label="(vx,vy,ω,δ)", color="#6D28D9", label_offset=(0.0, 0.36))

    # Kinematik -> Enerji Modeli
    draw_arrow(ax, (12.80, 3.82), (11.95, 3.22), label="Hız & İvme", color="#B45309", rad=-0.16, label_offset=(0.62, -0.05))
    # Sensör -> Enerji Modeli (Aviyonik güç)
    draw_arrow(ax, (5.82, 3.82), (5.82, 3.65), label="", color="#B45309")

    # Kinematikten Ortama Geri Besleme (Alt kanaldan temiz düz geri besleme hattı!)
    ax.plot([13.85, 13.85, 1.95], [3.82, 2.54, 2.54], color="#334155", linewidth=1.8, zorder=6)
    draw_arrow(ax, (1.95, 2.54), (1.95, 3.82), label="", color="#334155")
    ax.text(
        7.75,
        2.54,
        "Kapalı-Çevrim Geri Besleme: Güncel Robot Pozu (x, y, θ), Çarpışma ve İstasyon Varış Kontrolü",
        ha="center",
        va="center",
        fontsize=8.1,
        fontweight="bold",
        color="#334155",
        bbox=dict(boxstyle="round,pad=0.18", fc="#F8FAFC", ec="#334155", lw=0.8, alpha=0.96),
        zorder=7,
    )

    # Çekirdekten Alt Çıktı Kanallarına
    draw_arrow(ax, (3.85, 2.33), (3.85, 2.00), label="Canlı Telemetri", color="#059669", label_offset=(-1.05, 0.0))
    draw_arrow(ax, (11.15, 2.33), (11.15, 2.00), label="Bölüm Metrikleri", color="#BE123C", label_offset=(1.10, 0.0))

    fig.tight_layout(pad=0.3)
    out_assets = assets_dir / "system_architecture.png"
    out_docs = docs_dir / "system_architecture.png"
    fig.savefig(out_assets, dpi=300)
    fig.savefig(out_docs, dpi=300)
    plt.close(fig)
    print(f"[OK] Mimari diyagram üretildi: {out_assets} ve {out_docs}")


if __name__ == "__main__":
    generate_diagram()
