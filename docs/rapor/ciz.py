"""docs/rapor.md'nin çizimleri. Çalıştırmak için: python3 docs/rapor/ciz.py (matplotlib ister)."""

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle

HERE = Path(__file__).parent
DATA = json.loads((HERE / "veriler.json").read_text())

INK, SOFT, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BLUE, ORANGE = "#257de0", "#f47230"
BLUE_BG, ORANGE_BG, GRAY_BG = "#e6f0fc", "#fdeade", "#f4f4f4"

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10, "text.color": INK,
    "axes.edgecolor": AXIS, "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
})


def save(fig, name):
    fig.savefig(HERE / f"{name}.png", dpi=170, facecolor="white", bbox_inches="tight",
                pad_inches=0.15)
    plt.close(fig)


def canvas(width, height):
    fig, ax = plt.subplots(figsize=(width, height))
    ax.set(xlim=(0, width), ylim=(0, height))
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, title, text="", face="white", edge=AXIS):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.08",
                                facecolor=face, edgecolor=edge, linewidth=1.3))
    if not text:
        ax.text(x + w / 2, y + h / 2, title, ha="center", va="center", weight="bold")
        return
    lines = text.count("\n") + 1
    middle = y + h / 2
    ax.text(x + w / 2, middle + 0.10 * lines, title, ha="center", va="center", weight="bold")
    ax.text(x + w / 2, middle - 0.14, text, ha="center", va="center", fontsize=8.5,
            color=SOFT, linespacing=1.35)


def area(ax, x, y, w, h, title, face=GRAY_BG):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.12",
                                facecolor=face, edgecolor="none"))
    ax.text(x + 0.18, y + h - 0.24, title, va="center", fontsize=9.5, weight="bold", color=SOFT)


def arrow(ax, start, end, text="", offset=(0, 0), style="-|>", ha="center"):
    ax.annotate("", end, start, arrowprops=dict(arrowstyle=style, color=SOFT, linewidth=1.3,
                                                shrinkA=2, shrinkB=2, mutation_scale=12))
    if text:
        ax.text((start[0] + end[0]) / 2 + offset[0], (start[1] + end[1]) / 2 + offset[1], text,
                ha=ha, va="center", fontsize=8.5, color=SOFT, linespacing=1.3)


def architecture():
    fig, ax = canvas(9.4, 6.0)
    box(ax, 2.7, 5.05, 4.0, 0.8, "MCU uygulaması (app.hpp)", "App<Board>: init() ve step()",
        BLUE_BG, BLUE)
    box(ax, 2.7, 3.85, 4.0, 0.75, "halzebo::Hal (hal.hpp)", "PWM, pin, enkoder, saat, seri port",
        BLUE_BG, BLUE)
    arrow(ax, (4.7, 5.05), (4.7, 4.6), "board_.hal", (0.15, 0), ha="left")
    area(ax, 0.1, 0.1, 4.45, 3.2, "Simülasyon")
    area(ax, 4.85, 0.1, 4.45, 3.2, "Gerçek kart")
    arrow(ax, (3.7, 3.85), (3.2, 2.8))
    arrow(ax, (5.7, 3.85), (8.0, 2.8))
    box(ax, 0.35, 2.05, 3.95, 0.75, "GazeboHal", "çağrıyı eklentiye iletir")
    box(ax, 0.35, 1.15, 3.95, 0.75, "halzebo-system eklentisi", "motor, enkoder ve pin modelleri")
    box(ax, 0.35, 0.25, 3.95, 0.75, "Gazebo", "fizik, eklemler, temas", ORANGE_BG, ORANGE)
    box(ax, 5.1, 2.05, 3.95, 0.75, "Esp32Hal", "çağrıyı ESP32-S3 donanımına çevirir")
    box(ax, 5.1, 1.15, 3.95, 0.75, "ESP-IDF sürücüleri", "LEDC, PCNT, GPIO, USB, FreeRTOS")
    box(ax, 5.1, 0.25, 3.95, 0.75, "Donanım", "motor sürücüsü, enkoder, LED", ORANGE_BG, ORANGE)
    for x in (2.32, 7.07):
        arrow(ax, (x, 2.05), (x, 1.9), style="-")
        arrow(ax, (x, 1.15), (x, 1.0), style="-")
    save(fig, "mimari")


def timing():
    fig, ax = plt.subplots(figsize=(9.4, 3.3))
    ax.grid(False)
    rows = {"Sensörleri oku": 3, "MCU step()": 2, "Motor modeli, tork": 1, "Fizik adımı": 0}
    for ms in range(21):
        for name, color in (("Motor modeli, tork", ORANGE), ("Fizik adımı", AXIS)):
            ax.add_patch(Rectangle((ms + 0.12, rows[name] - 0.28), 0.76, 0.56, color=color))
        if ms % 10 == 0:
            for name in ("Sensörleri oku", "MCU step()"):
                ax.add_patch(Rectangle((ms + 0.12, rows[name] - 0.28), 0.76, 0.56, color=BLUE))
    ax.annotate("", (10.5, 2.45), (0.5, 2.45),
                arrowprops=dict(arrowstyle="<->", color=SOFT, linewidth=1.2))
    ax.text(5.5, 2.62, "period_us = 10 000 (10 ms)", ha="center", color=SOFT, fontsize=9)
    ax.set(xlim=(0, 21), ylim=(-0.6, 3.6), yticks=list(rows.values()),
           xticks=[x + 0.5 for x in range(0, 21, 5)], xlabel="simülasyon zamanı (ms)")
    ax.set_yticklabels(rows.keys(), color=INK)
    ax.set_xticklabels(range(0, 21, 5))
    ax.tick_params(length=0)
    ax.spines["left"].set_visible(False)
    save(fig, "zamanlama")


def system():
    fig, ax = canvas(10.2, 5.0)
    area(ax, 0.1, 1.75, 3.5, 3.1, "MCU tarafı")
    area(ax, 5.1, 0.1, 5.0, 4.75, "Robotun bilgisayarı (ROS 2)")
    box(ax, 0.35, 3.35, 3.0, 0.95, "tamr_firmware", "PI hız denetimi, ivme sınırı,\nacil durdurma",
        BLUE_BG, BLUE)
    box(ax, 0.35, 2.0, 3.0, 0.95, "Halzebo + Gazebo", "ya da Esp32Hal + ESP32-S3",
        ORANGE_BG, ORANGE)
    arrow(ax, (1.85, 3.35), (1.85, 2.95), "HAL", (0.12, 0), "<|-|>", "left")
    box(ax, 5.35, 3.35, 1.95, 0.95, "base_driver", "seri port\nsürücüsü")
    box(ax, 7.95, 3.35, 1.95, 0.95, "odometry", "tekerlek ve\njiroskop")
    box(ax, 7.95, 1.75, 1.95, 0.95, "SLAM / AMCL", "harita, konum")
    box(ax, 5.35, 1.75, 1.95, 0.95, "Nav2", "yol planlama\nve izleme")
    box(ax, 0.35, 0.35, 3.0, 0.95, "Lidar ve kamera", "Gazebo'da ros_gz_bridge,\nrobotta kendi sürücüsü")
    arrow(ax, (3.35, 3.82), (5.35, 3.82), "seri port\n(tamr_protocol)", (0.02, 0.36), "<|-|>")
    arrow(ax, (7.3, 3.82), (7.95, 3.82))
    arrow(ax, (8.92, 3.35), (8.92, 2.7), "odom, tf", (0.1, 0), ha="left")
    arrow(ax, (7.95, 2.22), (7.3, 2.22))
    arrow(ax, (6.32, 2.7), (6.32, 3.35), "cmd_vel", (0.1, 0), ha="left")
    ax.plot([3.35, 8.92], [0.82, 0.82], color=SOFT, linewidth=1.3)
    arrow(ax, (8.92, 0.76), (8.92, 1.75))
    ax.text(6.3, 0.98, "scan", ha="center", fontsize=8.5, color=SOFT)
    save(fig, "tamr")


def bugs():
    rows = sorted(DATA["hatalar"], key=lambda r: (r["sahte_hal"], not r["simulasyon"]))
    fig, ax = plt.subplots(figsize=(8.2, 5.2))
    ax.grid(False)
    columns = (("simulasyon", "Halzebo\n(Gazebo)", BLUE), ("sahte_hal", "Sahte HAL\n(birim testi)", ORANGE))
    for i, row in enumerate(rows):
        y = len(rows) - 1 - i
        ax.axhline(y - 0.5, color=GRID, linewidth=0.8)
        ax.text(-0.75, y, row["hata"], ha="right", va="center", fontsize=9.5)
        for x, (key, _, color) in enumerate(columns):
            if row[key]:
                ax.scatter(x, y, s=130, color=color)
                ax.text(x + 0.17, y, "yakaladı", va="center", fontsize=8.5, color=SOFT)
            else:
                ax.scatter(x, y, s=110, facecolor="white", edgecolor=AXIS, linewidth=1.4)
                ax.text(x + 0.17, y, "kaçırdı", va="center", fontsize=8.5, color=SOFT)
    for x, (key, title, _) in enumerate(columns):
        total = sum(row[key] for row in rows)
        ax.text(x + 0.15, len(rows) - 0.15, f"{title}\n{total} / {len(rows)}", ha="center",
                va="bottom", weight="bold", linespacing=1.35)
    ax.set(xlim=(-0.7, 1.75), ylim=(-0.6, len(rows) + 1.0))
    ax.axis("off")
    save(fig, "hatalar")


def motor():
    fig, axes = plt.subplots(1, 2, figsize=(9.4, 3.5), sharey=True)
    t = [i / 100 for i in range(500)]
    for ax, mass in zip(axes, ("6", "40")):
        ax.plot(t, DATA["hiz_10ms"][f"diffdrive_{mass}kg"], color=ORANGE, linewidth=2,
                label="Hazır DiffDrive eklentisi (varsayılan ayar)")
        ax.plot(t, DATA["hiz_10ms"][f"halzebo_{mass}kg"], color=BLUE, linewidth=2,
                label="Halzebo: MCU kodu + motor modeli")
        ax.set_title(f"Gövde {mass} kg", loc="left", fontsize=10.5, weight="bold")
        ax.set(xlabel="komuttan sonra geçen süre (s)", xlim=(0, 5), ylim=(-0.3, 1.15))
        ax.tick_params(length=0)
    axes[1].text(4.25, -0.2, "geri kaçıyor", ha="center", va="center", fontsize=9, color=SOFT,
                 bbox=dict(facecolor="white", edgecolor="none", pad=2))
    axes[0].set_ylabel("robotun hızı (m/s)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=2, frameon=False,
               bbox_to_anchor=(0.5, 1.07))
    fig.tight_layout()
    save(fig, "motor")


def arm():
    fig, axes = plt.subplots(1, 3, figsize=(9.4, 3.1), sharey=True)
    t = [i / 100 - 0.2 for i in range(170)]
    notes = {"1.0": "Yumuşak varış", "5.0": "%11 aşma", "40.0": "Durmadan titreme"}
    for ax, (gain, note) in zip(axes, notes.items()):
        ax.plot([-0.2, 0, 0, 1.5], [0, 0, 1, 1], color=SOFT, linewidth=1.5, dashes=(4, 2.7))
        ax.plot(t, DATA["kol_10ms"][gain], color=BLUE, linewidth=2)
        ax.set_title(f"kGain = {float(gain):.0f}: {note}", loc="left", fontsize=10, weight="bold")
        ax.set(xlabel="süre (s)", xlim=(-0.2, 1.5), ylim=(-0.05, 1.3))
        ax.tick_params(length=0)
    axes[0].set_ylabel("kolun açısı (rad)")
    axes[0].text(1.48, 1.05, "hedef", ha="right", color=SOFT, fontsize=9)
    fig.tight_layout()
    save(fig, "kol")


for draw in (architecture, timing, system, bugs, motor, arm):
    draw()
