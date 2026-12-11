"""Draw Péndulo's wiring diagram (SVG and PNG) from hardware/params.toml.

    cd sim && uv run python ../hardware/schematics/gen_wiring.py

Signal wires and the two power rails are drawn. Ground and 3V3 are shown as tags on each pin
instead of wires: every GND tag is one net, every 3V3 tag is one net. Pins are named as printed on
the boards. Clone boards differ: match the label, not the position.

Drawn from the design. Nothing here has been wired or powered.
"""

from __future__ import annotations

import tomllib
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

HERE = Path(__file__).resolve().parent
P = tomllib.loads((HERE.parent / "params.toml").read_text())
PIN, DRV, BAT = P["pins"], P["driver"], P["battery"]

INK, MUTED = "#111111", "#6c757d"
C = {
    "vm": "#d62828", "5v": "#e07a00", "3v3": "#7b2cbf", "gnd": "#222222", "step": "#257de0", "dir": "#00897b",
    "en": "#8d6e63", "uart": "#c2185b", "i2c": "#2a9d8f", "adc": "#5c6bc0", "motor": "#455a64",
    "board": "#1d3557", "driver": "#7a1f3d", "imu": "#2a6f97", "power": "#3a5a40", "part": "#495057",
}
PITCH = 0.62


def comp(ax, x, y, w, h, color, title, sub="", left=(), right=()):
    """A component box with pins down its sides. Returns {pin name: (x, y)}."""
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12", fc=color, ec="none"))
    ax.text(x + w / 2, y + h - 0.22, title, ha="center", va="top", color="white", fontsize=11, weight="bold")
    if sub:
        ax.text(x + w / 2, y + h - 0.62, sub, ha="center", va="top", color="white", fontsize=7.5)
    pins = {}
    top = y + h - (1.25 if sub else 0.95)
    for names, px, ha, dx in ((left, x, "left", 0.16), (right, x + w, "right", -0.16)):
        for i, name in enumerate(names):
            if name is None:
                continue
            py = top - i * PITCH
            ax.plot([px], [py], "o", color="white", ms=6, mec="#bbbbbb", zorder=6)
            ax.text(px + dx, py, name, ha=ha, va="center", color="white", fontsize=8, zorder=6)
            pins[name] = (px, py)
    return pins


def wire(ax, pts, color, label="", at=0, lw=2.0, dy=0.13):
    xs, ys = zip(*pts, strict=True)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=3)
    if label:
        (x0, y0), (x1, _) = pts[at], pts[at + 1]
        ax.text((x0 + x1) / 2, y0 + dy, label, ha="center", va="bottom", fontsize=7, color=INK, zorder=7,
                bbox={"fc": "white", "ec": "none", "pad": 0.6, "alpha": 0.9})


def tag(ax, pin, text, side):
    """A net tag on a pin: a short stub and a label. `side` is -1 (left) or +1 (right)."""
    x, y = pin
    color = C["gnd"] if text == "GND" else C["3v3"]
    ax.plot([x, x + side * 0.45], [y, y], color=color, lw=2, zorder=3)
    ax.text(x + side * 0.52, y, text, ha="left" if side > 0 else "right", va="center", fontsize=7.5, color="white",
            weight="bold", bbox={"fc": color, "ec": "none", "boxstyle": "round,pad=0.25"}, zorder=7)


def dot(ax, x, y, color):
    ax.plot([x], [y], "o", color=color, ms=5, zorder=5)


def draw():
    fig, ax = plt.subplots(figsize=(15.4, 11))
    ax.set_xlim(0, 23.2)
    ax.set_ylim(0, 16.5)
    ax.axis("off")
    ax.text(0.3, 16.15, "Péndulo wiring", fontsize=17, weight="bold", color=INK, va="center")
    ax.text(0.3, 15.65, "Every GND tag is one net. Every 3V3 tag is one net (from the ESP32's 3V3 pin). "
            "Drawn from the design: not wired, not powered.", fontsize=9, color=MUTED, va="center")

    cells, full = BAT["cells"], BAT["full_mv"] / 1000
    bat = comp(ax, 0.4, 11.2, 3.1, 2.3, C["power"], f"LiPo {cells}S", f"{full:.2f} V full, XT60", right=("+", "-"))
    sw = comp(ax, 0.4, 8.5, 3.1, 1.9, C["part"], "Switch + fuse", "rocker, 5 A blade fuse", left=("IN",), right=("OUT",))
    buck = comp(ax, 0.4, 5.3, 3.1, 2.5, C["power"], "MP1584EN buck", "set to 5.0 V before wiring", left=("IN+", "IN-"),
                right=("OUT+", "OUT-"))
    top_k, bot_k = BAT["divider_top_ohm"] // 1000, BAT["divider_bottom_ohm"] // 1000
    div = comp(ax, 0.4, 2.0, 3.1, 2.5, C["part"], "Divider", f"{top_k} k over {bot_k} k", left=("TOP", "BOTTOM"), right=("MID",))

    esp_left = ("VIN", "GND", "3V3", None, f"D{PIN['battery_adc_gpio']}")
    esp_right = (f"D{PIN['step_left_gpio']}", f"D{PIN['dir_left_gpio']}", f"D{PIN['step_right_gpio']}",
                 f"D{PIN['dir_right_gpio']}", f"D{PIN['enable_gpio']}", f"TX2 (D{PIN['tmc_uart_tx_gpio']})",
                 f"RX2 (D{PIN['tmc_uart_rx_gpio']})", f"D{PIN['i2c_sda_gpio']}", f"D{PIN['i2c_scl_gpio']}")
    esp = comp(ax, 6.6, 4.29, 3.4, 7.4, C["board"], "ESP32 DevKit V1", "30 pin, labels as printed", left=esp_left, right=esp_right)

    drv_left = ("STEP", "DIR", "EN", "PDN_UART", "VIO", "MS1", "MS2")
    drv_right = ("VM", "GND", "A2", "A1", "B1", "B2")
    dl = comp(ax, 14.6, 9.2, 3.4, 5.4, C["driver"], "TMC2209 left", f"UART address {DRV['address_left']}", left=drv_left, right=drv_right)
    dr = comp(ax, 14.6, 2.2, 3.4, 5.4, C["driver"], "TMC2209 right", f"UART address {DRV['address_right']}", left=drv_left, right=drv_right)
    ml = comp(ax, 20.6, 9.96, 2.3, 3.4, C["part"], "NEMA 17", "left", left=("A2", "A1", "B1", "B2"))
    mr = comp(ax, 20.6, 2.96, 2.3, 3.4, C["part"], "NEMA 17", "right", left=("A2", "A1", "B1", "B2"))
    imu = comp(ax, 6.6, 0.5, 3.4, 3.3, C["imu"], "GY-6500 (MPU-6500)", f"I2C 0x{P['imu']['i2c_addr']:02X}", left=("VCC", "GND"), right=("SDA", "SCL"))

    # --- motor power: battery, switch and fuse, then the VM rail along the top
    wire(ax, [bat["+"], (4.1, bat["+"][1]), (4.1, 10.7), (0.1, 10.7), (0.1, sw["IN"][1]), sw["IN"]], C["vm"])
    rail_y, rail_x = 14.95, 19.4
    wire(ax, [sw["OUT"], (4.6, sw["OUT"][1]), (4.6, rail_y), (rail_x, rail_y)], C["vm"], "VM: pack voltage, switched and fused", at=2, lw=3)
    wire(ax, [(rail_x, rail_y), (rail_x, dr["VM"][1]), dr["VM"]], C["vm"], lw=3)
    wire(ax, [(rail_x, dl["VM"][1]), dl["VM"]], C["vm"], lw=3)
    dot(ax, rail_x, dl["VM"][1], C["vm"])
    for d in (dl, dr):
        ax.text(rail_x + 0.15, d["VM"][1] + 0.25, "470 uF across\nVM and GND,\nat the driver", fontsize=6.8, color=INK, va="bottom")
        tag(ax, d["GND"], "GND", +1)
    wire(ax, [(4.6, 8.0), (0.1, 8.0), (0.1, buck["IN+"][1]), buck["IN+"]], C["vm"])
    dot(ax, 4.6, 8.0, C["vm"])
    wire(ax, [(4.6, 8.0), (4.6, 4.75), (0.1, 4.75), (0.1, div["TOP"][1]), div["TOP"]], C["vm"])
    tag(ax, bat["-"], "GND", +1)
    tag(ax, buck["IN-"], "GND", -1)
    tag(ax, buck["OUT-"], "GND", +1)
    tag(ax, div["BOTTOM"], "GND", -1)

    # --- logic power and the battery measurement
    wire(ax, [buck["OUT+"], (5.1, buck["OUT+"][1]), (5.1, esp["VIN"][1]), esp["VIN"]], C["5v"], "5 V", at=2)
    tag(ax, esp["GND"], "GND", -1)
    tag(ax, esp["3V3"], "3V3", -1)
    adc = f"D{PIN['battery_adc_gpio']}"
    wire(ax, [div["MID"], (5.5, div["MID"][1]), (5.5, esp[adc][1]), esp[adc]], C["adc"], "pack / 5.5", at=2)

    # --- step, direction, enable, UART: one lane each between the ESP32 and the drivers
    def lane(src, x, dst_pins, color, label=""):
        sx, sy = esp[src]
        ys = [p[1] for p in dst_pins]
        wire(ax, [(sx, sy), (x, sy)], color, label)
        wire(ax, [(x, min(ys + [sy])), (x, max(ys + [sy]))], color)
        for px, py in dst_pins:
            wire(ax, [(x, py), (px, py)], color)
            if len(dst_pins) > 1:
                dot(ax, x, py, color)

    lane(f"D{PIN['step_left_gpio']}", 11.3, [dl["STEP"]], C["step"], "STEP L")
    lane(f"D{PIN['dir_left_gpio']}", 11.7, [dl["DIR"]], C["dir"], "DIR L")
    lane(f"D{PIN['step_right_gpio']}", 13.9, [dr["STEP"]], C["step"], "STEP R")
    lane(f"D{PIN['dir_right_gpio']}", 13.5, [dr["DIR"]], C["dir"], "DIR R")
    lane(f"D{PIN['enable_gpio']}", 13.1, [dl["EN"], dr["EN"]], C["en"], "EN, low = on")
    rx = f"RX2 (D{PIN['tmc_uart_rx_gpio']})"
    tx = f"TX2 (D{PIN['tmc_uart_tx_gpio']})"
    lane(rx, 12.7, [dl["PDN_UART"], dr["PDN_UART"]], C["uart"])
    wire(ax, [esp[tx], (12.3, esp[tx][1]), (12.3, esp[rx][1])], C["uart"], "through 1 k", at=0)
    dot(ax, 12.3, esp[rx][1], C["uart"])
    ax.text(11.0, 1.7, "EN: add a 10 k pull-up to 3V3, so the drivers stay off while the ESP32 boots.\nPDN_UART: one wire to both drivers; TX2 joins it through 1 k, RX2 directly.", fontsize=7.5, color=INK, va="top")

    for d, ms1 in ((dl, "GND"), (dr, "3V3")):
        tag(ax, d["VIO"], "3V3", -1)
        tag(ax, d["MS1"], ms1, -1)
        tag(ax, d["MS2"], "GND", -1)
    for d, m in ((dl, ml), (dr, mr)):
        for name in ("A2", "A1", "B1", "B2"):
            wire(ax, [d[name], m[name]], C["motor"], lw=1.6)
    ax.text(21.75, 9.75, "one coil on A1 and A2,\nthe other on B1 and B2", fontsize=7, color=INK, ha="center", va="top")

    # --- IMU
    tag(ax, imu["VCC"], "3V3", -1)
    tag(ax, imu["GND"], "GND", -1)
    for name, gpio, x in (("SDA", "i2c_sda_gpio", 11.3), ("SCL", "i2c_scl_gpio", 11.7)):
        src = esp[f"D{PIN[gpio]}"]
        wire(ax, [src, (x, src[1]), (x, imu[name][1]), imu[name]], C["i2c"], name, at=2)

    for ext in ("svg", "png"):
        fig.savefig(HERE / f"wiring.{ext}", dpi=160, facecolor="white", bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


if __name__ == "__main__":
    draw()
    print("wrote wiring.svg and wiring.png")
