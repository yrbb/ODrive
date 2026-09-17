"""Render a new V2 package diagram and document tables from the reviewed pin map.

The drawing represents package positions only, not PCB placement or copper routes.
"""
import json
import re
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent
data = json.loads((ROOT / "pinmap.json").read_text())
pins = data["package_pins_in_order"]
signals = data["signals"]
roles = {s["pin"]: s for s in signals}
reserved = set(data["reserved_gpio"])
hall = [s for s in signals if s["group"] in ("h0", "h1")]
used_nc = {s["gpio"] for s in hall}

# Design data checks: these do not constitute electrical or PCB verification.
assert len(pins) == 64
assert len(signals) == len(roles) == len({s["gpio"] for s in signals}) == 12
assert used_nc <= set(data["original_unused_gpio"])
assert set(data["original_unused_gpio"]) - used_nc == reserved
assert len(used_nc) == 6 and len(reserved) == 2
for s in signals:
    assert pins[s["pin"] - 1] == s["gpio"], s
assert not ({s["gpio"] for s in signals} & set(data["unchanged_nets"]))
assert {s["peripheral"] for s in signals if s["group"] == "z"} == {"EXTI9", "EXTI15"}
assert len({int(s["gpio"][2:]) for s in hall + [s for s in signals if s["group"] == "z"]}) == 8
all_gpio = {p for p in pins if re.fullmatch(r"P[A-H]\d+", p)}
assert all_gpio == {s["gpio"] for s in signals} | set(data["unchanged_nets"]) | reserved

def table(headers, rows):
    return "\n".join([
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(["---"] * len(headers)) + " |",
        *["| " + " | ".join(map(str, r)) + " |" for r in rows],
    ])

by_net = {s["net"]: s for s in signals}
summary_rows = []
for suffix, label in [("ENC_A", "编码器 A"), ("ENC_B", "编码器 B"), ("ENC_Z", "编码器 Z"),
                      ("HALL_U", "Hall U"), ("HALL_V", "Hall V"), ("HALL_W", "Hall W")]:
    s0, s1 = by_net[f"M0_{suffix}"], by_net[f"M1_{suffix}"]
    summary_rows.append([label, f'{s0["gpio"]}〔{s0["pin"]}〕', f'{s1["gpio"]}〔{s1["pin"]}〕',
                         f'{s0["peripheral"]} / {s1["peripheral"]}'])
summary_table = table(["信号", "M0 GPIO〔封装脚号〕", "M1 GPIO〔封装脚号〕", "处理方式"], summary_rows)
migration_table = table(["霍尔信号", "原接 MCU 脚", "V2 改接", "原 MCU 脚的 V2 用途"], [
    [s["net"], s["hall_old_gpio"], f'{s["gpio"]}〔{s["pin"]}〕',
     next(t["net"] for t in signals if t["gpio"] == s["hall_old_gpio"])] for s in hall
])
full_rows = []
for n, name in enumerate(pins, 1):
    if n in roles:
        s = roles[n]
        net, mode = s["net"], s["mode"] + " / " + s["peripheral"]
        change = "新增 Hall 输入" if s in hall else "原 ENC 映射保留，接 ABZ"
    elif name in reserved:
        net, mode, change = "预留", "未分配", "保持图示 NC"
    elif name in data["unchanged_nets"]:
        net, mode, change = data["unchanged_nets"][name], "保持原用途", "保持"
    else:
        net, mode, change = "按原电源／复位／启动设计", "专用脚", "不修改；电源单元未完整提供"
    full_rows.append([n, name, net, mode, change])
full_table = table(["封装脚", "引脚", "V2 网络／用途", "配置", "变化"], full_rows)
doc = (ROOT / "README.md").read_text()
for key, content in [("PIN_TABLE", summary_table), ("MIGRATION_TABLE", migration_table), ("FULL_PIN_TABLE", full_table)]:
    begin, end = f"<!-- {key} -->", f"<!-- /{key} -->"
    block = f"{begin}\n\n{content}\n\n{end}"
    if end in doc:
        doc = re.sub(re.escape(begin) + r".*?" + re.escape(end), lambda m: block, doc, flags=re.S)
    else:
        assert doc.count(begin) == 1
        doc = doc.replace(begin, block)
(ROOT / "README.md").write_text(doc)

SCALE = 2
im = Image.new("RGB", (1800 * SCALE, 1370 * SCALE), "#f4f7fb")
d = ImageDraw.Draw(im)
font_path = "/System/Library/Fonts/PingFang.ttc"
colors = {"ab": "#246bc0", "z": "#087e88", "h0": "#c66b14", "h1": "#8651b4",
          "free": "#2c8058", "analog": "#a88570", "other": "#bfcad8"}
analog = {8, 9, 10, 11, 12, 13, 20, 21, 22, 25}

def font(size):
    return ImageFont.truetype(font_path, size * SCALE)

def text(x, y, s, size=18, fill="#27374b", anchor="lt"):
    d.text((x * SCALE, y * SCALE), s, font=font(size), fill=fill, anchor=anchor)

def rect(box, fill, outline=None, width=1, radius=0):
    b = tuple(round(v * SCALE) for v in box)
    if radius:
        d.rounded_rectangle(b, radius * SCALE, fill=fill, outline=outline, width=width * SCALE)
    else:
        d.rectangle(b, fill=fill, outline=outline, width=width * SCALE)

def pin_color(n):
    if n in roles:
        return colors[roles[n]["group"]]
    if pins[n - 1] in reserved:
        return colors["free"]
    return colors["analog"] if n in analog else colors["other"]

def vertical_label(x, y, label, color):
    tile = Image.new("RGBA", (215 * SCALE, 28 * SCALE), (0, 0, 0, 0))
    td = ImageDraw.Draw(tile)
    assert td.textlength(label, font=font(16)) < 215 * SCALE, label
    td.text((0, 0), label, font=font(16), fill=color)
    tile = tile.rotate(90, expand=True)
    im.paste(tile, (int(x * SCALE), int(y * SCALE)), tile)

text(55, 35, "V2  双轴独立 Hall + 完整 ABZ", 38)
text(55, 96, "STM32F405RGT6 · LQFP64 顶视图 · 原 ENC 保留为 ABZ，六路 Hall 迁至空闲 GPIO", 22, "#56667b")
rect((35, 150, 1765, 1248), "#ffffff", radius=18)
left, top, right, bottom = 630, 450, 1170, 990
rect((left, top, right, bottom), "#edf2f8", outline="#74849b", width=2, radius=15)
d.ellipse((651*SCALE, 471*SCALE, 670*SCALE, 490*SCALE), fill="#455973")
text(900, 566, "STM32F405RGT6", 33, anchor="mt")
text(900, 629, "TIM3 → M0 AB    TIM4 → M1 AB", 23, colors["ab"], "mt")
text(900, 674, "PC9 → M0 Z      PC15 → M1 Z", 23, colors["z"], "mt")
text(900, 735, "六路 Hall：GPIO 独立读取", 25, anchor="mt")
text(900, 794, "TIM1 / TIM8 双轴驱动 · TIM2 制动", 20, anchor="mt")
text(900, 835, "UART / CAN / USB / SPI / SWD / ADC 保留", 18, anchor="mt")
text(900, 922, "仅引脚位置示意；不表示铜线或实际板朝向", 16, "#60738a", "mt")

for n, name in enumerate(pins, 1):
    color = pin_color(n)
    label = name
    if n in roles:
        label += "  " + roles[n]["net"]
    elif name in reserved:
        label += "  预留"
    elif n in (5, 6):
        label += "  HSE"
    elif n in (8, 9, 10, 11):
        label += "  电流采样"
    ink = color if n in roles or name in reserved else "#66778d"
    if n <= 16:
        y = 477 + (n - 1) * 32
        rect((598, y - 8, 630, y + 8), color)
        text(640, y, str(n), 12, "#62748b", "lm")
        text(586, y, label, 18, ink, "rm")
    elif n <= 32:
        x = 657 + (n - 17) * 32
        rect((x - 8, 990, x + 8, 1022), color)
        text(x, 979, str(n), 12, "#62748b", "mb")
        vertical_label(x - 12, 1028, label, ink)
    elif n <= 48:
        y = 957 - (n - 33) * 32
        rect((1170, y - 8, 1202, y + 8), color)
        text(1160, y, str(n), 12, "#62748b", "rm")
        text(1214, y, label, 18, ink, "lm")
    else:
        x = 1137 - (n - 49) * 32
        rect((x - 8, 418, x + 8, 450), color)
        text(x, 461, str(n), 12, "#62748b", "mt")
        vertical_label(x - 12, 194, label, ink)

text(80, 214, "每轴 6 根独立传感器信号", 25)
text(80, 260, "ABZ × 1  +  三路 Hall × 1", 22, "#526780")
text(80, 303, "两轴共新增 6 个 GPIO", 21, colors["h0"])
text(80, 346, "剩余 PB2 / PD2", 22, colors["free"])
text(1260, 224, "AB：56–59 脚连续", 24, colors["ab"])
text(1260, 270, "Z：40 / 4 脚保持原映射", 22, colors["z"])
text(1260, 316, "先保证信号完整性与连续回流", 19, "#60738a")
text(80, 1025, "M1 Hall：2 / 3 / 16 脚", 23, colors["h1"])
text(80, 1069, "左侧引入，避开 HSE 和 ADC", 19, "#60738a")
text(80, 1111, "PA2 与 PC13/14 相距较远", 19, "#60738a")
text(80, 1153, "本图未验证实际走线长度", 19, "#60738a")
text(1260, 1025, "M0 Hall：17 / 24 / 33 脚", 23, colors["h0"])
text(1260, 1069, "从下侧至右下逻辑区引入", 19, "#60738a")
text(1260, 1111, "PC9 / PC15 在 V2 只作 Z", 20, colors["z"])
text(1260, 1153, "Hall W 改为 PA3 / PA2", 20)

legend = [("ab", "硬件 AB"), ("z", "Z / EXTI"), ("h0", "M0 Hall"),
          ("h1", "M1 Hall"), ("free", "预留 GPIO"), ("analog", "模拟 / 参考")]
for i, (key, label) in enumerate(legend):
    x = 85 + i * 288
    rect((x, 1270, x + 19, 1289), colors[key], radius=3)
    text(x + 30, 1269, label, 18)
text(55, 1320, "V2 · 2026-09-16   方案交接图；未修改 EDA 工程，未进行实际 PCB 布线、ERC / DRC 或实板验证。", 19, "#586c84")
im.resize((1800, 1370), Image.Resampling.LANCZOS).save(ROOT / "package.png")
print("V2 verified: 12 unique sensor inputs; 6 original NC used; PB2/PD2 reserved; all GPIO accounted for.")
print(ROOT / "package.png")
print(ROOT / "README.md")
