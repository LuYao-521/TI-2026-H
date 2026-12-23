"""Draw a top-view connector guide for TI PCB V1.0 using the exported pad centres."""

from html import escape

INK = "#123248"
TEAL = "#006c67"
POWER = "#bc481a"
GND = "#405582"
NC = "#a4b4bf"


def render(outline, pins):
    # Leader paths and annotation offsets below are specific to this board.
    kind, x0, y0, width, height, angle, radius = outline
    if (kind, round(width), round(height), angle) != ("R", 3937, 3268, 0):
        raise ValueError("The board outline changed. Review the pinout layout.")
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1710" height="1260" '
        'viewBox="-880 -500 5700 4200" role="img" aria-labelledby="title">',
        '<title id="title">TI PCB V1.0 元件面接线定位图</title>',
        '<rect x="-880" y="-500" width="5700" height="4200" fill="#ffffff"/>',
        '<g font-family="Segoe UI, Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
        f'<rect width="{width}" height="{height}" rx="{radius}" fill="#eff6f7" '
        f'stroke="{INK}" stroke-width="12"/>',
    ]

    def text(x, y, label, size=70, anchor="middle", color=INK, weight=600):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
                   f'font-weight="{weight}" fill="{color}">{escape(label)}</text>')

    def lead(points):
        pairs = " ".join(f"{x},{y}" for x, y in points)
        svg.append(f'<polyline points="{pairs}" fill="none" stroke="#6b8999" '
                   'stroke-width="9" stroke-linejoin="round" stroke-linecap="round"/>')

    def left(x, y, label):
        lead([(-105, y), (x, y)])
        text(-146, y+24, label, anchor="end")

    def right(points, label):
        y = points[-1][1]
        lead([*points, (4035, y)])
        text(4070, y+24, label, anchor="start")

    # Top and bottom headers. Vectors follow the first-to-last pin direction.
    text(-808, -315, "TI PCB V1.0", 112, "start")
    text(-808, -181, "元件面朝上   /   方形标记 1 脚", 63, "start", TEAL)
    for x, tx, y, label in [
        (670, 670, 80, "SW3  电源"),
        (1420, 1210, 6, "H5  STP"),
        (1520, 1660, 6, "H4  DIR"),
        (2130, 2310, 6, "H1–3  循迹 →"),
        (2980, 3130, 107, "P2  ← IMU"),
    ]:
        lead([(tx, -163), (x, -52), (x, y)])
        text(tx, -213, label)
    text(2080, -338, "H1 信号    /    H2 +5V    /    H3 GND", 61, color=TEAL)
    for x, y, label in [
        (885, 3205, "U6  TB6612"),
        (1710, 3005, "U8  左轮 →"),
        (2400, 2898, "U5  OLED →"),
        (3040, 3005, "U7  右轮 →"),
    ]:
        lead([(x, y), (x, 3360)])
        text(x, 3460, label)

    left(155, 570, "CON1  XT30")
    left(24, 1140, "P1  电源")
    for y, label in [(1544, "KEY4  返回"), (1846, "KEY3  确认"),
                     (2111, "KEY2  上"), (2385, "KEY1  下")]:
        left(95, y, label)
    left(206, 2930, "H10  供电")
    right([(3520, 400)], "H9  I²C 备用 ↓")
    right([(3370, 1430)], "BUZZER1")
    right([(3827, 1735)], "PB2  LED")
    right([(3827, 1914)], "R4")
    right([(3565, 2424), (3565, 2250)], "H7  无线 ↓")
    right([(3810, 2620)], "H6  X42S ↓")
    right([(3665, 2817), (3665, 2990)], "H8  视觉 ↓")
    text(4690, 3210, "三列从左到右", 59, "end", TEAL)
    text(4690, 3300, "H7  /  H8  /  H6", 65, "end", TEAL)

    text(675, 1205, "U9")
    text(675, 1300, "P03B", 62, color=TEAL)
    text(310, 2565, "+5V", 57, color=POWER)
    text(2390, 1510, "U1    /    MSPM0G3507", 98)
    text(2390, 1640, "天猛星开发板", 67, color=TEAL)
    text(2380, 610, "U3", 65)
    text(2380, 2455, "U2", 65)
    text(1120, 223, "PB1", 53)
    text(1270, 475, "R5", 53)
    text(3160, 1745, "Q1", 58, "start")
    text(3160, 1850, "R1", 58, "start")
    text(1470, 2888, "C1*", 56)
    text(2810, 2888, "C2*", 56)
    text(-808, 3450, "* C1、C2 在底层", 60, "start", TEAL)
    text(2390, 1980, "信号", 56, color=TEAL)
    text(2650, 1980, "GND", 56, color=GND)
    text(2110, 1980, "电源", 56, color=POWER)
    text(1970, 3632, "仅标焊盘中心与接口位置    /    颜色按网络分组    /    接线请按焊盘编号查表", 60, color="#476371")

    for ref in sorted(pins):
        for number, (_, net, px, py) in sorted(pins[ref].items()):
            x, y = round(px-x0, 2), round(y0-py, 2)
            color = TEAL
            if net in ("+5V", "VCC", "12V", "12VI"):
                color = POWER
            elif net in ("GND", "AGND"):
                color = GND
            elif not net:
                color = NC
            r = 22 if ref.startswith(("C", "PB", "R", "Q")) and ref != "CON1" else 32
            svg.append(f'<g fill="{color}"><title>{escape(ref)}.{number}  '
                       f'{escape(net or "NC")}</title>')
            if number == "1":
                svg.append(f'<rect x="{x-r}" y="{y-r}" width="{2*r}" height="{2*r}"/>')
            else:
                svg.append(f'<circle cx="{x}" cy="{y}" r="{r}"/>')
            svg.append(f'<circle cx="{x}" cy="{y}" r="{r//3}" fill="white"/></g>')
    svg.append("</g></svg>")
    return "\n".join(svg) + "\n"
