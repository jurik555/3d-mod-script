"""Лист с сеткой для замера деталей по фото.

  python grid.py                      создаёт grid_a4.pdf (печатать в масштабе 100%)
  python grid.py photo.jpg [out.png]  выпрямляет фото листа: вид строго сверху, 10 пикселей = 1 мм

Нужно: pip install reportlab opencv-python-headless
Сетка 180 x 260 мм, ноль в левом нижнем углу. По углам и бокам метки ArUco.
"""

import sys
from pathlib import Path

import cv2
import numpy as np

W, H, M = 180, 260, 20                 # поле сетки и размер метки, мм
OX, OY = 15.0, 22.0                    # отступ сетки от левого и нижнего края A4
MARKERS = {0: (0, 0), 1: (W - M, 0), 2: (0, H - M), 3: (W - M, H - M),
           4: (0, 120), 5: (W - M, 120)}    # левый нижний угол белого поля метки
PAD = 2.0                              # белая рамка вокруг метки
PX = 10                                # пикселей на мм после выпрямления
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def make_pdf(path):
    from reportlab.lib.units import mm
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.pdfgen import canvas

    fonts = Path("/usr/share/fonts/truetype/dejavu")
    pdfmetrics.registerFont(TTFont("D", str(fonts / "DejaVuSans.ttf")))
    pdfmetrics.registerFont(TTFont("DB", str(fonts / "DejaVuSans-Bold.ttf")))
    c = canvas.Canvas(str(path), pagesize=(210 * mm, 297 * mm))
    c.setTitle("Сетка для замеров, A4")
    c.setViewerPreference("PrintScaling", "None")      # просит печатать без подгонки

    def line(x0, y0, x1, y1, width, grey):
        c.setLineWidth(width * mm)
        c.setStrokeGray(grey)
        c.line((OX + x0) * mm, (OY + y0) * mm, (OX + x1) * mm, (OY + y1) * mm)

    for step, width, grey in ((5, 0.12, 0.72), (10, 0.22, 0.45), (50, 0.5, 0.15)):
        for x in range(0, W + 1, step):
            line(x, 0, x, H, width, grey)
        for y in range(0, H + 1, step):
            line(0, y, W, y, width, grey)
    line(0, H, W, H, 0.5, 0.15)
    line(W, 0, W, H, 0.5, 0.15)
    for x in range(W + 1):                             # миллиметры снаружи рамки
        n = 3.0 if x % 10 == 0 else 2.2 if x % 5 == 0 else 1.3
        line(x, 0, x, -n, 0.12, 0.1)
        line(x, H, x, H + n, 0.12, 0.1)
    for y in range(H + 1):
        n = 3.0 if y % 10 == 0 else 2.2 if y % 5 == 0 else 1.3
        line(0, y, -n, y, 0.12, 0.1)
        line(W, y, W + n, y, 0.12, 0.1)

    c.setFillGray(0)
    c.setFont("D", 7)
    for x in range(0, W + 1, 10):
        c.drawCentredString((OX + x) * mm, (OY - 6) * mm, str(x))
        c.drawCentredString((OX + x) * mm, (OY + H + 4) * mm, str(x))
    for y in range(0, H + 1, 10):
        c.drawRightString((OX - 3.6) * mm, (OY + y - 0.9) * mm, str(y))
        c.drawString((OX + W + 3.6) * mm, (OY + y - 0.9) * mm, str(y))

    for i, (mx, my) in MARKERS.items():
        c.setFillGray(1)
        c.rect((OX + mx + 0.3) * mm, (OY + my + 0.3) * mm, (M - 0.6) * mm, (M - 0.6) * mm, stroke=0, fill=1)
        c.setFillGray(0)
        bits = cv2.aruco.generateImageMarker(DICT, i, 6)
        s = (M - 2 * PAD) / 6
        for r in range(6):
            for k in range(6):
                if bits[r, k] < 128:                   # небольшой нахлёст убирает щели при печати
                    c.rect((OX + mx + PAD + k * s) * mm, (OY + my + PAD + (5 - r) * s) * mm,
                           (s + 0.02) * mm, (s + 0.02) * mm, stroke=0, fill=1)

    c.setFont("DB", 8)
    c.drawString(OX * mm, 11 * mm, "Печать: масштаб 100%, без «подогнать по странице».")
    c.setFont("D", 8)
    c.drawString(OX * mm, 7 * mm, "Проверь линейкой: от 0 до 150 должно быть ровно 150 мм. "
                                  "Клетка 10 мм, тонкие линии 5 мм.")
    c.save()


def rectify(photo, out):
    img = cv2.imread(str(photo))
    if img is None:
        raise SystemExit(f"Не открывается: {photo}")
    par = cv2.aruco.DetectorParameters()
    par.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT, par).detectMarkers(img)
    src, dst = [], []
    for q, i in zip(corners, [] if ids is None else np.ravel(ids)):
        if int(i) in MARKERS:
            x, y = MARKERS[int(i)]
            a, b = PAD, M - PAD
            src += list(q.reshape(4, 2))
            dst += [(x + a, y + b), (x + b, y + b), (x + b, y + a), (x + a, y + a)]
    if len(src) < 8:
        raise SystemExit("Видно меньше двух меток, выпрямить нельзя")
    src, dst = np.array(src, np.float32), np.array(dst, np.float32)
    edge = 12                                          # поля вокруг сетки, мм
    to_px = np.stack([(dst[:, 0] + edge) * PX, (H + edge - dst[:, 1]) * PX], 1)
    hom, _ = cv2.findHomography(src, to_px, cv2.RANSAC, 8.0)
    err = np.linalg.norm(cv2.perspectiveTransform(src[None], hom)[0] - to_px, axis=1) / PX
    cv2.imwrite(str(out), cv2.warpPerspective(img, hom, ((W + 2 * edge) * PX, (H + 2 * edge) * PX)))
    print(f"{out}: меток {len(src) // 4}, ошибка по меткам до {err.max():.2f} мм")
    return hom


if __name__ == "__main__":
    if len(sys.argv) > 1:
        p = Path(sys.argv[1])
        rectify(p, sys.argv[2] if len(sys.argv) > 2 else p.with_name(p.stem + "_flat.png"))
    else:
        make_pdf(Path(__file__).with_name("grid_a4.pdf"))
