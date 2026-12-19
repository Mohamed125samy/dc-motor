#!/usr/bin/env python3
"""
make_protractor.py - printable visual sensor (protractor + pointer) for Phase 2.

    python3 phase2/hardware/make_protractor.py      -> protractor.pdf (A4 landscape, 2 pages)

Page 1: 0 deg on the RIGHT, angles increase counter-clockwise (standard protractor).
Page 2: mirrored, 0 deg on the LEFT, angles increase clockwise.
Use the page whose direction matches the motor: with the firmware's default
DIRECTION = +1 the angle grows in the direction the shaft turns for positive PWM.
(The GUI dial has the same "mirror" option.)

Print at 100 % / "actual size" (check the 100 mm scale bar), glue on card,
cut the pointer, centre the protractor on the output shaft.
"""
import math
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Polygon, Rectangle, Wedge
from matplotlib import font_manager

HERE = pathlib.Path(__file__).resolve().parent
for f in (HERE.parents[0] / "report" / "fonts").glob("*.ttf"):
    font_manager.fontManager.addfont(str(f))
plt.rcParams.update({"font.family": "Noto Sans", "font.stretch": "semi-condensed", "pdf.fonttype": 42})

PAGE_W, PAGE_H = 297.0, 210.0        # A4 landscape [mm]
R = 85.0                             # outer radius of the scale [mm]
CX, CY = 105.0, 52.0                 # protractor centre on the page [mm]
SHAFT_D = 4.0                        # output shaft diameter mark [mm] (adjust to your motor)


def page(pdf, mirror):
    fig = plt.figure(figsize=(PAGE_W / 25.4, PAGE_H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, PAGE_W); ax.set_ylim(0, PAGE_H); ax.set_aspect("equal"); ax.axis("off")

    def P(a_deg, r):
        a = math.radians(180 - a_deg if mirror else a_deg)
        return CX + r * math.cos(a), CY + r * math.sin(a)

    ax.add_patch(Wedge((CX, CY), R + 6, 0, 180, facecolor="#fff3dd", edgecolor="#e8811a", lw=1.2))
    ax.add_patch(Wedge((CX, CY), R - 22, 0, 180, facecolor="white", edgecolor="#e8811a", lw=0.6))
    ax.plot([CX - R - 6, CX + R + 6], [CY, CY], color="#e8811a", lw=1.2)
    for a in range(0, 181):
        ln = 10 if a % 10 == 0 else (6.5 if a % 5 == 0 else 3.5)
        x1, y1 = P(a, R); x2, y2 = P(a, R - ln)
        ax.plot([x1, x2], [y1, y2], color="#1b2631", lw=0.9 if a % 10 == 0 else (0.6 if a % 5 == 0 else 0.35))
        if a % 10 == 0:
            x, y = P(min(max(a, 2.5), 177.5), R - 15.5)   # keep 0 / 180 labels above the base line
            rot = (90 - a) if not mirror else (a - 90)
            ax.text(x, y, f"{a}", ha="center", va="center", fontsize=9, rotation=rot, color="#0d3b66")
    for a in range(0, 181, 30):
        x1, y1 = P(a, R - 22); x2, y2 = P(a, 9)
        ax.plot([x1, x2], [y1, y2], color="#c9d2dc", lw=0.4, ls=(0, (2, 2)))
    # centre mark and shaft hole
    ax.add_patch(Circle((CX, CY), SHAFT_D / 2, fill=False, lw=0.8, color="#b3261e"))
    ax.plot([CX - 8, CX + 8], [CY, CY], color="#b3261e", lw=0.5)
    ax.plot([CX, CX], [CY - 8, CY + 8], color="#b3261e", lw=0.5)
    direction = "clockwise" if mirror else "counter-clockwise"
    ax.text(CX, CY + 18, f"angle increases {direction}", ha="center", fontsize=8, color="#5a6877")
    ax.text(CX, CY - 7, f"shaft centre (circle = {SHAFT_D:g} mm)", ha="center", va="top", fontsize=7, color="#b3261e")
    ax.text(CX, CY + R + 11, "Visual sensor — position control of a geared DC motor (CSE 481 / CSE 371, Phase 2)",
            ha="center", fontsize=10, color="#0d3b66", weight="bold")

    # pointer to cut out (right side of the page)
    px, py, L = 240.0, 52.0, 70.0
    ax.add_patch(Polygon([(px - 5, py), (px, py + L), (px + 5, py)], closed=True, facecolor="#b3261e", edgecolor="k", lw=0.6))
    ax.add_patch(Circle((px, py), 9, facecolor="#b3261e", edgecolor="k", lw=0.6))
    ax.add_patch(Circle((px, py), SHAFT_D / 2, facecolor="white", edgecolor="k", lw=0.6))
    ax.plot([px, px], [py + 9, py + L - 3], color="white", lw=0.8)
    ax.text(px, py - 14, "pointer: cut out, fix on the\noutput shaft (hole = shaft)", ha="center", va="top", fontsize=7.5)

    # print-scale check
    sx, sy = 195.0, 175.0
    ax.add_patch(Rectangle((sx, sy), 100, 3, facecolor="#1b2631"))
    for k in range(0, 101, 10):
        ax.plot([sx + k, sx + k], [sy, sy - (3 if k % 50 else 5)], color="#1b2631", lw=0.6)
    ax.text(sx + 50, sy + 6, "100 mm — print at 100 % (actual size) and check this bar", ha="center", fontsize=7.5)
    ax.text(10, 200, "page 2: mirrored (0° on the left)" if mirror else "page 1: standard (0° on the right)",
            fontsize=8, color="#5a6877", va="top")
    pdf.savefig(fig)
    plt.close(fig)


with PdfPages(HERE / "protractor.pdf") as pdf:
    page(pdf, mirror=False)
    page(pdf, mirror=True)
print("wrote", HERE / "protractor.pdf")

# cropped preview of page 1 for the report (phase2/report/figures/protractor_preview.png)
from matplotlib.transforms import Bbox  # noqa: E402

PREVIEW = HERE.parents[0] / "report" / "figures" / "protractor_preview.png"


class _PngPage:
    """Stand-in for PdfPages: page() calls savefig(fig) once."""
    def savefig(self, fig):
        fig.savefig(PREVIEW, dpi=150, bbox_inches=Bbox.from_bounds(
            0.02 * PAGE_W / 25.4, 0.14 * PAGE_H / 25.4, 0.90 * PAGE_W / 25.4, 0.56 * PAGE_H / 25.4))


if PREVIEW.parent.exists():
    page(_PngPage(), mirror=False)
    print("wrote", PREVIEW)
