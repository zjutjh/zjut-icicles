#!/usr/bin/env python3
"""Re-place the 3.5 schematics on a clean textbook grid and re-render them.

Component anchors are the symbol origin (the `x, y` that
``list_component_positions`` reports).  Pin offsets measured from the built
symbols:

  R horizontal : (+36, +54)  (+81, +54)
  R vertical   : (+54, -36)  (+54,  +9)
  C vertical   : (+63, -72)  (+63, -27)
  C horizontal : (-72, -63)  (-27, -63)
  V vertical   : (+63, +36)  (+63, +90)
  GND          : (+54, +36)
  XSC1         : A(+54,+126) B(+90,+126) C(+63,+126) D(+99,+126)
                 T(+153, +81) G(+153, +90)

NOTE: Multisim caches an already-open design, so every render MUST go to a
file path that has never been opened in this session.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

from multisim_mcp import component_placement as cp
from multisim_mcp import server

ROOT = Path(__file__).resolve().parents[1]
SCH = ROOT / "runs" / "exp_dynamic" / "schematics"

# 图 3-5-1：V1 上端 (126,153)、R1 两端 (306,153)/(351,153)、C1 上端 (630,153)
# 地线 y=207
LAYOUT_351 = {
    "V1": (63, 117),
    "R1": (270, 99),
    "C1": (567, 225),
    "0": (396, 171),
    "XSC1": (900, 27),
}

# 图 3-5-4：V1 上端 (126,153)、C1 两端 (306,153)/(351,153)、R1 上端 (630,153)
LAYOUT_354 = {
    "V1": (63, 117),
    "C1": (378, 216),
    "R1": (576, 189),
    "0": (396, 171),
    "XSC1": (900, 27),
}

LAYOUTS = {"351": LAYOUT_351, "354": LAYOUT_354}


def main() -> int:
    codec = cp._codec()
    stamp = time.strftime("%H%M%S")
    which = sys.argv[1:] or list(LAYOUTS)
    for tag in which:
        src = SCH / f"circuit_{tag}.ms14"
        dst = SCH / f"circuit_{tag}_{stamp}.ms14"
        res = cp.set_component_positions(
            str(src), LAYOUTS[tag], str(dst), overwrite=True, codec=codec,
            mode="absolute", anchor="origin", snap=0,
        )
        print(tag, "overlaps_after:", res.get("overlaps_after"))
        info = server.client.open_circuit(str(dst))
        print("   opened:", info.get("file"), info.get("name"))
        png = SCH / f"circuit_{tag}_{stamp}.png"
        server.client.get_circuit_image(str(png), 0)
        print("   rendered", png.name, png.stat().st_size)
    return 0


if __name__ == "__main__":
    sys.exit(main())
