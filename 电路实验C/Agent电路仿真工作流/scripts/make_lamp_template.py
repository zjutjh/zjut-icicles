#!/usr/bin/env python3
"""把本地虚拟白炽灯模板改成教材参数（220 V / 25 W）。

Multisim 的交互式白炽灯在交流分析里等效为 R = U_rated^2 / P_rated。
这里保留白炽灯符号，把内部模型写成同一电阻值的两端子子电路，
使 .ms14 在 Multisim 中可正常仿真（等价于教材 220 V/25 W 的灯）。
"""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACK = ROOT / ".runtime" / "component-pack-14.0"
R_LAMP = 220.0 ** 2 / 25.0

SIMPLE = (
    "&amp;ASCx%p %t1 %t2 Bulb%p\n"
    ".subckt Bulb%p 1 2\n"
    f"R1 1 2 {R_LAMP:g}\n"
    ".ends\n"
)


def patch_element(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    # 1) 所有交互模型块 -> 两端子电阻子电路（含 CiaCollString 里的仿真模型）
    pattern = re.compile(r"\* !!!BEGIN-INTERACT.*?\.ends", re.S)
    block = ("x%p %t1 %t2 Bulb%p\n"
             ".subckt Bulb%p 1 2\n"
             f"R1 1 2 {R_LAMP:g}\n"
             ".ends")
    text, count = pattern.subn(block, text)
    # 2) 型号名与显示文本
    text = text.replace("&amp;ASC5V_1W", "&amp;ASC220V_25W")
    text = text.replace("&amp;ASC 1W 5V Lamp", "&amp;ASC 25W 220V Lamp")
    path.write_text(text, encoding="utf-8")
    print(path.name, "interactive blocks replaced:", count)


def patch_symbol(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    before = text.count("&amp;ASC5V_1W")
    text = text.replace('Output="&amp;ASC5V_1W"', 'Output="&amp;ASC220V 25W"')
    text = text.replace("&amp;ASC5V_1W", "&amp;ASC220V_25W")
    path.write_text(text, encoding="utf-8")
    print(path.name, "value labels replaced:", before)


if __name__ == "__main__":
    patch_element(PACK / "lamp_element.xml")
    patch_symbol(PACK / "sym_lamp.xml")
