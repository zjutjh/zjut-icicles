#!/usr/bin/env python3
"""Run the v1.3.1 overlay tool with its tools/ directory on sys.path.

The embeddable Python uses a ._pth file, which ignores PYTHONPATH. This
wrapper keeps the local runtime free of permanent path edits.

Usage:
    .runtime\\python32\\python.exe scripts\\run_overlay.py --pack ... --source ... \
        --refdes U1 --kind DFF8 --identity-token 7474N --force
"""

from __future__ import annotations

import os
import runpy
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(ROOT, ".runtime", "src", "multisim-mcp-1.3.1-git", "tools")
TARGET = os.path.join(TOOLS, "overlay_local_component_pack.py")

if not os.path.isfile(TARGET):
    raise SystemExit("overlay tool not found: %s" % TARGET)

sys.path.insert(0, TOOLS)
sys.argv = [TARGET, *sys.argv[1:]]
runpy.run_path(TARGET, run_name="__main__")
