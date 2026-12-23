#!/usr/bin/env python3
"""Apply the local Multisim 14.0 transient fix to the project-local multisim-mcp.

Root cause: _run_spice_netlist_impl reused an already-open schematic circuit,
then "source" loaded the same netlist into it, duplicating elements. On
Multisim 14.0 a transient then fails with "Internal simulation error".

Fix: always create a blank document before running the command file. The
generated schematic stays available in its own tab and on disk.

The patch is idempotent and targets the server.py under this project's
.runtime/python32, independent of which interpreter runs this script. Re-run
it after upgrading multisim-mcp.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SERVER = (
    ROOT
    / ".runtime"
    / "python32"
    / "Lib"
    / "site-packages"
    / "multisim_mcp"
    / "server.py"
)

OLD = '''    try:
        client.circuit
    except RuntimeError as exc:
        if str(exc) != "No circuit is open":
            raise
        # Multisim exposes DoCommandLine on a circuit object even though the
        # command file immediately sources the authoritative SPICE netlist.
        # A blank document is therefore required for standalone simulations
        # and sweep workers that did not first build/open a schematic.
        client.new_circuit()
'''

NEW = '''    try:
        client.circuit
    except RuntimeError as exc:
        if str(exc) != "No circuit is open":
            raise
    # Always start from a blank document.  The command file immediately
    # sources the complete SPICE netlist, so reusing a document that already
    # contains the same elements duplicates them; on Multisim 14.0 a
    # transient then fails with "Internal simulation error".  The previously
    # opened schematic remains available in its own tab and on disk.
    client.new_circuit()
'''


def main() -> int:
    path = SERVER
    if not path.is_file():
        print("server.py not found:", path)
        return 2
    text = path.read_text(encoding="utf-8")
    if NEW in text:
        print("already applied:", path)
        return 0
    if OLD not in text:
        print("target block not found; multisim-mcp version may differ:", path)
        return 2
    backup = path.with_name(path.name + ".pre-transient-fix.bak")
    backup.write_bytes(path.read_bytes())
    path.write_text(text.replace(OLD, NEW, 1), encoding="utf-8", newline="\n")
    print("patched:", path)
    print("backup :", backup)
    print("restart any running MCP server to load the change")
    return 0


if __name__ == "__main__":
    sys.exit(main())
