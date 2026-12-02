# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""Action driver shared by the three toolbar entrypoints.

KiCad (10.0.1+) shows an IPC plugin's stdout/stderr in the editor's warning
messages (status bar, bottom right), so results are reported with print().
Usage outside KiCad: python kopt_action.py route-best|route-fast|check
"""
from __future__ import annotations

import os
import sys
import tempfile

import kopt_common as kc

ACTIONS = {"route-best": "best", "route-fast": "fast", "check": None}


def run(action: str) -> str:
    if action not in ACTIONS:
        raise kc.KoptError(f"unknown action {action!r}")
    kopt = kc.find_kopt()  # before kipy, so a missing binary is reported plainly
    import kopt_ipc
    from kipy import KiCad

    board = KiCad().get_board()
    with tempfile.TemporaryDirectory(prefix="kopt-") as tmp:
        path, note = kopt_ipc.snapshot_board(board, tmp)
        notes = [note] if note else []
        if action == "check":
            _, res = kc.run_cli(kc.check_argv(kopt, path), kc.CHECK_TIMEOUT_S)
            return "\n".join([kc.format_check_summary(res)] + notes)
        preset = ACTIONS[action]
        edits_path = os.path.join(tmp, "edits.json")
        rc, res = kc.run_cli(kc.route_argv(kopt, path, preset, edits_path), kc.ROUTE_TIMEOUT_S)
        ops = kc.edits_to_ops(kc.load_edits(kc.check_route_result(rc, res)))
        stats = kopt_ipc.apply_ops(board, ops, f"kopt route ({preset})")
        try:
            board.refill_zones()
        except Exception as e:  # routing is committed; a failed refill is only a warning
            notes.append(f"warning: zone refill failed: {e}")
        return "\n".join([kc.format_route_summary(res, stats)] + notes)


def main(action: str) -> int:
    try:
        print(run(action), flush=True)
        return 0
    except kc.KoptError as e:
        print(f"kopt: {e}", file=sys.stderr, flush=True)
        return 2
    except Exception as e:  # API/connection errors: report, never crash silently
        print(f"kopt: unexpected error: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else ""))
