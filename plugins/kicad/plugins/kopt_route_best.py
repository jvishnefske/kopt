# SPDX-License-Identifier: MIT
# Copyright (c) 2026 kopt contributors
"""KiCad IPC entrypoint: route-best (entrypoints are plain script paths, no arguments)."""
import sys

from kopt_action import main

sys.exit(main("route-best"))
