#!/usr/bin/env sh
# Run python with the KiCad 10 pcbnew module. Usage: kicad_py.sh script.py [args]
# The interpreter is $KOPT_BOARD_PY (set, with a PYTHONPATH holding pcbnew, by `nix develop` in this repo or by the
# `kopt-py` wrapper's environment); without it, bin/kpy-rs finds one from a `nix build .#kopt-py -o result-py`.
if [ -n "${KOPT_BOARD_PY:-}" ]; then
  exec "$KOPT_BOARD_PY" "$@"
fi
exec "$(dirname "$0")/../bin/kpy-rs" "$@"
