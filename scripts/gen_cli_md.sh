#!/bin/sh
# Regenerate docs/cli.md from the binary's own --help. Usage: scripts/gen_cli_md.sh [path/to/kopt] > docs/cli.md
set -eu
K=${1:-rust/target/release/kopt}
h() { echo; echo "## \`kopt $*\`"; echo; echo '```text'; "$K" "$@" --help; echo '```'; }
cat <<'HEAD'
# Command reference

Generated from `kopt --help` by `scripts/gen_cli_md.sh`; do not edit by hand. Exit codes of every command:
0 ok / pass, 1 a gate or check failed, 2 an error (bad input, KiCad failed, not implemented). `--json` prints one
JSON object on stdout; progress goes to stderr (`-q` silences it).

```text
HEAD
"$K" --help
echo '```'
for c in route place check gate inspect init config tune; do h $c; done
h power; for c in rules widen strips pour; do h power $c; done
h zoo; for c in list run score battle writeback; do h zoo $c; done
echo
echo '`kopt legacy ...` holds the pre-zoo engine commands of the `kopt-rs` binary (see `kopt legacy --help`).'
