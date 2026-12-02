# KiCad 10 plugin

The plugin adds three buttons to the PCB editor toolbar. It drives the `kopt` binary out of process and talks to
KiCad through the IPC API, so the editor stays responsive during long routes.

| button | runs | result |
|---|---|---|
| Route (best) | `kopt route <snapshot> --preset best --no-apply --emit-edits E.json` | rips, tracks, vias and moves applied to the open board as **one undo step**, then a zone refill |
| Route (fast) | the same with `--preset fast` | |
| Check | `kopt check <snapshot> all --json` | the per-check summary in KiCad's message panel |

The plugin snapshots the **in-memory** board (unsaved edits included) with `save_as`, so your file on disk is
never written by kopt; the edits come back keyed by KiCad uuids of that board.

## Install

Requirements: KiCad 10.0.6 or later with *Preferences > Plugins > Enable KiCad API* turned on, and the `kopt`
binary.

1. Get the PCM zip: from a GitHub release (`kopt-kicad-<version>.zip`), or build it:
   `cd plugins/kicad && python3 build_pcm_zip.py` (writes `dist/kopt-kicad-0.2.0.zip`; a `kopt` binary placed in
   `plugins/kicad/plugins/bin/<os>-<arch>/` is bundled).
2. KiCad: *Plugin and Content Manager > Install from File...*, pick the zip.
3. Restart the PCB editor. KiCad builds the plugin's Python venv (`kicad-python`) in the background; the buttons
   appear when it is done.

Manual install: copy `plugins/kicad/plugins/` to `${KICAD_DOCUMENTS_HOME}/10.0/plugins/kopt/`
(Linux: `~/.local/share/KiCad/10.0/plugins/kopt/`).

## How the plugin finds `kopt`

1. `$KOPT_BIN` (must exist);
2. `kopt` on the `PATH` of the KiCad process;
3. the bundled copy `plugins/bin/<os>-<arch>/kopt[.exe]`.

kopt itself then finds `kicad-cli` and KiCad's Python as described in the README.

## Limits

- The plugin refuses edits it cannot represent (a `rip_mode` other than `none`, an outline change).
- Zone refill is a separate undo step.
- The manual verification checklist for a live KiCad session (toolbar, undo, teardrops, flips) is in
  `plugins/kicad/README.md`, together with the API facts the plugin was built against.

Tests (no KiCad needed): `python3 -m pytest plugins/kicad/tests -q`.
