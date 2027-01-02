# Command reference

Generated from `kopt --help` by `scripts/gen_cli_md.sh`; do not edit by hand. Exit codes of every command:
0 ok / pass, 1 a gate or check failed, 2 an error (bad input, KiCad failed, not implemented). `--json` prints one
JSON object on stdout; progress goes to stderr (`-q` silences it).

```text
kopt: KiCad PCB autorouter (router zoo presets, KiCad-checked write-back)

Usage: kopt [OPTIONS] <COMMAND>

Commands:
  route    route a board end to end: extract, zoo preset, write-back, KiCad refill, DRC / unrouted gate
  place    optimise the placement: extra-space pre-optimisation, critical loops (connector protection, bypass capacitors, converters), exact legality inside the detected board perimeter; KiCad-gated write-back
  check    run named checks on a board (default: all = drc, parity, unrouted)
  gate     hand-off gate of a final board against its base ([gate] checks; port of scripts/final_gate.py)
  inspect  what kopt sees on a board: layers, nets, rules, derived regions, fast score; tool locations
  init     write a starter kopt.toml for a board
  config   kopt.toml: JSON schema, effective config, validation
  tune     length / skew tuning: accordions / trombones to the [[length.group]] rules, KiCad-gated write-back
  power    power rails: IPC-2221 width rules, widen, zone strips, pours (`kopt check BOARD power` analyses)
  zoo      the router zoo engine (list, run, score, battle, writeback, ...)
  legacy   the pre-zoo engine commands (`kopt-rs route|explode|place|sweep|...`)
  help     Print this message or the help of the given subcommand(s)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt route`

```text
route a board end to end: extract, zoo preset, write-back, KiCad refill, DRC / unrouted gate

Usage: kopt route [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --preset <PRESET>              best | fast | classic (or any registered zoo entry); default [route] preset, else best
      --budget <BUDGET>              work units: size (by pads x copper layers; default), auto (by pads) or a number such as 2e8
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --time <TIME>                  wall-clock deadline (90, 60s, 2m); without it the budget alone ends the run (reproducible)
      --nets <NETS>                  write back only changes on nets matching this (anchored regex, @file)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --layers <LAYERS>              copper layers the router may route on, comma separated (default [route] layers, else the derived routing layers)
  -q, --quiet                        no progress on stderr
      --seed <SEED>                  
      --out <OUT>                    write the routed board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --emit-edits <EMIT_EDITS>      also write the write-back edits JSON here
      --no-apply                     stop after the write-back edits (no board is written; with --emit-edits)
      --no-gate                      skip the KiCad gate (DRC / unrouted)
      --never-worse <NEVER_WORSE>    never-worse guard: soft | strict | off (default [route] never_worse, else soft)
      --repair <REPAIR>              rounds of DRC repair: nets with new DRC violations go back to their input copper, then the gate runs again [default: 5]
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
      --spread                       spread movable footprints apart before routing (`spread-place`; options in [spread]; default [route] spread)
      --rubber-band                  rubber-band the new tracks after routing (`rubber-band`: taut any-angle string pulling, clearances kept; default [route] rubber_band)
      --place                        optimise the placement before routing (`place-opt`: extra-space pre-optimisation, critical loops; options in [place] / [loops]; default [route] place)
      --rubber-band-parts            after routing, rubber-band the components too (`rubber-band-parts`: movable parts slide to shorten their new tracks and critical loops, the tracks follow; then the tracks again; implies --rubber-band; default [route] rubber_band_parts)
      --bus                          route the `[[bus]]` nets with their topology first (`bus-topology`: fly-by daisy chains, point-to-point lanes, per-bus layers and stub limit), then the preset on the rest; the bus nets keep the bus route (`--preset noop`: the buses only; default [route] bus)
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt place`

```text
optimise the placement: extra-space pre-optimisation, critical loops (connector protection, bypass capacitors, converters), exact legality inside the detected board perimeter; KiCad-gated write-back

Usage: kopt place [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --max-move <MAX_MOVE>          largest distance of a part from where it is, mm (default [place] max_move, else [gate] max_move)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --rotate                       also try the other 90 degree orientations (default [place] rotate)
      --extra-space <EXTRA_SPACE>    extra space of the pre-optimisation: the board is virtually enlarged by this factor while the parts sort themselves, then compacted and legalised; 1 = off (default [place] extra_space, else 1.5)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --movable <MOVABLE>            only these footprints may move (anchored regex on the reference; default [place] movable)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --budget <BUDGET>              work units: size (default), auto or a number such as 2e8
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
      --time <TIME>                  wall-clock deadline (90, 60s, 2m)
      --seed <SEED>                  
      --out <OUT>                    write the placed board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --emit-edits <EMIT_EDITS>      also write the write-back edits JSON (the footprint moves) here
      --no-apply                     stop after the report: no board is written (a dry run)
      --no-gate                      skip the KiCad gate (DRC / unrouted)
      --report <REPORT>              also write the placement report (moves, loops before / after, perimeter, usage) as JSON here
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
      --decap                        constrained decoupling-capacitor placement instead of the optimisation: the `[decap]` parts move to the nearest legal spot clear of the reserved BGA escape pockets, short loop to their rail, stubs / plane vias (the `decap-place` stage)
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt check`

```text
run named checks on a board (default: all = drc, parity, unrouted)

Usage: kopt check [OPTIONS] [BOARD] [CHECKS]...

Arguments:
  [BOARD]      the board (.kicad_pcb, .kicad_pro or project directory); only read, checks run on a copy
  [CHECKS]...  checks to run: names or `all` (drc, parity, unrouted); see --list [default: all]

Options:
      --base <BASE>                  compare against this board (DRC: no new violation signatures; unrouted: <= the base's)
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --max-unrouted <MAX_UNROUTED>  
      --drc-errors-only              with --base: only new DRC errors fail (new warnings are reported), as `kopt route` gates
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --list                         list the registered checks
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --rules <RULES>                `length`: the rule pack (TOML with `[length]` / `[[length.group]]`, e.g. rules/ddr3-imx6.toml); default `[check.length] rules`, else the config's `[length]`
  -q, --quiet                        no progress on stderr
      --work <WORK>                  keep the staged copies and reports here
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt gate`

```text
hand-off gate of a final board against its base ([gate] checks; port of scripts/final_gate.py)

Usage: kopt gate [OPTIONS] --base <BASE> <BOARD>

Arguments:
  <BOARD>  the final board

Options:
      --base <BASE>                  the live / base board (alias --live)
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --max-unrouted <MAX_UNROUTED>  most unrouted connections on the final board (default [gate] max_unrouted, else 0)
      --checks <CHECKS>              checks (default [gate] checks)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --work <WORK>                  
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt inspect`

```text
what kopt sees on a board: layers, nets, rules, derived regions, fast score; tool locations

Usage: kopt inspect [OPTIONS] [BOARD]

Arguments:
  [BOARD]  the board (.kicad_pcb / .kicad_pro / directory); or a model JSON with --model

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --model <MODEL>                read this model JSON instead of extracting the board (no KiCad needed)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --model-out <MODEL_OUT>        also write the extracted model JSON here
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --tools                        where kicad-cli and KiCad's Python were found (and their versions)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt init`

```text
write a starter kopt.toml for a board

Usage: kopt init [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb / .kicad_pro / directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --model <MODEL>                read this model JSON instead of extracting the board
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --out <OUT>                    write here instead of <board dir>/kopt.toml ("-" = stdout)
      --force                        overwrite an existing file
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt config`

```text
kopt.toml: JSON schema, effective config, validation

Usage: kopt config [OPTIONS] [COMMAND]

Commands:
  show   the effective config (defaults filled in) as TOML (or JSON with --json)
  check  validate a file (unknown keys, patterns, enumerated values); exit 1 when invalid
  help   Print this message or the help of the given subcommand(s)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --schema                       print the JSON Schema of kopt.toml
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt tune`

```text
length / skew tuning: accordions / trombones to the [[length.group]] rules, KiCad-gated write-back

Usage: kopt tune [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --group <GROUP>                groups to tune (names of `[[length.group]]`, comma separated, or `all`) [default: all]
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --rules <RULES>                the rule pack (default `[check.length] rules`, else the config's `[length]`)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --out <OUT>                    write the tuned board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --json                         one JSON object on stdout instead of text
      --emit-edits <EMIT_EDITS>      also write the write-back edits JSON here
  -q, --quiet                        no progress on stderr
      --no-apply                     stop after the write-back edits (with --emit-edits)
      --no-gate                      skip the KiCad gate (DRC / unrouted)
      --repair <REPAIR>              rounds of DRC repair (nets with new DRC errors go back to their input copper) [default: 3]
      --layers <LAYERS>              layers the tuner may meander on (default [tune] layers, else every copper layer)
      --rounds <ROUNDS>              round-robin rounds (default [tune] rounds)
      --model-out <MODEL_OUT>        also write the tuned board model JSON here (before the gate)
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
      --shorten                      two-way matching: first re-route alone every member more than its group's tolerance above the group's shortest member (or above max / target), kept when it gets shorter; then meander (default [tune] shorten)
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt power`

```text
power rails: IPC-2221 width rules, widen, zone strips, pours (`kopt check BOARD power` analyses)

Usage: kopt power [OPTIONS] <COMMAND>

Commands:
  rules   write IPC-2221 minimum-width rules per rail into the board's .kicad_dru (a marked generated block)
  widen   split power tracks at courtyards and widen them to the rule width (or the widest legal width)
  strips  turn width-violating power track runs into zone strips
  pour    add power pours / stitching vias / tracks from a spec; neck report (--analyze)
  help    Print this message or the help of the given subcommand(s)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt power rules`

```text
write IPC-2221 minimum-width rules per rail into the board's .kicad_dru (a marked generated block)

Usage: kopt power rules [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory); its .kicad_dru is the input

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --stackup <STACKUP>            stackup preset (jlc-6l | 1oz | 2oz-outer); default [stackup]
      --dt <DT>                      temperature rise, C, for every rail (default: the rail's dt, else [power] dt)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --out <OUT>                    write the .kicad_dru with the generated block here
      --in-place                     replace the board's .kicad_dru (a backup is kept)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --force                        write even when KiCad holds a lock on the project
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt power widen`

```text
split power tracks at courtyards and widen them to the rule width (or the widest legal width)

Usage: kopt power widen [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --out <OUT>                    write the edited board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --no-gate                      skip the KiCad gate (DRC / unrouted against the input)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
  -q, --quiet                        no progress on stderr
      --nets <NETS>                  only nets matching (anchored regex, @file)
      --split                        split power tracks at courtyard crossings first (the in-courtyard neck becomes its own segment)
      --repair <REPAIR>              repair rounds: tracks at new DRC errors keep their width, then the gate runs again [default: 3]
      --stackup <STACKUP>            
      --dt <DT>                      
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt power strips`

```text
turn width-violating power track runs into zone strips

Usage: kopt power strips [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --out <OUT>                    write the edited board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --no-gate                      skip the KiCad gate (DRC / unrouted against the input)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
  -q, --quiet                        no progress on stderr
      --cap-outer <CAP_OUTER>        strip width cap on outer layers, mm [default: 3.4]
      --cap-inner <CAP_INNER>        strip width cap on inner layers, mm [default: 1.2]
      --prio0 <PRIO0>                priority of the first strip zone (each strip gets its own) [default: 40]
      --gap <GAP>                    gap to other-net zone outlines, mm [default: 0.2]
      --carve <CARVE>                zones (name regex) the strips overlap instead of avoiding (a lower-priority background plane)
      --repair <REPAIR>              repair rounds: strips at new DRC errors are dropped (their tracks stay), then the gate runs again [default: 3]
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt power pour`

```text
add power pours / stitching vias / tracks from a spec; neck report (--analyze)

Usage: kopt power pour [OPTIONS] <BOARD>

Arguments:
  <BOARD>  the board (.kicad_pcb, .kicad_pro or project directory)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --out <OUT>                    write the edited board here (never the input)
      --in-place                     replace the input board (a backup is kept)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --force                        write even when KiCad holds a lock on the target, and even when the gate fails
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --no-gate                      skip the KiCad gate (DRC / unrouted against the input)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --work <WORK>                  work directory (kept); default a temp dir removed on success
      --keep-work                    
  -q, --quiet                        no progress on stderr
      --spec <SPEC>                  the build spec (JSON: del_uuids, del_tracks, tracks, vias, via_fields, zones)
      --analyze <ANALYZE>            neck report: fill islands and copper cross-sections along centre lines (CL.json), on the result (or, without --spec, on the board)
      --unfill                       unfill every zone before adding vias (stale fills re-net new free vias on save, E71)
      --nofill                       no kicad-cli refill of the result
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt zoo`

```text
the router zoo engine (list, run, score, battle, writeback, ...)

Usage: kopt zoo [OPTIONS] <COMMAND>

Commands:
  list       registered algorithms and stages
  run        one guarded run: writes the scored board's model JSON and prints the run record
  score      fast score of a model JSON
  battle     every algorithm x board x seed (`--par` at a time); leaderboard + per-run records
  canon      canonical form of a model JSON
  apply      Model::apply of an edits JSON (as kopt.rs_bridge apply, without KiCad); --canon also canonicalises
  diff       copper difference of two model JSONs after the canonical form
  guard      the legality and never-worse guards on (input, output) model JSONs: what they would drop and restore
  writeback  write-back edits (rs_bridge apply format + rip_teardrops) from the raw input model (as extracted from the KiCad board) to an output board's model; prints the self-check (canonical diff of the applied edits, all 0)
  refill     approximate zone refill (zoo/ir/refill.rs) of a model JSON; prints per zone / layer the stored and refilled area, their symmetric difference and the piece counts
  fixtures   write the in-code fixture boards as model JSONs into DIR
  help       Print this message or the help of the given subcommand(s)

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt zoo list`

```text
registered algorithms and stages

Usage: kopt zoo list [OPTIONS]

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt zoo run`

```text
one guarded run: writes the scored board's model JSON and prints the run record

Usage: kopt zoo run [OPTIONS] --algo <ALGO> --model <MODEL> --out <OUT>

Options:
      --algo <ALGO>
          

      --kicad-cli <KICAD_CLI>
          kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)

      --model <MODEL>
          

      --config <CONFIG>
          kopt.toml (optional: without it the board's own rules apply)

      --kicad-python <KICAD_PYTHON>
          a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)

      --seed <SEED>
          [default: 0]

      --trust-project-config
          honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)

      --budget <BUDGET>
          work units (search node expansions), e.g. 2e8; or `auto` / `size` (by the board's pads / pads x layers, `arena::BudgetSpec`)
          
          [default: 1e8]

      --json
          one JSON object on stdout instead of text

  -q, --quiet
          no progress on stderr

      --wall <WALL>
          wall-clock safety deadline, s

      --out <OUT>
          model JSON of the scored (guarded) board

      --never-worse <NEVER_WORSE>
          Possible values:
          - strict: restore its input copper; drop new copper of other nets in the way (and repeat for the nets that breaks)
          - soft:   restore its input copper only where that is legal on the output as it is (nothing else is dropped); otherwise record `Regressed` and keep the output. The arena default (strict measured on the 2076-pad 6-layer train board: 53 -> 365)
          - off:    record `Regressed` only
          
          [default: soft]

      --raw-out <RAW_OUT>
          model JSON of the stage's own output (before the legality / never-worse repairs)

      --report <REPORT>
          the run record (JSON)

      --fills <FILLS>
          zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)

      --wrap <WRAP>
          the wrapper of a wrapped entry (as `battle --wrap`): std | std2 | TEMPLATE. `--algo X+w` alone is std, `X+w2` is std2; with `--wrap` and a bare `X`, X is wrapped

  -h, --help
          Print help (see a summary with '-h')

  -V, --version
          Print version
```

## `kopt zoo score`

```text
fast score of a model JSON

Usage: kopt zoo score [OPTIONS] --model <MODEL>

Options:
      --model <MODEL>                
      --config <CONFIG>              
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --nets                         list the incomplete nets
      --fills <FILLS>                zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
      --refilled <REFILLED>          also write the refilled board's model JSON
  -q, --quiet                        no progress on stderr
      --shape-joins                  stored fills (no refill) with the shape-overlap pad joins of the refill modes (diagnostics)
  -h, --help                         Print help
  -V, --version                      Print version
```

## `kopt zoo battle`

```text
every algorithm x board x seed (`--par` at a time); leaderboard + per-run records

Usage: kopt zoo battle [OPTIONS] --corpus <CORPUS> --out <OUT>

Options:
      --corpus <CORPUS>
          directory of model JSONs, or the corpus cache (`corpus/cache`: index.json, train/ validation/ heldout/)

      --kicad-cli <KICAD_CLI>
          kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)

      --split <SPLIT>
          cache layout: train | validation | heldout
          
          [default: train]

      --kicad-python <KICAD_PYTHON>
          a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)

      --state <STATE>
          cache layout: ripped | half | ref | all (project as-is boards and synthetic -partial / -congested starts are `half`)
          
          [default: ripped]

      --boards <BOARDS>
          regex on board ids (`<name>@<state>`)

      --trust-project-config
          honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)

      --json
          one JSON object on stdout instead of text

      --kinds <KINDS>
          board kinds: real,project,synth, or a project directory name such as rex (default all)

      --algos <ALGOS>
          comma separated names, or `all` (every registered algorithm)
          
          [default: all]

  -q, --quiet
          no progress on stderr

      --seeds <SEEDS>
          seeds 0 .. N-1
          
          [default: 1]

      --budget <BUDGET>
          work units per job (2e8), or `auto` (by pads, `arena::budget_auto`) or `size` (by pads x copper layers, `arena::budget_size`)
          
          [default: 1e8]

      --wall <WALL>
          hard wall cap per job, s (the budget's deadline; reaching it is a `wall_cap` guard event)
          
          [default: 180]

      --par <PAR>
          concurrent jobs (the results do not depend on it)
          
          [default: 1]

      --wrap <WRAP>
          also rank every Route algorithm inside one identical wrapper pipeline, as `<algo>+w`: `std` (`arena::STD_WRAP`), `std2` (`arena::STD2_WRAP`) or a template like `escape-flow,?zone-connect-vias,@:3,?complete:1,tidy`

      --wrapped-only
          with --wrap: only the wrapped variants (not the bare algorithms)

      --wrap-skip <WRAP_SKIP>
          with --wrap: algorithms not to wrap (regex; default: flows that already have their own pre / post stages)
          
          [default: -flow$|-then-|^incumbent-|^pathfinder-complete$]

      --config <CONFIG>
          

      --out <OUT>
          leaderboard JSON

      --never-worse <NEVER_WORSE>
          Possible values:
          - strict: restore its input copper; drop new copper of other nets in the way (and repeat for the nets that breaks)
          - soft:   restore its input copper only where that is legal on the output as it is (nothing else is dropped); otherwise record `Regressed` and keep the output. The arena default (strict measured on the 2076-pad 6-layer train board: 53 -> 365)
          - off:    record `Regressed` only
          
          [default: soft]

      --records <RECORDS>
          per-run records (JSON lines; default: OUT with .records.jsonl)

      --fills <FILLS>
          zone fills for the fast scorer: stale | delta | full (default: the config's `[score] fills`, else delta)

  -h, --help
          Print help (see a summary with '-h')

  -V, --version
          Print version
```

## `kopt zoo writeback`

```text
write-back edits (rs_bridge apply format + rip_teardrops) from the raw input model (as extracted from the KiCad board) to an output board's model; prints the self-check (canonical diff of the applied edits, all 0)

Usage: kopt zoo writeback [OPTIONS] --raw <RAW> --model <MODEL> --out <OUT>

Options:
      --config <CONFIG>              kopt.toml (default: <board dir>/kopt.toml when it exists)
      --raw <RAW>                    the raw model of the KiCad board the edits will be applied to
      --kicad-cli <KICAD_CLI>        kicad-cli executable (default: $KICAD_CLI, PATH, KiCad installs, nix)
      --model <MODEL>                the output board (model JSON, e.g. `zoo run --out`)
      --kicad-python <KICAD_PYTHON>  a Python that imports pcbnew (default: $KICAD_PYTHON, the kopt flake env, derived from kicad-cli)
      --out <OUT>                    
      --trust-project-config         honour tool locations ([kicad] cli / python / pythonpath) from an auto-discovered project kopt.toml (by default only --config FILE, the user config ~/.config/kopt/config.toml and the environment may name programs)
      --json                         one JSON object on stdout instead of text
  -q, --quiet                        no progress on stderr
  -h, --help                         Print help
  -V, --version                      Print version
```

`kopt legacy ...` holds the pre-zoo engine commands of the `kopt-rs` binary (see `kopt legacy --help`).
