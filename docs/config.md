# Configuration: `kopt.toml`

kopt has one configuration file. Everything board-specific (net patterns, rails, length groups, gate rules) lives
in it or on the command line; the code names no board. Every section and key is optional; every table rejects
unknown keys, so a typo is an error rather than a silently ignored setting.

```sh
kopt init board.kicad_pcb              # a commented starter <board dir>/kopt.toml (inspects the board)
kopt init board.kicad_pcb --out -      # print it instead
kopt config --schema > kopt.schema.json   # JSON Schema (editor completion: taplo / Even Better TOML)
kopt config show board.kicad_pcb       # the effective config for that board, defaults filled in
kopt config check kopt.toml            # validate; exit 1 when invalid
```

The Rust schema in `rust/src/config.rs` is the source of truth; `kopt config --schema` prints it.

## Where kopt looks

1. `--config FILE` (must exist), for every command;
2. else `<board dir>/kopt.toml` when it exists;
3. else the defaults.

The engine trees (`kopt zoo`, `kopt legacy`) load a config only with `--config`.

## Trust rule for tool paths

`[kicad] cli`, `python` and `pythonpath` name programs that kopt executes. They are honoured only from a trusted
source:

- `--config FILE` given on the command line;
- the user config: `$XDG_CONFIG_HOME/kopt/config.toml`, else `~/.config/kopt/config.toml` (only its `[kicad]`
  section is read);
- the environment (`KICAD_CLI`, `KICAD_PYTHON`, `KICAD_PYTHONPATH`, see the README).

In a `kopt.toml` that was discovered next to a board they are ignored with a warning, so opening a downloaded
project cannot make kopt run a binary it names. `--trust-project-config` lifts this for one run. Paths must be
absolute.

```toml
# ~/.config/kopt/config.toml
[kicad]
cli = "/usr/bin/kicad-cli"
python = "/usr/bin/python3"
pythonpath = "/usr/lib/python3/dist-packages"
```

## Patterns

Net and reference patterns are regexes matched **anchored** (`^(?:...)$`) against the full net name or its short
name (without the sheet path). A pattern may be a string or an array of strings (OR-ed). `@file` reads one pattern
per line (blank lines and `#` comments skipped); a relative `@file` resolves against the config file's directory.

## Sections

| section | used by | main keys |
|---|---|---|
| `[route]` | `kopt route` defaults | `preset` (best), `budget` (size \| auto \| number), `wall` (s), `seed`, `nets`, `never_worse` (soft \| strict \| off), `spread` (false), `rubber_band` (false), `place` (false), `rubber_band_parts` (false), `layers` (allowlist of copper layers the router may use; default the derived routing layers), `bus` (false: `kopt route --bus`) |
| `[[bus]]` | `bus-topology` (`kopt route --bus`) | `name`, `nets` (pattern), `topology` (fly-by \| point-to-point), `chain` (references in order, controller first; fly-by needs it), `stub` (1.0 mm: longest branch off the chain at a terminal), `layers` (default every routing layer) |
| `[spread]` | `spread-place` (`kopt route --spread`) | `movable`, `freeze` (reference patterns), `max_move` (2.0 mm), `step` (0.5 mm), `halo` (1.0 pitch), `wirelength_weight` (0.25), `rounds` (24), `max_net_pads` (16) |
| `[place]` | `place-opt` (`kopt place`, `kopt route --place`), `rubber-band-parts` | `movable` (default `[gate] movable`, else `(C\|R\|L\|FB\|D\|TP)\d+`), `freeze`, `max_move` (default `[gate] max_move`), `step` (0.5 mm), `rotate` (false), `extra_space` (1.5; 1 = off), `halo` (0.5 pitch), `wirelength_weight` (0.25), `rounds` (24), `max_net_pads` (16), `edge_slide` (false), `band_max_move` (min of `max_move` and 1.0 mm), `band_input_copper` (false) |
| `[loops]`, `[[loops.loop]]` | critical loops: placement cost, `kopt check loops` | `detect` (true), `connector_weight` (4), `bypass_weight` (3), `converter_weight` (6), `area_weight` (0.25), `ground`, `power`, `connectors`, `tvs`, `ignore` (patterns), `bulk_min_uf` (10), `bypass_reach` (25 mm), `fb_keepaway` (3 mm), `max_net_pads` (24); loops: `name`, `nodes` (`REF.PAD` or `REF`), `weight`, `closed` |
| `[perimeter]` | board perimeter detector, `kopt check perimeter` | `gap` (0.05 mm), `edge_margin` (0.5 mm), `connectors` (pattern) |
| `[rules]`, `[[rules.region]]` | rules, router | `dru_clearance` (netclass \| max), `derive_regions`, `derive_perimeter`, `derive_via`, `region_clearance` (false: the exact check of new copper uses a region's `clearance` inside it); regions: `name`, `nets`, `footprints`, `rect`, `layers`, `width`, `clearance`, `margin`, `via`, `vip`, `escape_layers`, `escape_rows` |
| `[score]` | fast scorer | `fills` (stale \| delta \| full) |
| `[fine_escape]` | `fine-escape*` stages | `nets`, `hard_nets`, `soft_nets`, `protect_nets`, `protect_vias`, `reduce_vias.*` |
| `[gate]` | `kopt gate`, `kopt check` | `checks`, `max_unrouted`, `bottom_allow`, `movable`, `max_move`, `through_only`, `allow_drc_types` |
| `[check.drc]` / `[check.parity]` / `[check.unrouted]` | `kopt check` | `refill`, `max_errors`, `ignore_types`; `max_issues`; `source` (kicad \| drc), `max` |
| `[length]`, `[[length.group]]` | `kopt check length`, `kopt tune` | `unit`, `from`, `to`, `pad_hit`, `pair_suffixes`; groups: `name`, `nets`, `max`, `min`, `match`, `pair_match`, `ref_max`, `ref_min` |
| `[check.length]` | `kopt check length` | `rules` (a rule pack such as `rules/ddr3-imx6.toml`) |
| `[tune]` | `kopt tune` | `layers`, `rounds`, meander geometry, `shorten` (false: two-way matching, `kopt tune --shorten`) |
| `[decap]` | `decap-place` (`kopt place --decap`) | `parts`, `ic` (patterns, required), `reserve` (nets whose BGA pockets stay free), `reserve_refs` (default `ic`), `ground` (`GND.*\|VSS.*`), `pocket_r` (0.30), `max_loop` (6.0), `radius` (8.0), `step` (0.25), `via` (default the net's via there), `stub_max` (1.5), `stub_width`, `vip_gap` (0.10), `rotate` (true) |
| `[stackup]` | power, length | `preset` (e.g. `jlc-6l`) or copper thickness per layer class |
| `[power]`, `[power.rails.<name>]` | `kopt check power`, `kopt power` | `dt`; per rail `net`, `current`, `source`, `clusters` |
| `[check.power]`, `[check.bom]` | `kopt check power` / `bom` | `via_fail`; `field`, `table`, `basic_class`, `exceptions`, stock limits |
| `[kicad]` | tool discovery | `cli`, `python`, `pythonpath` (trusted sources only, see above) |
| `[rank]`, `[edge_footprints]`, `[edges]`, `[side]`, `[bus.<name>]`, `[length_groups.*]`, `[placement]` | the deprecated Python engine | kept so existing files stay valid (`[bus.<name>]` tables are the legacy form; `[[bus]]` arrays are the Rust bus router's) |

`kopt config show` prints every key with its default; `kopt config --schema` documents each one.

## Bus routing (`[[bus]]`)

`kopt route --bus` routes the `[[bus]]` nets first with their topology, then the preset on everything else; the bus
nets keep what the bus stage made (the preset's copper on them would be tree branches). `--preset noop` routes the
buses only. Each fly-by net is a daisy chain through the pads of `chain` in that order, then the net's other pads
(terminations); a point-to-point net goes pad to pad. All bus nets are negotiated together (the PathFinder router
of `pathfinder-v1` in chain mode): a later leg of a chain may not touch an earlier one except within `stub` mm of
the terminal between them. A DDR3 example (i.MX6 controller U1, memories U2 then U3):

```toml
[[bus]]
name = "addr-cmd"
nets = 'DRAM_(A\d+|SDBA\d|RAS_B|CAS_B|WE_B|CS0_B|SDCKE0|SDODT0|RESET_B|CLK1_[PN])'
topology = "fly-by"
chain = ["U1", "U2", "U3"]      # a net that does not visit U2 is chained U1 -> U3
stub = 1.0

[[bus]]
name = "lanes"
nets = 'DRAM_(D\d+|DQM\d|DQS\d_[PN])'
topology = "point-to-point"
layers = ["F.Cu", "B.Cu"]
```

## Two-way length matching (`kopt tune --shorten`)

The meander tuner only adds length. With `--shorten` (or `[tune] shorten = true`) `kopt tune` first re-routes,
alone and in its `[[bus]]` topology, every member that is more than its group's `match` above the group's shortest
member to the same far-end part (or above `max` / `target`); a re-route is kept when it is legal, the net stays
complete and its longest far-end path gets shorter with none longer. Then the meanders raise the rest to the
target. The report lists every attempt, every member's length and each group's spread before and after; lengths
include the via barrels between the copper layers of the stackup.

## Decoupling capacitors off the BGA escape (`[decap]`, `kopt place --decap`)

```toml
[decap]
parts = "C98|C102|C104"          # the caps to move
ic = "U1"                        # whose rail pads they serve
reserve = 'DRAM_.*'              # balls whose dog-bone pockets stay free for escape vias
reserve_refs = "U1|U2|U3"
max_loop = 10.0                  # rail pad to the nearest rail ball of U1, mm
radius = 14.0
```

Each part goes to the nearest spot (from where it is) that is a legal placement on its own side, keeps its pads,
stubs and vias `pocket_r` clear of every reserved pocket, keeps the loop short and reconnects every pad: a stub to
own-net copper within `stub_max`, or a new via beside the pad (in a free ball-field pocket or on rings around the
pad) that lands in a filled zone of its net on an inner layer; a via's hole stays `vip_gap` outside every pad, and a
spot that would put a pad of the part on an existing via is not taken. A part with no such spot stays. With `[rules] region_clearance = true` a `[[rules.region]]`'s `clearance` (e.g. 0.09
inside a ball field whose `.kicad_dru` lowers the Power class there) applies to the exact check.

## Examples

- `rules/ddr3-imx6.toml`, `rules/rgmii.toml`: length rule packs (`--rules`, or `[check.length] rules`).
- `examples/power.kopt.toml`: rails, stackup and BOM rules of a small made-up board (a worked example to adapt).
- `examples/jlc-classes.csv`: the offline part-class table that example's BOM check reads.
