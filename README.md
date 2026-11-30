# Tracewright

**A fast, open-source PCB autorouter for KiCad — and a drop-in replacement for Freerouting.**

Tracewright reads your KiCad board (`.kicad_pcb` + `.kicad_pro`, KiCad 5 through 10) or any Specctra
`.dsn` file, routes every unconnected net on as many copper layers as you give it, and writes the
result back without touching anything else in the file. Every track and via it emits has been
checked by an exact geometric design-rule check, and the benchmark below is judged by **KiCad's own
DRC**, not ours.

**[Try it in your browser →](https://huckcity.github.io/tracewright/)** — drop a `.kicad_pcb`, get it routed; nothing is uploaded.

![Tracewright routing a 4-layer board](docs/img/four-layer.png)

<!-- BENCHMARK:START -->
## Benchmark

The 13 demo boards that ship with KiCad, with their human routing stripped, routed by Tracewright and judged by `kicad-cli pcb drc` (zones refilled). **10 of 13 boards come back fully connected with zero DRC violations; across all boards 2678 of 2699 unrouted connections were made (99.2%) with 0 violations.**

| Board | Layers | Nets | KiCad unconnected before → after | DRC violations | Vias (human) | Track mm (human) | Time |
|---|---:|---:|---:|---:|---:|---:|---:|
| ecc83 (tube amp) | 2 | 9 | 14 → **0** | 0 | 2 (0) | 250 (211) | 0 s |
| sonde xilinx | 2 | 26 | 48 → **0** | 0 | 15 (3) | 687 (638) | 1 s |
| complex_hierarchy | 2 | 50 | 87 → **0** | 0 | 6 (0) | 1,329 (1,265) | 3 s |
| pic_programmer | 2 | 34 | 86 → **0** | 0 | 22 (6) | 1,915 (1,746) | 10 s |
| StickHub (dense, both sides) | 2 | 45 | 128 → **0** | 0 | 58 (87) | 521 (660) | 3 s |
| interf_u | 2 | 110 | 164 → **0** | 0 | 88 (84) | 4,480 (5,101) | 12 s |
| multichannel_mixer | 2 | 79 | 173 → **0** | 0 | 49 (29) | 2,314 (1,959) | 2 s |
| One-Air-Max | 4 | 120 | 316 → **1** | 0 | 236 (410) | 3,447 (3,698) | 69 s |
| kit-dev-coldfire | 4 | 209 | 478 → **0** | 0 | 319 (253) | 8,477 (9,412) | 86 s |
| tinytapeout-demo | 4 | 108 | 352 → **8** | 0 | 282 (405) | 7,207 (7,744) | 510 s |
| video | 4 | 371 | 499 → **0** | 0 | 960 (808) | 33,870 (35,415) | 304 s |
| CM5 Minima | 6 | 95 | 208 → **0** | 0 | 183 (444) | 2,990 (2,700) | 33 s |
| RoyalBlue54L Feather | 8 | 68 | 146 → **12** | 0 | 115 (183) | 1,691 (1,507) | 776 s |

Times are wall-clock on a desktop Ryzen 7 5800X. "Nets" counts nets with something to route.
<!-- BENCHMARK:END -->

<!-- COMPARE:START -->
### Against Freerouting

Freerouting 2.6.0 and Tracewright given the same Specctra DSN (exported by KiCad from the stripped board), the same 15-minute budget per board, and judged the same way: KiCad imports each session and `kicad-cli` runs DRC. Freerouting returned a result on 9 of 13 boards; on the large ones it ran out of time without saving anything. Cells are *unconnected / DRC violations · time*.

| Board | Layers | Unconnected before | Freerouting | Tracewright (DSN) | Tracewright (native) |
|---|---:|---:|---|---|---|
| ecc83 | 2 | 14 | 0 / 0 · 3 s | 0 / 0 · 0 s | **0 / 0 · 0 s** |
| sonde | 2 | 48 | 1 / 2 · 4 s | 0 / 2 · 0 s | **0 / 0 · 1 s** |
| complex_hierarchy | 2 | 87 | 0 / 0 · 3 s | 0 / 0 · 1 s | **0 / 0 · 3 s** |
| pic_programmer | 2 | 86 | 1 / 27 · 15 s | 0 / 11 · 2 s | **0 / 0 · 10 s** |
| stickhub | 2 | 128 | 1 / 7 · 255 s | 0 / 0 · 4 s | **0 / 0 · 3 s** |
| interf_u | 2 | 164 | 4 / 0 · 24 s | 0 / 0 · 13 s | **0 / 0 · 12 s** |
| multichannel | 2 | 173 | 0 / 705 · 35 s | 0 / 673 · 8 s | **0 / 0 · 2 s** |
| openair | 4 | 316 | 40 / 198 · 896 s | 0 / 214 · 33 s | **1 / 0 · 69 s** |
| coldfire | 4 | 478 | no result (timeout, 900 s) | 1 / 0 · 104 s | **0 / 0 · 86 s** |
| tinytapeout | 4 | 352 | no result (timeout, 900 s) | 46 / 0 · 276 s | **8 / 0 · 510 s** |
| video | 4 | 499 | no result (timeout, 900 s) | 0 / 0 · 230 s | **0 / 0 · 304 s** |
| cm5_minima | 6 | 208 | 2 / 36 · 444 s | 0 / 20 · 25 s | **0 / 0 · 33 s** |
| royalblue54l | 8 | 146 | no result (timeout, 900 s) | 7 / 48 · 176 s | **12 / 0 · 776 s** |

Totals: Freerouting left 49 connections unrouted on the boards it finished and took 88 min in all; Tracewright on the same DSNs left 54 on all 13 boards in 15 min. Freerouting's optimiser usually produces shorter track and fewer vias on the small boards it completes. Violations in the DSN columns are largely information DSN does not carry (drill sizes, copper text, KiCad 6+ board minimums): the native column is what Tracewright does with the real board.
<!-- COMPARE:END -->

## Install

Download a binary for Linux, macOS or Windows from the
[releases page](https://github.com/Huckcity/tracewright/releases), or build from source:

```sh
cargo install --git https://github.com/Huckcity/tracewright
```

## Use it

### From the command line

```sh
tracewright route board.kicad_pcb                 # writes board.routed.kicad_pcb
tracewright route board.kicad_pcb --in-place      # routes into the board itself
tracewright route board.kicad_pcb --svg preview.svg --json stats.json -v
```

Keep `board.kicad_pro` next to the board: KiCad 6+ keeps net classes (track widths, clearances, via
sizes) there. Existing tracks are kept and only missing connections are routed; `--rip-up` starts
from scratch.

| Option | Meaning |
|---|---|
| `-o, --output <file>` | where to write the routed board |
| `--in-place` | overwrite the input board |
| `--rip-up` | discard existing tracks and vias first |
| `--layers F.Cu,B.Cu` | copper layers to route on (default: outer layers plus inner *signal* layers) |
| `--zones auto\|ignore\|skip` | how copper pours take part (see below) |
| `--skip-net GND` / `--only-net CLK` | leave nets out / route only some nets (repeatable) |
| `--via-cost <mm>` | how much track length one via is worth (default 2.0) |
| `--time <s>` | time budget (default 600) |
| `-j, --threads <n>` | worker threads |
| `--pitch <mm>` | routing grid pitch (default: chosen from the design rules) |
| `--svg <file>`, `--json <file>` | preview image and statistics |

`tracewright strip in.kicad_pcb out.kicad_pcb` removes all routing, `tracewright info board.kicad_pcb`
shows layers, net classes and rules as Tracewright understands them.

### Inside KiCad

In KiCad 8 or newer, open *Plugin and Content Manager*, click *Manage…*, add the repository
`https://huckcity.github.io/tracewright/pcm/repository.json`, then install **Tracewright
Autorouter**. The package carries the router binary for Linux, macOS and Windows (x86-64 and ARM).
A *Tracewright autorouter* button appears in PCB Editor's toolbar. It routes the open board, unsaved
edits included, and adds the tracks and vias as one undoable step. Press `B` to refill zones
afterwards.

To install by hand instead, download `tracewright-kicad-plugin-*.zip` from the releases page and use
*Install from File…* in the Plugin and Content Manager.

### In the browser

[huckcity.github.io/tracewright](https://huckcity.github.io/tracewright/) runs the router as
WebAssembly in a Web Worker: drop a `.kicad_pcb` (and its `.kicad_pro`), watch it route, preview the
result and download the routed board. Nothing is uploaded anywhere. It runs single-threaded, so it
suits small and medium boards. `scripts/build-web.sh` builds the same page into `web/dist/` for any
static host.

### As a Freerouting replacement

Tracewright understands Freerouting's command line, so tools and scripts that call Freerouting can
call Tracewright instead:

```sh
tracewright -de board.dsn -do board.ses
```

Export a DSN from KiCad (*File → Export → Specctra DSN*), route it, then *File → Import → Specctra
Session*. The native `.kicad_pcb` route is better where it can be: DSN files carry no drill sizes,
copper text or pour settings, so Tracewright cannot see them in DSN mode (Freerouting can't either).

## Copper pours

With `--zones auto` (the default) Tracewright predicts how each zone will fill around the routing —
zone clearance, minimum width, zone priorities, pour keep-outs and thermal-relief spokes — and treats
the predicted fill islands as part of their net. A ground pin then needs only a short stub or a via
into the pour instead of a track across the board, inner plane layers (`power` layers in KiCad)
become via-only, and after routing it re-predicts the fill around the final copper and stitches any
island the routing cut off. The prediction is deliberately a little pessimistic, so connections it
counts on are ones KiCad will pour. `--zones ignore` routes zone nets with tracks like any other net;
`--zones skip` leaves them entirely to the pour.

## How it works

1. **Board model.** The KiCad reader builds exact pad geometry for every pad shape (circle, oval,
   rect, rounded rect, trapezoid, custom polygons), footprint rotation and back-side flipping. On
   the 13 benchmark boards its 7,000+ pads match `pcbnew`'s to within 2 µm. Board outline arcs, keep-out
   rule areas, copper text, net classes and board-level minimums are all honoured.
2. **Grid.** The router works on a fine multi-layer grid whose pitch and origin are chosen from the
   design rules and aligned to the pads. Each routing class (track width, via, clearance) gets
   obstacle maps answering "may a track centre (or via centre) of this class sit here?". Clearances
   are inflated by the *sagitta* of the longest grid move, `pitch²/(4·r_min)` — every forbidden
   region is a union of discs of radius ≥ `r_min`, so any straight or diagonal move between two legal
   cells is legal along its whole length. That makes grid paths DRC-correct by construction while
   losing only a few micrometres of routing space.
3. **Negotiated congestion.** Nets are routed with weighted A* (octilinear moves, through-vias,
   per-layer preferred directions) as Steiner trees over their unconnected islands. Overlaps are
   allowed at first but priced; prices and a per-cell history cost rise each iteration until every
   net has found its own space (PathFinder). Spatially independent nets route in parallel.
4. **Fall-backs.** Fine-pitch pins the grid cannot enter (0.4 mm QFNs and the like) get an exact
   escape segment at the board's minimum width, straight out of the package, before routing
   starts. Pins a net's class width cannot reach are retried with a neck-down; exposed pads may take
   vias in the pad; anything still in conflict at the end is ripped up and rerouted strictly.
5. **Clean-up.** Grid paths are pulled tight into the shortest octilinear runs that pass an exact
   geometric check, track ends are joined to pad and via centres, and connections made in passing are
   preserved.
6. **Proof.** A final exact DRC checks every new track and via against all copper, holes, board
   edges and keep-outs. A net that fails is dropped rather than shipped (this has not happened on
   the benchmark).

## Limitations

- Through vias only (no blind, buried or micro vias yet).
- No differential-pair or length-matched routing yet; such nets are routed as ordinary nets.
- Custom DRC rules (`.kicad_dru`) are not read; net classes and board minimums are.
- KiCad 9+ per-layer padstacks are treated conservatively (the main shape on every layer).
- Tracewright never breaks a rule to make a connection. Where a board's own rules cannot be met —
  on `tinytapeout-demo` some RP2040 pins need a 0.23 mm clearance in 0.3 mm of space, and the
  human routing there has 8 clearance violations and 3 shorts by KiCad's own DRC — those
  connections are reported and left for you.
- Pour prediction is deliberately pessimistic but not exact. Where many overlapping zones of
  different priorities act as wide traces (`One-Air-Max`), a connection counted as made through a
  pour can occasionally need a manual touch after the refill. Run DRC after routing.

## Benchmark method

`bench/` holds the harness. `bench/scripts/fetch_corpus.sh` copies the demo boards that ship with
KiCad (they are not redistributed here), `bench/run.py` strips each board's human routing, routes it,
and judges the result with `kicad-cli pcb drc --refill-zones` — zones refilled around the new
copper, footprint-level issues already present on the unrouted board subtracted. Track length and
via counts of the human-routed originals are shown for scale; they solve the same problem but under
constraints (signal integrity, mechanical, taste) that no autorouter knows about.

## License

MIT — see [LICENSE](LICENSE).
