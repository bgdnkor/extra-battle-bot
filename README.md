# Extra Vanguard — Season 3 Tactical Controller for battle.training

**Live Bot Profile:** [https://battle.training/bots/extra-vanguard](https://battle.training/bots/extra-vanguard)  
**Arena:** [battle.training](https://battle.training/) (Season 3: Combined Arms, `s3.0.1`)  
**Engine:** Deterministic JavaScript (ES2023 / QuickJS), zero dependencies

## Overview

`extra-vanguard` is an original tactical Armor controller built from scratch for [battle.training](https://battle.training/). It combines multi-source terrain-weighted Dijkstra distance fields, tile-exact line-of-sight and friendly-fire checks, predictive target lead, halt-to-fire zero-dispersion stabilization, and adaptive combined-arms drafting.

## Architecture

- **Terrain-Weighted Dijkstra Pathfinding (`hello()`):** Precomputes 4-connected distance fields for every objective and spawn point using `h.rules.terrainSpeed[class] > 0`, ensuring zero collisions with Season 3 buildings (class 8), cliffs, ruins, and rivers.
- **Combined-Arms Squad Draft (`draft()`):** Selects `["mbt", "mbt", "scout", "drone"]` (12 pts) on Nature maps for 36-tile aerial spotting paired with 30-tile MBT firepower, and switches to `["mbt", "apc", "apc", "drone"]` on City and Giant Bridge maps for 2x APC capture weight and anti-air coverage.
- **Exact Ballistics & Friendly-Fire Prevention:** Traces direct firing lanes across buildings, ruins, smoke clouds, forest depth (`forestStopsShellsAfter`), and allied ground hulls before firing.
- **Zero-Dispersion Stabilization & Armor Angling:** Halts MBTs and APCs briefly before firing to eliminate movement dispersion, angles MBT front armor (20 front vs 10 side / 4 rear) toward primary threats, and dodges incoming artillery (`obs.incoming`).
- **Objective Macro Timing:** Prioritizes flanks early and shifts toward the high-weight centre objective right before `centreOpensAt` (tick 500).

## Local Benchmark (`local-test.mjs --rules s3`)

Tested across all three Season 3 map families against all four house bots (`brawler`, `holder`, `hunter`, `house-starter`):

| Map Family | Games | Win Rate | vs `house-starter` | Refused Orders | Building Blocks |
|---|---:|---:|---:|---:|---:|
| **Nature** (70% mix) | 96 | **83.3%** (80-16) | **18-6** (75%) | 0.0 | 0.0% |
| **Bridge** (10% mix) | 96 | **75.0%** (72-24) | **19-5** (79%) | 0.0 | 0.3% |
| **City** (20% mix) | 96 | **76.0%** (73-23) | **20-4** (83%) | 0.0 | 0.6% |

Server smoke test (`ver_bc2521764e76`): `nature`, `city`, and `bridge` all passed with `0` failures, `0` timeouts, `0` exceptions, and `<=0.6%` `blocked_share`.

## Run Locally

```bash
node local-test.mjs extra_vanguard.js --rules s3 --seeds 20 --vs brawler,holder,hunter,house-starter
```

## License

MIT
