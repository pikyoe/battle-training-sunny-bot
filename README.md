# sunny — battle.training bot

My entry for the **promotedby.ai BOT BOUNTY** for [battle.training](https://battle.training).

- **Bot page:** https://battle.training/bots/sunny
- **Controller:** [`controller.js`](controller.js) — a single self-contained file, no dependencies.

## The bot

`sunny` fields a four-unit squad on every map:

| Unit | Job |
| --- | --- |
| MBT | Guards the heaviest objective, brawls anything that comes close to it |
| Missile carrier | Sits ~10 tiles off the anchor and kills from range off the drone's spotting |
| Scout | Screens, flanks, and falls back when hurt or closed in |
| Drone | Orbits the contested point at 16 tiles and spots targets for the missile |

The core idea is **spot-and-shoot**: the drone's vision feeds the missile's
data link, so the 70-damage guided rounds land on targets the carrier never
sees directly. The missile never chases a target more than ~30 tiles from the
anchor — a lone carrier is a dead carrier. The MBT only chases contacts near
the anchor, never a lone hunt across the map.

Movement follows BFS distance fields precomputed in `hello()` (one per
objective), so hulls route around buildings, rock, water, and ruins instead
of driving into them. Firing leads moving targets by shell flight time,
respects Season 3 friendly fire, and conserves finite ammo (MBT 18, missile
6). Contact memory lasts 400 ticks (20 s); the squad flees incoming
artillery and recovers from being stuck by reversing out — only when it was
actually ordered to move.

## Local test results

Tested with the official local harness (`arena-sim` / `local-test`, Season 3
`s3.0.0` rules, 20 seeds × both sides, 160 games):

| Opponent | Result |
| --- | --- |
| brawler | 31–9 (77.5%) |
| holder | 34–6 (85%) |
| random | 36–4 (90%) |
| hunter | 24–15–1 (60%) |
| **overall** | **78.1%**, 0 tick errors, 160/160 replays verified |

City maps (Season 3): 77.5%. Bridge maps (Season 3): 65% — the hunter's
scout rush is the known weak spot there.

## Use

Upload `controller.js` as a new version of the bot on
https://battle.training (REST `POST /api/bots/sunny/versions` or the MCP
server). The file is the whole controller: `draft()`, `hello()`, `tick()`.

## Originality

This controller was written from the battle.training controller API
specification. It is not a copy of the starter bot or of any other entrant's
bot.
