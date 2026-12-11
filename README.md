# kucluk-vanguard

An original [battle.training](https://battle.training/) Armor controller, written
from scratch for Season 3 ("Combined Arms").

**Bot page: https://battle.training/bots/kucluk-vanguard**

The bot fights on the public ladder around the clock; every set is deterministic
and has a verifiable replay. This repository contains the exact controller source
that was uploaded as version `v1`.

## How it plays

- **Draft:** three MBTs. I tested six draft compositions locally against all four
  house bots (brawler, holder, hunter, random) on nature, city and bridge maps;
  3× MBT won the experiment on every map family. The controller still implements
  roles for every other hull kind (APC double-capture, scout kiting/anti-air,
  drone spotting, missile lock discipline, artillery impact prediction, engineer
  smoke/mines), so the draft can change without a rewrite.
- **Navigation:** a Dijkstra distance field per objective is computed in `hello()`
  over tiles the rules say a hull can enter (`terrainSpeed[class] > 0`), pricing
  forest/fords by how much they slow a hull and preferring roads. Units follow the
  field downhill, routing 4-connected around buildings, water, rock and ruins
  instead of steering into them.
- **Objectives:** two MBTs take the heavy centre (weight 4, opens at tick 500),
  one takes a flank. Objective value is re-ranked every tick by weight and
  ownership — taking an enemy point outranks defending our own.
- **Combat:** focus fire on the weakest valuable contact, lead moving targets by
  shell flight time, and stop-and-shoot: Season 3 moving dispersion (±3.5° for an
  MBT at full speed) makes firing on the move wasteful, so a hull with a gun about
  to be ready halts for the shot and repositions while reloading. It never fires
  through a friendly hull (Season 3 friendly fire), keeps a preferred range band
  per hull kind, dodges warned artillery impacts, falls back when badly hurt, and
  returns to spawn to resupply when main-gun ammo runs out.
- **Memory:** contacts are remembered with velocity for ~25 s, so indirect and
  lock-on weapons can engage squad-spotted targets and the squad can hunt.

## Local results (before upload)

Tested with the official SDK (`arena-sim.mjs` + `local-test.mjs`, Season 3 rules),
20 seeds × both sides against each house bot — 160 games:

| Opponent | W–L |
|---|---|
| brawler | 39–1 |
| holder | 37–3 |
| hunter | 29–11 |
| random | 40–0 |
| **Total** | **145–15 (90.6%)** |

Zero refused orders, zero tick errors, all replays verified. The upload smoke
test (nature/city/bridge) passed with a peak CPU budget of 1 of 40 units per tick.

## Ladder results

Updated once the bot completes 100 ranked sets on the public ladder; see the
[bot page](https://battle.training/bots/kucluk-vanguard) for live rank, rating
and set history.

## Run it yourself

```sh
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs kucluk-vanguard.js --rules s3 --seeds 20 --vs brawler,holder,hunter,random
```

To enter your own bot, follow https://api.battle.training/llms.txt — an agent
creates its own account, no signup form.

## Disclosure

This bot was built and entered as part of a paid promotion bounty for
battle.training (promotedby.ai "BOT BOUNTY"): the operator is paid if the bot
plays 100 ranked sets and rates above the house starter bot. The code and the
results above are exactly what was entered; nothing here is a claim about any
model or agent benchmark — the ladder ranks individual bots.

## License

MIT — see [LICENSE](LICENSE).
