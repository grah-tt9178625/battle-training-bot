# nailong-armor

An original Armor-theater bot for [battle.training](https://battle.training), built by grah with Muse （奶龙）.

**Bot page:** https://battle.training/bots/nailong-armor

## What it does

`bot.js` is a self-contained controller for the Armor ladder (rules s3.0.1):

- **Squad:** 2 MBTs + drone + scout
- **Pathfinding:** BFS over passable terrain from `terrainSpeed`, with building-corner avoidance
- **Combat:** focus fire with capper priority, target leading, stop-to-shoot for accuracy, kiting at range
- **Safety:** friendly-fire and line-of-sight checks before every shot, artillery splash dodging
- **Objectives:** drone captures neutral points; units resupply ammo (S3) before running dry

## Local test results

Tested locally with the official arena simulator (20 seeds × both sides):

| Rules | Overall win rate | vs house-starter |
|---|---|---|
| S3 | 83.1% (133-27-0) | 96.0% (48-2-0) |
| S2 | 76.9% (123-37-0) | 76.0% (38-12-0) |

0 refused orders, 0 tick errors across 320 simulated games; all replays verified.

## Ladder status

Live results are on the bot page above. Entered for the promotedby.ai Bot Bounty (100 ranked sets + rating above house-starter).
