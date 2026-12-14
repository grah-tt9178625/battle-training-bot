// nailong-armor — an original battle.training Armor controller (Season 2 + Season 3 aware).
//
// Draft: 2 MBT + drone + scout (12 pts). The drone spots at 36 tiles so the MBTs can engage
// at their full 30-tile range with intel; the scout grabs a flank objective early and handles
// enemy drones (anti-air); the two MBTs focus-fire one target at a time.
//
// Tactics implemented:
//  - BFS distance fields (precomputed in hello, refreshed staggered in tick) for terrain-legal
//    movement: passability read from rules.terrainSpeed[class] > 0, 4-connected descent so hulls
//    never slip diagonally between corner-touching buildings.
//  - Focus fire: one shared priority target, chosen by threat x vulnerability x range.
//  - Target leading from contact heading/speed refined by observed position deltas.
//  - Stop-to-shoot: halt before firing to kill move dispersion (Season 3); front armor to threat.
//  - Kiting band: MBTs hold 20-28 tiles from the focus target, reversing out when crowded.
//  - Friendly-fire lane check (Season 3), line-of-sight height sampling before firing.
//  - Artillery dodge on obs.incoming; objective play with score-aware endgame behaviour.
//  - MBT resupply trip when ammunition runs dry (Season 3 finite ammo).

const FP = 65536;
const FULL = 4096;
const TAU = Math.PI * 2;

let R, MAP, SIDE, W, H;
let passGrid;            // Uint8Array W*H, 1 = hull may enter
let fields = {};         // key -> Int32Array distance field
// (all BFS fields are static, precomputed in hello)
let holdTiles = [];      // per objective: ranked hold positions [{x,y}]
let mySpawn, foeSpawn;
let memory = new Map();  // enemy id -> {x,y,vx,vy,tick,kind,hpFrac}
let unitState = new Map(); // my unit id -> {goalKey, goalTx, goalTy, unstick, holdIdx, patrol}
let focusId = 0;
let lastSay = -100;

function clamp(v, a, b) { return v < a ? a : v > b ? b : v; }
function dist(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / TAU) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function tileOf(v) { return Math.floor(v / FP); }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}
function nearestPassable(tx, ty) {
  if (passableTile(tx, ty)) return [tx, ty];
  for (let r = 1; r <= 6; r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      if (passableTile(tx + dx, ty + dy)) return [tx + dx, ty + dy];
    }
  }
  return [tx, ty];
}
function bfsField(tx, ty) {
  const f = new Int32Array(W * H).fill(-1);
  const [sx, sy] = nearestPassable(tx, ty);
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  const s = sy * W + sx;
  f[s] = 0; q[qt++] = s;
  while (qh < qt) {
    const c = q[qh++];
    const cx = c % W, cy = (c / W) | 0;
    const d = f[c] + 1;
    if (cx > 0 && f[c - 1] < 0 && passGrid[c - 1]) { f[c - 1] = d; q[qt++] = c - 1; }
    if (cx < W - 1 && f[c + 1] < 0 && passGrid[c + 1]) { f[c + 1] = d; q[qt++] = c + 1; }
    if (cy > 0 && f[c - W] < 0 && passGrid[c - W]) { f[c - W] = d; q[qt++] = c - W; }
    if (cy < H - 1 && f[c + W] < 0 && passGrid[c + W]) { f[c + W] = d; q[qt++] = c + W; }
  }
  return f;
}
function getField(key, tx, ty) {
  let f = fields[key];
  if (!f) { f = bfsField(tx, ty); fields[key] = f; }
  return f;
}
// heading (angle units) that descends the field from (x,y); falls back to direct bearing
function fieldHeading(f, x, y, gx, gy) {
  const tx = tileOf(x), ty = tileOf(y);
  const here = f[ty * W + tx];
  if (here > 0) {
    let bx = tx, by = ty, bd = here;
    const cand = [[tx - 1, ty], [tx + 1, ty], [tx, ty - 1], [tx, ty + 1]];
    for (const [cx, cy] of cand) {
      if (cx < 0 || cy < 0 || cx >= W || cy >= H) continue;
      const d = f[cy * W + cx];
      if (d >= 0 && d < bd) { bd = d; bx = cx; by = cy; }
    }
    if (bx !== tx || by !== ty) return angleTo(x, y, bx * FP + FP / 2, by * FP + FP / 2);
  }
  return angleTo(x, y, gx, gy);
}
function groundH(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return 0;
  return MAP.heights[ty * W + tx];
}
// approximate shell/LOS clearance: sample heights along the line; blocked if terrain rises
// above the eye-to-target line, or a ruin/building tile is crossed below roof height.
function losClear(u, tx, ty) {
  const spec = R.units[u.kind];
  const eye = groundH(tileOf(u.x), tileOf(u.y)) + (spec.eyeHeight || 5);
  const tgt = groundH(tileOf(tx), tileOf(ty)) + 3;
  const d = dist(u.x, u.y, tx, ty);
  const steps = Math.max(2, Math.floor(d / (FP * 0.8)));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const px = u.x + (tx - u.x) * t, py = u.y + (ty - u.y) * t;
    const ptx = tileOf(px), pty = tileOf(py);
    if (ptx < 0 || pty < 0 || ptx >= W || pty >= H) continue;
    const lineH = eye + (tgt - eye) * t;
    const terr = MAP.terrain[pty * W + ptx];
    if ((terr === 6 || terr === 8) && groundH(ptx, pty) > lineH - 2) return false;
    if (groundH(ptx, pty) > lineH + 4) return false;
  }
  return true;
}
function laneClear(u, tx, ty, friends) {
  if (!R.friendlyFire) return true;
  const dx = tx - u.x, dy = ty - u.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return true;
  for (const f of friends) {
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const t = ((f.x - u.x) * dx + (f.y - u.y) * dy) / len2;
    if (t < 0.08 || t > 0.97) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(f.x, f.y, px, py) < FP * 1.3) return false;
  }
  return true;
}
function steerToward(u, spec, want, order, speedFrac) {
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  const ad = Math.abs(d);
  order.throttle = Math.round(FP * speedFrac * (ad > 700 ? 0.25 : ad > 350 ? 0.6 : 1));
}
function moveTo(u, spec, order, gx, gy, key, speedFrac) {
  const st = unitState.get(u.id);
  const f = key ? fields[key] : null;
  let want;
  if (f) want = fieldHeading(f, u.x, u.y, gx, gy);
  else want = angleTo(u.x, u.y, gx, gy);
  // obstacle fan: try the wanted heading, then fan out; never drive at an impassable tile
  const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024];
  let chosen = want, ok = false;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * TAU;
    if (passableTile(tileOf(u.x + Math.cos(rad) * FP * 1.6), tileOf(u.y + Math.sin(rad) * FP * 1.6))) { chosen = a; ok = true; break; }
  }
  if (!ok) { order.throttle = -Math.round(FP * 0.6); order.steer = FP; return; }
  steerToward(u, spec, chosen, order, speedFrac);
  if (u.blocked) {
    st.unstick = (st.unstick || 0) + 1;
    order.throttle = -FP;
    order.steer = st.unstick % 2 ? FP : -FP;
  } else st.unstick = 0;
}
function leadPoint(u, c, mem) {
  const spec = R.units[u.kind];
  const ss = spec.gun.shellSpeed || FP * 2;
  const d = dist(u.x, u.y, c.x, c.y);
  const t = d / ss;
  return [Math.round(c.x + mem.vx * t), Math.round(c.y + mem.vy * t)];
}
function pickFocus(o, mine) {
  let best = null, bs = -1;
  for (const c of o.contacts) {
    if (c.kind === "drone") continue;
    const mem = memory.get(c.id);
    const hp = c.hpFrac / FP;
    const gun = R.units[c.kind].gun;
    // threat scales with main-gun damage: missile 70 > artillery 60 > MBT 45 >> scout/APC
    const threat = (gun.damage || 0) > 0 ? 0.5 + gun.damage / 45 : (R.units[c.kind].secondary ? 0.45 : 0.3);
    let inRange = 0, nearest = Infinity;
    for (const u of mine) {
      if (u.kind !== "mbt" && u.kind !== "scout") continue;
      const d = dist(u.x, u.y, c.x, c.y);
      if (d < nearest) nearest = d;
      if (d <= R.units[u.kind].gun.maxRange) inRange++;
    }
    // cappers are worth killing first: a unit inside an objective is scoring against us,
    // and an APC scores double
    let capBonus = 1;
    for (const ob of o.objectives) {
      if (dist(c.x, c.y, ob.x, ob.y) <= ob.radius) { capBonus = c.kind === "apc" ? 2.4 : 1.7; break; }
    }
    const s = threat * (1.35 - hp) * (1 + inRange * 0.6) * capBonus / (1 + nearest / (FP * 28)) * (mem ? 1 : 0.9);
    if (s > bs) { bs = s; best = c; }
  }
  return best;
}
function objectiveOrder(o) {
  const idx = o.objectives.map((ob, i) => i);
  idx.sort((a, b) => o.objectives[b].weight - o.objectives[a].weight);
  return idx;
}
function centreOpen(o) {
  const opens = R.centreOpensAt;
  return opens === undefined || o.tick >= opens;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    const armed = pick.some(k => (h.rules.units[k].gun.damage || 0) > 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) && armed ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    W = MAP.width; H = MAP.height;
    passGrid = new Uint8Array(W * H);
    for (let i = 0; i < W * H; i++) passGrid[i] = (R.terrainSpeed[MAP.terrain[i]] ?? 0) > 0 ? 1 : 0;
    mySpawn = MAP.spawns[SIDE]; foeSpawn = MAP.spawns[1 - SIDE];
    fields = {}; memory = new Map(); unitState = new Map(); focusId = 0;
    getField("spawn", mySpawn[0], mySpawn[1]);
    getField("foe", foeSpawn[0], foeSpawn[1]);
    holdTiles = h.objectives.map((ob, i) => {
      getField("obj" + i, tileOf(ob.x), tileOf(ob.y));
      const cands = [];
      const rTiles = Math.ceil(ob.radius / FP) + 2;
      const cx = tileOf(ob.x), cy = tileOf(ob.y);
      for (let ty = cy - rTiles; ty <= cy + rTiles; ty++) for (let tx = cx - rTiles; tx <= cx + rTiles; tx++) {
        if (!passableTile(tx, ty)) continue;
        const d = dist(tx * FP + FP / 2, ty * FP + FP / 2, ob.x, ob.y);
        if (d > ob.radius + FP * 2) continue;
        const forest = MAP.terrain[ty * W + tx] === 1 ? 14 : 0;
        const inside = d <= ob.radius ? 30 : 0;
        cands.push({ x: tx * FP + FP / 2, y: ty * FP + FP / 2, s: groundH(tx, ty) * 0.6 + forest + inside - d / FP });
      }
      cands.sort((a, b) => b.s - a.s);
      // keep spread-out picks
      const picks = [];
      for (const c of cands) {
        if (picks.every(p => dist(p.x, p.y, c.x, c.y) > FP * 3)) picks.push(c);
        if (picks.length >= 6) break;
      }
      return picks.length ? picks : [{ x: ob.x, y: ob.y }];
    });
    for (const u of h.units) unitState.set(u.id, { goalKey: "", goalTx: -99, goalTy: -99, unstick: 0, holdIdx: 0, patrol: 0 });
  },

  tick(o) {
    const mine = o.units.filter(u => u.alive);
    for (const u of mine) if (!unitState.has(u.id)) unitState.set(u.id, { goalKey: "", goalTx: -99, goalTy: -99, unstick: 0, holdIdx: 0, patrol: 0 });

    // contact memory with velocity
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const prev = memory.get(c.id);
      let vx = Math.cos((c.heading / FULL) * TAU) * c.speed;
      let vy = Math.sin((c.heading / FULL) * TAU) * c.speed;
      if (prev && o.tick > prev.tick) {
        const dt = o.tick - prev.tick;
        vx = (c.x - prev.x) / dt; vy = (c.y - prev.y) / dt;
      }
      memory.set(c.id, { x: c.x, y: c.y, vx, vy, tick: o.tick, kind: c.kind, hpFrac: c.hpFrac });
    }
    for (const [id, m] of memory) if (o.tick - m.tick > 400) memory.delete(id);

    const focus = pickFocus(o, mine);
    focusId = focus ? focus.id : 0;
    const focusMem = focus ? memory.get(focus.id) : null;
    const enemyArty = o.contacts.some(c => c.kind === "artillery");
    const enemyMissile = o.contacts.find(c => c.kind === "missile");
    const orderIdx = objectiveOrder(o);
    const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
    const lateGame = o.tick > R.maxTicks - 900;
    const ahead = myScore > foeScore + 40;

    const mbts = mine.filter(u => u.kind === "mbt");
    const scout = mine.find(u => u.kind === "scout");
    const drone = mine.find(u => u.kind === "drone");

    // objective assignment: heaviest open objective for MBT pair, flank for scout
    const openObjs = orderIdx.filter(i => {
      const ob = o.objectives[i];
      const isCentre = dist(ob.x, ob.y, W * FP / 2, H * FP / 2) < FP * 10;
      return !isCentre || centreOpen(o);
    });
    const mainObj = openObjs.length ? openObjs[0] : orderIdx[0];
    const flankObj = openObjs.find(i => i !== mainObj && o.objectives[i].owner !== SIDE) ?? mainObj;

    const orders = [];
    for (const u of mine) {
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const st = unitState.get(u.id);
      const hpFrac = u.hp / u.maxHp;
      if (!o.canMove) { orders.push(order); continue; } // startup ticks: movement orders are refused

      // artillery dodge overrides everything for ground units
      let dodging = false;
      if (u.kind !== "drone") {
        for (const inc of o.incoming) {
          if (inc.ticks <= 25 && dist(u.x, u.y, inc.x, inc.y) < FP * 4.2) {
            const away = angleTo(inc.x, inc.y, u.x, u.y) + 1024;
            steerToward(u, spec, away & (FULL - 1), order, 1);
            dodging = true;
            break;
          }
        }
      }

      if (u.kind === "drone") {
        // Season 2: drones may capture. Take an undefended objective when no enemy AA is near.
        if (!R.airCannotCapture) {
          let capTarget = null;
          for (const i of orderIdx) {
            const ob = o.objectives[i];
            if (ob.owner === SIDE && ob.state === "held") continue;
            const aaNear = o.contacts.some(c => (c.kind === "scout" || c.kind === "apc" || c.kind === "missile") && dist(c.x, c.y, ob.x, ob.y) < FP * 24);
            const groundNear = o.contacts.some(c => c.kind !== "drone" && dist(c.x, c.y, ob.x, ob.y) < FP * 12);
            if (!aaNear && !groundNear) { capTarget = ob; break; }
          }
          if (capTarget) {
            const dGoal = dist(u.x, u.y, capTarget.x, capTarget.y);
            if (dGoal > FP * 1.5) steerToward(u, spec, angleTo(u.x, u.y, capTarget.x, capTarget.y), order, clamp(dGoal / (FP * 10), 0.3, 1));
            else order.throttle = 0;
            orders.push(order);
            continue;
          }
        }
        // spotter: hover on the enemy side of our MBTs, keep clear of AA and missile range
        let ax = mySpawn[0] * FP + FP / 2, ay = mySpawn[1] * FP + FP / 2;
        if (mbts.length) {
          ax = mbts.reduce((s, m) => s + m.x, 0) / mbts.length;
          ay = mbts.reduce((s, m) => s + m.y, 0) / mbts.length;
        }
        let gx, gy;
        if (focusMem) {
          const a = angleTo(focusMem.x, focusMem.y, ax, ay);
          const rad = (a / FULL) * TAU;
          gx = focusMem.x + Math.cos(rad) * FP * 24;
          gy = focusMem.y + Math.sin(rad) * FP * 24;
        } else {
          const ob = o.objectives[mainObj];
          gx = ob ? (ax + ob.x) / 2 : ax; gy = ob ? (ay + ob.y) / 2 : ay;
        }
        // stay out of missile range
        if (enemyMissile && dist(gx, gy, enemyMissile.x, enemyMissile.y) < FP * 43) {
          const a = angleTo(enemyMissile.x, enemyMissile.y, gx, gy);
          const rad = (a / FULL) * TAU;
          gx = enemyMissile.x + Math.cos(rad) * FP * 44;
          gy = enemyMissile.y + Math.sin(rad) * FP * 44;
        }
        gx = clamp(Math.round(gx), FP, (W - 1) * FP); gy = clamp(Math.round(gy), FP, (H - 1) * FP);
        const dGoal = dist(u.x, u.y, gx, gy);
        if (dGoal > FP * 2 && o.canMove) steerToward(u, spec, angleTo(u.x, u.y, gx, gy), order, clamp(dGoal / (FP * 10), 0.3, 1));
        orders.push(order);
        continue;
      }

      if (u.kind === "scout") {
        // anti-air first: hunt enemy drones in range
        const eDrone = o.contacts.find(c => c.kind === "drone");
        let target = null, tMem = null;
        if (eDrone && dist(u.x, u.y, eDrone.x, eDrone.y) <= spec.gun.maxRange * 1.6) { target = eDrone; tMem = memory.get(eDrone.id); }
        else if (focus && dist(u.x, u.y, focus.x, focus.y) <= FP * 30) { target = focus; tMem = focusMem; }
        if (target && tMem) {
          const lp = leadPoint(u, target, tMem);
          order.aimAt = lp;
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lp[0], lp[1]))) <= spec.gun.aimTolerance;
          const d = dist(u.x, u.y, target.x, target.y);
          if (!dodging) {
            if (d < FP * 11) { // too close: pull back toward our MBTs
              const back = mbts.length ? [mbts[0].x, mbts[0].y] : [mySpawn[0] * FP, mySpawn[1] * FP];
              moveTo(u, spec, order, back[0], back[1], "spawn", 1);
            } else if (d > spec.gun.maxRange * 0.92) {
              moveTo(u, spec, order, target.x, target.y, null, 1);
            } else {
              order.throttle = 0; // steady shot
              steerToward(u, spec, angleTo(u.x, u.y, target.x, target.y), order, 0);
            }
          }
          if (u.reload === 0 && aimed && d <= spec.gun.maxRange && losClear(u, lp[0], lp[1]) && laneClear(u, lp[0], lp[1], mine)) order.fire = true;
        } else if (!dodging) {
          const ob = o.objectives[flankObj];
          const holds = holdTiles[flankObj] || [{ x: ob.x, y: ob.y }];
          const hp = holds[0];
          if (dist(u.x, u.y, hp.x, hp.y) > FP * 1.5) moveTo(u, spec, order, hp.x, hp.y, "obj" + flankObj, 1);
          else { order.throttle = 0; steerToward(u, spec, angleTo(u.x, u.y, foeSpawn[0] * FP, foeSpawn[1] * FP), order, 0); }
        }
        orders.push(order);
        continue;
      }

      // MBT behaviour
      if (u.kind === "mbt") {
        const needsAmmo = u.ammo === 0;
        if (needsAmmo && !dodging) {
          moveTo(u, spec, order, mySpawn[0] * FP + FP / 2, mySpawn[1] * FP + FP / 2, "spawn", 1);
          if (dist(u.x, u.y, mySpawn[0] * FP + FP / 2, mySpawn[1] * FP + FP / 2) < FP * 2.5) order.throttle = 0;
          orders.push(order);
          continue;
        }
        if (focus && focusMem) {
          const d = dist(u.x, u.y, focus.x, focus.y);
          const lp = leadPoint(u, focus, focusMem);
          order.aimAt = lp;
          const clear = losClear(u, lp[0], lp[1]);
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, lp[0], lp[1]))) <= spec.gun.aimTolerance;
          const readySoon = u.reload <= 8;
          // if the focus is capping our main objective, close in to contest instead of kiting out
          const mainOb = o.objectives[mainObj];
          const contesting = mainOb && mainOb.owner !== SIDE && dist(focus.x, focus.y, mainOb.x, mainOb.y) <= mainOb.radius && hpFrac > 0.35;
          if (!dodging) {
            if (d <= spec.gun.maxRange && clear && readySoon) {
              order.throttle = 0; // halt: zero dispersion
              steerToward(u, spec, angleTo(u.x, u.y, focus.x, focus.y), order, 0); // front armor
            } else if (contesting && dist(u.x, u.y, mainOb.x, mainOb.y) > mainOb.radius + FP * 4) {
              moveTo(u, spec, order, focus.x, focus.y, null, 1);
            } else if (d < FP * 17 && !contesting) {
              // kite out: reverse away while facing the threat, only if the rear corridor is clear
              const away = angleTo(focus.x, focus.y, u.x, u.y);
              steerToward(u, spec, angleTo(u.x, u.y, focus.x, focus.y), order, 0);
              order.throttle = -FP;
              const rad = (away / FULL) * TAU;
              const cx = Math.cos(rad), cy = Math.sin(rad);
              for (const depth of [1.4, 2.6]) {
                for (const lat of [0, 0.55, -0.55]) {
                  if (!passableTile(tileOf(u.x + (cx * depth - cy * lat) * FP), tileOf(u.y + (cy * depth + cx * lat) * FP))) order.throttle = 0;
                }
              }
            } else if (d > spec.gun.maxRange * 0.9 || !clear) {
              moveTo(u, spec, order, focus.x, focus.y, null, 1);
            } else {
              order.throttle = 0;
              steerToward(u, spec, angleTo(u.x, u.y, focus.x, focus.y), order, 0);
            }
          }
          const still = Math.abs(u.speed) < FP * 0.35;
          if (u.reload === 0 && aimed && d <= spec.gun.maxRange && clear && laneClear(u, lp[0], lp[1], mine) && (still || !R.friendlyFire)) order.fire = true;
          else if (u.reload === 0 && aimed && d <= spec.gun.maxRange && clear && laneClear(u, lp[0], lp[1], mine) && Math.abs(u.speed) < FP * 0.8) order.fire = true;
        } else if (!dodging) {
          // no contact: take/hold the main objective on a good firing tile
          const ob = o.objectives[mainObj];
          const holds = holdTiles[mainObj] || [{ x: ob.x, y: ob.y }];
          const myIdx = mbts.indexOf(u);
          let hp = holds[Math.min(myIdx, holds.length - 1)];
          if (enemyArty) { // jitter between hold tiles so artillery cannot zero in
            st.patrol++;
            if (st.patrol > 90) { st.patrol = 0; st.holdIdx = (st.holdIdx + 1) % Math.min(3, holds.length); }
            hp = holds[st.holdIdx % holds.length];
          }
          const retreat = hpFrac < 0.3 && lateGame && ahead;
          if (retreat) {
            moveTo(u, spec, order, mySpawn[0] * FP + FP / 2, mySpawn[1] * FP + FP / 2, "spawn", 1);
          } else if (dist(u.x, u.y, hp.x, hp.y) > FP * 1.6) {
            moveTo(u, spec, order, hp.x, hp.y, "obj" + mainObj, 1);
          } else {
            order.throttle = 0;
            const look = focusMem || { x: foeSpawn[0] * FP, y: foeSpawn[1] * FP };
            steerToward(u, spec, angleTo(u.x, u.y, look.x, look.y), order, 0);
            order.aimAt = [Math.round(look.x), Math.round(look.y)];
          }
        }
        orders.push(order);
        continue;
      }

      orders.push(order);
    }

    const out = { units: orders };
    if (o.tick - lastSay >= 400) {
      lastSay = o.tick;
      out.say = focus ? `focus ${focus.kind} #${focus.id}, holding objectives` : "advancing to objectives, drone spotting";
    }
    return out;
  },
};
