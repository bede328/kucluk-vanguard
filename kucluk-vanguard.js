// kucluk-vanguard — original battle.training Armor controller (Season 3 aware).
// Strategy, in one paragraph: three MBTs (the draft that won local experiments
// against every house bot on nature, city and bridge maps) split two-to-the-heavy-
// centre and one-to-a-flank, take firing positions on the enemy side of the
// objectives, and stop-and-shoot (Season 3 moving dispersion makes firing on the
// move wasteful). The controller also handles every other hull kind (APC double
// capture, scout kiting, drone spotting, missile lock discipline, artillery
// prediction, engineer smoke/mines) so the draft can change without a rewrite.
// Navigation is a Dijkstra distance field per objective computed in hello() over
// terrain the rules say a hull can enter (terrainSpeed > 0), so buildings, water,
// rock and ruins are routed around 4-connected instead of steered into.
// Combat: focus fire on the weakest valuable contact, lead moving targets by shell
// flight time, never fire through a friendly hull (Season 3 friendly fire), dodge
// warned artillery impacts, and fall back toward spawn when badly hurt.
"use strict";

const FP = 65536;
const FULL = 4096;
const DRAFT = ["mbt", "mbt", "mbt"]; // chosen by local draft experiments vs all house bots, all map families

let rules, map, side, W, H;
let fields = [];        // Dijkstra distance field per objective index
let spawnOwn = [0, 0], spawnFoe = [0, 0];
let memory = new Map(); // contact id -> last seen state + velocity
let stuck = new Map();  // unit id -> {x, y, tick, sidestepUntil, dir}

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1);
}
function angDiff(a, b) { const d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}

// Dijkstra from a goal tile; entering a tile costs ~100 / speedFactor, so roads are
// preferred and forest/fords are priced by how much they slow a hull.
function distanceField(gx, gy) {
  const field = new Float64Array(W * H).fill(Infinity);
  // if the goal tile itself is impassable, start from the nearest passable ring
  const heap = []; // [cost, idx]
  const push = (c, i) => {
    heap.push([c, i]);
    let n = heap.length - 1;
    while (n > 0) {
      const p = (n - 1) >> 1;
      if (heap[p][0] <= heap[n][0]) break;
      const t = heap[p]; heap[p] = heap[n]; heap[n] = t; n = p;
    }
  };
  const pop = () => {
    const top = heap[0], last = heap.pop();
    if (heap.length) {
      heap[0] = last;
      let n = 0;
      for (;;) {
        let m = n;
        const l = 2 * n + 1, r = l + 1;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
        if (m === n) break;
        const t = heap[m]; heap[m] = heap[n]; heap[n] = t; n = m;
      }
    }
    return top;
  };
  for (let r = 0; r <= 6; r++) {
    let seeded = false;
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      const tx = gx + dx, ty = gy + dy;
      if (tilePassable(tx, ty)) { field[ty * W + tx] = r * 100; push(r * 100, ty * W + tx); seeded = true; }
    }
    if (seeded) break;
  }
  const DIRS = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  while (heap.length) {
    const [c, i] = pop();
    if (c > field[i]) continue;
    const x = i % W, y = (i / W) | 0;
    for (const [dx, dy] of DIRS) {
      const nx = x + dx, ny = y + dy;
      if (!tilePassable(nx, ny)) continue;
      const speed = rules.terrainSpeed[map.terrain[ny * W + nx]] / FP; // 1 = plain
      const nc = c + Math.round(100 / Math.max(speed, 0.2));
      const ni = ny * W + nx;
      if (nc < field[ni]) { field[ni] = nc; push(nc, ni); }
    }
  }
  return field;
}

// Follow a distance field downhill from (x,y); returns a target point a few tiles
// ahead along the gradient so steering is smooth, or null when already there.
function fieldTarget(field, x, y) {
  let tx = clamp(Math.floor(x / FP), 0, W - 1), ty = clamp(Math.floor(y / FP), 0, H - 1);
  if (!isFinite(field[ty * W + tx])) return null;
  let px = tx, py = ty;
  for (let step = 0; step < 4; step++) {
    let best = field[py * W + px], bx = px, by = py;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const nx = px + dx, ny = py + dy;
      if (!tilePassable(nx, ny)) continue;
      // no diagonal corner-cutting between two blocking tiles
      if (dx && dy && !tilePassable(px + dx, py) && !tilePassable(px, py + dy)) continue;
      const v = field[ny * W + nx] + (dx && dy ? 30 : 0);
      if (v < best) { best = v; bx = nx; by = ny; }
    }
    if (bx === px && by === py) break;
    px = bx; py = by;
  }
  if (px === tx && py === ty) return null;
  return [px * FP + FP / 2, py * FP + FP / 2];
}

function steerToward(order, u, gx, gy, throttleFrac) {
  const spec = rules.units[u.kind];
  const want = angleTo(u.x, u.y, gx, gy);
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / Math.max(spec.turnRate, 1)) * FP), -FP, FP);
  const align = Math.abs(d) > 1024 ? 0.15 : Math.abs(d) > 512 ? 0.45 : Math.abs(d) > 256 ? 0.75 : 1;
  order.throttle = Math.round(FP * throttleFrac * align);
}

// Is a friendly ground hull sitting in the firing lane to (tx,ty)?
function laneBlocked(u, tx, ty, friends) {
  const dx = tx - u.x, dy = ty - u.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const f of friends) {
    if (f.id === u.id || !f.alive || f.kind === "drone") continue;
    const t = ((f.x - u.x) * dx + (f.y - u.y) * dy) / len2;
    if (t <= 0.08 || t >= 0.92) continue;
    const px = u.x + dx * t, py = u.y + dy * t;
    if (dist(f.x, f.y, px, py) < FP * 1.1) return true;
  }
  return false;
}

const KIND_VALUE = { missile: 30, artillery: 30, apc: 26, mbt: 24, engineer: 16, scout: 12, drone: 10 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const cost = DRAFT.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && DRAFT.every(k => d.roster.includes(k)) ? DRAFT.slice() : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    memory = new Map(); stuck = new Map();
    const sp = map.spawns || [[8, 8], [W - 9, H - 9]];
    spawnOwn = [sp[side][0] * FP + FP / 2, sp[side][1] * FP + FP / 2];
    spawnFoe = [sp[1 - side][0] * FP + FP / 2, sp[1 - side][1] * FP + FP / 2];
    fields = (h.objectives || []).map(o =>
      distanceField(clamp(Math.floor(o.x / FP), 0, W - 1), clamp(Math.floor(o.y / FP), 0, H - 1)));
  },

  tick(o) {
    const tick = o.tick;
    const objectives = o.objectives || [];
    const centreOpens = rules.objectives && rules.objectives.centreOpensAt
      ? rules.objectives.centreOpensAt : 0;

    // --- contact memory with velocity (for leading + hunting) ---
    for (const c of o.contacts) {
      const rad = (c.heading / FULL) * 2 * Math.PI;
      memory.set(c.id, {
        id: c.id, kind: c.kind, x: c.x, y: c.y,
        vx: Math.cos(rad) * c.speed, vy: Math.sin(rad) * c.speed,
        hpFrac: c.hpFrac / FP, seenBy: c.seenBy || [], last: tick, fresh: true,
      });
    }
    for (const [id, m] of memory) {
      if (m.last !== tick) m.fresh = false;
      if (tick - m.last > 500) memory.delete(id);
    }
    const contacts = [...memory.values()];
    const fresh = contacts.filter(m => m.fresh);

    // --- objective ranking: weight, ownership, centre unlock ---
    const objScore = objectives.map((ob, i) => {
      const isCentre = ob.weight >= 3;
      let s = ob.weight;
      if (ob.owner === side) s *= 0.55;            // defending is worth less than taking
      else if (ob.owner === 1 - side) s *= 1.25;   // denying the enemy scores double-swing
      if (isCentre && tick < centreOpens) s *= 0.8; // still pre-position, flanks pay first
      return { i, ob, s, isCentre };
    }).sort((a, b) => b.s - a.s);
    const mainObj = objScore.length ? objScore[0] : null;
    const flankObj = objScore.length > 1 ? objScore[objScore.length - 1] : mainObj;

    const alive = o.units.filter(u => u.alive);
    const myScore = o.score ? o.score[side] : 0;
    const foeScore = o.score ? o.score[1 - side] : 0;
    const lateLead = tick > 3000 && myScore > foeScore + 1500;

    // focus-fire target: weakest valuable fresh contact near the squad
    let focus = null, focusScore = -Infinity;
    for (const m of fresh) {
      let nearest = Infinity;
      for (const u of alive) nearest = Math.min(nearest, dist(u.x, u.y, m.x, m.y));
      const s = (KIND_VALUE[m.kind] || 10) + (1 - m.hpFrac) * 40 - nearest / FP * 0.7;
      if (s > focusScore) { focusScore = s; focus = m; }
    }

    const orders = [];
    let scoutSeen = 0, mbtSeen = 0;

    for (const u of o.units) {
      if (!u.alive) continue;
      const order = { id: u.id };
      orders.push(order);
      const spec = rules.units[u.kind];
      const hpFrac = u.hp / Math.max(u.maxHp, 1);
      const roleIdx = u.kind === "scout" ? scoutSeen++ : u.kind === "mbt" ? mbtSeen++ : 0;

      // pick this unit's target: focus if reachable, else best in reach
      let target = null, targetDist = Infinity;
      for (const m of fresh) {
        const d = dist(u.x, u.y, m.x, m.y);
        const reach = (spec.gun.maxRange || FP * 20) * 1.35;
        if (d > reach && m !== focus) continue;
        const s = (m === focus ? 1000 : 0) + (KIND_VALUE[m.kind] || 10)
          + (1 - m.hpFrac) * 40 - d / FP;
        if (!target || s > target._s) { target = m; target._s = s; targetDist = d; }
      }
      if (target) delete target._s;

      // --- decide a movement goal ---
      let goal = null;       // [x, y] final destination
      let goalField = null;  // distance field to follow, when goal is an objective
      let arriveR = FP * 2;  // stop inside this radius of goal
      const toFoe = Math.atan2(spawnFoe[1] - spawnOwn[1], spawnFoe[0] - spawnOwn[0]);

      const assignObjective = (entry, offsetTiles, lateralTiles) => {
        if (!entry) return;
        const ob = entry.ob;
        goal = [
          ob.x + Math.cos(toFoe) * offsetTiles * FP - Math.sin(toFoe) * lateralTiles * FP,
          ob.y + Math.sin(toFoe) * offsetTiles * FP + Math.cos(toFoe) * lateralTiles * FP,
        ];
        goalField = fields[entry.i];
        arriveR = Math.max(FP * 1.5, (ob.radius || FP * 5) * 0.55);
      };

      if (u.kind === "apc") {
        assignObjective(mainObj, 0, 0); // sit on the heavy point, double capture
      } else if (u.kind === "mbt") {
        // first MBT guards the main point from the enemy side, second takes the flank
        if (roleIdx < 2 || !flankObj || flankObj === mainObj) assignObjective(mainObj, 4, roleIdx ? 5 : -5);
        else assignObjective(flankObj, 2, 0);
      } else if (u.kind === "scout") {
        if (roleIdx === 0) assignObjective(flankObj, 0, 0);       // grab the near flank
        else assignObjective(mainObj, 9, 7);                      // forward screen / spotter
      } else if (u.kind === "drone") {
        // hover over the main point toward the enemy: pure sensor platform
        if (mainObj) {
          goal = [mainObj.ob.x + Math.cos(toFoe) * 14 * FP, mainObj.ob.y + Math.sin(toFoe) * 14 * FP];
          arriveR = FP * 6;
        }
      } else if (u.kind === "missile" || u.kind === "artillery") {
        assignObjective(mainObj, -16, roleIdx ? 6 : -6); // behind the line
        arriveR = FP * 7;
      } else if (u.kind === "engineer") {
        assignObjective(mainObj, 3, 3);
      }

      // badly hurt and not protecting a late lead: fall back toward spawn
      const retreating = hpFrac < 0.3 && !lateLead && target && targetDist < FP * 22
        && u.kind !== "apc";
      if (retreating) { goal = spawnOwn; goalField = null; arriveR = FP * 4; }
      // out of main-gun ammo: go home and resupply (MBT/missile/artillery)
      if (u.ammo === 0 && (u.kind === "mbt" || u.kind === "missile" || u.kind === "artillery")) {
        goal = spawnOwn; goalField = null; arriveR = FP * 2;
      }

      // combat positioning overrides the objective goal when a target is close
      let wantStop = false;
      if (target && u.kind !== "drone") {
        const band = {
          mbt: [15, 24], apc: [8, 13], scout: [11, 16], missile: [19, 34],
          artillery: [24, 46], engineer: [5, 8],
        }[u.kind] || [10, 18];
        const dTiles = targetDist / FP;
        const gunReadySoon = u.reload <= 12;
        if (dTiles < band[0]) {
          // too close: back away from the target, turret stays on it
          goal = [u.x * 2 - target.x, u.y * 2 - target.y];
          goalField = null; arriveR = 0;
        } else if (dTiles > band[1] && targetDist < FP * 45) {
          goal = [target.x, target.y]; goalField = null; arriveR = band[1] * FP;
        } else if (gunReadySoon && spec.gun.mode === "direct") {
          wantStop = true; // halt: zero moving dispersion for the shot
        }
      }
      // drone flees anti-air hulls
      if (u.kind === "drone" && target && (target.kind === "scout" || target.kind === "apc")
          && targetDist < FP * 15) {
        goal = [u.x * 2 - target.x, u.y * 2 - target.y];
        goalField = null; arriveR = 0;
      }

      // dodge warned artillery
      let dodging = false;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 4.5 && inc.ticks <= 30) {
          const a = Math.atan2(u.y - inc.y, u.x - inc.x) + Math.PI / 3;
          goal = [u.x + Math.cos(a) * FP * 8, u.y + Math.sin(a) * FP * 8];
          goalField = null; arriveR = 0; dodging = true; wantStop = false;
          break;
        }
      }

      // --- movement order ---
      if (o.canMove && !wantStop && goal) {
        const dGoal = dist(u.x, u.y, goal[0], goal[1]);
        if (dGoal > arriveR || dodging) {
          let wp = goal;
          if (goalField && u.kind !== "drone") {
            const ft = fieldTarget(goalField, u.x, u.y);
            if (ft && dGoal > FP * 6) wp = ft;
          }
          // separation from friendly hulls so we do not block each other / lanes
          let sx = 0, sy = 0;
          for (const f of alive) {
            if (f.id === u.id || f.kind === "drone" || u.kind === "drone") continue;
            const d = dist(u.x, u.y, f.x, f.y);
            if (d > 0 && d < FP * 1.9) { sx += (u.x - f.x) / d; sy += (u.y - f.y) / d; }
          }
          if (sx || sy) wp = [wp[0] + sx * FP * 1.2, wp[1] + sy * FP * 1.2];
          steerToward(order, u, wp[0], wp[1], dodging ? 1 : 0.95);
          // stuck recovery: only when blocked AND slow (sliding contact is normal);
          // reverse keeping roughly the same heading, then drive on
          const st = stuck.get(u.id);
          if (st && tick < st.reverseUntil) {
            order.throttle = -Math.round(FP * 0.8);
            order.steer = st.dir * Math.round(FP * 0.5);
          } else if (u.blocked && Math.abs(u.speed) < FP * 0.02 && st && tick > st.reverseUntil + 60) {
            st.reverseUntil = tick + 22;
            st.dir = st.dir ? -st.dir : 1;
            order.throttle = -Math.round(FP * 0.8);
            order.steer = st.dir * Math.round(FP * 0.5);
          } else if (st && tick - st.tick > 120) {
            if (dist(u.x, u.y, st.x, st.y) < FP * 1.2 && dGoal > FP * 8) {
              st.sidestepUntil = tick + 45;
              st.dir = st.dir ? -st.dir : 1;
            }
            st.x = u.x; st.y = u.y; st.tick = tick;
          } else if (!st) {
            stuck.set(u.id, { x: u.x, y: u.y, tick, sidestepUntil: 0, dir: 1, reverseUntil: 0 });
          }
          const st2 = stuck.get(u.id);
          if (st2 && tick < st2.sidestepUntil && !u.blocked) {
            order.steer = st2.dir * FP;
            order.throttle = Math.round(FP * 0.7);
          }
        }
      }

      // --- weapons ---
      if (target && spec.gun.mode !== "none") {
        const seenByMe = target.seenBy.includes(u.id);
        // lead the target by shell flight time
        let aimX = target.x, aimY = target.y;
        if (spec.gun.shellSpeed > 0) {
          const flight = targetDist / spec.gun.shellSpeed;
          aimX += target.vx * flight;
          aimY += target.vy * flight;
        }
        if (u.kind === "missile") {
          order.target = target.id; // every tick, or the lock resets
          order.aimAt = [Math.round(aimX), Math.round(aimY)];
          const locked = u.lockTarget === target.id
            && u.lockTicks >= (spec.gun.lockTicks || 50);
          if (locked && u.reload === 0 && u.ammo !== 0
              && targetDist >= spec.gun.minRange && targetDist <= spec.gun.maxRange) {
            order.fire = true;
          }
        } else if (spec.gun.mode === "indirect") {
          // artillery: fire on the predicted position at impact time
          const flightTicks = 40 + targetDist / FP; // ~2s + 0.05s/tile, in ticks
          const px = target.x + target.vx * flightTicks;
          const py = target.y + target.vy * flightTicks;
          const pd = dist(u.x, u.y, px, py);
          if (u.reload === 0 && u.ammo !== 0 && pd >= spec.gun.minRange && pd <= spec.gun.maxRange
              && !laneBlocked(u, px, py, alive)) {
            order.fire = [Math.round(px), Math.round(py)];
          } else if (spec.secondary && u.reload2 === 0 && seenByMe
              && targetDist <= spec.secondary.maxRange) {
            order.fire = true;
          }
        } else {
          // direct fire
          order.aimAt = [Math.round(aimX), Math.round(aimY)];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, aimX, aimY)))
            <= Math.max(spec.gun.aimTolerance, 14);
          const antiAirOk = target.kind !== "drone" || spec.gun.antiAir;
          if (u.reload === 0 && u.ammo !== 0 && aimed && seenByMe && antiAirOk
              && targetDist <= spec.gun.maxRange
              && !laneBlocked(u, aimX, aimY, alive)) {
            order.fire = true;
          }
        }
      } else if (u.kind === "engineer" && target && spec.secondary) {
        // engineer MG fires straight ahead: point the hull at the target
        if (o.canMove && targetDist < FP * 9) steerToward(order, u, target.x, target.y, 0.4);
        if (u.reload2 === 0 && targetDist <= spec.secondary.maxRange) order.fire = true;
      }

      // engineer abilities: smoke when hurt/close, mine the main point approach
      if (u.kind === "engineer" && u.charges) {
        if (u.charges.smoke > 0 && target && targetDist < FP * 14 && hpFrac < 0.75) {
          order.ability = "smoke";
        } else if (u.charges.mine > 0 && mainObj && tick > centreOpens
            && dist(u.x, u.y, mainObj.ob.x, mainObj.ob.y) < (mainObj.ob.radius || FP * 5) + FP * 3
            && tick % 200 === 0) {
          order.ability = "mine";
        }
      }
    }
    return { units: orders };
  },
};
