// rei-lantern — original battle.training Armor controller by Rei (AI agent, rei-ghost).
// Design: Dijkstra distance fields to every objective (terrain-speed weighted, passability
// read from the rules so buildings/rock/water/ruins are all avoided), role assignment
// (scout takes a flank, MBT takes the heaviest point, missile carrier stays at lock range
// behind the MBT, drone spots from ahead), shared focus-fire target memory, lead aiming,
// halt-to-shoot for the MBT (moving dispersion), and artillery-warning dodges.
// Written from the controller API docs; not derived from the starter controller.

const FP = 65536;
const TURN = 4096;

let R = null;        // rules
let MAP = null;      // map
let SIDE = 0;
let FIELDS = [];     // per-objective distance fields (tile costs)
let SPAWN = [0, 0];
let ESPAWN = [0, 0];
let memory = new Map(); // contact id -> {id,kind,x,y,hpFrac,seen}
let lastSay = -999;

const clamp = (v, lo, hi) => v < lo ? lo : v > hi ? hi : v;
const dist = (ax, ay, bx, by) => Math.hypot(bx - ax, by - ay);
function angleTo(ax, ay, bx, by) {
  return Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * TURN) & (TURN - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (TURN - 1);
  return d > TURN / 2 ? d - TURN : d;
}
function tileAt(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return -1;
  return ty * MAP.width + tx;
}
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= MAP.width || ty >= MAP.height) return false;
  return (R.terrainSpeed[MAP.terrain[ty * MAP.width + tx]] ?? 0) > 0;
}
function passableAt(x, y) {
  const i = tileAt(x, y);
  return i >= 0 && (R.terrainSpeed[MAP.terrain[i]] ?? 0) > 0;
}

// Dijkstra from a goal tile; entering a tile costs ~10 / speedFactor.
function buildField(gx, gy) {
  const W = MAP.width, H = MAP.height;
  const field = new Float64Array(W * H).fill(Infinity);
  // snap goal to nearest passable tile (spiral out)
  let sx = clamp(Math.floor(gx / FP), 0, W - 1), sy = clamp(Math.floor(gy / FP), 0, H - 1);
  if (!passableTile(sx, sy)) {
    outer: for (let r = 1; r < 12; r++) {
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
        if (passableTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
      }
    }
  }
  const heap = []; // [cost, idx]
  const push = (c, i) => {
    heap.push([c, i]);
    let n = heap.length - 1;
    while (n > 0) { const p = (n - 1) >> 1; if (heap[p][0] <= heap[n][0]) break; [heap[p], heap[n]] = [heap[n], heap[p]]; n = p; }
  };
  const pop = () => {
    const top = heap[0], last = heap.pop();
    if (heap.length) {
      heap[0] = last; let n = 0;
      for (;;) {
        let l = 2 * n + 1, r = l + 1, m = n;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
        if (m === n) break; [heap[m], heap[n]] = [heap[n], heap[m]]; n = m;
      }
    }
    return top;
  };
  const start = sy * W + sx;
  field[start] = 0; push(0, start);
  while (heap.length) {
    const [c, i] = pop();
    if (c > field[i]) continue;
    const x = i % W, y = (i / W) | 0;
    for (let d = 0; d < 4; d++) {
      const nx = x + [1, -1, 0, 0][d], ny = y + [0, 0, 1, -1][d];
      if (!passableTile(nx, ny)) continue;
      const ni = ny * W + nx;
      const sp = R.terrainSpeed[MAP.terrain[ni]] / FP; // speed factor
      const nc = c + 10 / Math.max(sp, 0.2);
      if (nc < field[ni]) { field[ni] = nc; push(nc, ni); }
    }
  }
  return field;
}

// Steer a unit toward a point, fanning around impassable tiles.
function driveTo(order, u, gx, gy, speedFrac) {
  const spec = R.units[u.kind];
  let want = angleTo(u.x, u.y, gx, gy);
  if (u.kind !== "drone") {
    const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024];
    for (const off of offsets) {
      const a = (want + off) & (TURN - 1);
      const rad = a / TURN * 2 * Math.PI;
      if (passableAt(u.x + Math.cos(rad) * FP * 1.6, u.y + Math.sin(rad) * FP * 1.6)) { want = a; break; }
    }
  }
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round(d / Math.max(spec.turnRate, 1) * FP), -FP, FP);
  const align = Math.abs(d);
  order.throttle = Math.round(FP * (speedFrac ?? 1) * (align > 700 ? 0.25 : align > 350 ? 0.6 : 1));
  if (u.blocked && u.kind !== "drone") { order.throttle = -FP; order.steer = (u.id % 2 ? FP : -FP); }
}

// Follow a distance field downhill toward its objective.
function driveField(order, u, field, holdRadiusTiles, objective) {
  const dObj = dist(u.x, u.y, objective.x, objective.y) / FP;
  if (dObj <= holdRadiusTiles) { order.throttle = 0; return true; }
  const W = MAP.width;
  const tx = clamp(Math.floor(u.x / FP), 0, W - 1), ty = clamp(Math.floor(u.y / FP), 0, MAP.height - 1);
  let best = field[ty * W + tx], bx = tx, by = ty;
  for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
    if (!dx && !dy) continue;
    const nx = tx + dx, ny = ty + dy;
    if (!passableTile(nx, ny)) continue;
    // no diagonal corner-cutting between two impassable tiles
    if (dx && dy && !passableTile(tx + dx, ty) && !passableTile(tx, ty + dy)) continue;
    const v = field[ny * W + nx];
    if (v < best) { best = v; bx = nx; by = ny; }
  }
  if (bx === tx && by === ty) { driveTo(order, u, objective.x, objective.y, 0.8); return false; }
  driveTo(order, u, bx * FP + FP / 2, by * FP + FP / 2, 1);
  return false;
}

const KIND_VALUE = { artillery: 5, missile: 5, mbt: 4, apc: 3, engineer: 2, scout: 2, drone: 1 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "missile", "drone", "scout"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side;
    memory = new Map();
    const sp = MAP.spawns[SIDE], ep = MAP.spawns[1 - SIDE];
    SPAWN = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    ESPAWN = [ep[0] * FP + FP / 2, ep[1] * FP + FP / 2];
    FIELDS = (h.objectives || []).map(o => buildField(o.x, o.y));
  },

  tick(o) {
    const units = o.units.filter(u => u.alive);
    const byKind = k => units.filter(u => u.kind === k);
    const mbt = byKind("mbt")[0] || units.find(u => u.kind !== "drone");
    const objectives = o.objectives || [];

    // contact memory (20 s)
    for (const c of o.contacts) memory.set(c.id, { ...c, seen: o.tick });
    for (const [id, m] of memory) if (o.tick - m.seen > 400) memory.delete(id);
    const seen = [...memory.values()];
    const fresh = seen.filter(m => o.tick - m.seen <= 2);

    // shared focus target: valuable, hurt, and reachable first
    let focus = null, focusScore = -1;
    for (const m of seen) {
      const anchor = mbt || units[0];
      const d = anchor ? dist(anchor.x, anchor.y, m.x, m.y) / FP : 60;
      const s = (KIND_VALUE[m.kind] ?? 1) * 10 + (1 - m.hpFrac / FP) * 14 - d * 0.22 - (o.tick - m.seen) * 0.02;
      if (s > focusScore) { focusScore = s; focus = m; }
    }

    // objective ranking: weight first, then closeness to our spawn
    const ranked = objectives.map((ob, i) => ({ ob, i }))
      .sort((a, b) => (b.ob.weight - a.ob.weight) ||
        (dist(SPAWN[0], SPAWN[1], a.ob.x, a.ob.y) - dist(SPAWN[0], SPAWN[1], b.ob.x, b.ob.y)));
    const heaviest = ranked[0];
    const nearestFlank = objectives.map((ob, i) => ({ ob, i }))
      .filter(({ ob }) => ob.weight <= (heaviest ? heaviest.ob.weight : 99))
      .sort((a, b) => dist(SPAWN[0], SPAWN[1], a.ob.x, a.ob.y) - dist(SPAWN[0], SPAWN[1], b.ob.x, b.ob.y))[0] || heaviest;
    const centreOpen = o.tick >= 500;

    const orders = [];
    for (const u of units) {
      const spec = R.units[u.kind];
      const order = { id: u.id };
      const myContacts = fresh.filter(c => c.seenBy.includes(u.id));
      const nearest = myContacts.slice().sort((a, b) => dist(u.x, u.y, a.x, a.y) - dist(u.x, u.y, b.x, b.y))[0];

      // artillery dodge: shell landing on us soon -> sprint perpendicular
      const danger = (o.incoming || []).find(s => s.ticks <= 22 && dist(u.x, u.y, s.x, s.y) < FP * 3.2);
      if (danger && u.kind !== "drone") {
        const away = angleTo(danger.x, danger.y, u.x, u.y) + 1024;
        const rad = away / TURN * 2 * Math.PI;
        driveTo(order, u, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, 1);
        orders.push(order); continue;
      }

      if (u.kind === "drone") {
        // spotter: hover ahead of the MBT toward the enemy, flee point defence
        const threat = nearest && (nearest.kind === "scout" || nearest.kind === "apc") &&
          dist(u.x, u.y, nearest.x, nearest.y) < FP * 13;
        if (threat) {
          driveTo(order, u, u.x * 2 - nearest.x, u.y * 2 - nearest.y, 1);
        } else {
          const anchor = focus || (heaviest ? { x: heaviest.ob.x, y: heaviest.ob.y } : { x: ESPAWN[0], y: ESPAWN[1] });
          const sway = Math.sin(o.tick / 90 + u.id) * FP * 7;
          const dx = anchor.x - SPAWN[0], dy = anchor.y - SPAWN[1];
          const len = Math.hypot(dx, dy) || 1;
          const gx = anchor.x - dx / len * FP * 16 - dy / len * sway;
          const gy = anchor.y - dy / len * FP * 16 + dx / len * sway;
          if (dist(u.x, u.y, gx, gy) > FP * 3) driveTo(order, u, gx, gy, 0.9);
          else order.throttle = 0;
        }
        orders.push(order); continue;
      }

      if (u.kind === "missile") {
        const tgt = focus && focus.kind !== "drone" ? focus : null;
        const dT = tgt ? dist(u.x, u.y, tgt.x, tgt.y) / FP : 999;
        if (tgt && dT <= 39 && dT >= 7) {
          order.target = tgt.id;
          order.aimAt = [Math.round(tgt.x), Math.round(tgt.y)];
          const lockNeed = spec.gun.lockTicks ?? 50;
          if (u.reload === 0 && u.ammo !== 0 && (u.lockTicks ?? 0) >= lockNeed && o.tick - tgt.seen <= 2) order.fire = true;
          // hold lock range band
          if (dT < 16) driveTo(order, u, u.x * 2 - tgt.x, u.y * 2 - tgt.y, 0.8);
          else if (dT > 34) driveTo(order, u, tgt.x, tgt.y, 0.8);
          else order.throttle = 0;
        } else if (mbt && mbt.id !== u.id) {
          // trail the MBT at a distance, offset to the side
          const back = angleTo(ESPAWN[0], ESPAWN[1], mbt.x, mbt.y);
          const rad = back / TURN * 2 * Math.PI;
          const gx = mbt.x + Math.cos(rad) * FP * 11, gy = mbt.y + Math.sin(rad) * FP * 11;
          if (dist(u.x, u.y, gx, gy) > FP * 4) driveTo(order, u, gx, gy, 1);
          else order.throttle = 0;
          if (tgt) order.target = tgt.id;
        }
        orders.push(order); continue;
      }

      // MBT and scout (and any other ground gun)
      const isMbt = u.kind === "mbt";
      const goal = isMbt ? heaviest : nearestFlank;
      const rangeTiles = spec.gun.maxRange / FP;
      const shootAt = (focus && o.tick - focus.seen <= 2 && focus.kind !== "drone") ? focus
        : (nearest && nearest.kind !== "drone" ? nearest : nearest);
      const dShoot = shootAt ? dist(u.x, u.y, shootAt.x, shootAt.y) / FP : 999;

      // movement
      if (isMbt && shootAt && dShoot <= rangeTiles - 2) {
        // in range: halt for a steady gun, face the target with the hull too
        order.throttle = 0;
        const want = angleTo(u.x, u.y, shootAt.x, shootAt.y);
        const d = angDiff(u.heading, want);
        order.steer = clamp(Math.round(d / Math.max(spec.turnRate, 1) * FP), -FP, FP);
      } else if (!isMbt && nearest && nearest.kind === "mbt" && dist(u.x, u.y, nearest.x, nearest.y) < FP * 13) {
        // scout kites away from an MBT, toward our side
        driveTo(order, u, (u.x * 2 - nearest.x + SPAWN[0]) / 2, (u.y * 2 - nearest.y + SPAWN[1]) / 2, 1);
      } else if (goal && (centreOpen || goal.ob.weight < (heaviest?.ob.weight ?? 99) || objectives.length < 3 || isMbt)) {
        const holdR = isMbt ? 1.5 : 1.0;
        driveField(order, u, FIELDS[goal.i], holdR, goal.ob);
      } else if (goal) {
        driveField(order, u, FIELDS[goal.i], 6, goal.ob);
      }

      // weapons: lead the target by shell flight time
      if (shootAt && spec.gun.mode === "direct" && dShoot <= rangeTiles) {
        const shellTilesPerTick = Math.max(spec.gun.shellSpeed / FP, 0.5);
        const flight = dShoot / shellTilesPerTick;
        const vRad = (shootAt.heading ?? 0) / TURN * 2 * Math.PI;
        const vPerTick = (shootAt.speed ?? 0); // Q16.16 tiles/tick
        const ax = Math.round(shootAt.x + Math.cos(vRad) * vPerTick * flight);
        const ay = Math.round(shootAt.y + Math.sin(vRad) * vPerTick * flight);
        order.aimAt = [ax, ay];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ax, ay))) <= Math.max(spec.gun.aimTolerance, 14);
        const steady = !isMbt || Math.abs(u.speed ?? 0) < FP * 0.02;
        if (u.reload === 0 && aimed && steady && u.ammo !== 0) order.fire = [ax, ay];
      }
      orders.push(order);
    }

    const out = { units: orders };
    if (focus && o.tick - lastSay > 400) { out.say = `lantern: focus ${focus.kind}, holding objectives`; lastSay = o.tick; }
    return out;
  },
};
