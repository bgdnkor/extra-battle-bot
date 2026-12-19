// Extra Vanguard v3 — Season 3 ("Combined Arms") tactical controller for battle.training
// Features:
//  - Multi-source terrain-weighted Dijkstra distance fields computed in hello() (zero building collisions)
//  - Adaptive squad drafting (MBT + MBT + Scout + Drone on Nature; MBT + APC + APC + Drone on City/Bridge)
//  - Team-wide focus-fire coordination (concentrate all guns on one killable target)
//  - Strict 0-dispersion halt-to-fire stabilization & tighter long-range aim tolerance
//  - Dynamic objective macro (hold centre + flanks, push unowned flanks when centre is secure, anti-clumping)
//  - Front-armor facing, incoming artillery evasion, anti-air separation, and recon-to-last-contact drone

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;

let rules = null;
let map = null;
let side = 0;
let W = 128;
let H = 128;
let passGrid = null;      // Uint8Array: 1 if ground passable
let moveCost = null;      // Uint16Array: movement cost per tile (scaled)
let objFields = [];       // Int32Array distance fields per objective
let spawnField = null;    // Int32Array distance field to own spawn
let lastContacts = new Map(); // id -> {x, y, tick, vx, vy, kind, hpFrac}
let stuckTicks = new Map();   // unitId -> {lx, ly, count, dir}
let sayTick = -100;

function dist(ax, ay, bx, by) {
  return Math.hypot(bx - ax, by - ay);
}

function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1);
}

function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > FULL / 2 ? d - FULL : d;
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}

function posPassable(x, y) {
  return tilePassable(Math.floor(x / FP), Math.floor(y / FP));
}

function computeDistField(goalTx, goalTy) {
  const N = W * H;
  const d = new Int32Array(N);
  d.fill(0x3fffffff);
  // Find nearest passable tile if goal is blocked
  let stx = clamp(goalTx, 0, W - 1);
  let sty = clamp(goalTy, 0, H - 1);
  if (!tilePassable(stx, sty)) {
    outer: for (let r = 1; r <= 6; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (tilePassable(stx + dx, sty + dy)) {
            stx += dx;
            sty += dy;
            break outer;
          }
        }
      }
    }
  }
  const startIdx = sty * W + stx;
  if (!tilePassable(stx, sty)) return d;

  // Bucketed Dial's algorithm (fast integer Dijkstra in JS, <4ms on 128x128)
  const BUCKETS = 64;
  const buckets = Array.from({ length: BUCKETS }, () => []);
  d[startIdx] = 0;
  buckets[0].push(startIdx);
  let remaining = 1;
  let curDist = 0;

  while (remaining > 0) {
    const b = buckets[curDist & (BUCKETS - 1)];
    if (b.length === 0) {
      curDist++;
      if (curDist > 200000) break;
      continue;
    }
    const idx = b.pop();
    remaining--;
    if (d[idx] !== curDist) continue;
    const x = idx % W;
    const y = (idx - x) / W;

    // 4-connected around buildings & tight gaps
    const nbs = [
      x > 0 ? idx - 1 : -1,
      x + 1 < W ? idx + 1 : -1,
      y > 0 ? idx - W : -1,
      y + 1 < H ? idx + W : -1,
    ];
    for (let i = 0; i < 4; i++) {
      const ni = nbs[i];
      if (ni < 0 || passGrid[ni] === 0) continue;
      const nd = curDist + moveCost[ni];
      if (nd < d[ni]) {
        d[ni] = nd;
        buckets[nd & (BUCKETS - 1)].push(ni);
        remaining++;
      }
    }
  }
  return d;
}

function stepFromField(field, ux, uy) {
  const tx = clamp(Math.floor(ux / FP), 0, W - 1);
  const ty = clamp(Math.floor(uy / FP), 0, H - 1);
  let bestVal = field[ty * W + tx];
  let bestTx = tx;
  let bestTy = ty;

  // Look in a 2-tile neighborhood for smooth cornering while verifying passability
  for (let dy = -2; dy <= 2; dy++) {
    for (let dx = -2; dx <= 2; dx++) {
      if (dx === 0 && dy === 0) continue;
      const nx = tx + dx;
      const ny = ty + dy;
      if (!tilePassable(nx, ny)) continue;
      // Avoid diagonal corner-cutting through buildings/walls
      if (dx !== 0 && dy !== 0) {
        if (!tilePassable(tx + Math.sign(dx), ty) || !tilePassable(tx, ty + Math.sign(dy))) continue;
      }
      if (Math.abs(dx) === 2 || Math.abs(dy) === 2) {
        const mx = tx + Math.round(dx / 2);
        const my = ty + Math.round(dy / 2);
        if (!tilePassable(mx, my)) continue;
      }
      const val = field[ny * W + nx];
      if (val < bestVal) {
        bestVal = val;
        bestTx = nx;
        bestTy = ny;
      }
    }
  }
  if (bestTx === tx && bestTy === ty) return null;
  return [bestTx * FP + FP / 2, bestTy * FP + FP / 2];
}

function hasClearShot(ax, ay, bx, by, smokes, targetIsAir) {
  const dx = bx - ax;
  const dy = by - ay;
  const d = Math.hypot(dx, dy);
  if (d < FP * 0.5) return true;
  const steps = Math.max(4, Math.ceil((d / FP) * 2.5));
  const maxForest = (rules.forestStopsShellsAfter ?? 4);
  let forestHits = 0;
  let lastTile = -1;

  // Check smoke occlusion
  if (smokes && smokes.length > 0) {
    for (const s of smokes) {
      const sr = s.radius || (FP * 3.5);
      // Closest point on segment AB to smoke center
      const t = clamp(((s.x - ax) * dx + (s.y - ay) * dy) / (d * d), 0, 1);
      const px = ax + dx * t;
      const py = ay + dy * t;
      if (Math.hypot(s.x - px, s.y - py) < sr * 0.9) return false;
    }
  }

  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const x = ax + dx * t;
    const y = ay + dy * t;
    const tx = Math.floor(x / FP);
    const ty = Math.floor(y / FP);
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
    const idx = ty * W + tx;
    if (idx === lastTile) continue;
    lastTile = idx;
    const tc = map.terrain[idx];
    // Ruins (6) and buildings (8) block direct shots
    if (tc === 6 || tc === 8) return false;
    if (!targetIsAir && tc === 1) {
      forestHits++;
      if (forestHits >= maxForest) return false;
    }
  }
  return true;
}

function hasFriendlyInLine(shooter, tx, ty, allUnits) {
  const dx = tx - shooter.x;
  const dy = ty - shooter.y;
  const d2 = dx * dx + dy * dy;
  if (d2 < 1) return false;
  const d = Math.sqrt(d2);
  for (const ally of allUnits) {
    if (!ally.alive || ally.id === shooter.id || ally.kind === "drone") continue;
    const proj = ((ally.x - shooter.x) * dx + (ally.y - shooter.y) * dy) / d2;
    if (proj <= 0.05 || proj >= 0.98) continue;
    const px = shooter.x + dx * proj;
    const py = shooter.y + dy * proj;
    const perp = Math.hypot(ally.x - px, ally.y - py);
    if (perp < FP * 1.15 && proj * d < d) return true;
  }
  return false;
}

function predictTarget(shooter, contact, spec) {
  const shellSpeed = spec.gun?.shellSpeed || (FP * 2.5);
  const d = dist(shooter.x, shooter.y, contact.x, contact.y);
  const flightTicks = clamp(d / Math.max(FP * 0.5, shellSpeed), 0, 28);
  const rad = (contact.heading / FULL) * TWO_PI;
  const vx = Math.cos(rad) * (contact.speed || 0);
  const vy = Math.sin(rad) * (contact.speed || 0);
  const lx = clamp(Math.round(contact.x + vx * flightTicks * 0.95), FP, (W - 1) * FP);
  const ly = clamp(Math.round(contact.y + vy * flightTicks * 0.95), FP, (H - 1) * FP);
  return [lx, ly];
}

function canHitAir(spec) {
  if (!spec || !spec.gun) return false;
  if (spec.gun.antiAir === true) return true;
  if (spec.gun.antiAir === false) return false;
  // Fallback for s2 rules: non-mbt direct guns can hit air
  return spec.gun.mode === "direct";
}

function steerToPoint(u, spec, gx, gy, reverseAllowed, allUnits) {
  const want = angleTo(u.x, u.y, gx, gy);
  // Check forward passability & ally collision avoidance; fan out if blocked
  const offsets = [0, 256, -256, 512, -512, 853, -853, 1195, -1195];
  let chosen = want;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * TWO_PI;
    const p1x = u.x + Math.cos(rad) * FP * 1.1;
    const p1y = u.y + Math.sin(rad) * FP * 1.1;
    const p2x = u.x + Math.cos(rad) * FP * 2.0;
    const p2y = u.y + Math.sin(rad) * FP * 2.0;
    const ok1 = posPassable(p1x, p1y);
    const ok2 = posPassable(p2x, p2y);
    if (!ok1 || !ok2) continue;
    let allyBlocked = false;
    if (allUnits) {
      for (const ally of allUnits) {
        if (!ally.alive || ally.id === u.id || ally.kind === "drone") continue;
        if (dist(p1x, p1y, ally.x, ally.y) < FP * 1.35) {
          allyBlocked = true;
          break;
        }
      }
    }
    if (!allyBlocked) {
      chosen = a;
      break;
    }
  }
  const diff = angDiff(u.heading, chosen);
  const tr = Math.max(1, spec.turnRate || 64);

  if (reverseAllowed && Math.abs(diff) > 1536) {
    const revAngle = (chosen + FULL / 2) & (FULL - 1);
    const rdiff = angDiff(u.heading, revAngle);
    return {
      steer: clamp(Math.round((rdiff / tr) * FP), -FP, FP),
      throttle: -FP,
    };
  }
  const steer = clamp(Math.round((diff / tr) * FP), -FP, FP);
  const throttle = Math.abs(diff) > 768 ? Math.round(FP * 0.25) : Math.abs(diff) > 384 ? Math.round(FP * 0.65) : FP;
  return { steer, throttle };
}

function choosePrimaryTarget(groundUnits, contacts, smokes, allUnits) {
  if (!contacts || contacts.length === 0) return null;
  let bestId = null;
  let bestScore = -1e9;
  for (const c of contacts) {
    let shooters = 0;
    let minD = Infinity;
    const targetIsAir = c.kind === "drone";
    for (const u of groundUnits) {
      const spec = rules.units[u.kind];
      if (!spec?.gun || spec.gun.mode !== "direct") continue;
      if (targetIsAir && !canHitAir(spec)) continue;
      const d = dist(u.x, u.y, c.x, c.y);
      if (d < minD) minD = d;
      if (d <= spec.gun.maxRange * 1.05 && hasClearShot(u.x, u.y, c.x, c.y, smokes, targetIsAir) && !hasFriendlyInLine(u, c.x, c.y, allUnits)) {
        shooters++;
      }
    }
    if (shooters === 0) continue;
    const hpRatio = (c.hpFrac ?? FP) / FP;
    let s = shooters * 550 + (1 - hpRatio) * 500 - (minD / FP) * 10;
    if (c.kind === "artillery" || c.kind === "missile") s += 300;
    else if (c.kind === "mbt") s += 240;
    else if (c.kind === "apc") s += 200;
    else if (c.kind === "scout") s += 120;
    if (s > bestScore) {
      bestScore = s;
      bestId = c.id;
    }
  }
  return bestId;
}

function pickBestTarget(u, spec, contacts, smokes, allUnits, primaryTargetId) {
  const isAirGun = canHitAir(spec);
  const maxR = spec.gun?.maxRange || (FP * 18);
  let best = null;
  let bestScore = -1e9;

  for (const c of contacts) {
    const targetIsAir = c.kind === "drone";
    if (targetIsAir && !isAirGun) continue;
    const d = dist(u.x, u.y, c.x, c.y);
    if (d > maxR * 1.35) continue;

    const clear = hasClearShot(u.x, u.y, c.x, c.y, smokes, targetIsAir);
    const inRange = d <= maxR;
    let score = 1000 - (d / FP) * 14;
    if (inRange) score += 450;
    if (clear) score += 520;
    if (primaryTargetId !== null && c.id === primaryTargetId && inRange && clear) {
      score += 750; // Strong team focus-fire
    }
    // Focus-fire low HP enemies
    const hpRatio = (c.hpFrac ?? FP) / FP;
    score += (1 - hpRatio) * 420;
    // Prioritize high-threat targets
    if (c.kind === "artillery" || c.kind === "missile") score += 260;
    else if (c.kind === "mbt") score += 180;
    else if (c.kind === "apc") score += 170;
    else if (c.kind === "drone" && isAirGun) score += 240;

    if (hasFriendlyInLine(u, c.x, c.y, allUnits)) score -= 650;
    if (score > bestScore) {
      bestScore = score;
      best = c;
    }
  }
  return best;
}

function isCentreObj(obj) {
  if ((obj.weight || 1) >= 3) return true;
  return Math.abs(obj.x - (W * FP) / 2) < FP * 10 && Math.abs(obj.y - (H * FP) / 2) < FP * 10;
}

function assignObjectives(groundUnits, objectives, tick, score, contacts) {
  const assignment = new Map();
  if (!objectives || objectives.length === 0 || groundUnits.length === 0) return assignment;

  const centreOpensAt = rules.centreOpensAt ?? 0;
  const centreActive = tick >= centreOpensAt - 120;
  const sp = map.spawns?.[side] || [W / 2, H / 2];
  const spx = sp[0] * FP;
  const spy = sp[1] * FP;

  let centreIdx = -1;
  const flanks = [];
  for (let i = 0; i < objectives.length; i++) {
    if (isCentreObj(objectives[i])) centreIdx = i;
    else flanks.push(i);
  }
  // Sort flanks by distance from our spawn (flanks[0] = home flank, flanks[1] = enemy flank)
  flanks.sort((a, b) => dist(spx, spy, objectives[a].x, objectives[a].y) - dist(spx, spy, objectives[b].x, objectives[b].y));
  const homeFlank = flanks.length > 0 ? flanks[0] : -1;
  const enemyFlank = flanks.length > 1 ? flanks[flanks.length - 1] : -1;

  const pathDist = (u, oi) => {
    const utx = clamp(Math.floor(u.x / FP), 0, W - 1);
    const uty = clamp(Math.floor(u.y / FP), 0, H - 1);
    const f = objFields[oi];
    return f ? f[uty * W + utx] : Math.round(dist(u.x, u.y, objectives[oi].x, objectives[oi].y) / FP) * 10;
  };

  const hasEnemyNear = (obj, radiusTiles) => {
    for (const c of contacts || []) {
      if (c.kind === "drone") continue;
      if (dist(c.x, c.y, obj.x, obj.y) < FP * radiusTiles) return true;
    }
    return false;
  };

  let remaining = [...groundUnits];

  // 1. Dedicated home-flank holder when homeFlank exists and we have 2+ units
  if (homeFlank >= 0 && remaining.length >= 2) {
    const hObj = objectives[homeFlank];
    const hOwned = hObj.owner === side && hObj.state === "held";
    const hThreat = hasEnemyNear(hObj, 22);
    // Always keep a holder if not owned or threatened, or if we have 3+ units
    if (!hOwned || hThreat || remaining.length >= 3) {
      let holder = null;
      let bestHScore = -1e9;
      for (const u of remaining) {
        const pd = pathDist(u, homeFlank);
        let s = -pd;
        if (u.kind === "apc") s += 380;
        else if (u.kind === "scout") s += 320;
        if (dist(u.x, u.y, hObj.x, hObj.y) <= (hObj.radius || FP * 5)) {
          s += 300;
        }
        if (s > bestHScore) {
          bestHScore = s;
          holder = u;
        }
      }
      if (holder) {
        assignment.set(holder.id, homeFlank);
        remaining = remaining.filter((u) => u.id !== holder.id);
      }
    }
  }

  // 2. Main combat force: centre + aggressive flank capture when centre is secure
  if (centreIdx >= 0 && centreActive) {
    const cObj = objectives[centreIdx];
    const cSecure = cObj.owner === side && cObj.state === "held" && !hasEnemyNear(cObj, 22);
    const eObj = enemyFlank >= 0 ? objectives[enemyFlank] : null;
    const needEnemyFlank = eObj && (eObj.owner !== side || eObj.state !== "held");

    if (cSecure && needEnemyFlank && remaining.length >= 2) {
      // Keep closest unit on centre, send the rest to capture enemyFlank!
      remaining.sort((a, b) => pathDist(a, centreIdx) - pathDist(b, centreIdx));
      assignment.set(remaining[0].id, centreIdx);
      for (let i = 1; i < remaining.length; i++) {
        assignment.set(remaining[i].id, enemyFlank);
      }
    } else {
      for (const u of remaining) {
        assignment.set(u.id, centreIdx);
      }
    }
  } else if (centreIdx >= 0 && tick >= centreOpensAt - 260) {
    // Stage near centre just before it opens
    for (const u of remaining) assignment.set(u.id, centreIdx);
  } else {
    // Early game or no-centre map: capture unowned flank
    const targetObj = enemyFlank >= 0 ? enemyFlank : (homeFlank >= 0 ? homeFlank : centreIdx);
    for (const u of remaining) {
      if (targetObj >= 0) assignment.set(u.id, targetObj);
    }
  }

  return assignment;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d || !d.roster || !d.costs) return undefined;
    let fam = h.map?.family;
    if (!fam && h.map?.terrain) {
      let bld = 0, brg = 0;
      for (let i = 0; i < h.map.terrain.length; i++) {
        const t = h.map.terrain[i];
        if (t === 8) bld++;
        else if (t === 7) brg++;
      }
      fam = bld > 30 ? "city" : brg > 60 ? "bridge" : "nature";
    }
    fam = fam || "nature";
    // Combined-arms squads tuned per map family:
    // - City / Bridge: MBT + APC + APC + Drone (2x capture weight + anti-air + tough front armor)
    // - Nature: MBT + MBT + Scout + Drone (long-range 30-tile MBT firepower with 36-tile drone spotting)
    const candidates = fam === "nature"
      ? [
          ["mbt", "mbt", "scout", "drone"],
          ["mbt", "apc", "apc", "drone"],
          ["mbt", "mbt", "scout", "scout"],
        ]
      : [
          ["mbt", "apc", "apc", "drone"],
          ["mbt", "mbt", "scout", "drone"],
          ["mbt", "mbt", "scout", "scout"],
        ];
    for (const pick of candidates) {
      if (pick.length < d.min || pick.length > d.max) continue;
      if (!pick.every((k) => d.roster.includes(k))) continue;
      const cost = pick.reduce((sum, k) => sum + (d.costs[k] ?? 99), 0);
      if (cost <= d.budget) return pick;
    }
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    lastContacts.clear();
    stuckTicks.clear();
    sayTick = -100;

    const N = W * H;
    passGrid = new Uint8Array(N);
    moveCost = new Uint16Array(N);
    for (let i = 0; i < N; i++) {
      const sp = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (sp > 0) {
        passGrid[i] = 1;
        // Prefer roads (cost ~6), plain (10), forest/ford (16-20)
        moveCost[i] = clamp(Math.round(10 / sp), 4, 30);
      } else {
        passGrid[i] = 0;
        moveCost[i] = 999;
      }
    }

    objFields = (h.objectives || []).map((o) =>
      computeDistField(Math.floor(o.x / FP), Math.floor(o.y / FP))
    );
    const sp = map.spawns?.[side];
    spawnField = sp ? computeDistField(sp[0], sp[1]) : null;
  },

  tick(o) {
    // Update contact memory
    for (const c of o.contacts || []) {
      const prev = lastContacts.get(c.id);
      const vx = prev && o.tick > prev.tick ? (c.x - prev.x) / (o.tick - prev.tick) : 0;
      const vy = prev && o.tick > prev.tick ? (c.y - prev.y) / (o.tick - prev.tick) : 0;
      lastContacts.set(c.id, { x: c.x, y: c.y, tick: o.tick, vx, vy, kind: c.kind, hpFrac: c.hpFrac });
    }

    const orders = [];
    const aliveUnits = o.units.filter((u) => u.alive);
    const groundUnits = aliveUnits.filter((u) => u.kind !== "drone");
    const objAssign = assignObjectives(groundUnits, o.objectives, o.tick, o.score, o.contacts || []);
    const primaryTargetId = choosePrimaryTarget(groundUnits, o.contacts || [], o.smokes || [], o.units);

    for (const u of aliveUnits) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // 1. Incoming artillery dodge (highest priority for ground units)
      let dodgeGoal = null;
      if (u.kind !== "drone" && o.incoming && o.incoming.length > 0) {
        for (const inc of o.incoming) {
          const idist = dist(u.x, u.y, inc.x, inc.y);
          if (idist < FP * 4.5) {
            const away = angleTo(inc.x, inc.y, u.x, u.y);
            const rad = (away / FULL) * TWO_PI;
            dodgeGoal = [
              clamp(u.x + Math.cos(rad) * FP * 6, FP, (W - 1) * FP),
              clamp(u.y + Math.sin(rad) * FP * 6, FP, (H - 1) * FP),
            ];
            break;
          }
        }
      }

      // 2. Drone recon & survival behavior
      if (u.kind === "drone") {
        // Stay at safe spotting ring (22-30 tiles) from anti-air threats, orbit objectives
        let threat = null;
        let threatD = Infinity;
        for (const c of o.contacts || []) {
          if (c.kind === "scout" || c.kind === "apc" || c.kind === "missile" || c.kind === "engineer") {
            const cd = dist(u.x, u.y, c.x, c.y);
            if (cd < threatD) {
              threatD = cd;
              threat = c;
            }
          }
        }
        let gx = (W * FP) / 2;
        let gy = (H * FP) / 2;
        if (threat && threatD < FP * 21) {
          // Kite away while orbiting laterally
          const away = (angleTo(threat.x, threat.y, u.x, u.y) + 380) & (FULL - 1);
          const rad = (away / FULL) * TWO_PI;
          gx = clamp(u.x + Math.cos(rad) * FP * 10, FP * 4, (W - 4) * FP);
          gy = clamp(u.y + Math.sin(rad) * FP * 10, FP * 4, (H - 4) * FP);
        } else {
          // Orbit unowned/contested objective or search last contact when no enemies visible
          const objs = o.objectives || [];
          let focusObj = null;
          if ((o.contacts || []).length === 0) {
            // Check fresh last contact
            let freshest = null;
            for (const lc of lastContacts.values()) {
              if (o.tick - lc.tick < 450 && (!freshest || lc.tick > freshest.tick)) freshest = lc;
            }
            if (freshest) {
              focusObj = { x: freshest.x, y: freshest.y };
            }
          }
          if (!focusObj) {
            for (const obj of objs) {
              if (isCentreObj(obj)) { focusObj = obj; break; }
            }
          }
          if (!focusObj && objs.length > 0) {
            focusObj = objs[Math.floor(o.tick / 300) % objs.length];
          }
          if (focusObj) {
            const ang = ((o.tick * 12) % FULL) / FULL * TWO_PI;
            gx = clamp(focusObj.x + Math.cos(ang) * FP * 11, FP * 4, (W - 4) * FP);
            gy = clamp(focusObj.y + Math.sin(ang) * FP * 11, FP * 4, (H - 4) * FP);
          }
        }
        if (o.canMove) {
          const want = angleTo(u.x, u.y, gx, gy);
          const diff = angDiff(u.heading, want);
          const tr = Math.max(1, spec.turnRate || 128);
          order.steer = clamp(Math.round((diff / tr) * FP), -FP, FP);
          order.throttle = Math.abs(diff) > 1024 ? Math.round(FP * 0.4) : FP;
        }
        orders.push(order);
        continue;
      }

      // 3. Target acquisition & weapon firing
      const target = pickBestTarget(u, spec, o.contacts || [], o.smokes || [], o.units, primaryTargetId);
      let shouldHaltToFire = false;

      if (target && spec.gun && spec.gun.mode === "direct") {
        const [lx, ly] = predictTarget(u, target, spec);
        order.aimAt = [lx, ly];
        const aimAngle = angleTo(u.x, u.y, lx, ly);
        const aimErr = Math.abs(angDiff(u.turret, aimAngle));
        const d = dist(u.x, u.y, target.x, target.y);
        const clear = hasClearShot(u.x, u.y, target.x, target.y, o.smokes || [], target.kind === "drone");
        const ff = hasFriendlyInLine(u, lx, ly, o.units);

        // Stabilize hull earlier for true 0-dispersion precision shot
        const haltTicks = u.kind === "mbt" ? 7 : 4;
        if (d <= spec.gun.maxRange && clear && !ff && u.reload <= haltTicks && !dodgeGoal) {
          shouldHaltToFire = true;
        }
        const tol = (u.kind === "mbt" && d > FP * 12)
          ? Math.min(spec.gun.aimTolerance || 64, 28)
          : (spec.gun.aimTolerance || 64);
        const steadyOk = u.kind !== "mbt" || d <= FP * 10 || Math.abs(u.speed || 0) <= FP * 0.05 || u.hp <= 25;
        if (u.reload === 0 && d <= spec.gun.maxRange && aimErr <= tol && clear && !ff && steadyOk) {
          if (u.ammo !== 0) {
            order.fire = true;
          }
        }
      }

      // 4. Movement & positioning
      if (o.canMove) {
        const objIdx = objAssign.has(u.id) ? objAssign.get(u.id) : -1;
        const assignedObj = objIdx >= 0 ? o.objectives[objIdx] : null;
        const inZone = assignedObj ? dist(u.x, u.y, assignedObj.x, assignedObj.y) <= Math.max(FP * 2.5, (assignedObj.radius || FP * 4) * 0.8) : false;

        // Track stuck state (never count as stuck when intentionally holding objective or halted to fire)
        let st = stuckTicks.get(u.id);
        if (!st) {
          st = { lx: u.x, ly: u.y, count: 0, dir: (u.id % 2 === 0 ? 1 : -1) };
          stuckTicks.set(u.id, st);
        }
        if (inZone || shouldHaltToFire) {
          st.count = 0;
        } else if (u.blocked) {
          st.count += 2;
        } else if (dist(u.x, u.y, st.lx, st.ly) < FP * 0.03) {
          st.count++;
        } else {
          st.count = 0;
        }
        st.lx = u.x;
        st.ly = u.y;

        if (dodgeGoal) {
          const mv = steerToPoint(u, spec, dodgeGoal[0], dodgeGoal[1], false, o.units);
          order.steer = mv.steer;
          order.throttle = mv.throttle;
        } else if (st.count > 24) {
          // Unstick maneuver: brief reverse + turn
          order.throttle = -FP;
          order.steer = st.dir * FP;
          if (st.count > 38) {
            st.count = 0;
            st.dir = -st.dir;
          }
        } else if (u.kind === "mbt" && u.ammo === 0 && spawnField) {
          // Resupply empty MBT at spawn
          const step = stepFromField(spawnField, u.x, u.y);
          if (step) {
            const mv = steerToPoint(u, spec, step[0], step[1], false, o.units);
            order.steer = mv.steer;
            order.throttle = mv.throttle;
          }
        } else if (shouldHaltToFire) {
          // Zero-dispersion steady shot + angle MBT front armor toward threat
          order.throttle = 0;
          if (u.kind === "mbt" && target && u.reload > 2) {
            const toEnemy = angleTo(u.x, u.y, target.x, target.y);
            const diff = angDiff(u.heading, toEnemy);
            order.steer = Math.abs(diff) > 128 ? clamp(Math.round((diff / Math.max(1, spec.turnRate)) * FP), -FP, FP) : 0;
          } else {
            order.steer = 0;
          }
        } else {
          // Navigate to assigned objective via precomputed Dijkstra field
          let moved = false;

          if (assignedObj) {
            if (inZone) {
              // Hold objective while angling front armor to enemy (or map center)
              order.throttle = 0;
              if (target) {
                const toEnemy = angleTo(u.x, u.y, target.x, target.y);
                const diff = angDiff(u.heading, toEnemy);
                order.steer = Math.abs(diff) > 160 ? clamp(Math.round((diff / Math.max(1, spec.turnRate)) * FP), -FP, FP) : 0;
              } else {
                order.steer = 0;
              }
              moved = true;
            } else if (objFields[objIdx]) {
              const step = stepFromField(objFields[objIdx], u.x, u.y);
              if (step) {
                const mv = steerToPoint(u, spec, step[0], step[1], false, o.units);
                order.steer = mv.steer;
                order.throttle = mv.throttle;
                moved = true;
              }
            }
          }

          if (!moved && target && spec.gun?.mode === "direct") {
            const d = dist(u.x, u.y, target.x, target.y);
            if (d > spec.gun.maxRange * 0.85) {
              const mv = steerToPoint(u, spec, target.x, target.y, false, o.units);
              order.steer = mv.steer;
              order.throttle = mv.throttle;
            } else if (u.kind === "mbt") {
              order.throttle = 0;
              const toEnemy = angleTo(u.x, u.y, target.x, target.y);
              const diff = angDiff(u.heading, toEnemy);
              order.steer = Math.abs(diff) > 160 ? clamp(Math.round((diff / Math.max(1, spec.turnRate)) * FP), -FP, FP) : 0;
            }
          }
        }
      }

      orders.push(order);
    }

    const resp = { units: orders };
    if (o.tick - sayTick >= 400 && o.tick > 0) {
      sayTick = o.tick;
      resp.say = `Vanguard S3 | score ${o.score[side]}-${o.score[1 - side]} | contacts ${(o.contacts || []).length}`;
    }
    return resp;
  },
};
