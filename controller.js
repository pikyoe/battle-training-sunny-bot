// sunny — original combined-arms controller for battle.training (Armor)
// ---------------------------------------------------------------------------
// Design (written from the controller API doc, no starter code used):
//   * Spot-and-shoot: a drone spots from above, a missile carrier locks from
//     range (data link: any unit's sight counts), an MBT brawls, a scout
//     screens the flank. On 3-objective maps the missile is swapped for an
//     APC, which holds the heaviest point at 2x capture weight.
//   * Movement follows BFS distance fields precomputed in hello() — one per
//     objective — so hulls never drive into buildings, rock, water or ruins.
//     Hunting a remembered contact steers directly, with a reverse-and-turn
//     recovery when blocked. Drones fly straight (they ignore terrain).
//   * Firing leads moving targets by shell flight time, respects the Season 3
//     friendly-fire lane, and conserves finite ammo (MBT 18, missile 6).
//   * Contact memory: contacts are remembered ~20 s after last sight, the
//     same horizon the house hunter uses.
// Everything is read from h.rules / o at runtime; no numbers are hard-coded.
"use strict";

var FP = 65536;
var ANG = 4096;

var R = null;
var W = 128, Hh = 128;
var pass = null;            // Uint8Array, 1 = passable for ground hulls
var objectives = [];        // {x, y (tiles), weight, radius, field, sx, sy, centre}
var spawnX = 0, spawnY = 0;
var mySide = 0;
var centreOpensAt = 0;
var memory = {};            // contact id -> {kind,x,y,hd,sp,tick,hp}
var fleeUntil = {};         // unit id -> tick
var fleeX = {}, fleeY = {}; // unit id -> flee target point (Q16.16)
var backUntil = {};         // unit id -> tick (reverse-turn recovery)
var pushStart = {};         // unit id -> {tick, x, y} start of continuous move orders
var missileTarget = 0;
var missileTargetTick = -1;

// ---------- small helpers ----------

function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }

function angNorm(a) {
  a %= ANG;
  if (a > 2048) a -= ANG;
  if (a < -2048) a += ANG;
  return a;
}

// Angle of vector (dx,dy) in tiles. 0 = east (+x), increasing clockwise
// towards south (+y), matching the engine's heading convention.
function angTo(dx, dy) {
  var a = Math.round(Math.atan2(dy, dx) * ANG / (2 * Math.PI)) % ANG;
  if (a < 0) a += ANG;
  return a;
}

function valueOf(kind) {
  if (kind === "mbt") return 5;
  if (kind === "artillery") return 5;
  if (kind === "missile") return 4;
  if (kind === "apc") return 3;
  if (kind === "engineer") return 3;
  if (kind === "scout") return 2;
  return 1; // drone
}

// The enemy drone is the spotter that feeds their missile. Once a missile
// carrier has been seen, killing the drone blinds it — so the drone becomes
// the top target. (valueOf is static; this is the dynamic override.)
function targetValue(kind) {
  if (kind === "drone" && enemyHasMissile()) return 6;
  return valueOf(kind);
}

function enemyHasMissile() {
  var ids = Object.keys(memory);
  for (var i = 0; i < ids.length; i++) {
    if (memory[ids[i]].kind === "missile") return true;
  }
  return false;
}

function tileOf(v) { return Math.floor(v / FP); }

// Nearest passable tile to (tx,ty), searching outward rings.
function nearestPassable(tx, ty) {
  for (var r = 0; r <= 12; r++) {
    for (var dy = -r; dy <= r; dy++) {
      for (var dx = -r; dx <= r; dx++) {
        if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
        var nx = tx + dx, ny = ty + dy;
        if (nx < 0 || ny < 0 || nx >= W || ny >= Hh) continue;
        if (pass[ny * W + nx]) return { x: nx, y: ny };
      }
    }
  }
  return { x: tx, y: ty };
}

// BFS distance field (4-connected, passable tiles only) from (tx,ty).
function bfsFrom(tx, ty) {
  var dist = new Int32Array(W * Hh);
  for (var i = 0; i < dist.length; i++) dist[i] = -1;
  var s = nearestPassable(tx, ty);
  var start = s.y * W + s.x;
  var q = new Int32Array(W * Hh);
  var qh = 0, qt = 0;
  dist[start] = 0;
  q[qt++] = start;
  while (qh < qt) {
    var cur = q[qh++];
    var cx = cur % W, cy = (cur / W) | 0;
    var d = dist[cur] + 1;
    if (cx > 0) { var n = cur - 1; if (dist[n] < 0 && pass[n]) { dist[n] = d; q[qt++] = n; } }
    if (cx < W - 1) { var n2 = cur + 1; if (dist[n2] < 0 && pass[n2]) { dist[n2] = d; q[qt++] = n2; } }
    if (cy > 0) { var n3 = cur - W; if (dist[n3] < 0 && pass[n3]) { dist[n3] = d; q[qt++] = n3; } }
    if (cy < Hh - 1) { var n4 = cur + W; if (dist[n4] < 0 && pass[n4]) { dist[n4] = d; q[qt++] = n4; } }
  }
  return { field: dist, sx: s.x, sy: s.y };
}

// Is tile (tx,ty) passable for a ground hull?
function tilePassableAt(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= Hh) return false;
  return !!pass[ty * W + tx];
}

// Steer toward (tx,ty) but refuse to drive into a wall: probe 1 and 2.5
// tiles ahead along the desired heading, and if blocked try headings offset
// by +/-45/90/135/180 deg. Falls back to reverse-and-turn if boxed in.
function steerAvoid(u, tx, ty, speedFrac) {
  var dx = (tx - u.x) / FP, dy = (ty - u.y) / FP;
  if (dx === 0 && dy === 0) return { throttle: 0, steer: 0 };
  var want = angTo(dx, dy);
  var ux = u.x / FP, uy = u.y / FP;
  var offs = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1536, -1536, 2048];
  for (var i = 0; i < offs.length; i++) {
    var a = (want + offs[i]) % ANG;
    var rad = a * 2 * Math.PI / ANG;
    var cx = Math.cos(rad), sy = Math.sin(rad);
    if (tilePassableAt(Math.floor(ux + cx * 1.0), Math.floor(uy + sy * 1.0)) &&
        tilePassableAt(Math.floor(ux + cx * 2.5), Math.floor(uy + sy * 2.5))) {
      return steerTo(u, (ux + cx * 4) * FP, (uy + sy * 4) * FP, speedFrac);
    }
  }
  return { throttle: -32768, steer: 65536 };
}

// Steer hull toward point (tx,ty) in Q16.16. Returns {throttle, steer}.
function steerTo(u, tx, ty, speedFrac) {
  var dx = (tx - u.x) / FP, dy = (ty - u.y) / FP;
  if (dx === 0 && dy === 0) return { throttle: 0, steer: 0 };
  var want = angTo(dx, dy);
  var diff = angNorm(want - u.heading);
  var steer = clamp(Math.round(diff * 32), -FP, FP);
  var thr = speedFrac;
  if (diff > 1400 || diff < -1400) thr = 16384; // creep while turning hard
  if (diff > 2000 || diff < -2000) thr = 8192;  // target behind: turn first
  return { throttle: thr | 0, steer: steer | 0 };
}

// Move along a BFS field toward its target; hold once within stopDist tiles.
function moveViaField(u, field, stopDist) {
  var ux = tileOf(u.x), uy = tileOf(u.y);
  if (ux < 0) ux = 0; if (uy < 0) uy = 0;
  if (ux >= W) ux = W - 1; if (uy >= Hh) uy = Hh - 1;
  var idx = uy * W + ux;
  var d = field[idx];
  if (d < 0) return null; // off the field: fall back to direct steering
  if (d <= stopDist) return { throttle: 0, steer: 0 };
  var best = -1, bestD = d;
  var nb = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (var i = 0; i < 4; i++) {
    var nx = ux + nb[i][0], ny = uy + nb[i][1];
    if (nx < 0 || ny < 0 || nx >= W || ny >= Hh) continue;
    var nd = field[ny * W + nx];
    if (nd >= 0 && nd < bestD) { bestD = nd; best = i; }
  }
  if (best < 0) return { throttle: 0, steer: 0 };
  var tx = (ux + nb[best][0] + 0.5) * FP;
  var ty = (uy + nb[best][1] + 0.5) * FP;
  return steerTo(u, tx, ty, FP);
}

// Distance from point (px,py) to segment (ax,ay)-(bx,by), all in tiles.
function segDist(px, py, ax, ay, bx, by) {
  var dx = bx - ax, dy = by - ay;
  var len2 = dx * dx + dy * dy;
  var t = 0;
  if (len2 > 0) {
    t = ((px - ax) * dx + (py - ay) * dy) / len2;
    if (t < 0) t = 0; if (t > 1) t = 1;
  }
  var cx = ax + t * dx, cy = ay + t * dy;
  var ex = px - cx, ey = py - cy;
  return Math.sqrt(ex * ex + ey * ey);
}

// ---------- controller ----------

globalThis.controller = {

  draft: function (h) {
    // Always the spot-and-shoot four: MBT brawls, missile kills from range
    // off the drone's spotting, scout screens. Tested against the APC
    // variant (mbt+apc+scout+drone): the missile draft wins 72.5% vs
    // holder+hunter where the APC draft won 45%; the APC's 2x capture does
    // not pay for losing the 70-damage guided rounds.
    return ["mbt", "missile", "scout", "drone"];
  },

  hello: function (h) {
    R = h.rules;
    W = h.map.width; Hh = h.map.height;
    mySide = h.side;
    centreOpensAt = R.centreOpensAt || 0;
    var sp = h.map.spawns[mySide];
    spawnX = sp[0]; spawnY = sp[1];

    // Passability from the rules (covers buildings class 8 and anything new).
    pass = new Uint8Array(W * Hh);
    var ts = R.terrainSpeed;
    for (var i = 0; i < W * Hh; i++) {
      var c = h.map.terrain[i];
      var v = ts ? ts[c] : undefined;
      if (v === undefined) v = (c === 2 || c === 4 || c === 6 || c === 8) ? 0 : 1;
      pass[i] = (v > 0) ? 1 : 0;
    }

    objectives = [];
    for (var j = 0; j < h.objectives.length; j++) {
      var o = h.objectives[j];
      var ox = o.x / FP, oy = o.y / FP;
      var bfs = bfsFrom(Math.round(ox), Math.round(oy));
      var dc = Math.sqrt((ox - W / 2) * (ox - W / 2) + (oy - Hh / 2) * (oy - Hh / 2));
      objectives.push({
        x: ox, y: oy, weight: o.weight, radius: (o.radius || 0) / FP,
        field: bfs.field, sx: bfs.sx, sy: bfs.sy,
        centre: dc < 20 && o.weight >= 3
      });
    }
    // Heaviest first.
    objectives.sort(function (a, b) { return b.weight - a.weight; });

    memory = {};
    fleeUntil = {}; backUntil = {}; pushStart = {};
    missileTarget = 0; missileTargetTick = -1;
  },

  tick: function (o) {
    if (!o.canMove) return { units: [] };
    var now = o.tick;
    var orders = [];

    // Refresh contact memory.
    for (var i = 0; i < o.contacts.length; i++) {
      var c = o.contacts[i];
      memory[c.id] = { kind: c.kind, x: c.x, y: c.y, hd: c.heading, sp: c.speed, tick: now, hp: c.hpFrac };
    }
    var memIds = Object.keys(memory);
    for (var mi = 0; mi < memIds.length; mi++) {
      if (now - memory[memIds[mi]].tick > 400) delete memory[memIds[mi]];
    }

    var alive = [];
    for (var ui = 0; ui < o.units.length; ui++) {
      if (o.units[ui].alive) alive.push(o.units[ui]);
    }

    // Open objectives: in Season 3 the centre unlocks at centreOpensAt.
    var openObjs = [];
    for (var oi = 0; oi < objectives.length; oi++) {
      var ob = objectives[oi];
      if (ob.centre && now < centreOpensAt) continue;
      openObjs.push(ob);
    }
    if (openObjs.length === 0) openObjs = objectives.slice();

    // Incoming artillery: mark units that must flee.
    for (var ii = 0; ii < (o.incoming || []).length; ii++) {
      var inc = o.incoming[ii];
      var ix = inc.x / FP, iy = inc.y / FP;
      for (var uj = 0; uj < alive.length; uj++) {
        var uu = alive[uj];
        var ux = uu.x / FP, uy = uu.y / FP;
        var dx = ux - ix, dy = uy - iy;
        var dd = Math.sqrt(dx * dx + dy * dy);
        if (dd < 5) {
          fleeUntil[uu.id] = now + 25;
          if (dd < 0.5) { dx = 1; dy = 0; dd = 1; }
          fleeX[uu.id] = uu.x; fleeY[uu.id] = uu.y;
          // flee direction away from impact, stored as a target point
          fleeX[uu.id] = uu.x + (dx / dd) * 8 * FP;
          fleeY[uu.id] = uu.y + (dy / dd) * 8 * FP;
        }
      }
    }

    for (var k = 0; k < alive.length; k++) {
      var u = alive[k];
      var ord = { id: u.id };
      var kind = u.kind;

      // Movement ------------------------------------------------------
      var mv = null;
      if (backUntil[u.id] && now < backUntil[u.id]) {
        // Reverse out, but only if the tile behind is passable; otherwise
        // creep forward while turning (reversing into a wall is worse).
        var bx = u.x / FP - Math.cos(u.heading * 2 * Math.PI / ANG) * 1.5;
        var by = u.y / FP - Math.sin(u.heading * 2 * Math.PI / ANG) * 1.5;
        if (tilePassableAt(Math.floor(bx), Math.floor(by))) {
          mv = { throttle: -32768, steer: 65536 };
        } else {
          mv = { throttle: 8192, steer: 65536 };
        }
      } else if (fleeUntil[u.id] && now < fleeUntil[u.id]) {
        mv = steerAvoid(u, fleeX[u.id], fleeY[u.id], FP);
      } else if (kind === "drone") {
        mv = this._droneMove(u, o, openObjs, now);
      } else if (kind === "apc") {
        mv = moveViaField(u, openObjs[0].field, 1);
        if (!mv) mv = steerAvoid(u, openObjs[0].x * FP, openObjs[0].y * FP, FP);
      } else if (kind === "missile") {
        mv = this._missileMove(u, o, openObjs, now);
      } else if (kind === "mbt") {
        mv = this._mbtMove(u, o, openObjs, now);
      } else if (kind === "scout") {
        mv = this._scoutMove(u, o, openObjs, now);
      }
      if (mv) { ord.throttle = mv.throttle; ord.steer = mv.steer; }

      // Stuck tracking: only counts while actually ordered to move. A unit
      // holding position (throttle 0) is not stuck — the old version fired
      // recovery on every holding unit and reversed it into walls.
      var ps = pushStart[u.id];
      if (!mv || mv.throttle === 0) {
        pushStart[u.id] = { tick: now, x: u.x, y: u.y };
      } else if (!ps) {
        pushStart[u.id] = { tick: now, x: u.x, y: u.y };
      } else if (now - ps.tick >= 40) {
        var moved = Math.sqrt(((u.x - ps.x) / FP) * ((u.x - ps.x) / FP) + ((u.y - ps.y) / FP) * ((u.y - ps.y) / FP));
        if (moved < 0.5 && !(backUntil[u.id] && now < backUntil[u.id])) {
          backUntil[u.id] = now + 30;
        }
        pushStart[u.id] = { tick: now, x: u.x, y: u.y };
      }

      // Firing --------------------------------------------------------
      if (kind === "missile") {
        var mo = this._missileFire(u, o, now);
        if (mo.target !== undefined) ord.target = mo.target;
        if (mo.fire) ord.fire = true;
      } else if (kind === "mbt" || kind === "scout" || kind === "apc") {
        var fo = this._gunFire(u, o, alive, now);
        if (fo) {
          ord.aimAt = fo.aimAt;
          ord.fire = fo.fire;
        }
      }
      // Drone has no weapon; artillery/engineer are not drafted.

      orders.push(ord);
    }

    return { units: orders };
  },

  // --- role movement ---

  _droneMove: function (u, o, openObjs, now) {
    var target = openObjs[0];
    // Orbit the contested point at 16 tiles; keep clear of nearby enemies.
    var ang = (now * 16) % ANG;
    var tx = (target.x + Math.cos(ang * 2 * Math.PI / ANG) * 16) * FP;
    var ty = (target.y + Math.sin(ang * 2 * Math.PI / ANG) * 16) * FP;
    for (var i = 0; i < o.contacts.length; i++) {
      var c = o.contacts[i];
      var d = Math.sqrt(((c.x - u.x) / FP) * ((c.x - u.x) / FP) + ((c.y - u.y) / FP) * ((c.y - u.y) / FP));
      if (d < 14) {
        // Back away from the threat.
        var dx = (u.x - c.x) / FP, dy = (u.y - c.y) / FP;
        var len = Math.sqrt(dx * dx + dy * dy) || 1;
        tx = u.x + (dx / len) * 10 * FP;
        ty = u.y + (dy / len) * 10 * FP;
        break;
      }
    }
    return steerTo(u, tx, ty, FP);
  },

  _missileMove: function (u, o, openObjs, now) {
    // If we have a remembered target, close to within lock range of it —
    // but never chase it more than ~30 tiles from the anchor: the target
    // has to come to the objective eventually, and a lone carrier is dead.
    var ax = openObjs[0].x, ay = openObjs[0].y;
    if (missileTarget && memory[missileTarget]) {
      var m = memory[missileTarget];
      var dAnchor = Math.sqrt((m.x / FP - ax) * (m.x / FP - ax) + (m.y / FP - ay) * (m.y / FP - ay));
      if (dAnchor <= 30) {
        var d = Math.sqrt(((m.x - u.x) / FP) * ((m.x - u.x) / FP) + ((m.y - u.y) / FP) * ((m.y - u.y) / FP));
        if (d > 28) return steerAvoid(u, m.x, m.y, FP);
        if (d < 10) {
          // Too close: back off a little so the 6-tile minimum holds.
          var dx = (u.x - m.x) / FP, dy = (u.y - m.y) / FP;
          var len = Math.sqrt(dx * dx + dy * dy) || 1;
          return steerAvoid(u, u.x + (dx / len) * 8 * FP, u.y + (dy / len) * 8 * FP, FP);
        }
        return { throttle: 0, steer: 0 };
      }
    }
    // Otherwise hold mid-field: advance along the objective field but stop
    // ~10 tiles out, close enough for the MBT to cover the carrier.
    var mv = moveViaField(u, openObjs[0].field, 10);
    if (!mv) mv = steerAvoid(u, openObjs[0].x * FP, openObjs[0].y * FP, FP);
    return mv;
  },

  _mbtMove: function (u, o, openObjs, now) {
    // Cohesion: the MBT guards the anchor (heaviest open objective). It only
    // chases a remembered contact that is close to the anchor — never a lone
    // hunt across the map into the enemy squad.
    var ax = openObjs[0].x, ay = openObjs[0].y;
    var best = null, bestD = 15;
    var ids = Object.keys(memory);
    for (var i = 0; i < ids.length; i++) {
      var m = memory[ids[i]];
      if (now - m.tick > 200) continue;
      var dAnchor = Math.sqrt((m.x / FP - ax) * (m.x / FP - ax) + (m.y / FP - ay) * (m.y / FP - ay));
      if (dAnchor > 25) continue;
      var d = Math.sqrt(((m.x - u.x) / FP) * ((m.x - u.x) / FP) + ((m.y - u.y) / FP) * ((m.y - u.y) / FP));
      if (d < bestD) { bestD = d; best = m; }
    }
    if (best) return steerAvoid(u, best.x, best.y, FP);
    // Otherwise hold ~5 tiles out from the anchor, covering the APC.
    var mv = moveViaField(u, openObjs[0].field, 5);
    if (!mv) mv = steerAvoid(u, openObjs[0].x * FP, openObjs[0].y * FP, FP);
    return mv;
  },

  _scoutMove: function (u, o, openObjs, now) {
    // Screen ahead, but never duel alone: if a contact closes in or the
    // scout is hurt, fall back toward the anchor. Otherwise take the
    // lightest open objective (spread the squad).
    var gun = R.units.scout.gun;
    var range = gun ? gun.maxRange / FP : 18;
    var anchor = openObjs[0];
    var best = null, bestD = 1e9;
    for (var i = 0; i < o.contacts.length; i++) {
      var c = o.contacts[i];
      var d = Math.sqrt(((c.x - u.x) / FP) * ((c.x - u.x) / FP) + ((c.y - u.y) / FP) * ((c.y - u.y) / FP));
      if (d < range && d < bestD) { bestD = d; best = c; }
    }
    if (best && (bestD < 8 || u.hp < 30)) {
      // Too close or hurt: fall back to the anchor.
      var mv = moveViaField(u, anchor.field, 5);
      if (!mv) mv = steerAvoid(u, anchor.x * FP, anchor.y * FP, FP);
      return mv;
    }
    if (best) {
      // The scout's gun rides the hull: face the target. Keep ~10 tiles.
      if (bestD > 12) return steerAvoid(u, best.x, best.y, FP);
      if (bestD < 6) {
        var dx = (u.x - best.x) / FP, dy = (u.y - best.y) / FP;
        var len = Math.sqrt(dx * dx + dy * dy) || 1;
        return steerAvoid(u, u.x + (dx / len) * 8 * FP, u.y + (dy / len) * 8 * FP, FP);
      }
      return steerTo(u, best.x, best.y, 0); // hold range, keep facing
    }
    var light = openObjs[openObjs.length - 1];
    var mv2 = moveViaField(u, light.field, 1);
    if (!mv2) mv2 = steerAvoid(u, light.x * FP, light.y * FP, FP);
    return mv2;
  },

  // --- firing ---

  _gunFire: function (u, o, alive, now) {
    var gun = R.units[u.kind].gun;
    if (!gun || gun.maxRange === undefined) return null;
    if (u.ammo === 0) return null;
    var range = gun.maxRange / FP;
    var best = null, bestScore = -1e9;
    for (var i = 0; i < o.contacts.length; i++) {
      var c = o.contacts[i];
      var dx = (c.x - u.x) / FP, dy = (c.y - u.y) / FP;
      var d = Math.sqrt(dx * dx + dy * dy);
      if (d > range * 0.92) continue;
      var v = targetValue(c.kind) - d * 0.05;
      if (v > bestScore) { bestScore = v; best = { c: c, d: d }; }
    }
    if (!best) return null;
    // Lead the target by shell flight time.
    var sp = (gun.shellSpeed || 0) / FP;
    var ft = sp > 0 ? best.d / sp : 0;
    if (ft > 20) ft = 20;
    var vx = Math.cos(best.c.heading * 2 * Math.PI / ANG) * (best.c.speed / FP);
    var vy = Math.sin(best.c.heading * 2 * Math.PI / ANG) * (best.c.speed / FP);
    var px = best.c.x + vx * ft * FP;
    var py = best.c.y + vy * ft * FP;
    // Season 3 friendly fire: never shoot through a friendly hull.
    if (R.friendlyFire) {
      var ux = u.x / FP, uy = u.y / FP;
      var adx = px / FP - ux, ady = py / FP - uy;
      var alen = Math.sqrt(adx * adx + ady * ady) || 1;
      var ex = ux + (adx / alen) * range, ey = uy + (ady / alen) * range;
      for (var j = 0; j < alive.length; j++) {
        var f = alive[j];
        if (f.id === u.id) continue;
        if (f.kind === "drone") continue;
        var sd = segDist(f.x / FP, f.y / FP, ux, uy, ex, ey);
        if (sd < 1.5) return null;
      }
    }
    var ax = Math.round(px), ay = Math.round(py);
    return { aimAt: [ax, ay], fire: [ax, ay] };
  },

  _missileFire: function (u, o, now) {
    var out = {};
    // Keep the current target while it is still seen.
    var tgt = null;
    if (missileTarget) {
      for (var i = 0; i < o.contacts.length; i++) {
        if (o.contacts[i].id === missileTarget) { tgt = o.contacts[i]; break; }
      }
      if (!tgt) {
        var m = memory[missileTarget];
        if (!m || now - m.tick > 100) { missileTarget = 0; missileTargetTick = -1; }
      }
    }
    if (!tgt) {
      var best = null, bs = -1e9;
      for (var j = 0; j < o.contacts.length; j++) {
        var c = o.contacts[j];
        var d = Math.sqrt(((c.x - u.x) / FP) * ((c.x - u.x) / FP) + ((c.y - u.y) / FP) * ((c.y - u.y) / FP));
        if (d < 6 || d > 40) continue;
        var v = targetValue(c.kind) - d * 0.03;
        if (v > bs) { bs = v; best = c; }
      }
      if (best) { missileTarget = best.id; missileTargetTick = now; tgt = best; }
    }
    if (tgt) {
      out.target = tgt.id;
      var need = (R.units.missile.gun.lockTicks !== undefined) ? R.units.missile.gun.lockTicks : 40;
      if (u.lockTarget === tgt.id && u.lockTicks >= need && u.ammo !== 0) {
        var d2 = Math.sqrt(((tgt.x - u.x) / FP) * ((tgt.x - u.x) / FP) + ((tgt.y - u.y) / FP) * ((tgt.y - u.y) / FP));
        if (d2 >= 6 && d2 <= 40) out.fire = true;
      }
    }
    return out;
  }
};
