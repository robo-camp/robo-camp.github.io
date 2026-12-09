/* Interactive Multi-Goals (Memory-T-Bench): push the T yourself and watch the
   memory target redraw your past actions from a few DCT terms. No dependencies.

   Physics, goal poses and the success rule follow the Multi-Goals environment:
   100 Hz simulation, actions recorded at 10 Hz, a kinematic pusher (radius 15)
   driven by a PD controller, a T block (mass 1, inertia 3000, rotating
   about its centre of mass at local (0, 45); its pose is the body origin, as
   in pymunk), frictionless contacts and zero damping, so the block
   moves only while it is pushed. A goal is reached above 95 % overlap, is
   "left" below 30 %, and covering a goal again after leaving it fails.
   For a light feel under the mouse, the pusher tracks the pointer every physics
   step with stiffer gains (kp 900, kv 60, critically damped; the env uses
   kp 100, kv 20 on a 10 Hz action) and a speed cap so it cannot tunnel.

   Memory target, as in CAMP (camp/model/memory/camp_memory.py, Multi-Goals config):
   a window of PAST_H = 500 past actions (past_chunk_H, which covers the longest
   demonstration), most recent first, on the PAST_H orthonormal DCT-II bases of that
   fixed length. Slots before the episode began are masked out of the loss, so the
   K kept coefficients per axis (default 32) are the least-squares fit of the first
   K bases to the steps actually taken; the right panel redraws that fit. */
(function () {
  'use strict';

  var root = document.getElementById('pt-demo');
  if (!root) return;

  /* ------------------------------------------------------------ constants */
  var WS = 512, SIM_DT = 0.01, SUBSTEPS = 10, KP = 900, KV = 60, V_MAX = 1100, AGENT_R = 15;
  var GRAB_MOUSE = 56, GRAB_TOUCH = 84;
  var THRESH = 0.95, LEAVE = 0.3, T_AREA = 6300;
  var COG = [0, 45], INV_M = 1, INV_I = 1 / 3000;
  var WALL_LO = 7, WALL_HI = 504, BIAS = 1 - Math.pow(Math.pow(0.9, 60), SIM_DT), SLOP = 0.1, ITERS = 10;
  var PARTS = [
    [[-60, 30], [60, 30], [60, 0], [-60, 0]],
    [[-15, 30], [-15, 120], [15, 120], [15, 30]]
  ];
  var OUTLINE = [[-60, 0], [60, 0], [60, 30], [15, 30], [15, 120], [-15, 120], [-15, 30], [-60, 30]];
  var T_CENTROID = [0, 40.71];
  var GOALS = [
    { label: 'Left', pose: [160, 360, Math.PI / 4] },
    { label: 'Top', pose: [256, 152, 0] },
    { label: 'Right', pose: [352, 360, -Math.PI / 4] }
  ];

  var COL = {
    bg: '#f8f9fb', goal: '#90e090', tee: '#93a3b8', teeEdge: '#5f6f86',
    agent: '#4169e1', agentEdge: '#2747b0', done: '#178a4c', bad: '#d92d20',
    old: [196, 213, 247], recent: [31, 79, 196]
  };

  /* ------------------------------------------------------------ geometry */
  function xf(pose, v, cog) {
    var c = Math.cos(pose[2]), s = Math.sin(pose[2]);
    var x = v[0] - (cog ? cog[0] : 0), y = v[1] - (cog ? cog[1] : 0);
    return [pose[0] + c * x - s * y, pose[1] + s * x + c * y];
  }
  function mapPoly(poly, pose, cog) { return poly.map(function (v) { return xf(pose, v, cog); }); }
  function side(a, b, p) { return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]); }
  function signedArea(poly) {
    var s = 0;
    for (var i = 0; i < poly.length; i++) {
      var p = poly[i], q = poly[(i + 1) % poly.length];
      s += p[0] * q[1] - q[0] * p[1];
    }
    return s / 2;
  }
  function clipConvex(subject, clipper) {            /* Sutherland-Hodgman */
    var out = subject, sgn = signedArea(clipper) > 0 ? 1 : -1;
    for (var i = 0; i < clipper.length && out.length; i++) {
      var a = clipper[i], b = clipper[(i + 1) % clipper.length], inp = out;
      out = [];
      for (var j = 0; j < inp.length; j++) {
        var p = inp[j], q = inp[(j + 1) % inp.length];
        var sp = side(a, b, p) * sgn, sq = side(a, b, q) * sgn;
        if (sp >= 0) {
          out.push(p);
          if (sq < 0) out.push(lerp2(p, q, sp / (sp - sq)));
        } else if (sq >= 0) {
          out.push(lerp2(p, q, sp / (sp - sq)));
        }
      }
    }
    return out;
  }
  function lerp2(p, q, t) { return [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]; }
  function pointInPoly(poly, p) {
    var inside = false;
    for (var i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      var a = poly[i], b = poly[j];
      if ((a[1] > p[1]) !== (b[1] > p[1]) &&
          p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]) inside = !inside;
    }
    return inside;
  }
  function closestOnPoly(poly, p) {
    var best = null, bd = Infinity;
    for (var i = 0; i < poly.length; i++) {
      var a = poly[i], b = poly[(i + 1) % poly.length];
      var ex = b[0] - a[0], ey = b[1] - a[1];
      var t = ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey);
      t = Math.max(0, Math.min(1, t));
      var qx = a[0] + ex * t, qy = a[1] + ey * t;
      var d = Math.hypot(p[0] - qx, p[1] - qy);
      if (d < bd) { bd = d; best = [qx, qy]; }
    }
    return { q: best, d: bd };
  }

  /* ------------------------------------------------------------ state */
  var agent, block, act, hist, reached, left, phase, failGoal, pulses, grabbed;
  var engaged = false, pointer = null, grabOff = [0, 0], keys = {}, subCount = 0, viaKeys = false;
  var K = 32;

  function blockPose() { return [block.p[0], block.p[1], block.a]; }
  function blockOutline() { return mapPoly(OUTLINE, blockPose()); }
  function blockCog() { return xf(blockPose(), COG); }
  var GOAL_PARTS = GOALS.map(function (g) { return PARTS.map(function (pt) { return mapPoly(pt, g.pose); }); });
  var GOAL_OUTLINES = GOALS.map(function (g) { return mapPoly(OUTLINE, g.pose); });

  function coverage(gi) {
    var pose = blockPose(), inter = 0;
    for (var i = 0; i < 2; i++) {
      var bp = mapPoly(PARTS[i], pose);
      for (var j = 0; j < 2; j++) {
        var c = clipConvex(bp, GOAL_PARTS[gi][j]);
        if (c.length > 2) inter += Math.abs(signedArea(c));
      }
    }
    return inter / T_AREA;
  }

  function gauss() {
    var u = 1 - Math.random(), v = Math.random();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  function randomStart() {
    for (var tries = 0; tries < 800; tries++) {
      block = { p: [140 + Math.random() * 232, 140 + Math.random() * 232], a: gauss() * 2 * Math.PI - Math.PI };
      var ol = blockOutline();
      if (ol.some(function (q) { return q[0] < 16 || q[0] > 496 || q[1] < 16 || q[1] > 496; })) continue;
      if ([0, 1, 2].some(function (i) { return coverage(i) > 0.12; })) continue;
      var ap = [50 + Math.random() * 412, 50 + Math.random() * 412];
      if (pointInPoly(ol, ap) || closestOnPoly(ol, ap).d < AGENT_R + 24) continue;
      if (GOAL_OUTLINES.some(function (g) { return pointInPoly(g, ap); })) continue;
      agent = { p: ap, v: [0, 0] };
      return;
    }
    block = { p: [256, 300], a: 0 };
    agent = { p: [256, 470], v: [0, 0] };
  }

  /* ------------------------------------------------------------ physics */
  /* One contact on the block at world point q. n is the direction the block must
     move; vt is the speed the other body pushes with along n (0 for a wall). As in
     Chipmunk, penetration is corrected by a separate "bias" velocity that moves
     the block but is not kept as velocity. */
  function contact(cog, q, nx, ny, vt, pen) {
    var rx = q[0] - cog[0], ry = q[1] - cog[1];
    var rn = rx * ny - ry * nx;
    return { rx: rx, ry: ry, nx: nx, ny: ny, rn: rn,
      mass: 1 / (INV_M + rn * rn * INV_I), vt: vt,
      bias: BIAS * Math.max(0, pen - SLOP) / SIM_DT, j: 0, jb: 0 };
  }
  function pusherContact(poly, cog, cs) {          /* circle vs one convex part */
    var cp = closestOnPoly(poly, agent.p), inside = pointInPoly(poly, agent.p);
    var pen = inside ? AGENT_R + cp.d : AGENT_R - cp.d;
    if (pen <= 0 || cp.d < 1e-9) return;
    var s = inside ? 1 : -1;
    var nx = s * (agent.p[0] - cp.q[0]) / cp.d, ny = s * (agent.p[1] - cp.q[1]) / cp.d;
    cs.push(contact(cog, cp.q, nx, ny, agent.v[0] * nx + agent.v[1] * ny, pen));
  }
  function substep() {
    /* kinematic pusher, PD toward the held action */
    agent.v[0] += (KP * (act[0] - agent.p[0]) - KV * agent.v[0]) * SIM_DT;
    agent.v[1] += (KP * (act[1] - agent.p[1]) - KV * agent.v[1]) * SIM_DT;
    var sp = Math.hypot(agent.v[0], agent.v[1]);
    if (sp > V_MAX) { agent.v[0] *= V_MAX / sp; agent.v[1] *= V_MAX / sp; }
    agent.p[0] += agent.v[0] * SIM_DT;
    agent.p[1] += agent.v[1] * SIM_DT;

    /* block: damping 0, so only this step's contact impulses move it */
    var pose = blockPose(), cog = blockCog(), cs = [];
    for (var pi = 0; pi < 2; pi++) {
      var part = mapPoly(PARTS[pi], pose);
      pusherContact(part, cog, cs);
      for (var i = 0; i < 4; i++) {
        var q = part[i];
        if (q[0] < WALL_LO) cs.push(contact(cog, q, 1, 0, 0, WALL_LO - q[0]));
        if (q[0] > WALL_HI) cs.push(contact(cog, q, -1, 0, 0, q[0] - WALL_HI));
        if (q[1] < WALL_LO) cs.push(contact(cog, q, 0, 1, 0, WALL_LO - q[1]));
        if (q[1] > WALL_HI) cs.push(contact(cog, q, 0, -1, 0, q[1] - WALL_HI));
      }
    }
    if (!cs.length) return;
    var vx = 0, vy = 0, w = 0, bx = 0, by = 0, bw = 0, c, dj, jn;
    for (var it = 0; it < ITERS; it++) {
      for (var k = 0; k < cs.length; k++) {
        c = cs[k];
        /* bias (penetration) impulse */
        var vbn = (bx - bw * c.ry) * c.nx + (by + bw * c.rx) * c.ny;
        jn = Math.max(0, c.jb + (c.bias - vbn) * c.mass); dj = jn - c.jb; c.jb = jn;
        bx += c.nx * dj * INV_M; by += c.ny * dj * INV_M; bw += c.rn * dj * INV_I;
        /* normal impulse (inelastic, frictionless) */
        var vn = (vx - w * c.ry) * c.nx + (vy + w * c.rx) * c.ny;
        jn = Math.max(0, c.j + (c.vt - vn) * c.mass); dj = jn - c.j; c.j = jn;
        vx += c.nx * dj * INV_M; vy += c.ny * dj * INV_M; w += c.rn * dj * INV_I;
      }
    }
    /* integrate the centre of mass, then recover the body origin */
    var cx = cog[0] + (vx + bx) * SIM_DT, cy = cog[1] + (vy + by) * SIM_DT;
    block.a += (w + bw) * SIM_DT;
    var co = Math.cos(block.a), sn = Math.sin(block.a);
    block.p[0] = cx - (co * COG[0] - sn * COG[1]);
    block.p[1] = cy - (sn * COG[0] + co * COG[1]);
  }

  /* ------------------------------------------------------------ memory target (DCT) */
  var PAST_H = 500, RIDGE = 1e-3, BASIS = null;
  function basis() {                               /* BASIS[j * PAST_H + k]: basis k at slot j (slot 0 = the latest action) */
    if (!BASIS) {
      BASIS = new Float32Array(PAST_H * PAST_H);
      var s0 = Math.sqrt(1 / PAST_H), s1 = Math.sqrt(2 / PAST_H);
      for (var j = 0; j < PAST_H; j++) {
        for (var k = 0; k < PAST_H; k++) BASIS[j * PAST_H + k] = (k ? s1 : s0) * Math.cos(Math.PI * k * (2 * j + 1) / (2 * PAST_H));
      }
    }
    return BASIS;
  }
  function memoryState() {
    var N = hist.length, M = Math.min(N, PAST_H), B = basis(), j, k, l;
    var x = new Float64Array(M), y = new Float64Array(M);
    for (j = 0; j < M; j++) { var a = hist[N - 1 - j]; x[j] = a[0] / 256 - 1; y[j] = a[1] / 256 - 1; }
    /* every term: the plain projection of the window (what all PAST_H terms would hold) */
    var sx = new Float64Array(PAST_H), sy = new Float64Array(PAST_H);
    for (j = 0; j < M; j++) {
      var row = j * PAST_H;
      for (k = 0; k < PAST_H; k++) { sx[k] += B[row + k] * x[j]; sy[k] += B[row + k] * y[j]; }
    }
    /* the K kept terms: masked least squares, (Bm' Bm + ridge) c = Bm' a, by Cholesky */
    var G = new Float64Array(K * K), rx = new Float64Array(K), ry = new Float64Array(K);
    for (j = 0; j < M; j++) {
      var r = j * PAST_H;
      for (k = 0; k < K; k++) {
        var bk = B[r + k];
        rx[k] += bk * x[j]; ry[k] += bk * y[j];
        for (l = 0; l <= k; l++) G[k * K + l] += bk * B[r + l];
      }
    }
    for (k = 0; k < K; k++) {
      G[k * K + k] += RIDGE;
      for (l = 0; l <= k; l++) {
        var v = G[k * K + l];
        for (var q = 0; q < l; q++) v -= G[k * K + q] * G[l * K + q];
        G[k * K + l] = k === l ? Math.sqrt(Math.max(v, 1e-12)) : v / G[l * K + l];
      }
    }
    function solve(rhs) {
      var z = new Float64Array(K), c = new Float64Array(K), i, m, t;
      for (i = 0; i < K; i++) { t = rhs[i]; for (m = 0; m < i; m++) t -= G[i * K + m] * z[m]; z[i] = t / G[i * K + i]; }
      for (i = K - 1; i >= 0; i--) { t = z[i]; for (m = i + 1; m < K; m++) t -= G[m * K + i] * c[m]; c[i] = t / G[i * K + i]; }
      return c;
    }
    return { n: N, m: M, k: K, cx: solve(rx), cy: solve(ry), sx: sx, sy: sy };
  }
  function redraw(st) {                            /* oldest first, world units, from the K kept terms */
    var B = basis(), pts = [];
    for (var j = st.m - 1; j >= 0; j--) {
      var row = j * PAST_H, x = 0, y = 0;
      for (var k = 0; k < st.k; k++) { x += B[row + k] * st.cx[k]; y += B[row + k] * st.cy[k]; }
      pts.push([(x + 1) * 256, (y + 1) * 256]);
    }
    return pts;
  }

  /* ------------------------------------------------------------ DOM */
  var world = root.querySelector('.pt-world canvas');
  var mem = root.querySelector('.pt-memory canvas');
  var bars = root.querySelector('.pt-bars');
  var wctx = world.getContext('2d'), mctx = mem.getContext('2d'), bctx = bars.getContext('2d');
  var meter = root.querySelector('.pt-meter');
  var meterFill = root.querySelector('.pt-meter-fill');
  var meterVal = root.querySelector('.pt-meter-val');
  var meterLabel = root.querySelector('.pt-meter-label');
  var msgEl = root.querySelector('.pt-msg');
  var stepEl = root.querySelector('.pt-steps');
  var result = root.querySelector('.pt-result');
  var resultTitle = root.querySelector('.pt-result h4');
  var resultText = root.querySelector('.pt-result p');
  var memEmpty = root.querySelector('.pt-empty');
  var confettiCv = result.querySelector('.pt-confetti');
  var REDUCE = !!(window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches);
  var episode = 0, confettiRaf = 0;
  var kButtons = Array.prototype.slice.call(root.querySelectorAll('.pt-k button'));
  var kOut = Array.prototype.slice.call(root.querySelectorAll('[data-k-out]'));
  var nOut = Array.prototype.slice.call(root.querySelectorAll('[data-n-out]'));
  var footEmpty = root.querySelector('.pt-foot-empty'), footLive = root.querySelector('.pt-foot-live');
  var windowOut = root.querySelector('[data-window]');
  function updateCounts() {                      /* the memory covers the last PAST_H steps */
    var N = hist.length, M = Math.min(N, PAST_H);
    kOut.forEach(function (el) { el.textContent = String(el.getAttribute('data-k-out') === 'x2' ? 2 * K : K); });
    nOut.forEach(function (el) { el.textContent = (el.getAttribute('data-n-out') === 'x2' ? 2 * M : M).toLocaleString('en-US'); });
    if (windowOut) windowOut.textContent = N > PAST_H ? 'last ' + PAST_H + ' steps' : 'whole history';
    if (footEmpty) { footEmpty.hidden = N > 0; footLive.hidden = N === 0; }
  }
  var dpr = 1;

  function sizeCanvas(cv, ctx) {
    var r = cv.getBoundingClientRect();
    var w = Math.max(1, Math.round(r.width * dpr)), h = Math.max(1, Math.round(r.height * dpr));
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    return r;
  }
  function resize() {
    dpr = Math.min(2, window.devicePixelRatio || 1);
    sizeCanvas(world, wctx); sizeCanvas(mem, mctx); sizeCanvas(bars, bctx);
    memDirty = true;
  }

  function msg(text, kind) {
    msgEl.textContent = text;
    msgEl.className = 'pt-msg' + (kind ? ' is-' + kind : '');
  }

  /* ------------------------------------------------------------ episode */
  var memDirty = true, current = null, lastCov = [0, 0, 0];
  var above = [false, false, false];            /* current overlap is past 95 % (with hysteresis) */

  function reset() {
    randomStart();
    act = agent.p.slice();
    hist = []; current = null;
    if (typeof updateCounts === 'function') updateCounts();
    reached = [false, false, false]; left = [false, false, false];
    failGoal = -1; pulses = []; grabbed = false; engaged = false; subCount = 0;
    above = [false, false, false];
    phase = 'play'; episode++;
    hideResult();
    msg(START_MSG);
    updateMeter([0, 1, 2].map(coverage));
    stepEl.textContent = '0';
    memEmpty.hidden = false;
    memDirty = true;
  }

  function clampAct(x, y) { return [Math.max(AGENT_R, Math.min(WS - AGENT_R, x)), Math.max(AGENT_R, Math.min(WS - AGENT_R, y))]; }
  function followPointer() { act = clampAct(pointer[0] - grabOff[0], pointer[1] - grabOff[1]); }
  function beginControl() {
    var moved = false;
    if (engaged && pointer) {
      followPointer();
      moved = true;
    } else {
      var dx = (keys.ArrowRight ? 1 : 0) - (keys.ArrowLeft ? 1 : 0);
      var dy = (keys.ArrowDown ? 1 : 0) - (keys.ArrowUp ? 1 : 0);
      if (dx || dy) {
        act = clampAct(act[0] + dx * 14, act[1] + dy * 14);
        moved = true;
      }
    }
    if (moved) {                                  /* one recorded action per 10 Hz step */
      hist.push(act.slice());
      current = memoryState();
      memDirty = true;
      if (hist.length === 1) memEmpty.hidden = true;
      updateCounts();
    }
  }

  /* The demo only says whether the T covers a goal well enough right now. It keeps
     no list of goals done: like the policy, the player has to remember. */
  var START_MSG = 'Drag the blue pusher. Cover each green goal once, in any order. Nothing here keeps score, so remember which goals you have covered.';
  var REARM = 0.9;

  function endControl() {
    var cov = [0, 1, 2].map(coverage);
    lastCov = cov;
    if (phase !== 'play') return;
    var fresh = -1;
    for (var i = 0; i < 3; i++) if (!reached[i] && cov[i] > THRESH) reached[i] = true;
    for (i = 0; i < 3; i++) if (reached[i] && !left[i] && cov[i] < LEAVE) left[i] = true;
    var n = reached.filter(Boolean).length;
    if (n < 3) {
      for (i = 0; i < 3; i++) if (left[i] && cov[i] > THRESH) { failGoal = i; break; }
    }
    stepEl.textContent = String(hist.length);
    if (failGoal >= 0) return finish(false);
    if (n === 3) return finish(true);
    var dropped = false;
    for (i = 0; i < 3; i++) {
      if (!above[i] && cov[i] > THRESH) { above[i] = true; fresh = i; }
      else if (above[i] && cov[i] < REARM) { above[i] = false; dropped = true; }
    }
    if (fresh >= 0) {
      pulses.push({ g: fresh, kind: 'done', t0: performance.now() });
      msg('Good enough: the T covers ' + (Math.floor(cov[fresh] * 1000) / 10).toFixed(1) + '% of the ' +
          GOALS[fresh].label + ' goal.', 'good');
    } else if (dropped && msgEl.classList.contains('is-good')) {
      msg('Which goals have you covered so far? The page does not say; that is the part you remember.');
    }
    updateMeter(cov);
  }

  function updateMeter(cov) {
    var best = 0;
    for (var i = 1; i < 3; i++) if (cov[i] > cov[best]) best = i;
    var c = cov[best];
    meterLabel.textContent = 'Overlap with the ' + GOALS[best].label + ' goal';
    meterVal.textContent = (Math.floor(c * 1000) / 10).toFixed(1) + '%';
    meterFill.style.width = Math.min(100, c * 100) + '%';
    meter.classList.toggle('is-over', c > THRESH);
  }

  function finish(ok) {
    phase = ok ? 'success' : 'fail';
    engaged = false;
    updateMeter(lastCov);
    if (ok) {
      resultTitle.textContent = 'Task complete';
      resultText.textContent = 'All three goals, each exactly once, in ' + hist.length + ' steps.';
      msg('Success: all three goals, each exactly once.', 'good');
      memDirty = true;
    } else {
      pulses.push({ g: failGoal, kind: 'fail', t0: performance.now() });
      resultTitle.textContent = 'Task failed';
      resultText.textContent = 'The T went back onto the ' + GOALS[failGoal].label +
        ' goal, which you had already covered. The picture alone cannot tell you that; a memory can.';
      msg('Failed: the ' + GOALS[failGoal].label + ' goal was covered a second time.', 'bad');
    }
    /* a short beat so the final push is seen, then the card pops up over the arena */
    var ep = episode;
    setTimeout(function () {
      if (ep !== episode) return;
      result.classList.remove('is-success', 'is-fail');
      void result.offsetWidth;                    /* restart the pop animation */
      result.classList.add('is-on', ok ? 'is-success' : 'is-fail');
      result.setAttribute('aria-hidden', 'false');
      var b = result.querySelector('[data-pt-reset]'); if (b) b.focus({ preventScroll: true });
      if (ok) confetti();
    }, 420);
  }

  function hideResult() {
    result.classList.remove('is-on', 'is-success', 'is-fail');
    result.setAttribute('aria-hidden', 'true');
    if (confettiRaf) { cancelAnimationFrame(confettiRaf); confettiRaf = 0; }
    var c = confettiCv.getContext('2d'); c.setTransform(1, 0, 0, 1, 0, 0); c.clearRect(0, 0, confettiCv.width, confettiCv.height);
  }
  function closeResult() {
    if (!result.classList.contains('is-on')) return;
    hideResult();
    world.focus({ preventScroll: true });
  }

  /* a short burst of paper bits behind the card, inside the arena, only on success */
  function confetti() {
    if (REDUCE) return;
    var box = result.getBoundingClientRect(), W = box.width, H = box.height, r = Math.min(2, window.devicePixelRatio || 1);
    confettiCv.width = Math.round(W * r); confettiCv.height = Math.round(H * r);
    var c = confettiCv.getContext('2d');
    var cols = ['#f2482c', '#ff8a70', '#3a63d8', '#2fa866', '#f2a516'];
    var cx = W / 2, cy = H * 0.42, k = Math.max(0.55, Math.min(1, W / 520)), ps = [];
    for (var i = 0; i < 90; i++) {
      var a = -Math.PI / 2 + (Math.random() - 0.5) * Math.PI * 1.35, sp = (300 + Math.random() * 420) * k;
      ps.push({ x: cx + (Math.random() - 0.5) * 120 * k, y: cy + (Math.random() - 0.5) * 40 * k, vx: Math.cos(a) * sp, vy: Math.sin(a) * sp,
                w: 5 + Math.random() * 5, h: 9 + Math.random() * 7, rot: Math.random() * 6.28, vr: (Math.random() - 0.5) * 14,
                flip: Math.random() * 6.28, c: cols[i % cols.length] });
    }
    var t0 = 0, last = 0, LIFE = 2.3;
    function frame(now) {
      if (!t0) { t0 = last = now; }
      var dt = Math.min(0.05, (now - last) / 1000), t = (now - t0) / 1000; last = now;
      c.setTransform(r, 0, 0, r, 0, 0); c.clearRect(0, 0, W, H);
      var fade = t < LIFE - 0.7 ? 1 : Math.max(0, (LIFE - t) / 0.7);
      ps.forEach(function (p) {
        p.vy += 1000 * k * dt; p.vx *= Math.pow(0.35, dt); p.vy *= Math.pow(0.55, dt);
        p.x += p.vx * dt; p.y += p.vy * dt; p.rot += p.vr * dt; p.flip += 9 * dt;
        c.save(); c.translate(p.x, p.y); c.rotate(p.rot); c.scale(1, Math.cos(p.flip));
        c.globalAlpha = fade; c.fillStyle = p.c; c.fillRect(-p.w / 2, -p.h / 2, p.w, p.h); c.restore();
      });
      if (t < LIFE && result.classList.contains('is-on')) confettiRaf = requestAnimationFrame(frame);
      else { confettiRaf = 0; c.setTransform(1, 0, 0, 1, 0, 0); c.clearRect(0, 0, confettiCv.width, confettiCv.height); }
    }
    confettiRaf = requestAnimationFrame(frame);
  }

  /* ------------------------------------------------------------ drawing */
  function pathPoly(ctx, poly) {
    ctx.beginPath();
    ctx.moveTo(poly[0][0], poly[0][1]);
    for (var i = 1; i < poly.length; i++) ctx.lineTo(poly[i][0], poly[i][1]);
    ctx.closePath();
  }
  function scaleAbout(poly, c, s) {
    return poly.map(function (p) { return [c[0] + (p[0] - c[0]) * s, c[1] + (p[1] - c[1]) * s]; });
  }
  function begin(ctx, cv) {
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = COL.bg;
    ctx.fillRect(0, 0, cv.width, cv.height);
    var s = cv.width / WS;
    ctx.setTransform(s, 0, 0, s, 0, 0);
    return s;
  }

  function drawWorld(now) {
    var s = begin(wctx, world);
    GOAL_OUTLINES.forEach(function (g) { pathPoly(wctx, g); wctx.fillStyle = COL.goal; wctx.fill(); });

    pulses = pulses.filter(function (p) { return now - p.t0 < (p.kind === 'fail' ? 1e9 : 1400); });
    pulses.forEach(function (p) {
      var t = Math.min(1, (now - p.t0) / 1400), g = GOAL_OUTLINES[p.g];
      var c = xf(GOALS[p.g].pose, T_CENTROID);
      if (p.kind === 'done') {
        pathPoly(wctx, g);
        wctx.fillStyle = 'rgba(23,138,76,' + (0.55 * (1 - t)) + ')';
        wctx.fill();
        for (var r = 0; r < 2; r++) {
          var tt = Math.max(0, Math.min(1, t * 1.25 - r * 0.25));
          if (tt <= 0 || tt >= 1) continue;
          pathPoly(wctx, scaleAbout(g, c, 1 + 0.45 * tt));
          wctx.strokeStyle = 'rgba(23,138,76,' + (1 - tt) + ')';
          wctx.lineWidth = 4 / Math.max(1, s * 0.9);
          wctx.lineJoin = 'round';
          wctx.stroke();
        }
      } else {
        var blink = 0.5 + 0.5 * Math.cos((now - p.t0) / 160);
        pathPoly(wctx, g);
        wctx.fillStyle = 'rgba(217,45,32,' + (0.25 + 0.35 * blink) + ')';
        wctx.fill();
        wctx.strokeStyle = COL.bad; wctx.lineWidth = 3; wctx.lineJoin = 'round';
        wctx.stroke();
      }
    });

    pathPoly(wctx, blockOutline());
    wctx.fillStyle = COL.tee; wctx.fill();
    wctx.strokeStyle = COL.teeEdge; wctx.lineWidth = 2; wctx.lineJoin = 'round'; wctx.stroke();

    if (!grabbed && phase === 'play') {               /* "grab me" ring until first grab */
      var k = ((now / 1300) % 1);
      wctx.beginPath(); wctx.arc(agent.p[0], agent.p[1], AGENT_R + 4 + 18 * k, 0, Math.PI * 2);
      wctx.strokeStyle = 'rgba(65,105,225,' + (0.55 * (1 - k)) + ')'; wctx.lineWidth = 2.5; wctx.stroke();
    }
    wctx.beginPath(); wctx.arc(agent.p[0], agent.p[1], AGENT_R, 0, Math.PI * 2);
    wctx.fillStyle = COL.agent; wctx.fill();
    wctx.strokeStyle = COL.agentEdge; wctx.lineWidth = 1.5; wctx.stroke();
  }

  function strokePath(ctx, pts) {
    if (pts.length < 2) return;
    ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]);
    for (var i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
    ctx.stroke();
  }
  function mix(a, b, t) {
    return 'rgb(' + Math.round(a[0] + (b[0] - a[0]) * t) + ',' + Math.round(a[1] + (b[1] - a[1]) * t) + ',' + Math.round(a[2] + (b[2] - a[2]) * t) + ')';
  }

  function drawMemory() {
    memDirty = false;
    begin(mctx, mem);
    GOAL_OUTLINES.forEach(function (g) { pathPoly(mctx, g); mctx.fillStyle = 'rgba(144,224,144,.38)'; mctx.fill(); });
    mctx.lineCap = 'round'; mctx.lineJoin = 'round';

    if (hist.length) {
      /* what you actually did: every recorded action */
      mctx.strokeStyle = 'rgba(16,19,26,.22)'; mctx.lineWidth = 1.5;
      strokePath(mctx, hist);

      var pts = redraw(current);
      /* the redraw from K DCT terms, light (old) to deep (recent) */
      mctx.lineWidth = 5;
      for (var i = 1; i < pts.length; i++) {
        mctx.strokeStyle = mix(COL.old, COL.recent, i / (pts.length - 1));
        mctx.beginPath(); mctx.moveTo(pts[i - 1][0], pts[i - 1][1]); mctx.lineTo(pts[i][0], pts[i][1]); mctx.stroke();
      }
      var last = pts[pts.length - 1];
      mctx.beginPath(); mctx.arc(last[0], last[1], 8, 0, Math.PI * 2);
      mctx.fillStyle = '#fff'; mctx.fill();
      mctx.strokeStyle = mix(COL.old, COL.recent, 1); mctx.lineWidth = 3; mctx.stroke();
    }
    drawBars();
  }

  function drawBars() {
    var r = bars.getBoundingClientRect();
    bctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    bctx.clearRect(0, 0, r.width, r.height);
    var total = PAST_H, kept = K;
    var labelW = 18, w = r.width - labelW, rowH = (r.height - 8) / 2, gap = w / total;
    bctx.font = '500 11px "IBM Plex Mono", ui-monospace, monospace';
    bctx.textBaseline = 'middle';
    ['x', 'y'].forEach(function (axis, row) {
      var y0 = row * (rowH + 8), base = y0 + rowH;
      bctx.fillStyle = '#9aa1ad';
      bctx.fillText(axis, 2, y0 + rowH / 2);
      /* kept terms: the fitted coefficients; the rest: the window's own projection, which the memory drops */
      var fitC = current ? (row ? current.cy : current.cx) : null, allC = current ? (row ? current.sy : current.sx) : null;
      var c = current ? function (k) { return k < kept ? fitC[k] : allC[k]; } : null, mx = 1e-9;
      if (c) for (var k = 0; k < total; k++) mx = Math.max(mx, Math.abs(c(k)));
      /* one bar per term; bars are ~1 px wide or less, so each run is one step shape */
      function run(from, to, colour) {
        bctx.beginPath();
        bctx.moveTo(labelW + from * gap, base);
        for (var k = from; k < to; k++) {
          var h = c ? Math.max(1, Math.sqrt(Math.abs(c(k)) / mx) * (rowH - 2)) : 1;
          bctx.lineTo(labelW + k * gap, base - h);
          bctx.lineTo(labelW + (k + 1) * gap, base - h);
        }
        bctx.lineTo(labelW + to * gap, base);
        bctx.closePath();
        bctx.fillStyle = colour;
        bctx.fill();
      }
      run(0, kept, c ? '#2b62d9' : '#c9d6f3');
      run(kept, total, '#dde1e8');
      bctx.fillStyle = '#e4e7ee';
      bctx.fillRect(labelW, base, w, 1);
    });
    var kx = labelW + kept * gap;
    bctx.fillStyle = '#10131a';
    bctx.fillRect(kx - 0.5, 0, 1, r.height);
  }

  /* ------------------------------------------------------------ loop */
  var raf = 0, lastT = 0, accT = 0, isVisible = false;
  function loop(now) {
    raf = 0;
    var dt = lastT ? Math.min(0.1, (now - lastT) / 1000) : 0;
    lastT = now;
    if (phase === 'play') {
      accT += dt;
      var guard = 0;
      while (accT >= SIM_DT && guard++ < 30) {
        if (subCount === 0) beginControl();
        else if (engaged && pointer) followPointer();   /* track the pointer between 10 Hz records */
        substep();
        accT -= SIM_DT;
        if (++subCount === SUBSTEPS) {
          subCount = 0;
          endControl();
          if (phase !== 'play') break;
        }
      }
    }
    drawWorld(now);
    if (memDirty) drawMemory();
    if (isVisible) raf = requestAnimationFrame(loop);
  }
  function start() { if (!raf) { lastT = 0; raf = requestAnimationFrame(loop); } }

  /* ------------------------------------------------------------ input */
  function toWorld(e) {
    var r = world.getBoundingClientRect();
    return [(e.clientX - r.left) / r.width * WS, (e.clientY - r.top) / r.height * WS];
  }
  world.addEventListener('pointerdown', function (e) {
    if (phase !== 'play') return;
    var p = toWorld(e), reach = e.pointerType === 'mouse' ? GRAB_MOUSE : GRAB_TOUCH;
    if (Math.hypot(p[0] - agent.p[0], p[1] - agent.p[1]) > reach) {
      msg('Grab the blue pusher, then drag it to push the T.');
      return;
    }
    e.preventDefault();
    engaged = true; grabbed = true; pointer = p; viaKeys = false;
    grabOff = [p[0] - agent.p[0], p[1] - agent.p[1]];
    world.classList.add('is-dragging');
    try { world.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
  });
  world.addEventListener('pointermove', function (e) {
    var p = toWorld(e);
    if (engaged) { pointer = p; return; }
    var near = phase === 'play' && Math.hypot(p[0] - agent.p[0], p[1] - agent.p[1]) < GRAB_MOUSE;
    world.classList.toggle('is-grab', near);
  });
  function release() { engaged = false; world.classList.remove('is-dragging'); }
  ['pointerup', 'pointercancel', 'lostpointercapture'].forEach(function (ev) { world.addEventListener(ev, release); });
  world.addEventListener('keydown', function (e) {
    if (/^Arrow/.test(e.key) && phase === 'play') { keys[e.key] = true; grabbed = true; viaKeys = true; e.preventDefault(); }
  });
  world.addEventListener('keyup', function (e) { delete keys[e.key]; });
  world.addEventListener('blur', function () { keys = {}; });

  root.querySelectorAll('[data-pt-reset]').forEach(function (b) {
    b.addEventListener('click', function () { reset(); world.focus({ preventScroll: true }); });
  });
  root.querySelectorAll('[data-pt-close]').forEach(function (b) { b.addEventListener('click', closeResult); });
  result.addEventListener('click', function (e) { if (e.target === result || e.target === confettiCv) closeResult(); });
  document.addEventListener('keydown', function (e) { if (e.key === 'Escape') closeResult(); });
  kButtons.forEach(function (b) {
    b.addEventListener('click', function () {
      K = parseInt(b.getAttribute('data-k'), 10);
      kButtons.forEach(function (o) { o.setAttribute('aria-pressed', o === b ? 'true' : 'false'); });
      if (hist.length) current = memoryState();
      updateCounts();
      memDirty = true;
    });
  });

  /* ------------------------------------------------------------ boot */
  reset();
  resize();
  window.addEventListener('resize', function () { resize(); });
  if ('ResizeObserver' in window) new ResizeObserver(function () { resize(); }).observe(world);
  if ('IntersectionObserver' in window) {
    new IntersectionObserver(function (es) {
      isVisible = es[0].isIntersecting;
      if (isVisible) start();
    }, { rootMargin: '200px 0px' }).observe(root);
  } else { isVisible = true; start(); }

  /* test hook (not used by the page) */
  root.__pt = {
    state: function () { return { agent: agent, block: block, reached: reached, left: left, phase: phase, failGoal: failGoal, steps: hist.length, cov: [0, 1, 2].map(coverage) }; },
    setBlock: function (x, y, a) { block = { p: [x, y], a: a }; },
    setAgent: function (x, y) { agent = { p: [x, y], v: [0, 0] }; act = [x, y]; },
    coverage: coverage, memoryState: function () { return memoryState(); }, redraw: redraw, basis: basis, PAST_H: PAST_H,
    hist: function () { return hist; }, reset: reset,
    rollout: function (a0, b0, actions, gains) {
      var saved = [agent, block, act, KP, KV, V_MAX];
      if (gains) { KP = gains[0]; KV = gains[1]; V_MAX = gains[2]; }
      agent = { p: a0.slice(), v: [0, 0] }; block = { p: [b0[0], b0[1]], a: b0[2] };
      var out = actions.map(function (a) {
        act = a.slice();
        for (var i = 0; i < SUBSTEPS; i++) substep();
        return [block.p[0], block.p[1], block.a, agent.p[0], agent.p[1]];
      });
      agent = saved[0]; block = saved[1]; act = saved[2]; KP = saved[3]; KV = saved[4]; V_MAX = saved[5];
      return out;
    }
  };
})();
