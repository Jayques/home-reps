// Stick-figure exercise animations. World units: ground at y=0, y up, figure faces +x.
(function (root) {
  const TOR = 52, NECK = 9, HR = 10, UA = 30, FA = 28, TH = 44, SH = 42, FT = 14;
  const D = Math.PI / 180;
  const dir = a => [Math.cos(a * D), Math.sin(a * D)];
  const add = (p, v, k = 1) => [p[0] + v[0] * k, p[1] + v[1] * k];
  const lerp = (a, b, e) => a + (b - a) * e;

  function clone(o) { return JSON.parse(JSON.stringify(o)); }
  function merge(base, over) {
    const o = clone(base);
    for (const k in over) o[k] = clone(over[k]);
    return o;
  }
  function mix(p, q, e) {
    if (typeof p === 'number') return lerp(p, q, e);
    if (Array.isArray(p)) return p.map((v, i) => mix(v, q[i], e));
    if (p && typeof p === 'object') {
      const o = {};
      for (const k in p) o[k] = (k in q) ? mix(p[k], q[k], e) : p[k];
      return o;
    }
    return e < 0.5 ? p : q;
  }

  // two-bone limb from joint P; spec = [a1,a2] angles, or {to,r,b}
  function limb(P, spec, L1, L2, frame) {
    if (Array.isArray(spec)) {
      const m = add(P, dir(spec[0]), L1);
      return [m, add(m, dir(spec[1]), L2)];
    }
    const ref = spec.r === 'S' ? frame.S : spec.r === 'H' ? frame.H : [0, 0];
    const T = add(ref, spec.to);
    const dx = T[0] - P[0], dy = T[1] - P[1];
    let d = Math.hypot(dx, dy);
    d = Math.max(Math.abs(L1 - L2) + 0.01, Math.min(L1 + L2 - 0.01, d));
    const a0 = Math.atan2(dy, dx);
    const ca = Math.max(-1, Math.min(1, (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d)));
    const a1 = a0 + (spec.b || 1) * Math.acos(ca);
    const m = [P[0] + Math.cos(a1) * L1, P[1] + Math.sin(a1) * L1];
    const end = [P[0] + Math.cos(a0) * d, P[1] + Math.sin(a0) * d];
    return [m, end];
  }

  function solve(p) {
    const H = p.hip.slice();
    const S = add(H, dir(p.t), TOR);
    const f = { H, S };
    const nrm = [-Math.sin(p.t * D), Math.cos(p.t * D)];
    f.C = add([(H[0] + S[0]) / 2, (H[1] + S[1]) / 2], nrm, p.c || 0);
    f.N = add(S, dir(p.h), NECK);
    f.Hd = add(S, dir(p.h), NECK + HR);
    [f.Ae, f.Ah] = limb(S, p.A, UA, FA, f);
    [f.Be, f.Bh] = limb(S, p.B, UA, FA, f);
    [f.Lk, f.La] = limb(H, p.L, TH, SH, f);
    [f.Mk, f.Ma] = limb(H, p.M, TH, SH, f);
    f.Lt = add(f.La, dir(p.lf), FT);
    f.Mt = add(f.Ma, dir(p.mf), FT);
    return f;
  }

  // ---------- base poses ----------
  const STAND = { hip: [0, 89], t: 90, c: 0, h: 90, A: [-90, -90], B: [-88, -88], L: { to: [2, 5], b: 1 }, M: { to: [-2, 5], b: 1 }, lf: 0, mf: 0, ball: 'hands' };
  const SUP = { hip: [0, 8], t: 180, c: 0, h: 178, A: { to: [56, -3], r: 'S', b: 1 }, B: { to: [54, -2], r: 'S', b: 1 }, L: { to: [44, 5], b: 1 }, M: { to: [47, 5], b: 1 }, lf: 0, mf: 0, ball: 'hands' };
  const QUAD = { hip: [0, 49], t: 15, c: 0, h: 10, A: [-90, -90], B: [-88, -88], L: [-90, 180], M: [-88, 180], lf: 180, mf: 180, ball: 'hands' };
  const S = o => merge(STAND, o), U = o => merge(SUP, o), Q = o => merge(QUAD, o);
  const armsW = (x, y, b = 1) => ({ A: { to: [x, y], b }, B: { to: [x - 3, y], b } });
  const armsS = (x, y, b = 1) => ({ A: { to: [x, y], r: 'S', b }, B: { to: [x - 3, y + 1], r: 'S', b } });

  const EX = {
    march: {
      name: 'March in place', hi: ['L.t', 'M.t'], k: [
        { p: S({ L: [-90, -90], M: [-90, -90], hip: [0, 90], A: [-75, -45], B: [-110, -100] }), d: .45, h: 0 },
        { p: S({ L: [-15, -100], M: [-90, -90], hip: [0, 90], A: [-110, -100], B: [-70, -40], lf: -20 }), d: .45, h: .1 },
        { p: S({ L: [-90, -90], M: [-90, -90], hip: [0, 90], A: [-90, -80], B: [-90, -80] }), d: .45, h: 0 },
        { p: S({ L: [-90, -90], M: [-15, -100], hip: [0, 90], A: [-75, -45], B: [-110, -100], mf: -20 }), d: .45, h: .1 },
      ]
    },
    circles: {
      name: 'Arm circles', lin: true, hi: ['A.u', 'A.f', 'B.u', 'B.f'], k: [
        { p: S({ A: [-90, -90], B: [-90, -90] }), d: 0, h: 0 },
        { p: S({ A: [0, 0], B: [0, 0] }), d: .5, h: 0 },
        { p: S({ A: [90, 90], B: [90, 90] }), d: .5, h: 0 },
        { p: S({ A: [180, 180], B: [180, 180] }), d: .5, h: 0 },
        { p: S({ A: [270, 270], B: [270, 270] }), d: .5, h: 0, jump: true },
      ]
    },
    hinge: {
      name: 'Bodyweight hip hinge', hi: ['L.t', 'M.t'], k: [
        { p: S(armsS(14, -20, -1)), d: 1.1, h: .4 },
        { p: S(Object.assign({ hip: [-20, 82], t: 35, h: 25 }, armsS(14, -20, -1))), d: 1.4, h: .4 },
      ]
    },
    goblet: {
      name: 'Goblet box squat', eq: ['dbv'], props: [{ k: 'box', x0: -66, x1: -22, h: 47 }], hi: ['L.t', 'M.t'], k: [
        { p: S(armsS(16, -14, -1)), d: 1.1, h: .5 },
        { p: S(Object.assign({ hip: [-31, 55], t: 55, h: 75 }, armsS(16, -14, -1))), d: 1.7, h: .5 },
      ]
    },
    floorpress: {
      name: 'Dumbbell floor press', eq: ['dbA', 'dbB'], hi: ['A.u', 'A.f', 'torso'], k: [
        { p: U(armsS(26, 22, -1)), d: 1.6, h: .5 },
        { p: U(armsS(7, 56, -1)), d: 1.1, h: .4 },
      ]
    },
    row: {
      name: 'Bent-over dumbbell row', eq: ['dbA', 'dbB'], hi: ['A.u', 'torso'], k: [
        { p: S(Object.assign({ hip: [-16, 81], t: 30, h: 15 }, armsS(3, -56, -1))), d: 1.4, h: .3 },
        { p: S(Object.assign({ hip: [-16, 81], t: 30, h: 15 }, armsS(-28, -18, -1))), d: 1.0, h: .5 },
      ]
    },
    bridge: {
      name: 'Glute bridge', hi: ['L.t', 'M.t'], k: [
        { p: U({}), d: 1.4, h: .4 },
        { p: U({ hip: [-11, 40], t: 218, h: 180 }), d: 1.0, h: .8 },
      ]
    },
    deadbug: {
      name: 'Dead bug', hi: ['torso'], k: [
        { p: U({ A: [90, 90], B: [88, 88], L: [90, 0], M: [88, -2], lf: 90, mf: 90 }), d: 1.2, h: .3 },
        { p: U({ A: [174, 176], B: [88, 88], L: [90, 0], M: [14, 10], lf: 90, mf: 50 }), d: 1.4, h: .4 },
        { p: U({ A: [90, 90], B: [88, 88], L: [90, 0], M: [88, -2], lf: 90, mf: 90 }), d: 1.2, h: .3 },
        { p: U({ A: [90, 90], B: [174, 176], L: [14, 10], M: [88, -2], lf: 50, mf: 90 }), d: 1.4, h: .4 },
      ]
    },
    kbdl: {
      name: 'Kettlebell deadlift', eq: ['kb'], hi: ['L.t', 'M.t', 'torso'], k: [
        { p: S(Object.assign({ hip: [0, 89] }, armsW(5, 82))), d: 1.4, h: .5 },
        { p: S(Object.assign({ hip: [-33, 59], t: 30, h: 15 }, armsW(10, 31))), d: 1.6, h: .4 },
      ]
    },
    incline: {
      name: 'Incline push-up', props: [{ k: 'box', x0: 62, x1: 128, h: 45 }], hi: ['A.u', 'A.f', 'torso'], k: [
        { p: { hip: [41.2, 71.3], t: 41.8, c: 0, h: 42, A: { to: [80, 50], b: -1 }, B: { to: [78, 50], b: -1 }, L: { to: [-22.9, 14], b: 1 }, M: { to: [-24.5, 14], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.1, h: .4 },
        { p: { hip: [53, 54.4], t: 28, c: 0, h: 28, A: { to: [80, 50], b: -1 }, B: { to: [78, 50], b: -1 }, L: { to: [-22.9, 14], b: 1 }, M: { to: [-24.5, 14], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.6, h: .4 },
      ]
    },
    ohp: {
      name: 'Dumbbell overhead press', eq: ['dbA', 'dbB'], hi: ['A.u', 'A.f'], k: [
        { p: S(armsS(11, 2, -1)), d: 1.5, h: .4 },
        { p: S(armsS(3, 57, -1)), d: 1.1, h: .4 },
      ]
    },
    birddog: {
      name: 'Bird dog', hi: ['torso'], k: [
        { p: Q({}), d: 1.1, h: .3 },
        { p: Q({ A: [6, 6], M: [-180, 180] }), d: 1.3, h: .8 },
        { p: Q({}), d: 1.1, h: .3 },
        { p: Q({ B: [6, 6], L: [-180, 180] }), d: 1.3, h: .8 },
      ]
    },
    carry: {
      name: "Farmer's carry", eq: ['dbA', 'dbB'], walk: true, hi: ['A.f', 'torso'], k: [
        { p: S({ hip: [0, 88], L: [-72, -82], M: [-108, -114], lf: 6, mf: -25, A: [-92, -90], B: [-89, -90] }), d: .36, h: 0 },
        { p: S({ hip: [0, 90.5], L: [-90, -92], M: [-75, -135], lf: 0, mf: -70, A: [-90, -90], B: [-90, -90] }), d: .36, h: 0 },
        { p: S({ hip: [0, 88], L: [-108, -114], M: [-72, -82], lf: -25, mf: 6, A: [-89, -90], B: [-92, -90] }), d: .36, h: 0 },
        { p: S({ hip: [0, 90.5], L: [-75, -135], M: [-90, -92], lf: -70, mf: 0, A: [-90, -90], B: [-90, -90] }), d: .36, h: 0 },
      ]
    },
    slam: {
      name: 'Medicine ball slam', eq: ['ball'], hi: ['torso', 'A.u', 'A.f'], k: [
        { p: S(Object.assign({ t: 94, h: 95, ball: 'hands' }, armsS(-4, 56, 1))), d: .9, h: .4 },
        { p: S(Object.assign({ hip: [-28, 66], t: 42, h: 30, ball: [32, 13] }, armsS(26, -42, 1))), d: .45, h: .5 },
        { p: S(Object.assign({ hip: [-35, 62], t: 8, h: -10, ball: [32, 13] }, armsS(15.5, -53.5, 1))), d: .8, h: .25 },
        { p: S(Object.assign({ ball: 'hands' }, armsS(15, -14, -1))), d: .9, h: .1 },
      ]
    },
    pushup: {
      name: 'Push-up', hi: ['A.u', 'A.f', 'torso'], k: [
        { p: { hip: [31.7, 43.8], t: 21.7, c: 0, h: 20, A: { to: [80, 5], b: -1 }, B: { to: [78, 5], b: -1 }, L: { to: [-48.2, 12], b: 1 }, M: { to: [-50, 12], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.0, h: .3 },
        { p: { hip: [37.6, 18.2], t: 4.2, c: 0, h: 6, A: { to: [80, 5], b: -1 }, B: { to: [78, 5], b: -1 }, L: { to: [-48.2, 12], b: 1 }, M: { to: [-50, 12], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.5, h: .3 },
      ]
    },
    diamond: {
      name: 'Diamond push-up', hi: ['A.u', 'A.f'], k: [
        { p: { hip: [31.7, 43.8], t: 21.7, c: 0, h: 20, A: { to: [69, 5], b: -1 }, B: { to: [68, 5], b: -1 }, L: { to: [-48.2, 12], b: 1 }, M: { to: [-50, 12], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.0, h: .3 },
        { p: { hip: [37.6, 20], t: 5, c: 0, h: 6, A: { to: [69, 5], b: -1 }, B: { to: [68, 5], b: -1 }, L: { to: [-48.2, 12], b: 1 }, M: { to: [-50, 12], b: 1 }, lf: -62, mf: -62, ball: 'hands' }, d: 1.5, h: .3 },
      ]
    },
    chop: {
      name: 'Medicine ball wood chop', eq: ['ball'], hi: ['torso', 'A.u'], k: [
        { p: S({ t: 93, h: 95, A: [95, 95], B: [93, 93] }), d: 1.0, h: .3 },
        { p: S({ hip: [-30, 64], t: 35, h: 25, A: [-62, -62], B: [-64, -64] }), d: 1.1, h: .25 },
      ]
    },
    rdl: {
      name: 'Dumbbell Romanian deadlift', eq: ['dbA', 'dbB'], hi: ['L.t', 'M.t'], k: [
        { p: S(armsS(4, -56, 1)), d: 1.1, h: .4 },
        { p: S(Object.assign({ hip: [-25, 80], t: 22, h: 10 }, armsS(1, -56, 1))), d: 1.7, h: .4 },
      ]
    },
    plank: {
      name: 'Forearm plank', hi: ['torso'], k: [
        { p: { hip: [8.9, 27.5], t: 10.4, c: 0, h: 8, A: [-90, 0], B: [-90, 2], L: { to: [-75.7, 12], b: 1 }, M: { to: [-77.5, 12], b: 1 }, lf: -60, mf: -60, ball: 'hands' }, d: 1.5, h: 0 },
        { p: { hip: [8.9, 28.6], t: 10.9, c: 0, h: 9, A: [-90, 0], B: [-90, 2], L: { to: [-75.7, 12], b: 1 }, M: { to: [-77.5, 12], b: 1 }, lf: -60, mf: -60, ball: 'hands' }, d: 1.5, h: 0 },
      ]
    },
    catcow: {
      name: 'Cat-cow', hi: ['torso'], k: [
        { p: Q({ c: 11, h: -65 }), d: 1.6, h: .6 },
        { p: Q({ c: -9, h: 40 }), d: 1.6, h: .6 },
      ]
    },
    hamstring: {
      name: 'Lying hamstring stretch', hi: ['L.t', 'L.s'], k: [
        { p: U({ A: { to: [-2, 5], b: 1 }, B: { to: [-4, 5], b: 1 }, L: { to: [44, 5], b: 1 }, lf: 0 }), d: 1.2, h: .4 },
        { p: U({ A: { to: [1, 27], b: 1 }, B: { to: [-1, 27], b: 1 }, L: { to: [14.5, 84], b: 1 }, lf: 175 }), d: 1.5, h: 2.0 },
      ]
    },
    calf: {
      name: 'Calf raise', hi: ['L.s', 'M.s'], k: [
        { p: S({ L: { to: [0, 5], b: 1 }, M: { to: [-3, 5], b: 1 } }), d: 1.0, h: .3 },
        { p: S({ hip: [3, 98.5], L: { to: [3.3, 14], b: 1 }, M: { to: [0.3, 14], b: 1 }, lf: -40, mf: -40 }), d: .9, h: .6 },
      ]
    },
  };

  function total(ex) { return ex.k.reduce((s, k) => s + k.d + k.h, 0); }

  function poseAt(ex, time) {
    const T = total(ex);
    let t = ((time % T) + T) % T;
    const n = ex.k.length;
    for (let i = 0; i < n; i++) {
      const prev = ex.k[(i - 1 + n) % n], cur = ex.k[i];
      // segment: transition prev->cur (d), then hold cur (h)
      if (t < cur.d) {
        let e = t / cur.d;
        if (!ex.lin) e = 0.5 - 0.5 * Math.cos(Math.PI * e);
        let from = prev.p;
        if (ex.lin && i === 0) from = ex.k[n - 1].p; // continuous
        if (cur.jump) { /* fine */ }
        return { p: mix(prev.jumpTo ? prev.p : from, cur.p, e), bf: from.ball, bt: cur.p.ball, e };
      }
      t -= cur.d;
      if (t < cur.h) return { p: clone(cur.p), bf: cur.p.ball, bt: cur.p.ball, e: 1 };
      t -= cur.h;
    }
    const last = ex.k[n - 1];
    return { p: clone(last.p), bf: last.p.ball, bt: last.p.ball, e: 1 };
  }

  function frameAt(ex, time) {
    const st = poseAt(ex, time);
    if (ex.lin) { // arm circle: wrap angles from 270 back to -90 seamlessly
      ['A', 'B'].forEach(k => { if (Array.isArray(st.p[k])) st.p[k] = st.p[k].map(a => a); });
    }
    const f = solve(st.p);
    const mid = [(f.Ah[0] + f.Bh[0]) / 2, (f.Ah[1] + f.Bh[1]) / 2];
    const res = b => b === 'hands' ? mid : b;
    const a = res(st.bf), b = res(st.bt);
    f.ball = [lerp(a[0], b[0], st.e), lerp(a[1], b[1], st.e)];
    return f;
  }

  const camCache = {};
  function bounds(id) {
    if (camCache[id]) return camCache[id];
    const ex = EX[id], T = total(ex);
    let x0 = 1e9, x1 = -1e9, y1 = 0;
    for (let i = 0; i < 80; i++) {
      const f = frameAt(ex, T * i / 80);
      const pts = [f.H, f.S, f.Hd, f.Ae, f.Ah, f.Be, f.Bh, f.Lk, f.La, f.Mk, f.Ma, f.Lt, f.Mt];
      if ((ex.eq || []).includes('ball')) pts.push(f.ball);
      for (const p of pts) { x0 = Math.min(x0, p[0] - 14); x1 = Math.max(x1, p[0] + 14); y1 = Math.max(y1, p[1] + 14); }
      if ((ex.eq || []).includes('kb')) y1 = Math.max(y1, f.Ah[1] + 6);
    }
    for (const pr of ex.props || []) { x0 = Math.min(x0, pr.x0 - 6); x1 = Math.max(x1, pr.x1 + 6); }
    return (camCache[id] = { x0, x1, y1: Math.max(y1, 60) });
  }

  const DEF = { ink: '#1c1b1a', far: '#a7a29b', accent: '#ff5b2e', accentFar: '#ffb39c', mat: '#2f6b5e', prop: '#d9d2c7', propTop: '#c4baac', ground: '#d6cfc5', metal: '#3a3a3a', metal2: '#6d6d6d', ballC: '#7a4bd0' };

  function draw(ctx, id, time, W, H, o = {}) {
    const ex = EX[id]; if (!ex) return;
    const C = Object.assign({}, DEF, o);
    const b = bounds(id);
    const padX = o.padX ?? 18, padTop = o.padTop ?? 14, padBot = o.padBot ?? 22;
    const s = Math.min((W - 2 * padX) / (b.x1 - b.x0), (H - padTop - padBot) / (b.y1 + 4));
    const cx = (b.x0 + b.x1) / 2;
    const gy = H - padBot;
    const X = x => W / 2 + (x - cx) * s, Y = y => gy - y * s;
    const f = frameAt(ex, time);
    const hi = new Set(ex.hi || []);
    ctx.save();
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    // ground + mat
    const mx0 = Math.min(b.x0, -40), mx1 = Math.max(b.x1, 40);
    ctx.fillStyle = C.ground; ctx.fillRect(X(mx0 - 40), gy, (mx1 - mx0 + 80) * s, 2 * s);
    ctx.fillStyle = C.mat;
    rr(ctx, X(b.x0 + 4), gy - 2.5 * s, (b.x1 - b.x0 - 8) * s, 3.5 * s, 1.5 * s); ctx.fill();
    // props
    for (const pr of ex.props || []) {
      ctx.fillStyle = C.prop; rr(ctx, X(pr.x0), Y(pr.h), (pr.x1 - pr.x0) * s, (pr.h - 2.5) * s, 3 * s); ctx.fill();
      ctx.fillStyle = C.propTop; rr(ctx, X(pr.x0), Y(pr.h), (pr.x1 - pr.x0) * s, 6 * s, 3 * s); ctx.fill();
    }
    // walking ground ticks
    if (ex.walk) {
      ctx.fillStyle = C.ground;
      const off = (time * 60) % 40;
      for (let x = -120; x < 160; x += 40) { const xx = x - off; ctx.fillRect(X(xx), gy + 4 * s, 14 * s, 1.6 * s); }
    }
    const seg = (p, q, w, key, far) => {
      const isHi = hi.has(key);
      ctx.strokeStyle = isHi ? (far ? C.accentFar : C.accent) : (far ? C.far : C.ink);
      ctx.lineWidth = w * s;
      ctx.beginPath(); ctx.moveTo(X(p[0]), Y(p[1])); ctx.lineTo(X(q[0]), Y(q[1])); ctx.stroke();
    };
    const eq = ex.eq || [];
    const db = (p) => {
      ctx.fillStyle = C.metal; ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 8 * s, 0, 7); ctx.fill();
      ctx.fillStyle = C.metal2; ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 4.2 * s, 0, 7); ctx.fill();
    };
    // far leg, far arm
    seg(f.H, f.Mk, 11, 'M.t', 1); seg(f.Mk, f.Ma, 9.5, 'M.s', 1); seg(f.Ma, f.Mt, 7, 'M.f', 1);
    seg(f.S, f.Be, 9, 'B.u', 1); seg(f.Be, f.Bh, 8, 'B.f', 1);
    if (eq.includes('dbB')) db(f.Bh);
    // torso (curved)
    ctx.strokeStyle = hi.has('torso') ? C.accent : C.ink; ctx.lineWidth = 14 * s;
    ctx.beginPath(); ctx.moveTo(X(f.H[0]), Y(f.H[1])); ctx.quadraticCurveTo(X(f.C[0]), Y(f.C[1]), X(f.S[0]), Y(f.S[1])); ctx.stroke();
    seg(f.S, f.N, 7, 'neck');
    ctx.fillStyle = C.ink; ctx.beginPath(); ctx.arc(X(f.Hd[0]), Y(f.Hd[1]), HR * s, 0, 7); ctx.fill();
    // near leg
    seg(f.H, f.Lk, 11, 'L.t'); seg(f.Lk, f.La, 9.5, 'L.s'); seg(f.La, f.Lt, 7, 'L.f');
    // held items between body and near arm
    if (eq.includes('ball')) {
      const [bx, by] = f.ball;
      ctx.fillStyle = C.ballC; ctx.beginPath(); ctx.arc(X(bx), Y(by), 13 * s, 0, 7); ctx.fill();
      ctx.strokeStyle = 'rgba(255,255,255,.35)'; ctx.lineWidth = 1.6 * s;
      ctx.beginPath(); ctx.arc(X(bx), Y(by), 13 * s, -0.9, 0.9); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(bx - 13), Y(by)); ctx.lineTo(X(bx + 13), Y(by)); ctx.stroke();
    }
    if (eq.includes('dbv')) {
      const m = [(f.Ah[0] + f.Bh[0]) / 2, (f.Ah[1] + f.Bh[1]) / 2];
      ctx.strokeStyle = C.metal2; ctx.lineWidth = 3.5 * s;
      ctx.beginPath(); ctx.moveTo(X(m[0]), Y(m[1] - 12)); ctx.lineTo(X(m[0]), Y(m[1] + 12)); ctx.stroke();
      ctx.fillStyle = C.metal;
      rr(ctx, X(m[0] - 9), Y(m[1] + 17), 18 * s, 7 * s, 2 * s); ctx.fill();
      rr(ctx, X(m[0] - 9), Y(m[1] - 10), 18 * s, 7 * s, 2 * s); ctx.fill();
    }
    if (eq.includes('kb')) {
      const h = [(f.Ah[0] + f.Bh[0]) / 2, (f.Ah[1] + f.Bh[1]) / 2];
      ctx.strokeStyle = C.metal; ctx.lineWidth = 3.4 * s;
      ctx.beginPath(); ctx.ellipse(X(h[0]), Y(h[1] - 5), 7 * s, 6 * s, 0, Math.PI, 0); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(X(h[0] - 7), Y(h[1] - 5)); ctx.lineTo(X(h[0] - 7), Y(h[1] - 9)); ctx.moveTo(X(h[0] + 7), Y(h[1] - 5)); ctx.lineTo(X(h[0] + 7), Y(h[1] - 9)); ctx.stroke();
      ctx.fillStyle = C.metal; ctx.beginPath(); ctx.arc(X(h[0]), Y(h[1] - 19), 12 * s, 0, 7); ctx.fill();
      ctx.fillStyle = C.metal2; ctx.font = `700 ${7 * s}px Inter, sans-serif`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
      ctx.fillText('20', X(h[0]), Y(h[1] - 19));
    }
    // near arm
    seg(f.S, f.Ae, 9, 'A.u'); seg(f.Ae, f.Ah, 8, 'A.f');
    if (eq.includes('dbA')) db(f.Ah);
    ctx.restore();
  }

  function rr(ctx, x, y, w, h, r) {
    ctx.beginPath(); ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
  }

  root.FIG = { EX, draw, total, frameAt };
})(typeof window !== 'undefined' ? window : globalThis);
