// ---- matemáticas RAPID + cinemática CRB/IRB 1100-4/0.58 (base del robot) ----
const DEG = Math.PI / 180;
const K = { D1: 327, A2: 280, A3X: 300, A3Z: 10, D6: 64 };
const LIM = [[-230, 230], [-115, 113], [-205, 55], [-230, 230], [-125, 120], [-400, 400]].map(a => a.map(v => v * DEG));
const VMAX = [460, 420, 590, 600, 600, 1000].map(v => v * DEG);

const qmul = (a, b) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
const qconj = q => [q[0], -q[1], -q[2], -q[3]];
const qnorm = q => { const n = Math.hypot(...q); return q.map(v => v / n); };
const qrot = (q, v) => { const r = qmul(qmul(q, [0, ...v]), qconj(q)); return [r[1], r[2], r[3]]; };
const qaxis = (ax, a) => { const s = Math.sin(a / 2); return [Math.cos(a / 2), ax[0] * s, ax[1] * s, ax[2] * s]; };
const add = (a, b) => a.map((v, i) => v + b[i]);
const sub = (a, b) => a.map((v, i) => v - b[i]);
const scl = (a, k) => a.map(v => v * k);
const dist = (a, b) => Math.hypot(...sub(a, b));
function qslerp(a, b, t) {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  if (d < 0) { b = b.map(v => -v); d = -d; }
  if (d > 0.9995) return qnorm(a.map((v, i) => v + (b[i] - v) * t));
  const th = Math.acos(d), s = Math.sin(th);
  return a.map((v, i) => (v * Math.sin((1 - t) * th) + b[i] * Math.sin(t * th)) / s);
}
const qangle = (a, b) => { let d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]); return 2 * Math.acos(Math.min(1, d)); };
function q2m(q) {
  const [w, x, y, z] = q;
  return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]];
}
const mT = m => m[0].map((_, i) => m.map(r => r[i]));
const mm = (a, b) => a.map(r => b[0].map((_, j) => r.reduce((s, v, k) => s + v * b[k][j], 0)));

// robtarget / pose: {p:[x,y,z], q:[w,x,y,z], cf:[cf1,cf4,cf6,cfx]}
const RT = (p, q, cf = [0, 0, 0, 0]) => ({ p, q: qnorm(q), cf });
const Offs = (t, x, y, z) => ({ ...t, p: add(t.p, [x, y, z]) });
function RelTool(t, x, y, z, rx = 0, ry = 0, rz = 0) {
  let q = t.q;
  if (rx) q = qmul(q, qaxis([1, 0, 0], rx * DEG));
  if (ry) q = qmul(q, qaxis([0, 1, 0], ry * DEG));
  if (rz) q = qmul(q, qaxis([0, 0, 1], rz * DEG));
  return { ...t, p: add(t.p, qrot(t.q, [x, y, z])), q };
}
const PoseVect = (pose, v) => add(pose.p, qrot(pose.q, v));
const TOOL0 = qaxis([0, 1, 0], Math.PI / 2);   // brida en pose cero

function fkAll(q) {
  const [q1, q2, q3, q4, q5, q6] = q;
  const R1 = qaxis([0, 0, 1], q1), R2 = qmul(R1, qaxis([0, 1, 0], q2));
  const j2 = [0, 0, K.D1], j3 = add(j2, qrot(R2, [0, 0, K.A2]));
  const R3 = qmul(R2, qaxis([0, 1, 0], q3));
  const wc = add(j3, qrot(R3, [K.A3X, 0, K.A3Z]));
  const Rw = qmul(qmul(qmul(R3, qaxis([1, 0, 0], q4)), qaxis([0, 1, 0], q5)), qaxis([1, 0, 0], q6));
  const fl = add(wc, qrot(Rw, [K.D6, 0, 0]));
  return { fl, fq: qmul(Rw, TOOL0) };
}
// pose del TCP de una herramienta (tframe {p,q}) a partir de las articulaciones
function tcpPose(q, tool) { const f = fkAll(q); return { p: add(f.fl, qrot(f.fq, tool.p)), q: qmul(f.fq, tool.q) }; }

const wrap = (a, ref) => { while (a - ref > Math.PI) a -= 2 * Math.PI; while (a - ref < -Math.PI) a += 2 * Math.PI; return a; };
const quad = a => Math.floor(a / (Math.PI / 2) + 1e-9);

// IK analítica. Devuelve todas las soluciones válidas (rama de codo "arriba" y "abajo", muñeca +/-)
function ikAll(target, tool) {
  const fq = qmul(target.q, qconj(tool.q));
  const fl = sub(target.p, qrot(fq, tool.p));
  const zf = qrot(fq, [0, 0, 1]);
  const wc = sub(fl, scl(zf, K.D6));
  const sols = [];
  const L3 = Math.hypot(K.A3X, K.A3Z), phi = Math.atan2(K.A3Z, K.A3X);
  for (const back of [0, 1]) {
    let q1 = Math.atan2(wc[1], wc[0]) + (back ? Math.PI : 0);
    const r = (back ? -1 : 1) * Math.hypot(wc[0], wc[1]), s = wc[2] - K.D1;
    const d = Math.hypot(r, s);
    const Kc = (d * d + K.A2 * K.A2 - L3 * L3) / (2 * K.A2);
    if (Math.abs(Kc / d) > 1) continue;
    const al = Math.atan2(r, s);
    for (const sg of [-1, 1]) {
      const q2 = al + sg * Math.acos(Kc / d);
      const rr = r - K.A2 * Math.sin(q2), ss = s - K.A2 * Math.cos(q2);
      const beta = Math.atan2(-ss, rr);
      const q3 = beta + phi - q2;
      const R03 = q2m(qmul(qmul(qaxis([0, 0, 1], q1), qaxis([0, 1, 0], q2)), qaxis([0, 1, 0], q3)));
      const Rw = q2m(qmul(fq, qconj(TOOL0)));
      const M = mm(mT(R03), Rw);
      const b = Math.acos(Math.max(-1, Math.min(1, M[0][0])));
      let a = Math.atan2(M[1][0], -M[2][0]), c = Math.atan2(M[0][1], M[0][2]);
      if (Math.abs(Math.sin(b)) < 1e-6) { a = 0; c = Math.atan2(-M[1][2], M[1][1]); }
      for (const w of [[a, b, c], [a + Math.PI, -b, c + Math.PI]]) {
        const q = [q1, q2, q3, ...w].map((v, i) => i === 5 ? v : wrap(v, 0));
        sols.push(q);
      }
    }
  }
  return sols;
}
const inLim = q => q.every((v, i) => v >= LIM[i][0] - 1e-6 && v <= LIM[i][1] + 1e-6);
const jd = (a, b) => a.reduce((s, v, i) => s + (v - b[i]) ** 2 * (i < 3 ? 4 : 1), 0);

// MoveJ: solución que cumple cf1/cf4/cf6 (si existe), más cercana a la actual
function ikConf(target, tool, cur) {
  let best = null, bd = 1e9, bestAny = null, bda = 1e9;
  for (let q of ikAll(target, tool)) {
    q = q.slice();
    for (const k of [3, 5]) {                   // probar vueltas de 4 y 6
      const cands = [q[k] - 2 * Math.PI, q[k], q[k] + 2 * Math.PI];
      q[k] = cands.reduce((A, B) => Math.abs(B - cur[k]) < Math.abs(A - cur[k]) ? B : A);
    }
    const variants = [q];
    for (const k6 of [-2 * Math.PI, 2 * Math.PI]) { const v = q.slice(); v[5] += k6; variants.push(v); }
    for (const v of variants) {
      if (!inLim(v)) continue;
      const okc = quad(v[0]) === target.cf[0] && quad(v[3]) === target.cf[1] && quad(v[5]) === target.cf[2];
      const d = jd(v, cur);
      if (okc && d < bd) { bd = d; best = v; }
      if (d < bda) { bda = d; bestAny = v; }
    }
  }
  return best || bestAny;
}
function ikNear(target, tool, cur) {
  let best = null, bd = 1e9;
  for (let q of ikAll(target, tool)) {
    for (const k of [3, 5]) q[k] = wrap(q[k], cur[k]);
    if (!inLim(q)) continue;
    const d = jd(q, cur); if (d < bd) { bd = d; best = q; }
  }
  return best;
}
if (typeof module !== 'undefined') module.exports = { K, DEG, RT, Offs, RelTool, PoseVect, fkAll, tcpPose, ikAll, ikConf, ikNear, qmul, qrot, qaxis, qslerp, qangle, dist, add, sub, quad, inLim, LIM, VMAX };
