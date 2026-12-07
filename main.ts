// Rubik's Cube solver v4 — Kociemba two-phase with deep phase-1 enumeration,
// joint pruning tables (orientation/slice, corner/slice, edge/slice),
// optimal phase-2 completion, three axis choices, and deterministic node
// budgets shared adaptively across the set. All tables are built at runtime
// from 3D geometry; the clock is never read, so two runs are byte-identical.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const F = 'URFDLB';
function fidx(p, n) {
  const [x, y, z] = p;
  let f, r, c;
  if (n[1] === 1) { f = 0; r = z + 1; c = x + 1; }
  else if (n[1] === -1) { f = 3; r = 1 - z; c = x + 1; }
  else if (n[0] === 1) { f = 1; r = 1 - y; c = 1 - z; }
  else if (n[0] === -1) { f = 4; r = 1 - y; c = z + 1; }
  else if (n[2] === 1) { f = 2; r = 1 - y; c = x + 1; }
  else { f = 5; r = 1 - y; c = 1 - x; }
  return f * 9 + r * 3 + c;
}
const CORN = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const EDGE = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],[1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];
function cfaces(p) {
  const [x, y, z] = p;
  const ny = [0, y, 0], nx = [x, 0, 0], nz = [0, 0, z];
  return (x * y * z > 0 ? [ny, nx, nz] : [ny, nz, nx]).map(n => fidx(p, n));
}
function efaces(p) {
  const [x, y, z] = p;
  const ns = [];
  if (y) ns.push([0, y, 0]);
  if (z) ns.push([0, 0, z]);
  if (x) ns.push([x, 0, 0]);
  ns.sort((a, b) => (Math.abs(b[1]) - Math.abs(a[1])) || (Math.abs(b[2]) - Math.abs(a[2])));
  return ns.map(n => fidx(p, n));
}
const CF = CORN.map(cfaces), EF = EDGE.map(efaces);
const CCOL = CORN.map(p => cfaces(p).map(i => F[(i / 9) | 0]).join(''));
const ECOL = EDGE.map(p => efaces(p).map(i => F[(i / 9) | 0]).join(''));

let cp, co, ep, eo;
function parse(s) {
  cp = [0,1,2,3,4,5,6,7]; co = [0,0,0,0,0,0,0,0];
  ep = [0,1,2,3,4,5,6,7,8,9,10,11]; eo = [0,0,0,0,0,0,0,0,0,0,0,0];
  let m = 0;
  for (let i = 0; i < 8; i++) {
    const a = s[CF[i][0]], b = s[CF[i][1]], c = s[CF[i][2]];
    let j = -1, o = 0;
    for (let k = 0; k < 8; k++) {
      const t = CCOL[k];
      if (t[0] === a && t[1] === b && t[2] === c) { j = k; o = 0; break; }
      if (t[0] === b && t[1] === c && t[2] === a) { j = k; o = 1; break; }
      if (t[0] === c && t[1] === a && t[2] === b) { j = k; o = 2; break; }
    }
    if (j < 0 || (m >> j & 1)) return 0;
    m |= 1 << j; cp[i] = j; co[i] = o;
  }
  m = 0;
  for (let i = 0; i < 12; i++) {
    const a = s[EF[i][0]], b = s[EF[i][1]];
    let j = -1, o = 0;
    for (let k = 0; k < 12; k++) {
      if (ECOL[k][0] === a && ECOL[k][1] === b) { j = k; o = 0; break; }
      if (ECOL[k][0] === b && ECOL[k][1] === a) { j = k; o = 1; break; }
    }
    if (j < 0 || (m >> j & 1)) return 0;
    m |= 1 << j; ep[i] = j; eo[i] = o;
  }
  return 1;
}
function rotVec(axis, sign, v) {
  const [x, y, z] = v;
  if (axis === 0) return sign > 0 ? [x, z, -y] : [x, -z, y];
  if (axis === 1) return sign > 0 ? [-z, y, x] : [z, y, -x];
  return sign > 0 ? [y, -x, z] : [-y, x, z];
}
function posNorm(f, r, c) {
  if (f === 0) return [[c-1, 1, r-1], [0,1,0]];
  if (f === 3) return [[c-1, -1, 1-r], [0,-1,0]];
  if (f === 1) return [[1, 1-r, 1-c], [1,0,0]];
  if (f === 4) return [[-1, 1-r, c-1], [-1,0,0]];
  if (f === 2) return [[c-1, 1-r, 1], [0,0,1]];
  return [[1-c, 1-r, -1], [0,0,-1]];
}
function layerPerm(axis, sign) {
  const P = new Array(54);
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const [p, n] = posNorm(f, r, c);
    P[f * 9 + r * 3 + c] = p[axis] === sign ? fidx(rotVec(axis, sign, p), rotVec(axis, sign, n)) : f * 9 + r * 3 + c;
  }
  return P;
}
function rotPerm(axis, sign) {
  const P = new Array(54);
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const [p, n] = posNorm(f, r, c);
    P[f * 9 + r * 3 + c] = fidx(rotVec(axis, sign, p), rotVec(axis, sign, n));
  }
  return P;
}
const SOLVED = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
function applyPermStr(s, P) { const a = new Array(54); for (let i = 0; i < 54; i++) a[P[i]] = s[i]; return a.join(''); }
const FACEAXIS = [[1,1],[0,1],[2,1],[1,-1],[0,-1],[2,-1]];
const BM = FACEAXIS.map(([a, s]) => {
  parse(applyPermStr(SOLVED, layerPerm(a, s)));
  return { cp: cp.slice(), co: co.slice(), ep: ep.slice(), eo: eo.slice() };
});
// 18 moves as cubie ops (quarter, half, counter-quarter per face)
const BM18 = [];
for (let f = 0; f < 6; f++) {
  let cur = { cp: [0,1,2,3,4,5,6,7], co: [0,0,0,0,0,0,0,0], ep: [0,1,2,3,4,5,6,7,8,9,10,11], eo: [0,0,0,0,0,0,0,0,0,0,0,0] };
  for (let p = 0; p < 3; p++) {
    const m = BM[f], ncp = [], nco = [], nep = [], neo = [];
    for (let i = 0; i < 8; i++) { ncp[i] = cur.cp[m.cp[i]]; nco[i] = (cur.co[m.cp[i]] + m.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { nep[i] = cur.ep[m.ep[i]]; neo[i] = (cur.eo[m.ep[i]] + m.eo[i]) % 2; }
    cur = { cp: ncp, co: nco, ep: nep, eo: neo };
    BM18.push(cur);
  }
}
const FA = [1,1,2,6,24,120,720,5040,40320];
const POP = new Uint8Array(256);
for (let i = 1; i < 256; i++) POP[i] = POP[i >> 1] + (i & 1);
function rankPerm(a, n) {
  let r = 0, avail = (1 << n) - 1;
  for (let i = 0; i < n; i++) { const v = a[i]; r += POP[avail & ((1 << v) - 1)] * FA[n - 1 - i]; avail &= ~(1 << v); }
  return r;
}
function unrankPerm(r, n) {
  const a = new Array(n);
  let avail = (1 << n) - 1;
  for (let i = 0; i < n; i++) {
    let d = (r / FA[n - 1 - i]) | 0; r %= FA[n - 1 - i];
    let v = 0;
    while (true) { if (avail >> v & 1) { if (d === 0) break; d--; } v++; }
    a[i] = v; avail &= ~(1 << v);
  }
  return a;
}
const CK = [];
for (let n = 0; n < 13; n++) { CK.push(new Array(13).fill(0)); CK[n][0] = 1; CK[n][n] = 1; }
for (let n = 2; n < 13; n++) for (let k = 1; k < n; k++) CK[n][k] = CK[n-1][k-1] + CK[n-1][k];
function getTwist() { let v = 0; for (let i = 0; i < 7; i++) v = v * 3 + co[i]; return v; }
function setTwist(v) { let s = 0; for (let i = 6; i >= 0; i--) { co[i] = v % 3; v = (v / 3) | 0; s += co[i]; } co[7] = (3 - s % 3) % 3; }
function getFlip() { let v = 0; for (let i = 0; i < 11; i++) v = v * 2 + eo[i]; return v; }
function setFlip(v) { let s = 0; for (let i = 10; i >= 0; i--) { eo[i] = v % 2; v = (v / 2) | 0; s += eo[i]; } eo[11] = (2 - s % 2) % 2; }
function slicePos(comb) {
  const q = [];
  for (let j = 4; j >= 1; j--) { let v = j - 1; while (CK[v + 1][j] <= comb) v++; q.push(v); comb -= CK[v][j]; }
  return [11 - q[0], 11 - q[1], 11 - q[2], 11 - q[3]];
}
function getSlice() {
  const pos = [], seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { pos.push(i); seq.push(ep[i] - 8); }
  let comb = 0;
  for (let j = 0; j < 4; j++) comb += CK[11 - pos[j]][4 - j];
  return comb * 24 + rankPerm(seq, 4);
}
function setSlice(fb) {
  const pos = slicePos((fb / 24) | 0), perm = unrankPerm(fb % 24, 4);
  ep = new Array(12);
  let u = 0;
  for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? 8 + perm[pos.indexOf(i)] : u++;
}
function getCorner() { return rankPerm(cp, 8); }
function getUD() { return rankPerm(ep.slice(0, 8), 8); }
function setUDSlice(ud, sl) {
  const a = unrankPerm(ud, 8), b = unrankPerm(sl, 4);
  ep = a.concat(b.map(x => x + 8));
}
const M2 = [0,1,2, 9,10,11, 4, 13, 7, 16];
let TW, FL, FB, CN, UD, SL, CM, PF1, PF2, PC2, PU2, PCC, E1, PMID, PMAP, QF, QT, T2A;
function bfs2(size, mult, tabA, tabB, moves) {
  const T = new Uint8Array(size).fill(255); T[0] = 0;
  const q = new Int32Array(size); let h = 0, e = 0; q[e++] = 0;
  while (h < e) {
    const i = q[h++], d = T[i] + 1, a = (i / mult) | 0, b = i % mult, a18 = a * 18, b18 = b * 18;
    for (let mi = 0; mi < moves.length; mi++) {
      const m = moves[mi], j = tabA[a18 + m] * mult + tabB[b18 + m];
      if (T[j] === 255) { T[j] = d; q[e++] = j; }
    }
  }
  return T;
}
const ALL18 = [0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17];
function init() {
  // move tables by direct cubie composition
  TW = new Int32Array(2187 * 18);
  for (let tw = 0; tw < 2187; tw++) {
    setTwist(tw); const c0 = co.slice();
    for (let m = 0; m < 18; m++) { const b = BM18[m]; for (let i = 0; i < 8; i++) co[i] = (c0[b.cp[i]] + b.co[i]) % 3; TW[tw * 18 + m] = getTwist(); }
  }
  FL = new Int32Array(2048 * 18);
  for (let fl = 0; fl < 2048; fl++) {
    setFlip(fl); const e0 = eo.slice();
    for (let m = 0; m < 18; m++) { const b = BM18[m]; for (let i = 0; i < 12; i++) eo[i] = (e0[b.ep[i]] + b.eo[i]) % 2; FL[fl * 18 + m] = getFlip(); }
  }
  FB = new Int32Array(11880 * 18);
  for (let fb = 0; fb < 11880; fb++) {
    setSlice(fb); const e0 = ep.slice();
    for (let m = 0; m < 18; m++) { const b = BM18[m]; for (let i = 0; i < 12; i++) ep[i] = e0[b.ep[i]]; FB[fb * 18 + m] = getSlice(); }
  }
  CN = new Int32Array(40320 * 18);
  {
    const tmp = new Array(8);
    for (let cn = 0; cn < 40320; cn++) {
      const c0 = unrankPerm(cn, 8);
      for (let m = 0; m < 18; m++) { const b = BM18[m].cp; for (let i = 0; i < 8; i++) tmp[i] = c0[b[i]]; CN[cn * 18 + m] = rankPerm(tmp, 8); }
    }
  }
  UD = new Int32Array(40320 * 18); SL = new Int32Array(24 * 18);
  for (let i = 0; i < 40320; i++) {
    setUDSlice(i, 0); const e0 = ep.slice();
    for (let m = 0; m < 18; m++) { const b = BM18[m]; for (let k = 0; k < 12; k++) ep[k] = e0[b.ep[k]]; UD[i * 18 + m] = getUD(); }
  }
  for (let i = 0; i < 24; i++) {
    setUDSlice(0, i); const e0 = ep.slice();
    for (let m = 0; m < 18; m++) { const b = BM18[m]; for (let k = 0; k < 12; k++) ep[k] = e0[b.ep[k]]; SL[i * 18 + m] = getSlice() % 24; }
  }
  CM = new Int32Array(495 * 18);
  for (let c = 0; c < 495; c++) for (let m = 0; m < 18; m++) CM[c * 18 + m] = (FB[c * 432 + m] / 24) | 0;
  // phase-1 pruning tables (exact projection distances)
  PF1 = bfs2(2048 * 495, 495, FL, CM, ALL18);
  PF2 = bfs2(2187 * 495, 495, TW, CM, ALL18);
  // phase-2 pruning tables
  PC2 = bfs2(40320 * 24, 24, CN, SL, M2);
  PU2 = bfs2(40320 * 24, 24, UD, SL, M2);
  // E1: (slice combination, UD-edge relative order) distance to (0,0)
  const seqs = new Uint8Array(40320 * 8);
  for (let u = 0; u < 40320; u++) { const s = unrankPerm(u, 8); for (let i = 0; i < 8; i++) seqs[u * 8 + i] = s[i]; }
  const permIds = new Map(); const permList = [];
  PMID = new Int32Array(495 * 18);
  const sliceSets = [];
  for (let c = 0; c < 495; c++) sliceSets.push(slicePos(c));
  for (let c = 0; c < 495; c++) {
    const sp = sliceSets[c];
    const P = []; for (let i = 0; i < 12; i++) if (!sp.includes(i)) P.push(i);
    for (let m = 0; m < 18; m++) {
      const MP = BM18[m].ep;
      const nsp = sliceSets[CM[c * 18 + m]];
      const NP = []; for (let i = 0; i < 12; i++) if (!nsp.includes(i)) NP.push(i);
      const src = NP.map(pos => P.indexOf(MP[pos]));
      const key = src.join(',');
      let id = permIds.get(key);
      if (id === undefined) { id = permList.length; permIds.set(key, id); permList.push(src); }
      PMID[c * 18 + m] = id;
    }
  }
  PMAP = new Int32Array(permList.length * 40320);
  for (let id = 0; id < permList.length; id++) {
    const src = permList[id];
    for (let u = 0; u < 40320; u++) {
      const base = u * 8;
      let r = 0, avail = 255;
      for (let i = 0; i < 8; i++) { const v = seqs[base + src[i]]; r += POP[avail & ((1 << v) - 1)] * FA[7 - i]; avail &= ~(1 << v); }
      PMAP[id * 40320 + u] = r;
    }
  }
  // (the (combination, UD-order) bound table E1 was dropped: its BFS cost
  // more init time than the pruning it bought back in search nodes)
  QF = new Uint8Array(2048 * 495 * 18);
  for (let fl = 0; fl < 2048; fl++) for (let cb = 0; cb < 495; cb++) for (let m = 0; m < 18; m++)
    QF[(fl * 495 + cb) * 18 + m] = PF1[FL[fl * 18 + m] * 495 + CM[cb * 18 + m]];
  QT = new Uint8Array(2187 * 495 * 18);
  for (let tw = 0; tw < 2187; tw++) for (let cb = 0; cb < 495; cb++) for (let m = 0; m < 18; m++)
    QT[(tw * 495 + cb) * 18 + m] = PF2[TW[tw * 18 + m] * 495 + CM[cb * 18 + m]];
}
function allowed(last) {
  const out = [];
  for (let f = 0; f < 6; f++) {
    if (f === last) continue;
    if (last !== 6 && (f ^ 3) === last && f < last) continue;
    for (let p = 0; p < 3; p++) out.push(f * 3 + p);
  }
  return out;
}
const ALLOW = [0,1,2,3,4,5,6].map(allowed);
const ALLOW2 = ALLOW.map(a => a.filter(m => M2.includes(m)));
const IS2 = new Uint8Array(18); for (const m of M2) IS2[m] = 1;

const PATH = new Int8Array(128);
const ORD = new Int32Array(128 * 18), OLH = new Int32Array(128 * 18), TMP = new Int32Array(128 * 18), CNT = new Int32Array(32);
let best, bestLen, nodes, budget, aborted;
function h2v(cn, ud, sl) { const a = PC2[cn * 24 + sl], b = PU2[ud * 24 + sl]; return a > b ? a : b; }
function phase2(d, depth, cn, ud, sl, last) {
  if (++nodes > budget) { aborted = true; return false; }
  if (depth === 0) return cn === 0 && ud === 0 && sl === 0;
  if (h2v(cn, ud, sl) > depth) return false;
  const base = d * 18; let n = 0;
  for (const m of ALLOW2[last]) {
    const ch = h2v(CN[cn * 18 + m], UD[ud * 18 + m], SL[sl * 18 + m]);
    if (ch <= depth - 1) { OLH[base + n] = ch; ORD[base + n] = m; n++; }
  }
  CNT.fill(0);
  for (let i = 0; i < n; i++) CNT[OLH[base + i]]++;
  for (let i = 1; i < 32; i++) CNT[i] += CNT[i - 1];
  for (let i = n - 1; i >= 0; i--) TMP[base + --CNT[OLH[base + i]]] = ORD[base + i];
  for (let i = 0; i < n; i++) {
    const m = TMP[base + i];
    PATH[d] = m;
    if (phase2(d + 1, depth - 1, CN[cn * 18 + m], UD[ud * 18 + m], SL[sl * 18 + m], (m / 3) | 0)) return true;
    if (aborted) return false;
  }
  return false;
}
function tryPhase2(d1, cn, ud, sl) {
  const last = d1 === 0 ? 6 : (PATH[d1 - 1] / 3) | 0;
  const lb = h2v(cn, ud, sl);
  for (let d2 = lb; d1 + d2 < bestLen; d2++) {
    if (phase2(d1, d2, cn, ud, sl, last)) {
      best = Array.from(PATH.slice(0, d1 + d2)); bestLen = d1 + d2;
      return;
    }
    if (aborted) return;
  }
}
// phase-1 enumeration as an explicit stack machine (per-depth reusable
// frames), so a node budget can stop mid-level and the next chunk resumes
// exactly where it stopped
function phase1Stack(ax) {
  const FR = ax.frames;
  while (ax.height > 0) {
    const d = ax.height - 1, fr = FR[d];
    if (fr.stage === 0) {
      if (++nodes > budget) { aborted = true; return; }
      fr.stage = 1;
      const comb = (fr.fb / 24) | 0;
      const h1v = Math.max(PF1[fr.fl * 495 + comb], PF2[fr.tw * 495 + comb]);
      if (h1v > fr.depth || d + h1v >= bestLen) { ax.height--; continue; }
      if (fr.depth === 0) {
        if (h1v === 0 && (d === 0 || !IS2[PATH[d - 1]])) {
          tryPhase2(d, fr.cn, fr.ud, fr.fb % 24);
          if (aborted) { fr.stage = 0; return; }
        }
        ax.height--; continue;
      }
      fr.ai = 0;
    }
    const allow = ALLOW[fr.last];
    let pushed = false;
    while (fr.ai < allow.length) {
      const m = allow[fr.ai++];
      const comb = (fr.fb / 24) | 0;
      const ch = Math.max(QF[(fr.fl * 495 + comb) * 18 + m], QT[(fr.tw * 495 + comb) * 18 + m]);
      if (ch > fr.depth - 1 || d + 1 + ch >= bestLen) continue;
      const nf = FR[ax.height];
      PATH[d] = m;
      nf.depth = fr.depth - 1; nf.fl = FL[fr.fl * 18 + m]; nf.tw = TW[fr.tw * 18 + m]; nf.fb = FB[fr.fb * 18 + m]; nf.cn = CN[fr.cn * 18 + m]; nf.ud = PMAP[PMID[comb * 18 + m] * 40320 + fr.ud]; nf.last = (m / 3) | 0; nf.stage = 0;
      ax.height++;
      pushed = true;
      break;
    }
    if (!pushed) ax.height--;
  }
}
function solveAxis(bud, ax) {
  budget = bud; nodes = 0; aborted = false;
  const fl = getFlip(), tw = getTwist(), fb = getSlice(), cn = getCorner();
  const comb = (fb / 24) | 0;
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) seq.push(ep[i]);
  const ud = rankPerm(seq, 8);
  const start = Math.max(PF1[fl * 495 + comb], PF2[tw * 495 + comb]);
  if (ax.nextD1 < start) ax.nextD1 = start;
  while (ax.nextD1 < bestLen) {
    if (ax.height === 0) {
      const fr = ax.frames[0];
      fr.depth = ax.nextD1; fr.fl = fl; fr.tw = tw; fr.fb = fb; fr.cn = cn; fr.ud = ud; fr.last = 6; fr.stage = 0;
      ax.height = 1;
    }
    phase1Stack(ax);
    if (aborted) break;
    ax.nextD1++;
  }
  return nodes;
}
const ROTX = rotPerm(0, 1), ROTZ = rotPerm(2, 1);
function faceMap(P) {
  const s = applyPermStr(SOLVED, P);
  const map = [];
  for (let f = 0; f < 6; f++) map.push(F.indexOf(s[f * 9 + 4]));
  return map;
}
function rotatedAxis(str, P) {
  // rotate the whole cube, then relabel colors so centers read URFDLB again;
  // without the relabeling the parsed state has mismatched parity
  const s = applyPermStr(str, P);
  const map = faceMap(P);
  const relabel = {};
  for (let f = 0; f < 6; f++) relabel[s[f * 9 + 4]] = F[f];
  return { s: s.split('').map(ch => relabel[ch]).join(''), map, len: 99, sol: null, done: false, nextD1: 0, height: 0, frames: Array.from({ length: 24 }, () => ({})), kids: Array.from({ length: 24 }, () => new Int32Array(108)) };
}
function makeAxes(str) {
  return [
    { s: str, map: [0,1,2,3,4,5], len: 99, sol: null, done: false, nextD1: 0, height: 0, frames: Array.from({ length: 24 }, () => ({})), kids: Array.from({ length: 24 }, () => new Int32Array(108)) },
    rotatedAxis(str, ROTX),
    rotatedAxis(str, ROTZ),
  ];
}
function runAxis(ax, bud, capLen) {
  if (ax.done) return 0;
  if (!parse(ax.s)) { ax.done = true; return 0; }
  best = null; bestLen = Math.min(capLen, 23);
  const used = solveAxis(bud, ax);
  if (!aborted) ax.done = true;
  if (best) {
    const mapped = best.map(m => ax.map[(m / 3) | 0] * 3 + m % 3);
    if (mapped.length < ax.len) { ax.len = mapped.length; ax.sol = mapped; }
  }
  return used;
}
init();
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
const cubes = ids.map(id => ({ id, s: readFileSync(join(I, id, 'cube.txt'), 'utf8').trim(), axes: null, len: 99, sol: null, nextAx: 0 }));
for (const c of cubes) c.axes = makeAxes(c.s);
function writeOut() {
  for (const c of cubes) {
    mkdirSync(join(O, c.id), { recursive: true });
    writeFileSync(join(O, c.id, 'solution.txt'), (c.sol ? c.sol.map(m => F[(m / 3) | 0] + ['', '2', "'"][m % 3]).join(' ') : '') + '\n');
  }
}
let pool = 60000000;
// pass 1: probe every axis of every cube for an incumbent
for (const c of cubes) {
  for (const ax of c.axes) {
    pool -= runAxis(ax, 600000, 99);
    if (ax.len < c.len) { c.len = ax.len; c.sol = ax.sol; }
  }
}
writeOut();
// pass 2: deepen the best axis of the longest cubes, resuming enumeration
while (pool > 0) {
  let target = null;
  for (const c of cubes) if (c.len > 15 && c.axes.some(a => !a.done) && (!target || c.len > target.len)) target = c;
  if (!target) break;
  const ax = target.axes.filter(a => !a.done).reduce((a, b) => (b.len < a.len ? b : a));
  const chunk = Math.min(pool, 7000000);
  pool -= runAxis(ax, chunk, target.len);
  if (ax.len < target.len) { target.len = ax.len; target.sol = ax.sol; }
}
writeOut();
