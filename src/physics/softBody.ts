import * as THREE from 'three';
import { BoneChainNode } from './chainSolver';
import {
  closestPointOnSegment,
  ClosestSegmentResult,
  invert3x3ColumnMajor,
} from './math';
import { ColliderDef, PhysicsParams, RegionRule, TIER_CONFIG, TierName } from './types';

export interface SoftBodyData {
  geo: THREE.BufferGeometry;
  pos: THREE.BufferAttribute;
  nor: THREE.BufferAttribute | null;
  basePos: Float32Array;
  baseNor: Float32Array | null;
  n: number;
  m: number;
  verts: Int32Array;
  aff: Uint8Array;
  av: Int32Array;
  partOf: Int32Array;
  bi: Int32Array;
  bw: Float32Array;
  bp: Float32Array;
  dom: Int32Array;
  rg: Int8Array;
  jw: Float32Array;
  bn: Float32Array;
  edge: Uint8Array;
  pw: Float32Array;
  sn: Float32Array;
  dv: Float32Array;
  gw: Float32Array;
  gD: Float32Array;
  // Clothing followers (k=3 IDW + rigid hardware support)
  fv: Int32Array;
  fp3: Int32Array; // 3 particle indices per follower
  fw3: Float32Array; // 3 normalized IDW weights * envelope per follower
  fEnv: Float32Array; // overall follow strength
  fd: Int32Array; // dominant bone for inverse skin transform
  fClearance: Float32Array; // rest-pose normal clearance above skin
  // Triangle & seam-welded normal buffers
  tri: Uint32Array;
  weldId: Int32Array;
  weldCount: number;
  weldAccum: Float32Array;
  restN: Float32Array;
  accN: Float32Array;
  used: number[];
  nbrStart: Int32Array;
  nbr: Int32Array;
  nbrRestLen: Float32Array;
  bm: Float32Array;
  rinv: Float32Array;
  S: Float32Array;
  SPrev: Float32Array;
  q: Float32Array;
  v: Float32Array;
  d: Float32Array;
  d2: Float32Array;
  snap: boolean;
  tick: number;
  nDirty: boolean;
  active: number;
  // Mapping from bone index -> chain index for bidirectional soft-to-bone impulse transfer
  boneToChain: Int32Array;
}

const _M4 = new THREE.Matrix4();
const _IM4 = new THREE.Matrix4();
const _tmpV = new THREE.Vector3();
const _blendM = new Float32Array(9);
const _blendInv = new Float32Array(9);
const _segOut: ClosestSegmentResult = { dist: 0, t: 0, cx: 0, cy: 0, cz: 0 };

export interface PureSoftStepInput {
  m: number;
  S: Float32Array;
  SPrev: Float32Array;
  sn: Float32Array;
  q: Float32Array;
  v: Float32Array;
  d: Float32Array;
  d2: Float32Array;
  dv: Float32Array;
  amp: Float32Array;
  ksMul: Float32Array;
  kdMul: Float32Array;
  volMul: Float32Array;
  gw: Float32Array;
  gD: Float32Array;
  nbrStart: Int32Array;
  nbr: Int32Array;
  stiffness: number;
  damping: number;
  gravityAcc: number;
  smooth: number;
  volumeKeep: number;
  maxU: number;
  dragU: number;
  upm: number;
  dt: number;
  enabled: boolean;
  colliders?: { ca: Float32Array; radii: Float32Array; count: number; colScale: number };
}

/**
 * Pure, deterministic Symplectic-Euler soft-body substepper:
 * - Relative velocity damping (damps `v - vTarget`, never drags behind rigid motion)
 * - Anisotropic fascia stiffness (tangential stiffness 1.75x normal stiffness)
 * - Momentum-conserving neighbor shear coupling (applied as force, not position overwrite)
 * - Elastic volume-preserving divergence bulge (inside physics step, smoothed, collision-safe)
 * - Capsule collision with normal velocity projection + tangential friction
 */
let _colAabbMinX = new Float32Array(0);
let _colAabbMaxX = new Float32Array(0);
let _colAabbMinY = new Float32Array(0);
let _colAabbMaxY = new Float32Array(0);
let _colAabbMinZ = new Float32Array(0);
let _colAabbMaxZ = new Float32Array(0);

export function stepSoftParticlesPure(inp: PureSoftStepInput): void {
  const {
    m, S, SPrev, sn, q, v, d, d2, dv, amp, ksMul, kdMul, volMul, gw, gD,
    nbrStart, nbr, stiffness, damping, gravityAcc, smooth, volumeKeep,
    maxU, dragU, upm, dt, enabled, colliders,
  } = inp;

  if (m === 0 || dt <= 0) return;
  const invDt = 1 / dt;

  // Precompute expanded world AABBs for colliders so non-overlapping particles skip segment math completely
  const nc = colliders ? colliders.count : 0;
  if (nc > 0 && colliders) {
    if (_colAabbMinX.length < nc) {
      _colAabbMinX = new Float32Array(nc); _colAabbMaxX = new Float32Array(nc);
      _colAabbMinY = new Float32Array(nc); _colAabbMaxY = new Float32Array(nc);
      _colAabbMinZ = new Float32Array(nc); _colAabbMaxZ = new Float32Array(nc);
    }
    const ca = colliders.ca;
    const cs = colliders.colScale;
    for (let c = 0; c < nc; c++) {
      const o = c * 6;
      const rPad = colliders.radii[c] * cs + 1e-4;
      _colAabbMinX[c] = Math.min(ca[o], ca[o + 3]) - rPad;
      _colAabbMaxX[c] = Math.max(ca[o], ca[o + 3]) + rPad;
      _colAabbMinY[c] = Math.min(ca[o + 1], ca[o + 4]) - rPad;
      _colAabbMaxY[c] = Math.max(ca[o + 1], ca[o + 4]) + rPad;
      _colAabbMinZ[c] = Math.min(ca[o + 2], ca[o + 5]) - rPad;
      _colAabbMaxZ[c] = Math.max(ca[o + 2], ca[o + 5]) + rPad;
    }
  }

  // 1. Update displacement d = q - S and compute neighbor shear coupling + divergence
  for (let i = 0; i < m; i++) {
    const k = i * 3;
    d[k] = q[k] - S[k];
    d[k + 1] = q[k + 1] - S[k + 1];
    d[k + 2] = q[k + 2] - S[k + 2];
  }

  // Compute smoothed neighbor target offsets `d2` and volume-preserving normal bulge `dv`
  const vk = enabled ? volumeKeep * upm * 0.016 : 0;
  const mv = maxU * 0.3;
  for (let i = 0; i < m; i++) {
    const k = i * 3;
    const a = nbrStart[i];
    const b = nbrStart[i + 1];
    const cnt = b - a;
    if (cnt === 0) {
      d2[k] = d[k];
      d2[k + 1] = d[k + 1];
      d2[k + 2] = d[k + 2];
      dv[k] = dv[k + 1] = dv[k + 2] = 0;
      continue;
    }

    let ax = 0, ay = 0, az = 0;
    let div = 0;
    const minEdgeSq = (0.008 * upm) * (0.008 * upm);
    for (let t = a; t < b; t++) {
      const j = nbr[t] * 3;
      ax += d[j];
      ay += d[j + 1];
      az += d[j + 2];
      if (vk > 0) {
        const ex = S[j] - S[k];
        const ey = S[j + 1] - S[k + 1];
        const ez = S[j + 2] - S[k + 2];
        // Regularized denominator prevents single-vertex spikes on short seam edges
        const l2 = ex * ex + ey * ey + ez * ez + minEdgeSq;
        div += ((d[j] - d[k]) * ex + (d[j + 1] - d[k + 1]) * ey + (d[j + 2] - d[k + 2]) * ez) / l2;
      }
    }
    d2[k] = ax / cnt;
    d2[k + 1] = ay / cnt;
    d2[k + 2] = az / cnt;

    if (vk > 0) {
      const mag = Math.max(-mv, Math.min(mv, (-div / cnt) * vk * volMul[i]));
      dv[k] = sn[k] * mag;
      dv[k + 1] = sn[k + 1] * mag;
      dv[k + 2] = sn[k + 2] * mag;
    } else {
      dv[k] = dv[k + 1] = dv[k + 2] = 0;
    }
  }

  // Smooth dv once over neighbors so volume bulge has zero spiky artifacts
  if (vk > 0) {
    for (let i = 0; i < m; i++) {
      const k = i * 3;
      const a = nbrStart[i];
      const b = nbrStart[i + 1];
      const cnt = b - a;
      if (cnt === 0) continue;
      let bx = 0, by = 0, bz = 0;
      for (let t = a; t < b; t++) {
        const j = nbr[t] * 3;
        bx += dv[j];
        by += dv[j + 1];
        bz += dv[j + 2];
      }
      // Temporarily reuse d as scratch for smoothed bulge? No, keep d intact; blend 50% in place via tiny nudge
      dv[k] = dv[k] * 0.55 + (bx / cnt) * 0.45;
      dv[k + 1] = dv[k + 1] * 0.55 + (by / cnt) * 0.45;
      dv[k + 2] = dv[k + 2] * 0.55 + (bz / cnt) * 0.45;
    }
  }

  // 2. Symplectic Euler integration with anisotropic fascia spring + relative damping
  for (let i = 0; i < m; i++) {
    const k = i * 3;
    const aVal = amp[i];
    const grab = gw[i] > 0;
    if (!enabled || (aVal < 0.01 && !grab)) {
      q[k] = S[k]; q[k + 1] = S[k + 1]; q[k + 2] = S[k + 2];
      v[k] = v[k + 1] = v[k + 2] = 0;
      d[k] = d[k + 1] = d[k + 2] = 0;
      continue;
    }

    const effAmp = Math.min(3, aVal);
    // Target velocity of skinned point S
    const vSx = (S[k] - SPrev[k]) * invDt;
    const vSy = (S[k + 1] - SPrev[k + 1]) * invDt;
    const vSz = (S[k + 2] - SPrev[k + 2]) * invDt;

    // Natural frequency squared & relative damping
    const omega2 = (stiffness * ksMul[i] * 26) / Math.max(0.2, effAmp);
    const dampCoeff = damping * kdMul[i] * 4.2;

    // Target position at start of substep (t_n) includes elastic volume bulge dv
    // Using SPrev eliminates the 1-substep phase lag during steady character motion
    const tx = SPrev[k] + dv[k];
    const ty = SPrev[k + 1] + dv[k + 1];
    const tz = SPrev[k + 2] + dv[k + 2];

    const ex = q[k] - tx;
    const ey = q[k + 1] - ty;
    const ez = q[k + 2] - tz;

    // Decompose offset into surface-normal vs tangential fascia directions
    const nx = sn[k], ny = sn[k + 1], nz = sn[k + 2];
    const eDotN = ex * nx + ey * ny + ez * nz;
    const enx = nx * eDotN, eny = ny * eDotN, enz = nz * eDotN;
    const etx = ex - enx, ety = ey - eny, etz = ez - enz;

    // Tangential skin fascia is 1.75x stiffer than normal squash/bounce
    const tanScale = 1.75;
    let ax = -omega2 * (enx + etx * tanScale);
    let ay = -omega2 * (eny + ety * tanScale) - gravityAcc * effAmp;
    let az = -omega2 * (enz + etz * tanScale);

    // Neighbor coherence shear force (momentum-conserving!)
    if (smooth > 0) {
      const shearK = omega2 * smooth * 2.2;
      ax += shearK * (d2[k] - d[k]);
      ay += shearK * (d2[k + 1] - d[k + 1]);
      az += shearK * (d2[k + 2] - d[k + 2]);
    }

    // Relative velocity damping
    ax -= dampCoeff * (v[k] - vSx);
    ay -= dampCoeff * (v[k + 1] - vSy);
    az -= dampCoeff * (v[k + 2] - vSz);

    // Grab spring pull
    if (grab) {
      const gTargetX = S[k] + gD[0] * gw[i];
      const gTargetY = S[k + 1] + gD[1] * gw[i];
      const gTargetZ = S[k + 2] + gD[2] * gw[i];
      const grabK = omega2 * 6.0 + 350;
      ax += grabK * (gTargetX - q[k]) - 22 * (v[k] - vSx);
      ay += grabK * (gTargetY - q[k + 1]) - 22 * (v[k + 1] - vSy);
      az += grabK * (gTargetZ - q[k + 2]) - 22 * (v[k + 2] - vSz);
    }

    v[k] += ax * dt;
    v[k + 1] += ay * dt;
    v[k + 2] += az * dt;

    q[k] += v[k] * dt;
    q[k + 1] += v[k + 1] * dt;
    q[k + 2] += v[k + 2] * dt;

    // Clamp max displacement relative to S
    let dx = q[k] - S[k];
    let dy = q[k + 1] - S[k + 1];
    let dz = q[k + 2] - S[k + 2];
    const lim = grab ? dragU : maxU;
    const len = Math.hypot(dx, dy, dz);
    if (len > lim && len > 1e-8) {
      const f = lim / len;
      dx *= f; dy *= f; dz *= f;
      q[k] = S[k] + dx;
      q[k + 1] = S[k + 1] + dy;
      q[k + 2] = S[k + 2] + dz;
      // Project outward radial velocity when hitting max range
      const rnx = dx / lim, rny = dy / lim, rnz = dz / lim;
      const vRad = (v[k] - vSx) * rnx + (v[k + 1] - vSy) * rny + (v[k + 2] - vSz) * rnz;
      if (vRad > 0) {
        v[k] -= vRad * rnx;
        v[k + 1] -= vRad * rny;
        v[k + 2] -= vRad * rnz;
      }
    }

    // Capsule collision with AABB early-out + lazy rest-clearance floor
    if (nc > 0 && colliders) {
      const qx = q[k], qy = q[k + 1], qz = q[k + 2];
      for (let c = 0; c < nc; c++) {
        if (
          qx < _colAabbMinX[c] || qx > _colAabbMaxX[c] ||
          qy < _colAabbMinY[c] || qy > _colAabbMaxY[c] ||
          qz < _colAabbMinZ[c] || qz > _colAabbMaxZ[c]
        ) {
          continue;
        }
        const o = c * 6;
        const rawR = colliders.radii[c] * colliders.colScale;
        closestPointOnSegment(
          colliders.ca[o], colliders.ca[o + 1], colliders.ca[o + 2],
          colliders.ca[o + 3], colliders.ca[o + 4], colliders.ca[o + 5],
          qx, qy, qz,
          _segOut
        );
        if (_segOut.dist >= rawR) continue;

        const cx = _segOut.cx, cy = _segOut.cy, cz = _segOut.cz;
        const qDist = _segOut.dist;
        // Only check rest-pose distance for particles actually inside rawR
        closestPointOnSegment(
          colliders.ca[o], colliders.ca[o + 1], colliders.ca[o + 2],
          colliders.ca[o + 3], colliders.ca[o + 4], colliders.ca[o + 5],
          S[k], S[k + 1], S[k + 2],
          _segOut
        );
        const rEff = _segOut.dist < rawR ? _segOut.dist * 0.96 : rawR;
        if (qDist < rEff && qDist > 1e-6) {
          const cnx = (qx - cx) / qDist;
          const cny = (qy - cy) / qDist;
          const cnz = (qz - cz) / qDist;
          q[k] = cx + cnx * rEff;
          q[k + 1] = cy + cny * rEff;
          q[k + 2] = cz + cnz * rEff;

          // Cancel inward normal velocity & damp tangential slip slightly
          const vn = (v[k] - vSx) * cnx + (v[k + 1] - vSy) * cny + (v[k + 2] - vSz) * cnz;
          if (vn < 0) {
            v[k] -= vn * cnx;
            v[k + 1] -= vn * cny;
            v[k + 2] -= vn * cnz;
          }
          // Light surface sliding friction
          v[k] = vSx + (v[k] - vSx) * 0.92;
          v[k + 1] = vSy + (v[k + 1] - vSy) * 0.92;
          v[k + 2] = vSz + (v[k + 2] - vSz) * 0.92;
        }
      }
    }

    d[k] = q[k] - S[k];
    d[k + 1] = q[k + 1] - S[k + 1];
    d[k + 2] = q[k + 2] - S[k + 2];
  }
}

export function buildSoftBodyData(
  mesh: THREE.SkinnedMesh,
  regions: RegionRule[],
  boneReg: number[],
  chains: BoneChainNode[],
  P: PhysicsParams,
  tier: TierName,
  upm: number,
  skinMatPattern: string,
  followExcludePattern: string,
  followEnabled: boolean,
  log: (msg: string) => void
): SoftBodyData | null {
  const geo = mesh.geometry;
  const pos = geo.getAttribute('position') as THREE.BufferAttribute | undefined;
  const si = geo.getAttribute('skinIndex') as THREE.BufferAttribute | undefined;
  const sw = geo.getAttribute('skinWeight') as THREE.BufferAttribute | undefined;
  const nor = (geo.getAttribute('normal') as THREE.BufferAttribute | undefined) ?? null;
  if (!pos || !si || !sw) {
    log('Jelly layer unavailable: mesh has no skin attributes.');
    return null;
  }

  const bones = mesh.skeleton.bones;
  const nb = bones.length;
  const softRegions = regions.map((r) => !!r.soft);
  if (!boneReg.some((r) => r >= 0 && softRegions[r])) {
    log('Jelly: no bones in a region with the Jelly toggle on.');
    return null;
  }

  const n = pos.count;
  const basePos = new Float32Array(pos.array as ArrayLike<number>);
  const baseNor = nor ? new Float32Array(nor.array as ArrayLike<number>) : null;
  const idx = geo.getIndex();

  const mats = ([] as THREE.Material[]).concat(mesh.material as THREE.Material | THREE.Material[]);
  const matOf = new Int16Array(n).fill(-1);
  if (idx) {
    for (const g of geo.groups) {
      const end = g.start + g.count;
      for (let t = g.start; t < end; t++) {
        matOf[idx.getX(t)] = g.materialIndex ?? 0;
      }
    }
  } else {
    matOf.fill(0);
  }

  let skinRx: RegExp | null = null;
  let exRx: RegExp | null = null;
  try {
    skinRx = new RegExp(skinMatPattern, 'i');
    exRx = new RegExp(followExcludePattern, 'i');
  } catch {
    log('Bad material regex');
  }

  const matName = (m: THREE.Material | undefined) => (m?.name ?? '');
  const matVisible = (m: THREE.Material | undefined) => !m || (m.visible !== false && m.opacity > 0.01);

  const anySkin = !!skinRx && mats.some((m) => m && matVisible(m) && skinRx!.test(matName(m)));
  const skinM = mats.map((m) => matVisible(m) && (!anySkin || (!!skinRx && skinRx.test(matName(m)))));
  const exM = mats.map((m) => !matVisible(m) || (!!exRx && exRx.test(matName(m))));
  const rigidMatM = mats.map((m) => /metal|ring|buckle|clasp/i.test(matName(m)));

  const comp = (a: THREE.BufferAttribute, v: number, j: number) =>
    j === 0 ? a.getX(v) : j === 1 ? a.getY(v) : j === 2 ? a.getZ(v) : a.getW(v);

  // Pass 1: dominant bone & active bones (skipping unreferenced vertices!)
  const dom0 = new Int16Array(n);
  const hasW = new Uint8Array(nb);
  for (let v = 0; v < n; v++) {
    if (matOf[v] < 0) continue;
    let bw0 = -1;
    let bb = 0;
    for (let j = 0; j < 4; j++) {
      const w = comp(sw, v, j);
      const b = comp(si, v, j);
      if (w > 0) {
        hasW[b] = 1;
        if (w > bw0) {
          bw0 = w;
          bb = b;
        }
      }
    }
    dom0[v] = bb;
  }

  // Procedural auto-coverage seeds (e.g. Butt glutes)
  const seeds: THREE.Vector3[][] = regions.map(() => []);
  const M = new THREE.Matrix4();
  regions.forEach((r, ri) => {
    if (!softRegions[ri] || !(r.rad > 0)) return;
    bones.forEach((_, j) => {
      if (boneReg[j] === ri && hasW[j]) {
        M.copy(mesh.skeleton.boneInverses[j]).invert();
        seeds[ri].push(new THREE.Vector3().setFromMatrixPosition(M));
      }
    });
  });

  const NOPROC = /足|ひざ|膝|腕|肩|手|指|頭|首|目|hair|head|vagina|vulva|kokan|foot|leg|arm|ana$/i;
  const noProc = bones.map((b) => NOPROC.test(b.name));

  // Compute anatomical chain-depth attenuation per soft bone:
  // Multi-link root anchors (e.g., boobs 1 near collarbone) blend smoothly into the ribcage (0.28),
  // intermediate links (boobs 2) use 0.75, and terminal/leaf bones (boobs 3, glutes) keep 1.0.
  const boneSoftScale = new Float32Array(nb).fill(1);
  for (let bIdx = 0; bIdx < nb; bIdx++) {
    const ri = boneReg[bIdx];
    if (ri < 0 || !softRegions[ri]) continue;
    const bone = bones[bIdx];
    const hasRegChild = bone.children.some(
      (ch) => (ch as THREE.Bone).isBone && boneReg[bones.indexOf(ch as THREE.Bone)] === ri
    );
    if (!hasRegChild) {
      boneSoftScale[bIdx] = 1.0;
      continue;
    }
    let depth = 0;
    let p = bone.parent;
    while (p && (p as THREE.Bone).isBone) {
      const pIdx = bones.indexOf(p as THREE.Bone);
      if (pIdx >= 0 && boneReg[pIdx] === ri) depth++;
      p = p.parent;
    }
    boneSoftScale[bIdx] = depth === 0 ? 0.28 : depth === 1 ? 0.78 : 1.0;
  }

  // Pass 2: effective jelly weight + region per referenced skin vertex
  const vJ = new Float32Array(n);
  const vR = new Int8Array(n).fill(-1);
  const rw = new Float32Array(regions.length);
  const covered: number[] = [];

  for (let v = 0; v < n; v++) {
    const mi = matOf[v];
    if (mi < 0 || !skinM[mi]) continue;
    rw.fill(0);
    for (let j = 0; j < 4; j++) {
      const w = comp(sw, v, j);
      const bIdx = comp(si, v, j);
      const r = boneReg[bIdx];
      if (w > 0 && r >= 0 && softRegions[r]) {
        rw[r] += w * boneSoftScale[bIdx];
      }
    }
    if (!noProc[dom0[v]]) {
      for (let ri = 0; ri < regions.length; ri++) {
        const sd = seeds[ri];
        if (!sd.length) continue;
        const R = (regions[ri].rad / 100) * upm;
        let dm = 1e9;
        for (const p of sd) {
          const dx = basePos[v * 3] - p.x;
          const dy = basePos[v * 3 + 1] - p.y;
          const dz = basePos[v * 3 + 2] - p.z;
          dm = Math.min(dm, dx * dx + dy * dy + dz * dz);
        }
        const f = 1 - Math.sqrt(dm) / R;
        if (f > 0 && f * f > rw[ri]) rw[ri] = f * f;
      }
    }
    let br = -1;
    let bv = 0.02;
    for (let ri = 0; ri < regions.length; ri++) {
      if (rw[ri] >= bv) {
        bv = rw[ri];
        br = ri;
      }
    }
    if (br >= 0) {
      vJ[v] = Math.min(1, bv);
      vR[v] = br;
      covered.push(v);
    }
  }

  // Merge vertices into particles by rest position (under tier particle cap)
  const partOf = new Int32Array(n).fill(-1);
  let rep: number[] = [];
  const cap = TIER_CONFIG[tier].cap;
  for (let cell = 1e-4, it = 0; it < 24; it++, cell *= 1.45) {
    const key = new Map<string, number>();
    partOf.fill(-1);
    rep = [];
    for (const v of covered) {
      const k = `${Math.round(basePos[v * 3] / cell)},${Math.round(basePos[v * 3 + 1] / cell)},${Math.round(basePos[v * 3 + 2] / cell)}`;
      let pi = key.get(k);
      if (pi === undefined) {
        pi = rep.length;
        key.set(k, pi);
        rep.push(v);
      }
      partOf[v] = pi;
    }
    if (rep.length <= cap) break;
  }

  const m = rep.length;
  if (!m) {
    log('Jelly: no skin vertices are weighted to jelly bones.');
    return null;
  }

  const bi = new Int32Array(m * 4);
  const bw = new Float32Array(m * 4);
  const bp = new Float32Array(m * 3);
  const dom = new Int32Array(m);
  const rg = new Int8Array(m);
  const jw = new Float32Array(m);
  const bn = new Float32Array(m * 3);
  const used = new Set<number>();

  for (let i = 0; i < m; i++) {
    const v = rep[i];
    let tot = 0;
    let best = -1;
    let bestW = -1;
    for (let j = 0; j < 4; j++) tot += comp(sw, v, j);
    tot = tot || 1;
    for (let j = 0; j < 4; j++) {
      const b = comp(si, v, j);
      const w = comp(sw, v, j) / tot;
      bi[i * 4 + j] = b;
      bw[i * 4 + j] = w;
      if (w > 0) {
        used.add(b);
        if (w > bestW) {
          bestW = w;
          best = b;
        }
      }
    }
    dom[i] = best;
    rg[i] = vR[v];
    jw[i] = vJ[v];
    if (baseNor) {
      bn[i * 3] = baseNor[v * 3];
      bn[i * 3 + 1] = baseNor[v * 3 + 1];
      bn[i * 3 + 2] = baseNor[v * 3 + 2];
    }
    _tmpV.set(basePos[v * 3], basePos[v * 3 + 1], basePos[v * 3 + 2]).applyMatrix4(mesh.bindMatrix);
    bp[i * 3] = _tmpV.x;
    bp[i * 3 + 1] = _tmpV.y;
    bp[i * 3 + 2] = _tmpV.z;
  }

  // Clothing followers: k=3 Inverse-Distance-Weighted (IDW) interpolation + rigid hardware grouping
  const fv: number[] = [];
  const fp3List: number[] = [];
  const fw3List: number[] = [];
  const fEnvList: number[] = [];
  const fdm: number[] = [];
  const fClearList: number[] = [];

  if (followEnabled && P.follow > 0) {
    const Rf = (P.follow / 100) * upm;
    const cell = Rf;
    const lo = [1e9, 1e9, 1e9];
    const hi = [-1e9, -1e9, -1e9];
    const grid = new Map<number, number[]>();

    for (let i = 0; i < m; i++) {
      const r = rep[i];
      let k = 0;
      for (let a = 0; a < 3; a++) {
        const x = basePos[r * 3 + a];
        lo[a] = Math.min(lo[a], x);
        hi[a] = Math.max(hi[a], x);
        k = k * 1024 + Math.floor(x / cell) + 512;
      }
      let g = grid.get(k);
      if (!g) grid.set(k, (g = []));
      g.push(i);
    }

    // Group rigid hardware (metal rings) into connected mesh clusters so rings don't stretch like rubber
    const rigidRepPos = new Map<number, [number, number, number]>();
    if (idx) {
      const rigidVerts: number[] = [];
      const vertToAdj = new Map<number, number[]>();
      for (let t = 0; t < idx.count; t += 3) {
        const t0 = idx.getX(t), t1 = idx.getX(t + 1), t2 = idx.getX(t + 2);
        if (matOf[t0] >= 0 && rigidMatM[matOf[t0]]) {
          rigidVerts.push(t0, t1, t2);
          const addE = (a: number, b: number) => {
            let l = vertToAdj.get(a);
            if (!l) vertToAdj.set(a, (l = []));
            l.push(b);
          };
          addE(t0, t1); addE(t1, t2); addE(t2, t0);
        }
      }
      const seen = new Set<number>();
      for (const rv of rigidVerts) {
        if (seen.has(rv)) continue;
        const compVerts: number[] = [rv];
        seen.add(rv);
        for (let h = 0; h < compVerts.length; h++) {
          for (const nbv of vertToAdj.get(compVerts[h]) ?? []) {
            if (!seen.has(nbv)) {
              seen.add(nbv);
              compVerts.push(nbv);
            }
          }
        }
        let cx = 0, cy = 0, cz = 0;
        for (const cv of compVerts) {
          cx += basePos[cv * 3];
          cy += basePos[cv * 3 + 1];
          cz += basePos[cv * 3 + 2];
        }
        cx /= compVerts.length;
        cy /= compVerts.length;
        cz /= compVerts.length;
        for (const cv of compVerts) rigidRepPos.set(cv, [cx, cy, cz]);
      }
    }

    const Rf2 = Rf * Rf;
    const eps = (0.002 * upm) ** 2;

    for (let v = 0; v < n; v++) {
      const mi = matOf[v];
      if (mi < 0 || partOf[v] >= 0 || skinM[mi] || exM[mi]) continue;

      const rigidAnchor = rigidRepPos.get(v);
      const x = rigidAnchor ? rigidAnchor[0] : basePos[v * 3];
      const y = rigidAnchor ? rigidAnchor[1] : basePos[v * 3 + 1];
      const z = rigidAnchor ? rigidAnchor[2] : basePos[v * 3 + 2];

      if (x < lo[0] - Rf || x > hi[0] + Rf || y < lo[1] - Rf || y > hi[1] + Rf || z < lo[2] - Rf || z > hi[2] + Rf) {
        continue;
      }

      const cx = Math.floor(x / cell);
      const cy = Math.floor(y / cell);
      const cz = Math.floor(z / cell);

      // Find top 3 nearest skin particles
      let i0 = -1, d0 = Rf2;
      let i1 = -1, d1 = Rf2;
      let i2 = -1, d2 = Rf2;

      for (let a = -1; a <= 1; a++) {
        for (let b = -1; b <= 1; b++) {
          for (let c = -1; c <= 1; c++) {
            const g = grid.get(((cx + a + 512) * 1024 + cy + b + 512) * 1024 + cz + c + 512);
            if (!g) continue;
            for (const pi of g) {
              const r = rep[pi];
              const ex = basePos[r * 3] - x;
              const ey = basePos[r * 3 + 1] - y;
              const ez = basePos[r * 3 + 2] - z;
              const d2_ = ex * ex + ey * ey + ez * ez;
              if (d2_ < d0) {
                d2 = d1; i2 = i1;
                d1 = d0; i1 = i0;
                d0 = d2_; i0 = pi;
              } else if (d2_ < d1) {
                d2 = d1; i2 = i1;
                d1 = d2_; i1 = pi;
              } else if (d2_ < d2) {
                d2 = d2_; i2 = pi;
              }
            }
          }
        }
      }

      if (i0 >= 0) {
        const w0 = 1 / (d0 + eps);
        const w1 = i1 >= 0 ? 1 / (d1 + eps) : 0;
        const w2 = i2 >= 0 ? 1 / (d2 + eps) : 0;
        const wSum = w0 + w1 + w2;

        // Smooth C1 Hermite envelope: keeps near-contact bra/bikini firmly coupled (~1.0),
        // tapering smoothly to 0 only near the outer follow radius boundary
        const tNorm = Math.min(1, Math.sqrt(d0) / Rf);
        const env = 1 - tNorm * tNorm * (3 - 2 * tNorm);

        // Rest-pose normal clearance above closest skin particle
        const r0 = rep[i0];
        const clx = x - basePos[r0 * 3];
        const cly = y - basePos[r0 * 3 + 1];
        const clz = z - basePos[r0 * 3 + 2];
        const clear = baseNor
          ? clx * baseNor[r0 * 3] + cly * baseNor[r0 * 3 + 1] + clz * baseNor[r0 * 3 + 2]
          : 0;

        fv.push(v);
        fp3List.push(i0, i1 >= 0 ? i1 : i0, i2 >= 0 ? i2 : i0);
        fw3List.push((w0 / wSum) * env, (w1 / wSum) * env, (w2 / wSum) * env);
        fEnvList.push(env);
        fdm.push(dom0[v]);
        fClearList.push(Math.max(0, clear));
        used.add(dom0[v]);
      }
    }
  }

  const aff = new Uint8Array(n);
  const verts: number[] = [];
  const av: number[] = [];
  for (let v = 0; v < n; v++) {
    if (partOf[v] >= 0) {
      aff[v] = 1;
      verts.push(v);
    }
  }
  for (const v of fv) aff[v] = 1;
  for (let v = 0; v < n; v++) if (aff[v]) av.push(v);

  // Seam-weld map for ALL affected vertices so UV seam splits shade identically
  const weldMap = new Map<string, number>();
  const weldId = new Int32Array(n).fill(-1);
  let weldCount = 0;
  for (const v of av) {
    const k = `${Math.round(basePos[v * 3] * 1e4)},${Math.round(basePos[v * 3 + 1] * 1e4)},${Math.round(basePos[v * 3 + 2] * 1e4)}`;
    let wid = weldMap.get(k);
    if (wid === undefined) {
      wid = weldCount++;
      weldMap.set(k, wid);
    }
    weldId[v] = wid;
  }

  // Particle adjacency from triangle edges
  const es = new Set<number>();
  const edge = new Uint8Array(m);
  const tri: number[] = [];
  if (idx) {
    for (let t = 0; t < idx.count; t += 3) {
      const t0 = idx.getX(t), t1 = idx.getX(t + 1), t2 = idx.getX(t + 2);
      const a = partOf[t0], b = partOf[t1], c = partOf[t2];
      if (aff[t0] || aff[t1] || aff[t2]) tri.push(t0, t1, t2);
      const add = (x: number, y: number) => {
        if (x >= 0 && y >= 0 && x !== y) es.add(x < y ? x * m + y : y * m + x);
        else if ((x >= 0) !== (y >= 0)) edge[x >= 0 ? x : y] = 1;
      };
      add(a, b);
      add(b, c);
      add(c, a);
    }
  }

  const deg = new Int32Array(m + 1);
  const pairs = [...es];
  for (const e of pairs) {
    deg[Math.floor(e / m)]++;
    deg[e % m]++;
  }
  const start = new Int32Array(m + 1);
  for (let i = 0; i < m; i++) start[i + 1] = start[i] + deg[i];
  const fill = start.slice(0, m);
  const nbr = new Int32Array(start[m]);
  for (const e of pairs) {
    const a = Math.floor(e / m);
    const b = e % m;
    nbr[fill[a]++] = b;
    nbr[fill[b]++] = a;
  }
  const nbrRestLen = new Float32Array(start[m]);
  for (let i = 0; i < m; i++) {
    for (let t = start[i]; t < start[i + 1]; t++) {
      const j = nbr[t];
      nbrRestLen[t] = Math.hypot(bp[j * 3] - bp[i * 3], bp[j * 3 + 1] - bp[i * 3 + 1], bp[j * 3 + 2] - bp[i * 3 + 2]);
    }
  }

  // Build bone -> chain index map for bidirectional poke/grab coupling
  const boneToChain = new Int32Array(nb).fill(-1);
  chains.forEach((c, ci) => {
    boneToChain[c.i] = ci;
  });

  const softData: SoftBodyData = {
    geo,
    pos,
    nor,
    basePos,
    baseNor,
    n,
    m,
    verts: Int32Array.from(verts),
    aff,
    av: Int32Array.from(av),
    partOf,
    bi,
    bw,
    bp,
    dom,
    rg,
    jw,
    bn,
    edge,
    pw: new Float32Array(m).fill(1),
    sn: new Float32Array(m * 3),
    dv: new Float32Array(m * 3),
    gw: new Float32Array(m),
    gD: new Float32Array(3),
    fv: Int32Array.from(fv),
    fp3: Int32Array.from(fp3List),
    fw3: Float32Array.from(fw3List),
    fEnv: Float32Array.from(fEnvList),
    fd: Int32Array.from(fdm),
    fClearance: Float32Array.from(fClearList),
    tri: Uint32Array.from(tri),
    weldId,
    weldCount,
    weldAccum: new Float32Array(weldCount * 3),
    restN: new Float32Array(n * 3),
    accN: new Float32Array(n * 3),
    used: [...used],
    nbrStart: start,
    nbr,
    nbrRestLen,
    bm: new Float32Array(nb * 16),
    rinv: new Float32Array(nb * 9),
    S: new Float32Array(m * 3),
    SPrev: new Float32Array(m * 3),
    q: new Float32Array(m * 3),
    v: new Float32Array(m * 3),
    d: new Float32Array(m * 3),
    d2: new Float32Array(m * 3),
    snap: true,
    tick: 0,
    nDirty: false,
    active: m,
    boneToChain,
  };

  calcNormalsSeamWelded(softData, softData.restN, basePos);
  log(
    `Jelly layer: ${m.toLocaleString()} particles · ${verts.length.toLocaleString()} skin verts · ${fv.length.toLocaleString()} clothing followers · ${pairs.length.toLocaleString()} links`
  );
  log(
    'Jelly by region: ' +
      regions
        .map((r, ri) => (softRegions[ri] ? `${r.n} ${rg.filter((x) => x === ri).length}` : null))
        .filter(Boolean)
        .join(' | ')
  );

  return softData;
}

export function restoreSoftBody(s: SoftBodyData | null): void {
  if (!s) return;
  (s.pos.array as Float32Array).set(s.basePos);
  s.pos.needsUpdate = true;
  if (s.nor && s.baseNor) {
    (s.nor.array as Float32Array).set(s.baseNor);
    s.nor.needsUpdate = true;
  }
}

/**
 * Compute area-weighted vertex normals accumulated per welded rest position (`weldId`)
 * so UV/material seams shade seamlessly with zero split creases.
 */
export function calcNormalsSeamWelded(
  s: SoftBodyData,
  out: Float32Array,
  arr: ArrayLike<number>
): void {
  const { tri, av, aff, weldId, weldCount, weldAccum } = s;
  weldAccum.fill(0, 0, weldCount * 3);

  for (let t = 0; t < tri.length; t += 3) {
    const a = tri[t], b = tri[t + 1], c = tri[t + 2];
    const ia = a * 3, ib = b * 3, ic = c * 3;
    const ux = arr[ib] - arr[ia], uy = arr[ib + 1] - arr[ia + 1], uz = arr[ib + 2] - arr[ia + 2];
    const vx = arr[ic] - arr[ia], vy = arr[ic + 1] - arr[ia + 1], vz = arr[ic + 2] - arr[ia + 2];
    const x = uy * vz - uz * vy;
    const y = uz * vx - ux * vz;
    const z = ux * vy - uy * vx;

    if (aff[a]) {
      const wa = weldId[a] * 3;
      weldAccum[wa] += x; weldAccum[wa + 1] += y; weldAccum[wa + 2] += z;
    }
    if (aff[b]) {
      const wb = weldId[b] * 3;
      weldAccum[wb] += x; weldAccum[wb + 1] += y; weldAccum[wb + 2] += z;
    }
    if (aff[c]) {
      const wc = weldId[c] * 3;
      weldAccum[wc] += x; weldAccum[wc + 1] += y; weldAccum[wc + 2] += z;
    }
  }

  for (let t = 0; t < av.length; t++) {
    const v = av[t];
    const w = weldId[v] * 3;
    const x = weldAccum[w], y = weldAccum[w + 1], z = weldAccum[w + 2];
    const l = Math.hypot(x, y, z) || 1;
    const k = v * 3;
    out[k] = x / l;
    out[k + 1] = y / l;
    out[k + 2] = z / l;
  }
}

// Reusable scratch buffers for updateSoftBody
let _ampBuf = new Float32Array(0);
let _ksBuf = new Float32Array(0);
let _kdBuf = new Float32Array(0);
let _volBuf = new Float32Array(0);
let _colRadii = new Float32Array(0);
let _sTargetEndBuf = new Float32Array(0);
let _sStartBuf = new Float32Array(0);

export function updateSoftBody(
  mesh: THREE.SkinnedMesh,
  s: SoftBodyData,
  regions: RegionRule[],
  chains: BoneChainNode[],
  P: PhysicsParams,
  tier: TierName,
  upm: number,
  colliders: ColliderDef[],
  ca: Float32Array,
  collisionsEnabled: boolean,
  softEnabled: boolean,
  softNormals: boolean,
  dt: number
): void {
  const bones = mesh.skeleton.bones;
  const inv = mesh.skeleton.boneInverses;
  const {
    m, bi, bw, bp, S, SPrev, q, v, d, d2, dv, bm, rinv, nbrStart, nbr,
    dom, bn, sn, rg, jw, pw, gw, gD, boneToChain,
  } = s;

  if (_ampBuf.length < m) {
    _ampBuf = new Float32Array(m);
    _ksBuf = new Float32Array(m);
    _kdBuf = new Float32Array(m);
    _volBuf = new Float32Array(m);
    _sTargetEndBuf = new Float32Array(m * 3);
    _sStartBuf = new Float32Array(m * 3);
  }
  if (_colRadii.length < colliders.length) {
    _colRadii = new Float32Array(colliders.length);
  }
  for (let c = 0; c < colliders.length; c++) _colRadii[c] = colliders[c].radius;

  for (const j of s.used) {
    _M4.multiplyMatrices(bones[j].matrixWorld, inv[j]).multiply(mesh.bindMatrix);
    bm.set(_M4.elements, j * 16);
    _IM4.copy(_M4).invert();
    const e = _IM4.elements;
    const o = j * 9;
    rinv[o] = e[0]; rinv[o + 1] = e[1]; rinv[o + 2] = e[2];
    rinv[o + 3] = e[4]; rinv[o + 4] = e[5]; rinv[o + 5] = e[6];
    rinv[o + 6] = e[8]; rinv[o + 7] = e[9]; rinv[o + 8] = e[10];
  }

  // Skin every particle & compute per-particle region multipliers
  for (let i = 0; i < m; i++) {
    const bx = bp[i * 3], by = bp[i * 3 + 1], bz = bp[i * 3 + 2];
    let sx = 0, sy = 0, sz = 0;
    for (let j = 0; j < 4; j++) {
      const w = bw[i * 4 + j];
      if (w <= 0) continue;
      const o = bi[i * 4 + j] * 16;
      sx += w * (bm[o] * bx + bm[o + 4] * by + bm[o + 8] * bz + bm[o + 12]);
      sy += w * (bm[o + 1] * bx + bm[o + 5] * by + bm[o + 9] * bz + bm[o + 13]);
      sz += w * (bm[o + 2] * bx + bm[o + 6] * by + bm[o + 10] * bz + bm[o + 14]);
    }
    const k = i * 3;
    if (s.snap) {
      SPrev[k] = sx; SPrev[k + 1] = sy; SPrev[k + 2] = sz;
      q[k] = sx; q[k + 1] = sy; q[k + 2] = sz;
      v[k] = v[k + 1] = v[k + 2] = 0;
      d[k] = d[k + 1] = d[k + 2] = 0;
    } else {
      SPrev[k] = S[k]; SPrev[k + 1] = S[k + 1]; SPrev[k + 2] = S[k + 2];
    }
    S[k] = sx; S[k + 1] = sy; S[k + 2] = sz;

    const od = dom[i] * 16;
    const nx0 = bn[k], ny0 = bn[k + 1], nz0 = bn[k + 2];
    const nx = bm[od] * nx0 + bm[od + 4] * ny0 + bm[od + 8] * nz0;
    const ny = bm[od + 1] * nx0 + bm[od + 5] * ny0 + bm[od + 9] * nz0;
    const nz = bm[od + 2] * nx0 + bm[od + 6] * ny0 + bm[od + 10] * nz0;
    const nl = Math.hypot(nx, ny, nz) || 1;
    sn[k] = nx / nl; sn[k + 1] = ny / nl; sn[k + 2] = nz / nl;

    const R = regions[rg[i]];
    _ampBuf[i] = (R.on ? jw[i] * R.s : 0) * P.softStrength * pw[i];
    _ksBuf[i] = R.ks;
    _kdBuf[i] = R.kd;
    _volBuf[i] = R.vol;
  }

  if (!s.snap) {
    const maxU = (P.softMax / 100) * upm;
    const dragU = Math.max(maxU, (P.dragMax / 100) * upm);
    const substeps = TIER_CONFIG[tier].substeps;
    const subDt = dt / substeps;
    const colArg = collisionsEnabled
      ? { ca, radii: _colRadii, count: colliders.length, colScale: P.colScale }
      : undefined;

    if (substeps === 1) {
      stepSoftParticlesPure({
        m, S, SPrev, sn, q, v, d, d2, dv,
        amp: _ampBuf, ksMul: _ksBuf, kdMul: _kdBuf, volMul: _volBuf,
        gw, gD, nbrStart, nbr,
        stiffness: P.softStiffness,
        damping: P.softDamping,
        gravityAcc: P.softGravity * 9.81 * upm,
        smooth: P.softSmooth,
        volumeKeep: P.softVolume,
        maxU, dragU, upm,
        dt: subDt,
        enabled: softEnabled,
        colliders: colArg,
      });
    } else {
      _sTargetEndBuf.set(S.subarray(0, m * 3));
      _sStartBuf.set(SPrev.subarray(0, m * 3));
      for (let sub = 0; sub < substeps; sub++) {
        const f0 = sub / substeps;
        const f1 = (sub + 1) / substeps;
        for (let k = 0; k < m * 3; k++) {
          SPrev[k] = _sStartBuf[k] + (_sTargetEndBuf[k] - _sStartBuf[k]) * f0;
          S[k] = _sStartBuf[k] + (_sTargetEndBuf[k] - _sStartBuf[k]) * f1;
        }
        stepSoftParticlesPure({
          m, S, SPrev, sn, q, v, d, d2, dv,
          amp: _ampBuf, ksMul: _ksBuf, kdMul: _kdBuf, volMul: _volBuf,
          gw, gD, nbrStart, nbr,
          stiffness: P.softStiffness,
          damping: P.softDamping,
          gravityAcc: P.softGravity * 9.81 * upm,
          smooth: P.softSmooth,
          volumeKeep: P.softVolume,
          maxU, dragU, upm,
          dt: subDt,
          enabled: softEnabled,
          colliders: colArg,
        });
      }
    }

    // Soft-to-Bone coupling: transfer weighted skin reaction momentum into driving dynamic bones
    if (softEnabled && chains.length > 0) {
      const coupleGain = 0.0028;
      for (let i = 0; i < m; i++) {
        if (_ampBuf[i] < 0.05) continue;
        const ci = boneToChain[dom[i]];
        if (ci < 0) continue;
        const ch = chains[ci];
        if (!ch.r.on) continue;
        const k = i * 3;
        ch.impulseAccum.x += d[k] * coupleGain;
        ch.impulseAccum.y += d[k + 1] * coupleGain;
        ch.impulseAccum.z += d[k + 2] * coupleGain;
      }
    }
  }
  s.snap = false;

  // Map world-space particle displacement back to bind pose using true blended 3x3 inverse
  // for multi-bone particles, and fast cached inverse for single-bone particles!
  const { verts, basePos, pos, fv, fp3, fw3, fEnv, fd, fClearance, partOf } = s;
  // Cache per-particle inverse linear matrix (9 floats per particle) on first frame? No, compute per particle m (much fewer than verts!)
  for (let i = 0; i < m; i++) {
    const k = i * 3;
    const dx = d[k];
    const dy = d[k + 1];
    const dz = d[k + 2];
    if (bw[i * 4 + 1] <= 1e-4) {
      // Single-bone vertex: reuse cached rinv[dom*9]
      const o = dom[i] * 9;
      d2[k] = rinv[o] * dx + rinv[o + 3] * dy + rinv[o + 6] * dz;
      d2[k + 1] = rinv[o + 1] * dx + rinv[o + 4] * dy + rinv[o + 7] * dz;
      d2[k + 2] = rinv[o + 2] * dx + rinv[o + 5] * dy + rinv[o + 8] * dz;
    } else {
      // Multi-bone blended linear matrix inversion
      _blendM.fill(0);
      for (let j = 0; j < 4; j++) {
        const w = bw[i * 4 + j];
        if (w <= 0) continue;
        const o = bi[i * 4 + j] * 16;
        _blendM[0] += w * bm[o];     _blendM[1] += w * bm[o + 1]; _blendM[2] += w * bm[o + 2];
        _blendM[3] += w * bm[o + 4]; _blendM[4] += w * bm[o + 5]; _blendM[5] += w * bm[o + 6];
        _blendM[6] += w * bm[o + 8]; _blendM[7] += w * bm[o + 9]; _blendM[8] += w * bm[o + 10];
      }
      invert3x3ColumnMajor(_blendM, _blendInv, 0);
      d2[k] = _blendInv[0] * dx + _blendInv[3] * dy + _blendInv[6] * dz;
      d2[k + 1] = _blendInv[1] * dx + _blendInv[4] * dy + _blendInv[7] * dz;
      d2[k + 2] = _blendInv[2] * dx + _blendInv[5] * dy + _blendInv[8] * dz;
    }
  }

  for (let t = 0; t < verts.length; t++) {
    const vert = verts[t];
    const i = partOf[vert] * 3;
    pos.setXYZ(
      vert,
      basePos[vert * 3] + d2[i],
      basePos[vert * 3 + 1] + d2[i + 1],
      basePos[vert * 3 + 2] + d2[i + 2]
    );
  }

  // Clothing followers: k=3 IDW interpolation + anti-penetration clearance pushout
  for (let t = 0; t < fv.length; t++) {
    const vert = fv[t];
    const i0 = fp3[t * 3] * 3;
    const i1 = fp3[t * 3 + 1] * 3;
    const i2 = fp3[t * 3 + 2] * 3;
    const w0 = fw3[t * 3];
    const w1 = fw3[t * 3 + 1];
    const w2 = fw3[t * 3 + 2];

    let dx = d[i0] * w0 + d[i1] * w1 + d[i2] * w2;
    let dy = d[i0 + 1] * w0 + d[i1 + 1] * w1 + d[i2 + 1] * w2;
    let dz = d[i0 + 2] * w0 + d[i1 + 2] * w1 + d[i2 + 2] * w2;

    // Anti-penetration: if underlying primary skin particle moved outward more than clothing envelope,
    // push clothing outward along skin normal so skin never pokes through bra/bikini!
    const env = fEnv[t];
    if (softEnabled && env > 0.25) {
      const snx = sn[i0], sny = sn[i0 + 1], snz = sn[i0 + 2];
      const skinOut = d[i0] * snx + d[i0 + 1] * sny + d[i0 + 2] * snz;
      const clothOut = dx * snx + dy * sny + dz * snz;
      const minClear = fClearance[t] * 0.25;
      if (skinOut - clothOut > minClear) {
        const push = (skinOut - clothOut - minClear) * env;
        dx += snx * push;
        dy += sny * push;
        dz += snz * push;
      }
    }

    const o = fd[t] * 9;
    pos.setXYZ(
      vert,
      basePos[vert * 3] + rinv[o] * dx + rinv[o + 3] * dy + rinv[o + 6] * dz,
      basePos[vert * 3 + 1] + rinv[o + 1] * dx + rinv[o + 4] * dy + rinv[o + 7] * dz,
      basePos[vert * 3 + 2] + rinv[o + 2] * dx + rinv[o + 5] * dy + rinv[o + 8] * dz
    );
  }

  pos.needsUpdate = true;

  if (softNormals) {
    if (++s.tick % TIER_CONFIG[tier].nrm === 0 && s.nor && s.baseNor) {
      calcNormalsSeamWelded(s, s.accN, pos.array as ArrayLike<number>);
      const nr = s.nor;
      const b0 = s.baseNor;
      const ac = s.accN;
      const rn = s.restN;
      const av = s.av;
      for (let t = 0; t < av.length; t++) {
        const vert = av[t];
        const k = vert * 3;
        const x = b0[k] + ac[k] - rn[k];
        const y = b0[k + 1] + ac[k + 1] - rn[k + 1];
        const z = b0[k + 2] + ac[k + 2] - rn[k + 2];
        const l = Math.hypot(x, y, z) || 1;
        nr.setXYZ(vert, x / l, y / l, z / l);
      }
      nr.needsUpdate = true;
      s.nDirty = true;
    }
  } else if (s.nDirty && s.nor && s.baseNor) {
    (s.nor.array as Float32Array).set(s.baseNor);
    s.nor.needsUpdate = true;
    s.nDirty = false;
  }
}
