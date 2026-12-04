import * as THREE from 'three';
import {
  closestPointOnSegment,
  ClosestSegmentResult,
  shortestArcQuaternion,
  solveDistanceConstraintXPBD,
} from './math';
import { ColliderDef, EXCLUDE_BONE_RE, PhysicsParams, RegionRule } from './types';
import { computeBoneVertexCentroids, resolveBoneTailLocal } from './rigCleanup';

export interface BoneChainNode {
  b: THREE.Bone;
  i: number;
  r: RegionRule;
  regionIdx: number;
  rq: THREE.Quaternion;
  tipL: THREE.Vector3;
  rd: THREE.Vector3;
  len: number;
  depth: number;
  parentChainIdx: number;
  childChainIndices: number[];
  invMass: number;
  p: THREE.Vector3;
  v: THREE.Vector3;
  target: THREE.Vector3;
  prevTarget: THREE.Vector3;
  hasPrevTarget: boolean;
  impulseAccum: THREE.Vector3;
}

const _H = new THREE.Vector3();
const _T = new THREE.Vector3();
const _B = new THREE.Vector3();
const _vRel = new THREE.Vector3();
const _vTarget = new THREE.Vector3();
const _tq = new THREE.Quaternion();
const _dq = new THREE.Quaternion();
const _qArr: [number, number, number, number] = [0, 0, 0, 1];
const _segOut: ClosestSegmentResult = { dist: 0, t: 0, cx: 0, cy: 0, cz: 0 };

/**
 * Pure XPBD + Spring-Damper chain integrator testable without Three.js Mesh.
 * Integrates one substep for a list of connected point-mass links.
 */
export interface PureChainLink {
  headX: number; headY: number; headZ: number;
  targetX: number; targetY: number; targetZ: number;
  targetVx: number; targetVy: number; targetVz: number;
  px: number; py: number; pz: number;
  vx: number; vy: number; vz: number;
  len: number;
  invMass: number;
  parentIdx: number;
  stiffness: number;
  damping: number;
  gravityAcc: number;
  windX: number;
  windZ: number;
  maxMoveRatio: number;
}

export function stepPureChainLinks(
  links: PureChainLink[],
  dt: number,
  iterations = 3
): void {
  const n = links.length;
  if (n === 0 || dt <= 0) return;

  const posBuf = new Float32Array(n * 3);
  const oldBuf = new Float32Array(n * 3);

  for (let i = 0; i < n; i++) {
    const L = links[i];
    // Natural angular frequency omega^2 = stiffness * 26, critical-scaled damping
    const omega2 = L.stiffness * 26;
    const dampCoeff = L.damping * 52;

    // Spring-damper acceleration relative to moving target
    const rvx = L.vx - L.targetVx;
    const rvy = L.vy - L.targetVy;
    const rvz = L.vz - L.targetVz;

    const ax = omega2 * (L.targetX - L.px) - dampCoeff * rvx + L.windX;
    const ay = omega2 * (L.targetY - L.py) - dampCoeff * rvy - L.gravityAcc;
    const az = omega2 * (L.targetZ - L.pz) - dampCoeff * rvz + L.windZ;

    L.vx += ax * dt;
    L.vy += ay * dt;
    L.vz += az * dt;

    oldBuf[i * 3] = L.px;
    oldBuf[i * 3 + 1] = L.py;
    oldBuf[i * 3 + 2] = L.pz;

    posBuf[i * 3] = L.px + L.vx * dt;
    posBuf[i * 3 + 1] = L.py + L.vy * dt;
    posBuf[i * 3 + 2] = L.pz + L.vz * dt;
  }

  // Bidirectional XPBD constraint iterations (child <-> parent tension + root bone length)
  for (let it = 0; it < iterations; it++) {
    for (let i = 0; i < n; i++) {
      const L = links[i];
      const pIdx = L.parentIdx;
      if (pIdx >= 0) {
        // Bidirectional link between parent tip and child tip
        solveDistanceConstraintXPBD(
          posBuf,
          pIdx * 3,
          i * 3,
          links[pIdx].invMass,
          L.invMass,
          L.len,
          0.00015,
          dt
        );
      } else {
        // Root link pinned at headX/Y/Z
        const dx = posBuf[i * 3] - L.headX;
        const dy = posBuf[i * 3 + 1] - L.headY;
        const dz = posBuf[i * 3 + 2] - L.headZ;
        const dist = Math.hypot(dx, dy, dz) || 1;
        const f = L.len / dist;
        posBuf[i * 3] = L.headX + dx * f;
        posBuf[i * 3 + 1] = L.headY + dy * f;
        posBuf[i * 3 + 2] = L.headZ + dz * f;
      }

      // Max angular excursion clamp around target
      const ox = posBuf[i * 3] - L.targetX;
      const oy = posBuf[i * 3 + 1] - L.targetY;
      const oz = posBuf[i * 3 + 2] - L.targetZ;
      const oLen = Math.hypot(ox, oy, oz);
      const limit = L.len * L.maxMoveRatio;
      if (oLen > limit && oLen > 1e-8) {
        const s = limit / oLen;
        posBuf[i * 3] = L.targetX + ox * s;
        posBuf[i * 3 + 1] = L.targetY + oy * s;
        posBuf[i * 3 + 2] = L.targetZ + oz * s;
      }
    }
  }

  // Derive physically consistent post-constraint velocity
  const invDt = 1 / dt;
  for (let i = 0; i < n; i++) {
    const L = links[i];
    L.px = posBuf[i * 3];
    L.py = posBuf[i * 3 + 1];
    L.pz = posBuf[i * 3 + 2];
    L.vx = (L.px - oldBuf[i * 3]) * invDt;
    L.vy = (L.py - oldBuf[i * 3 + 1]) * invDt;
    L.vz = (L.pz - oldBuf[i * 3 + 2]) * invDt;
  }
}

export function compileRegionRegexes(regions: RegionRule[], log: (msg: string) => void): void {
  for (const r of regions) {
    try {
      r.rx = new RegExp(r.re, 'i');
    } catch {
      r.rx = null;
      log(`Bad regex in region "${r.n}"`);
    }
  }
}

export function buildBoneChains(
  mesh: THREE.SkinnedMesh,
  regions: RegionRule[],
  restBones: THREE.Quaternion[],
  upm: number,
  log: (msg: string) => void
): { chains: BoneChainNode[]; boneReg: number[] } {
  compileRegionRegexes(regions, log);
  const bones = mesh.skeleton.bones;
  const boneReg = bones.map((b) =>
    EXCLUDE_BONE_RE.test(b.name) ? -1 : regions.findIndex((r) => r.rx && r.rx.test(b.name))
  );

  // Reset to original rest pose before sampling bone positions
  bones.forEach((b, i) => {
    if (restBones[i]) b.quaternion.copy(restBones[i]);
    b.updateMatrix();
  });
  mesh.updateMatrixWorld(true);

  const depthOf = (b: THREE.Object3D) => {
    let d = 0;
    for (let p = b.parent; p; p = p.parent) d++;
    return d;
  };

  const centroids = computeBoneVertexCentroids(mesh);

  const candidates = bones
    .map((b, i) => ({
      b,
      i,
      ri: boneReg[i],
      depth: depthOf(b),
    }))
    .filter((x) => x.ri >= 0 && x.b.parent && (x.b.parent as THREE.Bone).isBone)
    .sort((a, b) => a.depth - b.depth);

  const chains: BoneChainNode[] = [];
  const chainByBone = new Map<THREE.Bone, number>();

  for (const { b, i, ri, depth } of candidates) {
    const r = regions[ri];
    const tipL = resolveBoneTailLocal(b, i, ri, boneReg, bones, centroids, upm);
    if (!tipL) continue;

    const rq = (restBones[i] ?? b.quaternion).clone();
    _H.setFromMatrixPosition(b.matrixWorld);
    _T.copy(tipL).applyMatrix4(b.matrixWorld);
    const len = _T.distanceTo(_H);
    if (!Number.isFinite(len) || len < 1e-5) continue;

    // Look up if parent bone is also in chains (for bidirectional chain coupling)
    const parentChainIdx = b.parent ? (chainByBone.get(b.parent as THREE.Bone) ?? -1) : -1;
    const chainIdx = chains.length;
    chainByBone.set(b, chainIdx);

    const node: BoneChainNode = {
      b,
      i,
      r,
      regionIdx: ri,
      rq,
      tipL,
      rd: tipL.clone().applyQuaternion(rq).normalize(),
      len,
      depth,
      parentChainIdx,
      childChainIndices: [],
      // Base links heavier (lower invMass) than distal tips so tips whip naturally
      invMass: 1.0,
      p: _T.clone(),
      v: new THREE.Vector3(),
      target: _T.clone(),
      prevTarget: _T.clone(),
      hasPrevTarget: false,
      impulseAccum: new THREE.Vector3(),
    };
    chains.push(node);
    if (parentChainIdx >= 0) {
      chains[parentChainIdx].childChainIndices.push(chainIdx);
    }
  }

  // Assign depth-dependent inverse masses along connected chains (root heavier, tips lighter)
  for (const c of chains) {
    let hop = 0;
    let cur: BoneChainNode | undefined = c;
    while (cur && cur.parentChainIdx >= 0) {
      hop++;
      cur = chains[cur.parentChainIdx];
    }
    // Root = 1.0 kg (invMass 1), distal links taper down to ~0.35 kg (invMass ~2.8)
    c.invMass = 1 + Math.min(hop, 10) * 0.18;
  }

  return { chains, boneReg };
}

// Preallocated reusable scratch buffers for stepBoneChains (zero GC)
let _chainPosBuf = new Float32Array(0);
let _chainOldBuf = new Float32Array(0);
let _chainHeadBuf = new Float32Array(0);

/**
 * Sub-stepped XPBD + Spring-Damper Bone Chain Solver:
 * - Real 9.81 * upm gravitational acceleration (independent of bone length)
 * - Relative velocity damping (does not drag behind steady character motion)
 * - Bidirectional parent-child XPBD tension propagation (3 solver iterations)
 * - Soft-body reaction impulse coupling
 * - Anatomical capsule collision for hair & accessory chains
 */
export function stepBoneChains(
  mesh: THREE.SkinnedMesh,
  chains: BoneChainNode[],
  P: PhysicsParams,
  upm: number,
  colliders: ColliderDef[],
  ca: Float32Array,
  collisionsEnabled: boolean,
  dt: number,
  substeps = 2
): void {
  if (!chains.length || dt <= 0) return;

  const steps = Math.max(1, substeps);
  const h = dt / steps;
  const gBase = P.gravity * 9.81 * upm;
  const cs = P.colScale;
  const n = chains.length;
  if (_chainPosBuf.length < n * 3) {
    _chainPosBuf = new Float32Array(n * 3);
    _chainOldBuf = new Float32Array(n * 3);
    _chainHeadBuf = new Float32Array(n * 3);
  }
  const posBuf = _chainPosBuf;
  const oldBuf = _chainOldBuf;
  const headBuf = _chainHeadBuf;

  for (let sub = 0; sub < steps; sub++) {
    // 1. Sample rest targets from current animated parent hierarchy (chains already sorted by depth)
    mesh.updateMatrixWorld(true);
    for (let idx = 0; idx < n; idx++) {
      const c = chains[idx];
      const { b, r } = c;
      if (r.on) {
        b.quaternion.copy(c.rq);
      }
      b.updateMatrix();
      if (b.parent) b.matrixWorld.multiplyMatrices(b.parent.matrixWorld, b.matrix);

      _H.setFromMatrixPosition(b.matrixWorld);
      _T.copy(c.tipL).applyMatrix4(b.matrixWorld);
      headBuf[idx * 3] = _H.x;
      headBuf[idx * 3 + 1] = _H.y;
      headBuf[idx * 3 + 2] = _H.z;
      c.target.copy(_T);

      if (!r.on) {
        c.p.copy(_T);
        c.v.set(0, 0, 0);
        c.prevTarget.copy(_T);
        c.hasPrevTarget = true;
        c.impulseAccum.set(0, 0, 0);
        posBuf[idx * 3] = oldBuf[idx * 3] = _T.x;
        posBuf[idx * 3 + 1] = oldBuf[idx * 3 + 1] = _T.y;
        posBuf[idx * 3 + 2] = oldBuf[idx * 3 + 2] = _T.z;
        continue;
      }

      if (!c.hasPrevTarget) {
        c.prevTarget.copy(_T);
        c.hasPrevTarget = true;
      }
      // Target linear velocity over the full step `dt` (consistent across substeps)
      _vTarget.copy(_T).sub(c.prevTarget).divideScalar(dt);
      if (sub === steps - 1) c.prevTarget.copy(_T);

      // Apply soft-body feedback impulse once per step
      if (sub === 0 && c.impulseAccum.lengthSq() > 1e-12) {
        c.v.addScaledVector(c.impulseAccum, c.invMass);
        c.impulseAccum.set(0, 0, 0);
      }

      // Spring-damper acceleration relative to moving bone target
      const omega2 = P.stiffness * r.k * 26;
      const dampCoeff = P.damping * r.d * 52;
      _vRel.copy(c.v).sub(_vTarget);

      const ax = omega2 * (_T.x - c.p.x) - dampCoeff * _vRel.x + P.windX * upm * 0.45;
      const ay = omega2 * (_T.y - c.p.y) - dampCoeff * _vRel.y - gBase * r.g;
      const az = omega2 * (_T.z - c.p.z) - dampCoeff * _vRel.z + P.windZ * upm * 0.45;

      c.v.x += ax * h;
      c.v.y += ay * h;
      c.v.z += az * h;

      oldBuf[idx * 3] = c.p.x;
      oldBuf[idx * 3 + 1] = c.p.y;
      oldBuf[idx * 3 + 2] = c.p.z;

      posBuf[idx * 3] = c.p.x + c.v.x * h;
      posBuf[idx * 3 + 1] = c.p.y + c.v.y * h;
      posBuf[idx * 3 + 2] = c.p.z + c.v.z * h;
    }

    // 2. Bidirectional XPBD chain constraints + range limits + anatomical collisions
    const isHairOrAcc = (r: RegionRule) => /hair|cloth|acc/i.test(r.n);
    const colIters = steps === 1 ? 2 : 3;
    for (let it = 0; it < colIters; it++) {
      for (let idx = 0; idx < n; idx++) {
        const c = chains[idx];
        if (!c.r.on) continue;

        const pIdx = c.parentChainIdx;
        if (pIdx >= 0 && chains[pIdx].r.on) {
          solveDistanceConstraintXPBD(
            posBuf,
            pIdx * 3,
            idx * 3,
            chains[pIdx].invMass,
            c.invMass,
            c.len,
            0.0001,
            h
          );
        }

        const hx = pIdx >= 0 && chains[pIdx].r.on ? posBuf[pIdx * 3] : headBuf[idx * 3];
        const hy = pIdx >= 0 && chains[pIdx].r.on ? posBuf[pIdx * 3 + 1] : headBuf[idx * 3 + 1];
        const hz = pIdx >= 0 && chains[pIdx].r.on ? posBuf[pIdx * 3 + 2] : headBuf[idx * 3 + 2];

        const dx = posBuf[idx * 3] - hx;
        const dy = posBuf[idx * 3 + 1] - hy;
        const dz = posBuf[idx * 3 + 2] - hz;
        const dist = Math.hypot(dx, dy, dz);
        if (dist > 1e-7) {
          const f = c.len / dist;
          posBuf[idx * 3] = hx + dx * f;
          posBuf[idx * 3 + 1] = hy + dy * f;
          posBuf[idx * 3 + 2] = hz + dz * f;
        }

        const ox = posBuf[idx * 3] - c.target.x;
        const oy = posBuf[idx * 3 + 1] - c.target.y;
        const oz = posBuf[idx * 3 + 2] - c.target.z;
        const oLen = Math.hypot(ox, oy, oz);
        const limit = c.len * P.maxMove * c.r.m;
        if (oLen > limit && oLen > 1e-7) {
          const s = limit / oLen;
          posBuf[idx * 3] = c.target.x + ox * s;
          posBuf[idx * 3 + 1] = c.target.y + oy * s;
          posBuf[idx * 3 + 2] = c.target.z + oz * s;
        }

        if (collisionsEnabled && isHairOrAcc(c.r)) {
          for (let ci = 0; ci < colliders.length; ci++) {
            const col = colliders[ci];
            if (col.softBodyOnly) continue;
            const o = ci * 6;
            const rEff = col.radius * cs;
            const px = posBuf[idx * 3];
            const py = posBuf[idx * 3 + 1];
            const pz = posBuf[idx * 3 + 2];
            closestPointOnSegment(
              ca[o], ca[o + 1], ca[o + 2],
              ca[o + 3], ca[o + 4], ca[o + 5],
              px, py, pz,
              _segOut
            );
            if (_segOut.dist < rEff && _segOut.dist > 1e-6) {
              const push = rEff / _segOut.dist;
              posBuf[idx * 3] = _segOut.cx + (px - _segOut.cx) * push;
              posBuf[idx * 3 + 1] = _segOut.cy + (py - _segOut.cy) * push;
              posBuf[idx * 3 + 2] = _segOut.cz + (pz - _segOut.cz) * push;
            }
          }
        }
      }
    }

    // 3. Finalize velocities & solve bone orientations cleanly in depth-sorted order (no O(N^2) traversal)
    const invH = 1 / h;
    for (let idx = 0; idx < n; idx++) {
      const c = chains[idx];
      if (!c.r.on) continue;

      c.p.set(posBuf[idx * 3], posBuf[idx * 3 + 1], posBuf[idx * 3 + 2]);
      c.v.set(
        (c.p.x - oldBuf[idx * 3]) * invH,
        (c.p.y - oldBuf[idx * 3 + 1]) * invH,
        (c.p.z - oldBuf[idx * 3 + 2]) * invH
      );

      const { b } = c;
      if (b.parent) b.matrixWorld.multiplyMatrices(b.parent.matrixWorld, b.matrix);
      _H.setFromMatrixPosition(b.matrixWorld);
      _B.copy(c.p).sub(_H);
      if (_B.lengthSq() < 1e-12) _B.copy(c.rd);
      _B.normalize();
      c.p.copy(_H).addScaledVector(_B, c.len);

      b.parent!.getWorldQuaternion(_tq).invert();
      _B.applyQuaternion(_tq).normalize();
      shortestArcQuaternion(c.rd.x, c.rd.y, c.rd.z, _B.x, _B.y, _B.z, _qArr);
      _dq.set(_qArr[0], _qArr[1], _qArr[2], _qArr[3]);
      b.quaternion.copy(_dq).multiply(c.rq);
      b.updateMatrix();
      if (b.parent) b.matrixWorld.multiplyMatrices(b.parent.matrixWorld, b.matrix);
    }
    mesh.updateMatrixWorld(true);
  }
}
