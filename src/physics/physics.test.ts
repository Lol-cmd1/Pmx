import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import {
  closestPointOnSegment,
  invert3x3ColumnMajor,
  shortestArcQuaternion,
  solveDistanceConstraintXPBD,
  intersectRayTriangle,
} from './math';
import { buildBoneChains, PureChainLink, stepBoneChains, stepPureChainLinks } from './chainSolver';
import { fixSkeletonHierarchy } from './rigCleanup';
import { stepSoftParticlesPure } from './softBody';
import { createDefaultRegions, DEFAULT_PARAMS } from './types';

test('closestPointOnSegment finds accurate point and distance', () => {
  const res = closestPointOnSegment(0, 0, 0, 0, 2, 0, 1, 1, 0);
  assert.ok(Math.abs(res.t - 0.5) < 1e-6);
  assert.ok(Math.abs(res.dist - 1) < 1e-6);
  assert.ok(Math.abs(res.cy - 1) < 1e-6);

  const clamped = closestPointOnSegment(0, 0, 0, 0, 2, 0, 0, 5, 0);
  assert.equal(clamped.t, 1);
  assert.ok(Math.abs(clamped.dist - 3) < 1e-6);
});

test('shortestArcQuaternion handles antipodal 180-degree vectors without NaN', () => {
  const q: [number, number, number, number] = [0, 0, 0, 1];
  shortestArcQuaternion(0, 1, 0, 0, -1, 0, q);
  const norm = Math.hypot(q[0], q[1], q[2], q[3]);
  assert.ok(Number.isFinite(norm) && Math.abs(norm - 1) < 1e-6);
  assert.ok(Math.abs(q[3]) < 1e-6); // 180 deg rotation has w = 0
});

test('invert3x3ColumnMajor accurately inverts a non-uniform rotated 3x3 matrix', () => {
  // Column-major 3x3: scale(2, 0.5, 4) rotated 90 deg around Z -> col0=[0,2,0], col1=[-0.5,0,0], col2=[0,0,4]
  const m = new Float32Array([0, 2, 0, -0.5, 0, 0, 0, 0, 4]);
  const inv = new Float32Array(9);
  const ok = invert3x3ColumnMajor(m, inv, 0);
  assert.equal(ok, true);
  // M * M^-1 should equal Identity
  const p = [3, -2, 5];
  const mp = [
    m[0] * p[0] + m[3] * p[1] + m[6] * p[2],
    m[1] * p[0] + m[4] * p[1] + m[7] * p[2],
    m[2] * p[0] + m[5] * p[1] + m[8] * p[2],
  ];
  const back = [
    inv[0] * mp[0] + inv[3] * mp[1] + inv[6] * mp[2],
    inv[1] * mp[0] + inv[4] * mp[1] + inv[7] * mp[2],
    inv[2] * mp[0] + inv[5] * mp[1] + inv[8] * mp[2],
  ];
  assert.ok(Math.abs(back[0] - p[0]) < 1e-5);
  assert.ok(Math.abs(back[1] - p[1]) < 1e-5);
  assert.ok(Math.abs(back[2] - p[2]) < 1e-5);
});

test('XPBD bidirectional chain propagates child pull to parent and settles stably', () => {
  const links: PureChainLink[] = [
    {
      headX: 0, headY: 2, headZ: 0,
      targetX: 0, targetY: 1, targetZ: 0,
      targetVx: 0, targetVy: 0, targetVz: 0,
      px: 0, py: 1, pz: 0,
      vx: 0, vy: 0, vz: 0,
      len: 1, invMass: 1, parentIdx: -1,
      stiffness: 12, damping: 0.12, gravityAcc: 9.81, windX: 0, windZ: 0, maxMoveRatio: 1,
    },
    {
      headX: 0, headY: 1, headZ: 0,
      targetX: 0, targetY: 0, targetZ: 0,
      targetVx: 0, targetVy: 0, targetVz: 0,
      px: 0.8, py: 0.2, pz: 0, // displaced child pulls on parent
      vx: 2.0, vy: 0, vz: 0,
      len: 1, invMass: 1.5, parentIdx: 0,
      stiffness: 12, damping: 0.12, gravityAcc: 9.81, windX: 0, windZ: 0, maxMoveRatio: 1,
    },
  ];

  stepPureChainLinks(links, 1 / 120, 4);
  // Child tension should have propagated upward to move parent link in +X
  assert.ok(links[0].px > 0.001, `expected parent px > 0.001, got ${links[0].px}`);

  // Run 240 steps (2 seconds) and verify energy decays and settles near rest
  for (let i = 0; i < 240; i++) stepPureChainLinks(links, 1 / 120, 3);
  const speed0 = Math.hypot(links[0].vx, links[0].vy, links[0].vz);
  const speed1 = Math.hypot(links[1].vx, links[1].vy, links[1].vz);
  assert.ok(speed0 < 0.1 && speed1 < 0.1, `chain failed to settle: ${speed0}, ${speed1}`);
});

test('soft-body solver preserves relative motion under rigid translation, prevents collapse into collider, and settles', () => {
  // 3 connected particles arranged in a triangle on a chest surface facing +Z
  const m = 3;
  const S = new Float32Array([0, 1, 0.2, -0.1, 0.9, 0.2, 0.1, 0.9, 0.2]);
  const SPrev = new Float32Array(S);
  const sn = new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]);
  const q = new Float32Array(S);
  const v = new Float32Array(m * 3);
  const d = new Float32Array(m * 3);
  const d2 = new Float32Array(m * 3);
  const dv = new Float32Array(m * 3);
  const amp = new Float32Array([1, 1, 1]);
  const ones = new Float32Array([1, 1, 1]);
  const gw = new Float32Array(m);
  const gD = new Float32Array(3);
  const nbrStart = new Int32Array([0, 2, 4, 6]);
  const nbr = new Int32Array([1, 2, 0, 2, 0, 1]);

  // Chest collider behind z = 0.2 (center at z = 0.05, radius = 0.14 -> surface at z = 0.19)
  const ca = new Float32Array([0, 0.8, 0.05, 0, 1.2, 0.05]);
  const radii = new Float32Array([0.14]);

  // Give particle 0 a strong inward (-Z) velocity toward the chest wall
  v[2] = -2.5;
  for (let step = 0; step < 30; step++) {
    stepSoftParticlesPure({
      m, S, SPrev, sn, q, v, d, d2, dv,
      amp, ksMul: ones, kdMul: ones, volMul: ones, gw, gD,
      nbrStart, nbr,
      stiffness: 14, damping: 2.5, gravityAcc: 9.81,
      smooth: 0.4, volumeKeep: 1, maxU: 0.05, dragU: 0.1, upm: 1,
      dt: 1 / 120, enabled: true,
      colliders: { ca, radii, count: 1, colScale: 1 },
    });
  }
  // Particle 0 must NOT penetrate inside collider surface z = 0.19
  const distToAxis = Math.hypot(q[0] - 0, q[2] - 0.05);
  assert.ok(distToAxis >= 0.139, `particle penetrated ribcage collider: dist=${distToAxis}`);

  // Steady rigid walk translation: relative velocity damping should prevent syrup-like drag lag
  const steadyVx = 1.5;
  for (let step = 0; step < 120; step++) {
    SPrev.set(S);
    for (let i = 0; i < m; i++) {
      S[i * 3] += steadyVx * (1 / 120);
    }
    stepSoftParticlesPure({
      m, S, SPrev, sn, q, v, d, d2, dv,
      amp, ksMul: ones, kdMul: ones, volMul: ones, gw, gD,
      nbrStart, nbr,
      stiffness: 14, damping: 3.0, gravityAcc: 0,
      smooth: 0.4, volumeKeep: 1, maxU: 0.2, dragU: 0.2, upm: 1,
      dt: 1 / 120, enabled: true,
    });
  }
  const lagX = Math.abs(q[0] - S[0]);
  assert.ok(lagX < 0.005, `steady translation caused excessive drag lag: ${lagX}`);
});

test('intersectRayTriangle respects frontFaceOnly and hits front surface accurately', () => {
  // Triangle facing +Z at z = 1
  const hitFront = intersectRayTriangle(
    0.2, 0.2, 5, 0, 0, -1,
    0, 0, 1, 1, 0, 1, 0, 1, 1,
    true
  );
  assert.ok(Math.abs(hitFront - 4) < 1e-6);

  // Ray from behind (-Z toward +Z) hits back face, should be rejected when frontFaceOnly=true
  const hitBack = intersectRayTriangle(
    0.2, 0.2, -5, 0, 0, 1,
    0, 0, 1, 1, 0, 1, 0, 1, 1,
    true
  );
  assert.equal(hitBack, -1);
});

test('stepBoneChains preserves disabled spine animation and isolates bust chains from leg rotations', () => {
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute([0, 1.4, 0.2, 0, 1.4, 0.2], 3));
  geo.setAttribute('skinIndex', new THREE.Uint16BufferAttribute([0, 0, 0, 0, 0, 0, 0, 0], 4));
  geo.setAttribute('skinWeight', new THREE.Float32BufferAttribute([1, 0, 0, 0, 1, 0, 0, 0], 4));

  const root = new THREE.Bone();
  root.name = '腰';
  const upper = new THREE.Bone();
  upper.name = '上半身';
  upper.position.set(0, 0.2, 0);
  const lower = new THREE.Bone();
  lower.name = '下半身';
  lower.position.set(0, 0.1, 0);
  const chest = new THREE.Bone();
  chest.name = '上半身2';
  chest.position.set(0, 0.4, 0);
  const boobL = new THREE.Bone();
  boobL.name = 'boobs left';
  boobL.position.set(0.1, 0.1, 0.1);
  const boobL2 = new THREE.Bone();
  boobL2.name = 'boobs left 2';
  boobL2.position.set(0.02, 0.01, 0.08);
  const thighL = new THREE.Bone();
  thighL.name = '左足';
  thighL.position.set(0.1, -0.1, 0);

  root.add(upper);
  upper.add(chest);
  chest.add(boobL);
  boobL.add(boobL2);
  root.add(lower);
  lower.add(thighL);

  const bones = [root, upper, lower, chest, boobL, boobL2, thighL];
  const skeleton = new THREE.Skeleton(bones);
  const mesh = new THREE.SkinnedMesh(geo, new THREE.MeshBasicMaterial());
  mesh.add(root);
  mesh.bind(skeleton);
  mesh.updateMatrixWorld(true);
  skeleton.calculateInverses();

  const restBones = bones.map((b) => b.quaternion.clone());
  const regions = createDefaultRegions();
  const { chains } = buildBoneChains(mesh, regions, restBones, 1, () => {});
  const upperChain = chains.find((c) => c.b === upper);
  const boobChain = chains.find((c) => c.b === boobL);
  assert.ok(upperChain && !upperChain.r.on);
  assert.ok(boobChain && boobChain.r.on);

  // Rotate leg aggressively while keeping upper/lower at rest -> bust chain target must not move
  const targetBefore = boobChain.target.clone();
  thighL.quaternion.setFromEuler(new THREE.Euler(-1.2, 0.3, 0.2));
  mesh.updateMatrixWorld(true);
  stepBoneChains(mesh, chains, DEFAULT_PARAMS, 1, [], new Float32Array(0), false, 1 / 60, 2);
  assert.ok(boobChain.target.distanceTo(targetBefore) < 1e-6);

  // Animate disabled spine bone (`上半身`) and verify stepBoneChains preserves its rotation
  const animRot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.15, -0.2, 0.08));
  upper.quaternion.copy(animRot);
  lower.quaternion.setFromEuler(new THREE.Euler(0.05, 0.1, -0.05));
  mesh.updateMatrixWorld(true);
  stepBoneChains(mesh, chains, DEFAULT_PARAMS, 1, [], new Float32Array(0), false, 1 / 60, 2);
  assert.ok(upper.quaternion.angleTo(animRot) < 1e-6, 'disabled spine bone rotation was overwritten');
  assert.ok(boobChain.target.distanceTo(targetBefore) > 0.01, 'child bust did not inherit preserved spine pose');
});

test('fixSkeletonHierarchy reparents distal bust/IK helpers and symmetrizes pivots without shifting bound vertices', () => {
  const geo = new THREE.BufferGeometry();
  const restVerts = [0.47, 15.26, 0.6, -0.47, 15.26, 0.6];
  geo.setAttribute('position', new THREE.Float32BufferAttribute(restVerts, 3));
  geo.setAttribute('skinIndex', new THREE.Uint16BufferAttribute([2, 0, 0, 0, 5, 0, 0, 0], 4));
  geo.setAttribute('skinWeight', new THREE.Float32BufferAttribute([1, 0, 0, 0, 1, 0, 0, 0], 4));

  const mune = new THREE.Bone();
  mune.name = 'cf_J_Mune00';
  mune.position.set(0, 15.18, -0.11);
  const bL1 = new THREE.Bone();
  bL1.name = 'boobs left';
  bL1.position.set(0.475, 0.08, 0.0);
  const bL2 = new THREE.Bone();
  bL2.name = 'boobs left 2';
  bL2.position.set(0.24, 0.14, 0.7);
  const bR1 = new THREE.Bone();
  bR1.name = 'boobs right';
  bR1.position.set(-0.46, 0.07, -0.02); // asymmetric pivot
  const bR2 = new THREE.Bone();
  bR2.name = 'boobs right 2';
  bR2.position.set(-0.36, 0.22, 0.99); // asymmetric pivot
  const bR3 = new THREE.Bone();
  bR3.name = 'boobs right 3';
  bR3.position.set(-0.11, 0.12, 0.28);
  const endR = new THREE.Bone();
  endR.name = 'Boob end_R';
  endR.position.set(-0.48, 0.22, 1.37); // misparented under boobs right
  const lToe = new THREE.Bone();
  lToe.name = '左つま先';
  lToe.position.set(1.2, 0.2, 0.5);
  const rToe = new THREE.Bone();
  rToe.name = '右つま先';
  rToe.position.set(-1.2, 0.2, 0.5);
  const rIkTip = new THREE.Bone();
  rIkTip.name = '右足ＩＫ先';
  rIkTip.position.set(-2.4, 0, 0);

  mune.add(bL1, bR1, lToe, rToe);
  bL1.add(bL2);
  bR1.add(bR2, endR);
  bR2.add(bR3);
  lToe.add(rIkTip);

  const bones = [mune, bL1, bL2, bR1, bR2, bR3, endR, lToe, rToe, rIkTip];
  const skeleton = new THREE.Skeleton(bones);
  const mesh = new THREE.SkinnedMesh(geo, new THREE.MeshBasicMaterial());
  mesh.add(mune);
  mesh.bind(skeleton);
  mesh.updateMatrixWorld(true);
  skeleton.calculateInverses();

  const bR3WorldBefore = new THREE.Vector3().setFromMatrixPosition(bR3.matrixWorld);
  const skinMatBefore = new THREE.Matrix4().multiplyMatrices(bR3.matrixWorld, skeleton.boneInverses[5]);

  fixSkeletonHierarchy(mesh, () => {});
  mesh.updateMatrixWorld(true);

  assert.equal(endR.parent, bR2);
  assert.equal(rIkTip.parent, rToe);
  const posL1 = new THREE.Vector3().setFromMatrixPosition(bL1.matrixWorld);
  const posR1 = new THREE.Vector3().setFromMatrixPosition(bR1.matrixWorld);
  const posL2 = new THREE.Vector3().setFromMatrixPosition(bL2.matrixWorld);
  const posR2 = new THREE.Vector3().setFromMatrixPosition(bR2.matrixWorld);
  assert.ok(Math.abs(posR1.x + posL1.x) < 1e-4 && Math.abs(posR1.y - posL1.y) < 1e-4);
  assert.ok(Math.abs(posR2.x + posL2.x) < 1e-4 && Math.abs(posR2.y - posL2.y) < 1e-4);
  const bR3WorldAfter = new THREE.Vector3().setFromMatrixPosition(bR3.matrixWorld);
  assert.ok(bR3WorldAfter.distanceTo(bR3WorldBefore) < 1e-4);
  const skinMatAfter = new THREE.Matrix4().multiplyMatrices(bR3.matrixWorld, skeleton.boneInverses[5]);
  for (let i = 0; i < 16; i++) {
    assert.ok(Math.abs(skinMatAfter.elements[i] - skinMatBefore.elements[i]) < 1e-4);
  }
});
