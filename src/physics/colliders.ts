import * as THREE from 'three';
import { ColliderDef } from './types';

const _pa = new THREE.Vector3();
const _pb = new THREE.Vector3();

/**
 * Build an anatomical capsule collider rig from the model's skeleton bones:
 * - Head & Neck (keeps hair out of face/neck)
 * - Upper Torso / Ribcage & Lower Torso / Pelvis (interior backstop preventing breast/glute collapse)
 * - Left & Right Upper Arms, Forearms, and Thighs
 */
export function buildAnatomicalColliders(
  skeleton: THREE.Skeleton,
  upm: number
): ColliderDef[] {
  const byName = new Map<string, number>();
  skeleton.bones.forEach((b, idx) => {
    if (!byName.has(b.name)) byName.set(b.name, idx);
  });
  const bones = skeleton.bones;
  const defs: ColliderDef[] = [];

  const boneWorldPos = (idx: number, out: THREE.Vector3) =>
    out.setFromMatrixPosition(bones[idx].matrixWorld);

  const addSegmentCollider = (
    name: string,
    group: ColliderDef['group'],
    aIdx: number | undefined,
    bIdx: number | undefined,
    radiusMeters: number,
    offA: [number, number, number] = [0, 0, 0],
    offB: [number, number, number] = [0, 0, 0],
    softBodyOnly = false
  ) => {
    if (aIdx === undefined || bIdx === undefined || aIdx < 0 || bIdx < 0) return;
    _pa.set(offA[0], offA[1], offA[2]).applyMatrix4(bones[aIdx].matrixWorld);
    _pb.set(offB[0], offB[1], offB[2]).applyMatrix4(bones[bIdx].matrixWorld);
    const len = _pa.distanceTo(_pb);
    defs.push({
      name,
      group,
      boneAIndex: aIdx,
      boneBIndex: bIdx,
      localOffsetA: offA,
      localOffsetB: offB,
      radius: radiusMeters * upm,
      length: Math.max(len, 1e-4),
      softBodyOnly,
    });
  };

  // 1. Head & Neck (keeps hair ponytails and front bangs out of skull/face/neck)
  const headIdx = byName.get('頭') ?? byName.get('head');
  const neckIdx = byName.get('首') ?? byName.get('neck');
  if (headIdx !== undefined) {
    addSegmentCollider(
      'Head',
      'head',
      headIdx,
      headIdx,
      0.088,
      [0, 0.045 * upm, -0.005 * upm],
      [0, 0.115 * upm, 0.01 * upm]
    );
  }
  if (neckIdx !== undefined && headIdx !== undefined) {
    addSegmentCollider('Neck', 'head', neckIdx, headIdx, 0.046);
  }

  // 2. Ribcage / Upper Torso & Pelvis (interior backstop + hair torso wrap)
  // Positioned behind pectoral/abdominal front surfaces so resting bust & waist never intersect
  const upper2 = byName.get('上半身2');
  const upperB = byName.get('上半身b') ?? byName.get('上半身');
  const lower = byName.get('下半身');
  if (upperB !== undefined && upper2 !== undefined) {
    addSegmentCollider(
      'Ribcage',
      'torso',
      upperB,
      upper2,
      0.062,
      [0, 0.02 * upm, -0.022 * upm],
      [0, 0.11 * upm, -0.022 * upm]
    );
  }
  if (upper2 !== undefined) {
    // Left & right interior pectoral ribcage backstops (front edge around z ≈ +0.29 in Naotora)
    addSegmentCollider(
      'ChestWall_L',
      'torso',
      upper2,
      upper2,
      0.044,
      [0.042 * upm, 0.045 * upm, -0.022 * upm],
      [0.042 * upm, 0.105 * upm, -0.02 * upm],
      true
    );
    addSegmentCollider(
      'ChestWall_R',
      'torso',
      upper2,
      upper2,
      0.044,
      [-0.042 * upm, 0.045 * upm, -0.022 * upm],
      [-0.042 * upm, 0.105 * upm, -0.02 * upm],
      true
    );
  }
  if (lower !== undefined) {
    addSegmentCollider(
      'Pelvis',
      'torso',
      lower,
      lower,
      0.072,
      [0, -0.075 * upm, -0.02 * upm],
      [0, 0.035 * upm, -0.018 * upm],
      true
    );
  }

  // 3. Arms, Forearms & Thighs (Left & Right)
  for (const side of ['左', '右'] as const) {
    const shoulder = byName.get(`${side}肩`);
    const arm = byName.get(`${side}腕`);
    const elbow = byName.get(`${side}ひじ`);
    const wrist = byName.get(`${side}手首`);
    const thigh = byName.get(`${side}足`);
    const knee = byName.get(`${side}ひざ`);

    if (shoulder !== undefined && arm !== undefined) {
      boneWorldPos(shoulder, _pa);
      boneWorldPos(arm, _pb);
      const sVec = _pb.clone().sub(_pa);
      const invShoulderMat = new THREE.Matrix4().copy(bones[shoulder].matrixWorld).invert();
      const offA = _pa.clone().addScaledVector(sVec, 0.35).applyMatrix4(invShoulderMat);
      addSegmentCollider(
        `${side}肩`,
        'limb',
        shoulder,
        arm,
        0.044,
        [offA.x, offA.y, offA.z],
        [0, 0, 0]
      );
    }
    if (arm !== undefined && elbow !== undefined) {
      boneWorldPos(arm, _pa);
      boneWorldPos(elbow, _pb);
      addSegmentCollider(`${side}腕`, 'limb', arm, elbow, 0.044);
    }
    if (elbow !== undefined && wrist !== undefined) {
      addSegmentCollider(`${side}ひじ`, 'limb', elbow, wrist, 0.034);
    }
    if (thigh !== undefined && knee !== undefined) {
      boneWorldPos(thigh, _pa);
      boneWorldPos(knee, _pb);
      const tVec = _pb.clone().sub(_pa);
      // Trim thigh capsule slightly below hip socket and above knee cap
      const invMat = new THREE.Matrix4().copy(bones[thigh].matrixWorld).invert();
      const invKneeMat = new THREE.Matrix4().copy(bones[knee].matrixWorld).invert();
      const offAWorld = _pa.clone().addScaledVector(tVec, 0.08).applyMatrix4(invMat);
      const offBWorld = _pa.clone().addScaledVector(tVec, 0.84).applyMatrix4(invKneeMat);
      addSegmentCollider(
        `${side}足`,
        'limb',
        thigh,
        knee,
        0.066,
        [offAWorld.x, offAWorld.y, offAWorld.z],
        [offBWorld.x, offBWorld.y, offBWorld.z]
      );
    }
  }

  return defs;
}

/**
 * Update world-space endpoints `ca` (6 floats per collider) from current bone matrices.
 */
export function updateColliderEndpoints(
  defs: ColliderDef[],
  bones: THREE.Bone[],
  ca: Float32Array
): void {
  for (let i = 0; i < defs.length; i++) {
    const c = defs[i];
    const o = i * 6;
    const [ax, ay, az] = c.localOffsetA;
    const [bx, by, bz] = c.localOffsetB;
    _pa.set(ax, ay, az).applyMatrix4(bones[c.boneAIndex].matrixWorld);
    _pb.set(bx, by, bz).applyMatrix4(bones[c.boneBIndex].matrixWorld);
    ca[o] = _pa.x;
    ca[o + 1] = _pa.y;
    ca[o + 2] = _pa.z;
    ca[o + 3] = _pb.x;
    ca[o + 4] = _pb.y;
    ca[o + 5] = _pb.z;
  }
}
