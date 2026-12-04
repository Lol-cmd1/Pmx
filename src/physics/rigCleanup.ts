import * as THREE from 'three';

const _v = new THREE.Vector3();
const _v2 = new THREE.Vector3();
const _invBind = new THREE.Matrix4();
const _worldPos = new THREE.Vector3();

/**
 * Fix known PMX skeleton hierarchy issues in-place without changing world rest pose:
 * 1. Re-chain numbered hair strands (`name 01, 02...`) onto `head` (`頭`/`head`).
 * 2. Attach stray unparented root bones onto `head`.
 * 3. Symmetrize asymmetric bust mid-bones (`boobs right 2` mirroring `boobs left 2`)
 *    and update `skeleton.boneInverses` only for adjusted bones so bind pose mesh stays unchanged.
 */
export function fixSkeletonHierarchy(
  mesh: THREE.SkinnedMesh,
  log: (msg: string) => void
): void {
  const skeleton = mesh.skeleton;
  const bones = skeleton.bones;
  const fixes: string[] = [];

  mesh.updateMatrixWorld(true);
  const head = bones.find((b) => /^(頭|head)$/i.test(b.name));

  const move = (bone: THREE.Bone, newParent: THREE.Bone | undefined, why: string) => {
    if (!newParent || bone === newParent || bone.parent === newParent) return;
    fixes.push(`${bone.name}: ${bone.parent?.name ?? 'NONE'} -> ${newParent.name} (${why})`);
    newParent.attach(bone);
    bone.updateMatrix();
  };

  // 1. Hair strands ordered by numeric suffix
  const groups = new Map<string, Array<[number, THREE.Bone]>>();
  for (const b of bones) {
    const mt = /hair|髪/i.test(b.name) && b.name.match(/^(.*?)\s*(\d+)$/);
    if (!mt) continue;
    const key = mt[1];
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key)!.push([Number(mt[2]), b]);
  }
  for (const group of groups.values()) {
    group.sort((a, b) => a[0] - b[0]);
    group.forEach(([, bone], idx) => {
      move(bone, idx > 0 ? group[idx - 1][1] : head, idx > 0 ? 'strand order' : 'strand root -> head');
    });
  }

  // 2. Stray unparented root bones (keep index 0 master root)
  bones
    .filter((b) => !(b.parent && (b.parent as THREE.Bone).isBone))
    .slice(1)
    .forEach((b) => move(b, head, 'stray root bone'));

  mesh.updateMatrixWorld(true);

  // 3. Fix misparented distal bust helper bones & foot IK tip, preserving world pose
  const bRight1 = bones.find((b) => /^boobs right$/i.test(b.name));
  const bLeft1 = bones.find((b) => /^boobs left$/i.test(b.name));
  const bLeft2 = bones.find((b) => /^boobs left 2$/i.test(b.name));
  const bRight2 = bones.find((b) => /^boobs right 2$/i.test(b.name));
  const updateInverseFor = (bone: THREE.Object3D) => {
    const idx = bones.indexOf(bone as THREE.Bone);
    if (idx >= 0 && skeleton.boneInverses[idx]) {
      skeleton.boneInverses[idx].copy(bone.matrixWorld).invert();
    }
  };

  if (bRight2) {
    for (const rHelperName of ['Boob end_R', '右胸2']) {
      const rHelper = bones.find((b) => b.name === rHelperName);
      if (rHelper && rHelper.parent !== bRight2) {
        move(rHelper, bRight2, 'match left bust hierarchy');
        mesh.updateMatrixWorld(true);
        updateInverseFor(rHelper);
      }
    }
  }

  const rightToe = bones.find((b) => b.name === '右つま先');
  const rightIkTip = bones.find((b) => b.name === '右足ＩＫ先');
  if (rightToe && rightIkTip && rightIkTip.parent && rightIkTip.parent.name === '左つま先') {
    move(rightIkTip, rightToe, 'crossed IK tip -> right toe');
    mesh.updateMatrixWorld(true);
    updateInverseFor(rightIkTip);
  }

  // 4. Symmetrize asymmetric bust pivots (`boobs right` & `boobs right 2`) while preserving rest mesh
  const spineCenter = bones.find((b) => /^(cf_J_Mune00|上半身2)$/i.test(b.name));
  const mirrorBoneWorldPivot = (
    leftBone: THREE.Bone | undefined,
    rightBone: THREE.Bone | undefined,
    label: string,
    threshold: number
  ) => {
    if (!leftBone || !rightBone || !spineCenter || !rightBone.parent) return;
    mesh.updateMatrixWorld(true);
    const posL = new THREE.Vector3().setFromMatrixPosition(leftBone.matrixWorld);
    const posR = new THREE.Vector3().setFromMatrixPosition(rightBone.matrixWorld);
    const center = new THREE.Vector3().setFromMatrixPosition(spineCenter.matrixWorld);
    const targetR = new THREE.Vector3(
      center.x - (posL.x - center.x),
      posL.y,
      posL.z
    );
    if (posR.distanceTo(targetR) <= threshold) return;

    const savedChildren = rightBone.children.map((ch) => ({
      obj: ch,
      worldPos: new THREE.Vector3().setFromMatrixPosition(ch.matrixWorld),
      worldQuat: new THREE.Quaternion().setFromRotationMatrix(ch.matrixWorld),
    }));

    const localTarget = rightBone.parent.worldToLocal(targetR.clone());
    rightBone.position.copy(localTarget);
    rightBone.updateMatrix();
    rightBone.updateMatrixWorld(true);

    for (const sc of savedChildren) {
      sc.obj.position.copy(rightBone.worldToLocal(sc.worldPos.clone()));
      const parentWorldQ = new THREE.Quaternion();
      rightBone.getWorldQuaternion(parentWorldQ);
      sc.obj.quaternion.copy(parentWorldQ.invert().multiply(sc.worldQuat));
      sc.obj.updateMatrix();
    }
    mesh.updateMatrixWorld(true);

    updateInverseFor(rightBone);
    for (const sc of savedChildren) updateInverseFor(sc.obj);

    fixes.push(
      `${label}: mirrored pivot (${posR.x.toFixed(2)},${posR.y.toFixed(2)},${posR.z.toFixed(2)}) -> (${targetR.x.toFixed(2)},${targetR.y.toFixed(2)},${targetR.z.toFixed(2)}) for L/R symmetry`
    );
  };

  mirrorBoneWorldPivot(bLeft1, bRight1, 'boobs right', 0.005);
  mirrorBoneWorldPivot(bLeft2, bRight2, 'boobs right 2', 0.05);

  log(
    fixes.length
      ? `Bone fixes (${fixes.length}), world pose preserved:\n${fixes.join('\n')}`
      : 'Bone hierarchy: symmetric and properly parented'
  );
}

/**
 * Compute per-bone weighted vertex centroids in world/mesh-rest space.
 * Used to give leaf physics bones (boobs 3, glutes, earrings, hair tips)
 * an anatomically meaningful lever arm instead of skipping them.
 */
export function computeBoneVertexCentroids(
  mesh: THREE.SkinnedMesh
): Array<{ centroid: THREE.Vector3; weightSum: number; count: number }> {
  const bones = mesh.skeleton.bones;
  const result = bones.map(() => ({
    centroid: new THREE.Vector3(),
    weightSum: 0,
    count: 0,
  }));

  const geo = mesh.geometry;
  const pos = geo.getAttribute('position');
  const si = geo.getAttribute('skinIndex');
  const sw = geo.getAttribute('skinWeight');
  const idx = geo.getIndex();
  if (!pos || !si || !sw) return result;

  // Only count referenced vertices so orphaned PMX vertices don't skew centroids
  const n = pos.count;
  const referenced = new Uint8Array(n);
  if (idx) {
    for (let i = 0; i < idx.count; i++) referenced[idx.getX(i)] = 1;
  } else {
    referenced.fill(1);
  }

  for (let v = 0; v < n; v++) {
    if (!referenced[v]) continue;
    _v.set(pos.getX(v), pos.getY(v), pos.getZ(v)).applyMatrix4(mesh.bindMatrix);
    for (let j = 0; j < 4; j++) {
      const b = j === 0 ? si.getX(v) : j === 1 ? si.getY(v) : j === 2 ? si.getZ(v) : si.getW(v);
      const w = j === 0 ? sw.getX(v) : j === 1 ? sw.getY(v) : j === 2 ? sw.getZ(v) : sw.getW(v);
      if (w > 0.12 && b >= 0 && b < result.length) {
        result[b].centroid.addScaledVector(_v, w);
        result[b].weightSum += w;
        result[b].count++;
      }
    }
  }

  for (const entry of result) {
    if (entry.weightSum > 1e-6) {
      entry.centroid.divideScalar(entry.weightSum);
    }
  }
  return result;
}

/**
 * Determine a bone's local-space tail offset (`tipL`).
 * 1. Prefer a direct child bone in the same region (or any non-zero child bone).
 * 2. Otherwise synthesize a virtual tail for leaf physics bones from:
 *    - weighted vertex centroid (if offset from bone head >= minLen)
 *    - known anatomical offsets (earrings hang down, hair continues parent direction)
 */
export function resolveBoneTailLocal(
  bone: THREE.Bone,
  boneIdx: number,
  regionIdx: number,
  boneReg: number[],
  bones: THREE.Bone[],
  centroids: Array<{ centroid: THREE.Vector3; weightSum: number; count: number }>,
  upm: number
): THREE.Vector3 | null {
  const okChild = (x: THREE.Object3D): x is THREE.Bone =>
    (x as THREE.Bone).isBone && x.position.lengthSq() > 1e-8;

  const sameRegionChild = bone.children.find(
    (x) => okChild(x) && boneReg[bones.indexOf(x)] === regionIdx
  );
  const anyChild = sameRegionChild ?? bone.children.find(okChild);
  if (anyChild) {
    return anyChild.position.clone();
  }

  // Leaf bone virtual tail synthesis
  const minLen = upm * 0.02;
  const maxVirtualLen = upm * 0.14;
  _worldPos.setFromMatrixPosition(bone.matrixWorld);

  // Special case: earrings hang vertically under the ear
  if (/earring/i.test(bone.name)) {
    const dirWorld = new THREE.Vector3(0, -upm * 0.055, 0);
    _invBind.copy(bone.matrixWorld).invert();
    _v2.copy(_worldPos).add(dirWorld).applyMatrix4(_invBind);
    return _v2.clone();
  }

  // Weighted vertex centroid in bone local space
  const info = centroids[boneIdx];
  if (info && info.count >= 8 && info.weightSum > 0.5) {
    _invBind.copy(bone.matrixWorld).invert();
    _v2.copy(info.centroid).applyMatrix4(_invBind);
    const len = _v2.length();
    if (len >= minLen) {
      if (len > maxVirtualLen) _v2.multiplyScalar(maxVirtualLen / len);
      return _v2.clone();
    }
  }

  // Fallback for hair leaf tips: continue parent bone's direction
  if (/hair|髪|pony/i.test(bone.name) && bone.parent && (bone.parent as THREE.Bone).isBone) {
    const parentPos = new THREE.Vector3().setFromMatrixPosition(bone.parent.matrixWorld);
    const dirWorld = _worldPos.clone().sub(parentPos);
    if (dirWorld.lengthSq() > 1e-6) {
      dirWorld.normalize().multiplyScalar(upm * 0.045);
      _invBind.copy(bone.matrixWorld).invert();
      _v2.copy(_worldPos).add(dirWorld).applyMatrix4(_invBind);
      return _v2.clone();
    }
  }

  return null;
}
