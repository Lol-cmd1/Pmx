import * as THREE from 'three';
import { MotionMode } from './types';

export interface BiomechanicalRig {
  waist?: number;
  lower?: number;
  upper?: number;
  upperB?: number;
  upper2?: number;
  neck?: number;
  head?: number;
  shoulderL?: number;
  shoulderR?: number;
  armL?: number;
  armR?: number;
  elbowL?: number;
  elbowR?: number;
  thighL?: number;
  thighR?: number;
  kneeL?: number;
  kneeR?: number;
  ankleL?: number;
  ankleR?: number;
}

const _euler = new THREE.Euler(0, 0, 0, 'YXZ');
const _q = new THREE.Quaternion();

export function mapBiomechanicalRig(bones: THREE.Bone[]): BiomechanicalRig {
  const find = (re: RegExp) => {
    const idx = bones.findIndex((b) => re.test(b.name));
    return idx >= 0 ? idx : undefined;
  };
  return {
    waist: find(/^(腰|waist|グルーブ)$/i),
    lower: find(/^(下半身|lowerbody)$/i),
    upper: find(/^(上半身|upperbody)$/i),
    upperB: find(/^上半身b$/i),
    upper2: find(/^(上半身2|upperchest)$/i),
    neck: find(/^(首|neck)$/i),
    head: find(/^(頭|head)$/i),
    shoulderL: find(/^左肩$/i),
    shoulderR: find(/^右肩$/i),
    armL: find(/^左腕$/i),
    armR: find(/^右腕$/i),
    elbowL: find(/^左ひじ$/i),
    elbowR: find(/^右ひじ$/i),
    thighL: find(/^左足$/i),
    thighR: find(/^右足$/i),
    kneeL: find(/^左ひざ$/i),
    kneeR: find(/^右ひざ$/i),
    ankleL: find(/^左足首$/i),
    ankleR: find(/^右足首$/i),
  };
}

function addBoneRot(
  bones: THREE.Bone[],
  restBones: THREE.Quaternion[],
  idx: number | undefined,
  rx: number,
  ry: number,
  rz: number
): void {
  if (idx === undefined) return;
  const bone = bones[idx];
  const rest = restBones[idx];
  if (!bone || !rest) return;
  _euler.set(rx, ry, rz, 'YXZ');
  _q.setFromEuler(_euler);
  bone.quaternion.copy(rest).multiply(_q);
  bone.updateMatrix();
}

/**
 * Reset all non-physics skeletal pose bones back to `restBones` and apply
 * biomechanical articulation for each test motion mode.
 * Physics-driven bones (`chains`) will subsequently overwrite their own quaternions
 * in `stepBoneChains` while inheriting the animated parent transforms.
 */
export function applyProceduralMotion(
  mesh: THREE.SkinnedMesh,
  basePos: THREE.Vector3,
  rig: BiomechanicalRig,
  restBones: THREE.Quaternion[],
  mode: MotionMode,
  t: number,
  amp: number,
  upm: number
): void {
  const bones = mesh.skeleton.bones;
  // Restore non-simulated pose bones cleanly
  for (let i = 0; i < bones.length; i++) {
    if (restBones[i]) bones[i].quaternion.copy(restBones[i]);
  }

  mesh.position.copy(basePos);
  mesh.rotation.set(0, 0, 0);
  const s = upm * 0.15 * amp;

  if (mode === 'none') {
    mesh.updateMatrixWorld(true);
    return;
  }

  if (mode === 'sway') {
    const phase = t * 2.5;
    const sw = Math.sin(phase);
    const swLag = Math.sin(phase - 0.35);
    mesh.position.x += sw * s * 0.75;
    mesh.position.y -= Math.abs(sw) * s * 0.08;
    addBoneRot(bones, restBones, rig.lower, 0, sw * 0.08 * amp, -sw * 0.06 * amp);
    addBoneRot(bones, restBones, rig.upper, 0, -swLag * 0.06 * amp, swLag * 0.08 * amp);
    addBoneRot(bones, restBones, rig.upper2, 0, -swLag * 0.05 * amp, swLag * 0.07 * amp);
    addBoneRot(bones, restBones, rig.head, 0, swLag * 0.07 * amp, -swLag * 0.06 * amp);
    addBoneRot(bones, restBones, rig.armL, 0, 0, swLag * 0.1 * amp);
    addBoneRot(bones, restBones, rig.armR, 0, 0, swLag * 0.1 * amp);
  } else if (mode === 'spin') {
    const ang = t * 1.6 * amp;
    mesh.rotation.y = ang;
    // Slight upper body lean and arm counterbalance
    addBoneRot(bones, restBones, rig.upper2, 0.03 * amp, 0.06 * amp, 0);
    addBoneRot(bones, restBones, rig.armL, 0, 0, -0.1 * amp);
    addBoneRot(bones, restBones, rig.armR, 0, 0, 0.1 * amp);
  } else if (mode === 'hop') {
    // Smooth C2 hop cycle with knee flexion on contact (no discontinuous |sin| kink!)
    const cycle = (t * 2.2) % (Math.PI * 2);
    const lift = Math.max(0, Math.sin(cycle));
    const crouch = Math.max(0, -Math.sin(cycle));
    mesh.position.y += (lift * lift * 0.9 - crouch * 0.28) * s;
    const kneeFlex = crouch * 0.55 * amp;
    addBoneRot(bones, restBones, rig.thighL, -kneeFlex * 0.55, 0, 0);
    addBoneRot(bones, restBones, rig.thighR, -kneeFlex * 0.55, 0, 0);
    addBoneRot(bones, restBones, rig.kneeL, kneeFlex, 0, 0);
    addBoneRot(bones, restBones, rig.kneeR, kneeFlex, 0, 0);
    addBoneRot(bones, restBones, rig.ankleL, -kneeFlex * 0.45 + lift * 0.25 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.ankleR, -kneeFlex * 0.45 + lift * 0.25 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.upper, crouch * 0.12 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.armL, -lift * 0.22 * amp, 0, -0.08 * amp);
    addBoneRot(bones, restBones, rig.armR, -lift * 0.22 * amp, 0, 0.08 * amp);
  } else if (mode === 'idle') {
    // Subtle organic breathing + weight shift + micro head look
    const breath = Math.sin(t * 1.85);
    const sway = Math.sin(t * 0.85);
    mesh.position.y += breath * s * 0.04;
    mesh.position.x += sway * s * 0.09;
    addBoneRot(bones, restBones, rig.lower, 0, sway * 0.03 * amp, -sway * 0.03 * amp);
    addBoneRot(bones, restBones, rig.upper, breath * 0.025 * amp, -sway * 0.02 * amp, sway * 0.025 * amp);
    addBoneRot(bones, restBones, rig.upper2, breath * 0.04 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.shoulderL, 0, 0, -breath * 0.02 * amp);
    addBoneRot(bones, restBones, rig.shoulderR, 0, 0, breath * 0.02 * amp);
    addBoneRot(bones, restBones, rig.head, Math.sin(t * 1.1) * 0.04 * amp, Math.sin(t * 0.65) * 0.08 * amp, sway * 0.02 * amp);
  } else if (mode === 'walk') {
    // Articulated human walk cycle: pelvis bounce/yaw, counter-rotated torso, arm & leg stride
    const w = t * 4.4;
    const s1 = Math.sin(w);
    const c1 = Math.cos(w);
    const doubleBounce = -Math.cos(w * 2);

    mesh.position.y += (doubleBounce * 0.5 + 0.5) * s * 0.26;
    mesh.position.x += s1 * s * 0.14;

    // Pelvis list & yaw
    addBoneRot(bones, restBones, rig.lower, 0.03 * amp, s1 * 0.12 * amp, -c1 * 0.05 * amp);
    // Spine counter-rotation
    addBoneRot(bones, restBones, rig.upper, 0.04 * amp, -s1 * 0.09 * amp, c1 * 0.04 * amp);
    addBoneRot(bones, restBones, rig.upper2, 0.03 * amp, -s1 * 0.11 * amp, 0);
    // Head stabilization
    addBoneRot(bones, restBones, rig.neck, -0.02 * amp, s1 * 0.05 * amp, 0);
    addBoneRot(bones, restBones, rig.head, -0.02 * amp + doubleBounce * 0.02 * amp, s1 * 0.04 * amp, 0);

    // Opposite arm swing (notice inward/forward arc near torso!)
    const armSwing = 0.36 * amp;
    addBoneRot(bones, restBones, rig.armL, s1 * armSwing, 0, -0.04 * amp);
    addBoneRot(bones, restBones, rig.armR, -s1 * armSwing, 0, 0.04 * amp);
    addBoneRot(bones, restBones, rig.elbowL, -Math.max(0, -s1) * 0.35 * amp - 0.12 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.elbowR, -Math.max(0, s1) * 0.35 * amp - 0.12 * amp, 0, 0);

    // Leg stride + knee flexion during swing phase
    const legSwing = 0.42 * amp;
    addBoneRot(bones, restBones, rig.thighL, -s1 * legSwing, 0, 0);
    addBoneRot(bones, restBones, rig.thighR, s1 * legSwing, 0, 0);
    addBoneRot(bones, restBones, rig.kneeL, Math.max(0, c1) * 0.65 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.kneeR, Math.max(0, -c1) * 0.65 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.ankleL, s1 * 0.18 * amp, 0, 0);
    addBoneRot(bones, restBones, rig.ankleR, -s1 * 0.18 * amp, 0, 0);
  } else if (mode === 'jump') {
    // 1.8s cycle: 0..0.22 anticipation crouch, 0.22..0.72 parabolic flight, 0.72..1.0 landing compression & recovery
    const u = (t % 1.8) / 1.8;
    let yOff = 0;
    let knee = 0;
    let spinePitch = 0;
    let armPitch = 0;

    if (u < 0.22) {
      const p = Math.sin((u / 0.22) * Math.PI);
      yOff = -p * 0.38 * s;
      knee = p * 0.72 * amp;
      spinePitch = p * 0.24 * amp;
      armPitch = p * 0.45 * amp;
    } else if (u < 0.72) {
      const w = (u - 0.22) / 0.5;
      yOff = 4 * w * (1 - w) * s * 2.15;
      const tuck = Math.sin(w * Math.PI);
      knee = tuck * 0.28 * amp;
      spinePitch = -tuck * 0.08 * amp;
      armPitch = -tuck * 0.55 * amp;
    } else {
      const p = Math.sin(((u - 0.72) / 0.28) * Math.PI);
      yOff = -p * 0.46 * s;
      knee = p * 0.85 * amp;
      spinePitch = p * 0.3 * amp;
      armPitch = p * 0.35 * amp;
    }

    mesh.position.y += yOff;
    addBoneRot(bones, restBones, rig.thighL, -knee * 0.58, 0, 0);
    addBoneRot(bones, restBones, rig.thighR, -knee * 0.58, 0, 0);
    addBoneRot(bones, restBones, rig.kneeL, knee, 0, 0);
    addBoneRot(bones, restBones, rig.kneeR, knee, 0, 0);
    addBoneRot(bones, restBones, rig.ankleL, -knee * 0.42, 0, 0);
    addBoneRot(bones, restBones, rig.ankleR, -knee * 0.42, 0, 0);
    addBoneRot(bones, restBones, rig.upper, spinePitch, 0, 0);
    addBoneRot(bones, restBones, rig.upper2, spinePitch * 0.6, 0, 0);
    addBoneRot(bones, restBones, rig.head, -spinePitch * 0.5, 0, 0);
    addBoneRot(bones, restBones, rig.armL, armPitch, 0, -0.15 * amp);
    addBoneRot(bones, restBones, rig.armR, armPitch, 0, 0.15 * amp);
  }

  mesh.updateMatrixWorld(true);
}
