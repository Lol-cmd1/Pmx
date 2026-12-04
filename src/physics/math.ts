export interface ClosestSegmentResult {
  dist: number;
  t: number;
  cx: number;
  cy: number;
  cz: number;
}

/**
 * Closest point on 3D segment AB to point P.
 * Writes closest point into `out` when provided to avoid GC allocation.
 */
export function closestPointOnSegment(
  ax: number,
  ay: number,
  az: number,
  bx: number,
  by: number,
  bz: number,
  px: number,
  py: number,
  pz: number,
  out?: ClosestSegmentResult
): ClosestSegmentResult {
  const abx = bx - ax;
  const aby = by - ay;
  const abz = bz - az;
  const denom = abx * abx + aby * aby + abz * abz;
  let t = denom > 1e-12 ? ((px - ax) * abx + (py - ay) * aby + (pz - az) * abz) / denom : 0;
  if (t < 0) t = 0;
  else if (t > 1) t = 1;
  const cx = ax + abx * t;
  const cy = ay + aby * t;
  const cz = az + abz * t;
  const dist = Math.hypot(px - cx, py - cy, pz - cz);
  if (out) {
    out.dist = dist;
    out.t = t;
    out.cx = cx;
    out.cy = cy;
    out.cz = cz;
    return out;
  }
  return { dist, t, cx, cy, cz };
}

/**
 * Compute shortest-arc unit quaternion [x, y, z, w] rotating unit vector `from` to unit vector `to`.
 * Handles 180-degree antipodal vectors deterministically without NaN or sudden axis flips.
 */
export function shortestArcQuaternion(
  fx: number,
  fy: number,
  fz: number,
  tx: number,
  ty: number,
  tz: number,
  out: [number, number, number, number]
): [number, number, number, number] {
  const dot = fx * tx + fy * ty + fz * tz;
  if (dot < -0.999999) {
    // Pick deterministic orthogonal axis
    let ax = 0;
    let ay = -fz;
    let az = fy;
    if (Math.abs(fx) < 0.9) {
      ax = 0;
      ay = -fz;
      az = fy;
    } else {
      ax = -fz;
      ay = 0;
      az = fx;
    }
    const len = Math.hypot(ax, ay, az) || 1;
    out[0] = ax / len;
    out[1] = ay / len;
    out[2] = az / len;
    out[3] = 0;
    return out;
  }
  const cx = fy * tz - fz * ty;
  const cy = fz * tx - fx * tz;
  const cz = fx * ty - fy * tx;
  const w = 1 + dot;
  const len = Math.hypot(cx, cy, cz, w) || 1;
  out[0] = cx / len;
  out[1] = cy / len;
  out[2] = cz / len;
  out[3] = w / len;
  return out;
}

/**
 * Invert a 3x3 column-major matrix stored in `m[0..8]` into `out[0..8]`.
 * Returns true if invertible, false if singular (falls back to identity).
 */
export function invert3x3ColumnMajor(m: ArrayLike<number>, out: Float32Array, outOffset = 0): boolean {
  const a00 = m[0], a10 = m[1], a20 = m[2];
  const a01 = m[3], a11 = m[4], a21 = m[5];
  const a02 = m[6], a12 = m[7], a22 = m[8];

  const b01 = a22 * a11 - a12 * a21;
  const b11 = -a22 * a10 + a12 * a20;
  const b21 = a21 * a10 - a11 * a20;

  const det = a00 * b01 + a01 * b11 + a02 * b21;
  if (Math.abs(det) < 1e-10) {
    out[outOffset] = 1; out[outOffset + 1] = 0; out[outOffset + 2] = 0;
    out[outOffset + 3] = 0; out[outOffset + 4] = 1; out[outOffset + 5] = 0;
    out[outOffset + 6] = 0; out[outOffset + 7] = 0; out[outOffset + 8] = 1;
    return false;
  }
  const invDet = 1 / det;
  // Column-major output
  out[outOffset] = b01 * invDet;
  out[outOffset + 1] = b11 * invDet;
  out[outOffset + 2] = b21 * invDet;
  out[outOffset + 3] = (-a22 * a01 + a02 * a21) * invDet;
  out[outOffset + 4] = (a22 * a00 - a02 * a20) * invDet;
  out[outOffset + 5] = (-a21 * a00 + a01 * a20) * invDet;
  out[outOffset + 6] = (a12 * a01 - a02 * a11) * invDet;
  out[outOffset + 7] = (-a12 * a00 + a02 * a10) * invDet;
  out[outOffset + 8] = (a11 * a00 - a01 * a10) * invDet;
  return true;
}

/**
 * Solve one bidirectional XPBD distance constraint between points A and B.
 * `wA` and `wB` are inverse masses (0 = pinned/kinematic).
 * `compliance` = 0 for rigid link, > 0 for elastic stretch compliance.
 */
export function solveDistanceConstraintXPBD(
  pos: Float32Array,
  idxA: number,
  idxB: number,
  wA: number,
  wB: number,
  restLen: number,
  compliance: number,
  dt: number
): void {
  const wSum = wA + wB;
  if (wSum <= 1e-12) return;
  const ax = pos[idxA], ay = pos[idxA + 1], az = pos[idxA + 2];
  const bx = pos[idxB], by = pos[idxB + 1], bz = pos[idxB + 2];
  const dx = bx - ax;
  const dy = by - ay;
  const dz = bz - az;
  const dist = Math.hypot(dx, dy, dz);
  if (dist < 1e-9) return;
  const c = dist - restLen;
  const alpha = compliance / (dt * dt);
  const lambda = -c / (wSum + alpha);
  const nx = dx / dist;
  const ny = dy / dist;
  const nz = dz / dist;
  if (wA > 0) {
    pos[idxA] -= lambda * wA * nx;
    pos[idxA + 1] -= lambda * wA * ny;
    pos[idxA + 2] -= lambda * wA * nz;
  }
  if (wB > 0) {
    pos[idxB] += lambda * wB * nx;
    pos[idxB + 1] += lambda * wB * ny;
    pos[idxB + 2] += lambda * wB * nz;
  }
}

/**
 * Möller–Trumbore ray-triangle intersection returning distance `t` (> 0) or -1 if miss.
 * Optionally rejects back-facing triangles when `frontFaceOnly` is true.
 */
export function intersectRayTriangle(
  ox: number, oy: number, oz: number,
  dx: number, dy: number, dz: number,
  ax: number, ay: number, az: number,
  bx: number, by: number, bz: number,
  cx: number, cy: number, cz: number,
  frontFaceOnly = true
): number {
  const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
  const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
  if (frontFaceOnly) {
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    if (nx * dx + ny * dy + nz * dz >= 0) return -1;
  }
  const hx = dy * e2z - dz * e2y;
  const hy = dz * e2x - dx * e2z;
  const hz = dx * e2y - dy * e2x;
  const a = e1x * hx + e1y * hy + e1z * hz;
  if (a > -1e-7 && a < 1e-7) return -1;
  const f = 1 / a;
  const sx = ox - ax, sy = oy - ay, sz = oz - az;
  const u = f * (sx * hx + sy * hy + sz * hz);
  if (u < 0 || u > 1) return -1;
  const qx = sy * e1z - sz * e1y;
  const qy = sz * e1x - sx * e1z;
  const qz = sx * e1y - sy * e1x;
  const v = f * (dx * qx + dy * qy + dz * qz);
  if (v < 0 || u + v > 1) return -1;
  const t = f * (e2x * qx + e2y * qy + e2z * qz);
  return t > 1e-4 ? t : -1;
}
