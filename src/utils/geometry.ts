import { Point2, Point3 } from '../core/types';

/**
 * Rodrigues rotation vector [rx, ry, rz] -> 3x3 Rotation Matrix R (row-major length 9)
 */
export function rodriguesToMatrix(rvec: [number, number, number]): number[] {
  const [rx, ry, rz] = rvec;
  const theta = Math.hypot(rx, ry, rz);
  if (theta < 1e-12) {
    return [1, 0, 0, 0, 1, 0, 0, 0, 1];
  }
  const kx = rx / theta;
  const ky = ry / theta;
  const kz = rz / theta;
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  const v = 1 - c;

  return [
    c + kx * kx * v,
    kx * ky * v - kz * s,
    kx * kz * v + ky * s,
    ky * kx * v + kz * s,
    c + ky * ky * v,
    ky * kz * v - kx * s,
    kz * kx * v - ky * s,
    kz * ky * v + kx * s,
    c + kz * kz * v,
  ];
}

/**
 * 3x3 Rotation Matrix R -> Rodrigues vector [rx, ry, rz]
 */
export function matrixToRodrigues(R: number[]): [number, number, number] {
  const trace = R[0] + R[4] + R[8];
  const cosTheta = Math.max(-1, Math.min(1, (trace - 1) / 2));
  const theta = Math.acos(cosTheta);
  if (theta < 1e-8) {
    return [0, 0, 0];
  }
  const denom = 2 * Math.sin(theta);
  const rx = ((R[7] - R[5]) / denom) * theta;
  const ry = ((R[2] - R[6]) / denom) * theta;
  const rz = ((R[3] - R[1]) / denom) * theta;
  return [rx, ry, rz];
}

/**
 * Kannala-Brandt Fisheye Forward Projection:
 * World Point3 (mm) -> Camera Point3 -> Ideal Pinhole -> Fisheye Distorted Pixel [u, v]
 */
export function projectPointFisheye(
  ptWorld: Point3,
  rvec: [number, number, number],
  tvec: [number, number, number],
  intrinsic: {
    fx: number;
    fy: number;
    cx: number;
    cy: number;
    k1: number;
    k2: number;
    k3: number;
    k4: number;
  }
): { pixel: Point2; camPoint: Point3; pinholeNormalized: Point2 } {
  const R = rodriguesToMatrix(rvec);
  const [X, Y, Z] = ptWorld;
  const Xc = R[0] * X + R[1] * Y + R[2] * Z + tvec[0];
  const Yc = R[3] * X + R[4] * Y + R[5] * Z + tvec[1];
  const Zc = R[6] * X + R[7] * Y + R[8] * Z + tvec[2];

  const safeZ = Math.abs(Zc) < 1e-6 ? (Zc >= 0 ? 1e-6 : -1e-6) : Zc;
  const a = Xc / safeZ;
  const b = Yc / safeZ;
  const r = Math.hypot(a, b);
  const theta = Math.atan(r);
  const theta2 = theta * theta;
  const theta4 = theta2 * theta2;
  const theta6 = theta4 * theta2;
  const theta8 = theta4 * theta4;

  const thetaD =
    theta *
    (1 +
      intrinsic.k1 * theta2 +
      intrinsic.k2 * theta4 +
      intrinsic.k3 * theta6 +
      intrinsic.k4 * theta8);

  const scale = r > 1e-8 ? thetaD / r : 1.0;
  const xDist = a * scale;
  const yDist = b * scale;

  const u = intrinsic.fx * xDist + intrinsic.cx;
  const v = intrinsic.fy * yDist + intrinsic.cy;

  return {
    pixel: [u, v],
    camPoint: [Xc, Yc, Zc],
    pinholeNormalized: [a, b],
  };
}

/**
 * Kannala-Brandt Fisheye Inverse Undistortion (cv.fisheye.undistortPoints equivalent):
 * Distorted Pixel [u, v] -> Ideal Normalized Pinhole Coordinates [a, b] via Newton-Raphson
 */
export function undistortPointFisheye(
  pixel: Point2,
  intrinsic: {
    fx: number;
    fy: number;
    cx: number;
    cy: number;
    k1: number;
    k2: number;
    k3: number;
    k4: number;
  }
): Point2 {
  const xDist = (pixel[0] - intrinsic.cx) / intrinsic.fx;
  const yDist = (pixel[1] - intrinsic.cy) / intrinsic.fy;
  const thetaD = Math.hypot(xDist, yDist);

  if (thetaD < 1e-8) {
    return [0, 0];
  }

  let theta = thetaD;
  for (let iter = 0; iter < 15; iter++) {
    const t2 = theta * theta;
    const t4 = t2 * t2;
    const t6 = t4 * t2;
    const t8 = t4 * t4;
    const poly =
      1 +
      intrinsic.k1 * t2 +
      intrinsic.k2 * t4 +
      intrinsic.k3 * t6 +
      intrinsic.k4 * t8;
    const dPoly =
      1 +
      3 * intrinsic.k1 * t2 +
      5 * intrinsic.k2 * t4 +
      7 * intrinsic.k3 * t6 +
      9 * intrinsic.k4 * t8;
    const f = theta * poly - thetaD;
    if (Math.abs(f) < 1e-10) break;
    theta = theta - f / (Math.abs(dPoly) > 1e-8 ? dPoly : 1);
  }

  const r = Math.tan(Math.min(Math.max(theta, -1.48), 1.48));
  const scale = r / thetaD;
  return [xDist * scale, yDist * scale];
}

/**
 * Inverse projection from Distorted Pixel [u, v] to Ground Plane Z = 0 (world coordinates in mm)
 */
export function imagePointToGroundPlane(
  pixel: Point2,
  rvec: [number, number, number],
  tvec: [number, number, number],
  intrinsic: {
    fx: number;
    fy: number;
    cx: number;
    cy: number;
    k1: number;
    k2: number;
    k3: number;
    k4: number;
  }
): Point3 {
  const [xn, yn] = undistortPointFisheye(pixel, intrinsic);
  const R = rodriguesToMatrix(rvec);
  // Ray in camera frame: s * [xn, yn, 1]^T = R * [X, Y, 0]^T + tvec
  // Let H = [R_col0, R_col1, tvec], so s * [xn, yn, 1]^T = H * [X, Y, 1]^T
  // Actually: P_w = R^T * (s * [xn, yn, 1]^T - tvec), with P_w.z = 0
  // R^T row 2 is [R[2], R[5], R[8]]
  const r20 = R[2];
  const r21 = R[5];
  const r22 = R[8];
  const num = r20 * tvec[0] + r21 * tvec[1] + r22 * tvec[2];
  const den = r20 * xn + r21 * yn + r22 * 1.0;
  const s = Math.abs(den) > 1e-8 ? num / den : 1000;

  const dx = s * xn - tvec[0];
  const dy = s * yn - tvec[1];
  const dz = s * 1.0 - tvec[2];

  const X = R[0] * dx + R[3] * dy + R[6] * dz;
  const Y = R[1] * dx + R[4] * dy + R[7] * dz;
  return [X, Y, 0];
}
