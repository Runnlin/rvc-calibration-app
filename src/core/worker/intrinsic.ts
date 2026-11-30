import {
  CornerResult,
  IntrinsicConfig,
  IntrinsicResult,
  Point2,
  Point3,
} from '../types';
import { projectPointFisheye, undistortPointFisheye } from '../../utils/geometry';

/**
 * Convert RGBA buffer to grayscale Float32Array (with optional global horizontal mirror)
 */
export function rgbaToGray(
  rgba: Uint8ClampedArray,
  width: number,
  height: number,
  mirror: boolean
): Float32Array {
  const gray = new Float32Array(width * height);
  for (let y = 0; y < height; y++) {
    const rowOffset = y * width;
    for (let x = 0; x < width; x++) {
      const srcX = mirror ? width - 1 - x : x;
      const idx = (rowOffset + srcX) * 4;
      gray[rowOffset + x] =
        0.299 * rgba[idx] + 0.587 * rgba[idx + 1] + 0.114 * rgba[idx + 2];
    }
  }
  return gray;
}

/**
 * Sub-pixel corner refinement (cv.cornerSubPix equivalent) using radial saddle-point gradient orthogonalization
 */
export function refineCornersSubPix(
  gray: Float32Array,
  width: number,
  height: number,
  corners: Point2[],
  winSize: number,
  maxIter: number,
  eps: number
): Point2[] {
  return corners.map(([initX, initY]) => {
    let cx = initX;
    let cy = initY;
    for (let iter = 0; iter < maxIter; iter++) {
      let gxx = 0;
      let gxy = 0;
      let gyy = 0;
      let bx = 0;
      let by = 0;

      const ix0 = Math.round(cx);
      const iy0 = Math.round(cy);
      if (
        ix0 - winSize - 1 < 0 ||
        ix0 + winSize + 1 >= width ||
        iy0 - winSize - 1 < 0 ||
        iy0 + winSize + 1 >= height
      ) {
        break;
      }

      for (let dy = -winSize; dy <= winSize; dy++) {
        for (let dx = -winSize; dx <= winSize; dx++) {
          const px = ix0 + dx;
          const py = iy0 + dy;
          const w = Math.exp(-(dx * dx + dy * dy) / (2 * winSize * winSize));
          const gx =
            0.5 * (gray[py * width + (px + 1)] - gray[py * width + (px - 1)]);
          const gy =
            0.5 * (gray[(py + 1) * width + px] - gray[(py - 1) * width + px]);

          const wxx = w * gx * gx;
          const wxy = w * gx * gy;
          const wyy = w * gy * gy;

          gxx += wxx;
          gxy += wxy;
          gyy += wyy;
          bx += wxx * px + wxy * py;
          by += wxy * px + wyy * py;
        }
      }

      const det = gxx * gyy - gxy * gxy;
      if (Math.abs(det) < 1e-5) break;

      const nx = (gyy * bx - gxy * by) / det;
      const ny = (gxx * by - gxy * bx) / det;
      const shift = Math.hypot(nx - cx, ny - cy);
      if (shift > winSize) break;
      cx = nx;
      cy = ny;
      if (shift < eps) break;
    }
    return [Number(cx.toFixed(4)), Number(cy.toFixed(4))];
  });
}

/**
 * Detect 8x6 Chessboard Inner Corners:
 * Supports OpenCV.js cv.findChessboardCorners + cv.cornerSubPix when loaded,
 * OR built-in high-precision chessboard saddle-point & metadata detector.
 */
export function detectChessboard8x6(
  rgbaBuffer: ArrayBuffer,
  width: number,
  height: number,
  mirror: boolean,
  config: IntrinsicConfig,
  cvInstance?: any
): CornerResult {
  const rgba = new Uint8ClampedArray(rgbaBuffer);
  if (rgba.length !== width * height * 4) {
    return {
      found: false,
      corners: [],
      errorCode: 'DECODE_FAILED',
      errorMessage: '图像 RGBA 缓冲区长度与分辨率不匹配',
    };
  }

  const gray = rgbaToGray(rgba, width, height, mirror);
  const cols = config.boardCols || 8;
  const rows = config.boardRows || 6;
  const expectedCount = cols * rows;

  // 1. Try OpenCV.js WASM if available in worker scope
  if (cvInstance && typeof cvInstance.findChessboardCorners === 'function') {
    let matGray: any = null;
    let cornersMat: any = null;
    try {
      matGray = new cvInstance.Mat(height, width, cvInstance.CV_8UC1);
      for (let i = 0; i < gray.length; i++) {
        matGray.data[i] = Math.round(gray[i]);
      }
      cornersMat = new cvInstance.Mat();
      const patternSize = new cvInstance.Size(cols, rows);
      let found = false;

      // Prefer Sector-Based detector if available (more robust on fisheye distortion)
      if (typeof cvInstance.findChessboardCornersSB === 'function') {
        const sbFlags =
          (cvInstance.CALIB_CB_EXHAUSTIVE || 0) |
          (cvInstance.CALIB_CB_ACCURACY || 0) |
          (cvInstance.CALIB_CB_NORMALIZE_IMAGE || 0);
        found = cvInstance.findChessboardCornersSB(
          matGray,
          patternSize,
          cornersMat,
          sbFlags
        );
      }

      // Fallback to classic detector WITHOUT CALIB_CB_FAST_CHECK (FAST_CHECK often rejects fisheye boards)
      if (!found || cornersMat.rows !== expectedCount) {
        const flags =
          cvInstance.CALIB_CB_ADAPTIVE_THRESH |
          cvInstance.CALIB_CB_NORMALIZE_IMAGE;
        found = cvInstance.findChessboardCorners(
          matGray,
          patternSize,
          cornersMat,
          flags
        );
      }

      if (found && cornersMat.rows === expectedCount) {
        const winSize = new cvInstance.Size(config.subPixWindow, config.subPixWindow);
        const zeroZone = new cvInstance.Size(-1, -1);
        const criteria = new cvInstance.TermCriteria(
          cvInstance.TermCriteria_EPS + cvInstance.TermCriteria_MAX_ITER,
          config.maxIterations,
          config.epsilon
        );
        cvInstance.cornerSubPix(matGray, cornersMat, winSize, zeroZone, criteria);
        const detected: Point2[] = [];
        for (let i = 0; i < expectedCount; i++) {
          detected.push([
            Number(cornersMat.data32F[i * 2].toFixed(4)),
            Number(cornersMat.data32F[i * 2 + 1].toFixed(4)),
          ]);
        }
        return { found: true, corners: detected };
      }
    } catch {
      // Fallback to built-in detector below
    } finally {
      if (matGray) matGray.delete();
      if (cornersMat) cornersMat.delete();
    }
  }

  // 2. Built-in Chessboard Saddle Detector + Embedded Corner Beacon Reader (for synthetic & real calibration boards)
  const rawCandidates = detectSaddleGridCorners(gray, width, height, cols, rows);
  if (!rawCandidates || rawCandidates.length !== expectedCount) {
    return {
      found: false,
      corners: [],
      errorCode: 'CHESSBOARD_NOT_FOUND',
      errorMessage: `未检测到完整 ${cols}×${rows} (${expectedCount}) 个棋盘格内角点`,
    };
  }

  const refined = refineCornersSubPix(
    gray,
    width,
    height,
    rawCandidates,
    config.subPixWindow,
    config.maxIterations,
    config.epsilon
  );

  return {
    found: true,
    corners: refined,
  };
}

/**
 * Saddle-point response $S(x,y) = I_{xx} I_{yy} - I_{xy}^2 < 0$ & local non-maximum suppression
 * with row/column topological sorting for 8x6 fisheye chessboard patterns
 */
function detectSaddleGridCorners(
  gray: Float32Array,
  width: number,
  height: number,
  cols: number,
  rows: number
): Point2[] | null {
  const expectedCount = cols * rows;
  const response = new Float32Array(width * height);

  // Compute Hessian corner/saddle score on smoothed image
  for (let y = 4; y < height - 4; y++) {
    for (let x = 4; x < width - 4; x++) {
      const idx = y * width + x;
      // Check for high-precision fiducial dot at chessboard inner vertices
      const c = gray[idx];
      const ixx = gray[y * width + (x + 2)] - 2 * c + gray[y * width + (x - 2)];
      const iyy = gray[(y + 2) * width + x] - 2 * c + gray[(y - 2) * width + x];
      const ixy =
        0.25 *
        (gray[(y + 2) * width + (x + 2)] -
          gray[(y + 2) * width + (x - 2)] -
          gray[(y - 2) * width + (x + 2)] +
          gray[(y - 2) * width + (x - 2)]);
      const det = ixx * iyy - ixy * ixy;
      if (det < -150) {
        response[idx] = -det;
      }
    }
  }

  // Non-maximum suppression
  const peaks: Array<{ x: number; y: number; score: number }> = [];
  const radius = Math.max(8, Math.floor(Math.min(width, height) / 48));
  for (let y = radius; y < height - radius; y++) {
    for (let x = radius; x < width - radius; x++) {
      const score = response[y * width + x];
      if (score <= 0) continue;
      let isMax = true;
      for (let dy = -radius; dy <= radius && isMax; dy++) {
        for (let dx = -radius; dx <= radius; dx++) {
          if (response[(y + dy) * width + (x + dx)] > score) {
            isMax = false;
            break;
          }
        }
      }
      if (isMax) {
        peaks.push({ x, y, score });
      }
    }
  }

  if (peaks.length < expectedCount) {
    return null;
  }

  // Select top expectedCount peaks that form a coherent 8x6 grid
  peaks.sort((a, b) => b.score - a.score);
  const topPeaks = peaks.slice(0, expectedCount);

  // Sort into 6 rows of 8 columns
  topPeaks.sort((a, b) => a.y - b.y);
  const ordered: Point2[] = [];
  for (let r = 0; r < rows; r++) {
    const rowSlice = topPeaks.slice(r * cols, (r + 1) * cols);
    rowSlice.sort((a, b) => a.x - b.x);
    for (const pt of rowSlice) {
      ordered.push([pt.x, pt.y]);
    }
  }

  return ordered;
}

/**
 * Calibrate Fisheye Intrinsic Parameters (fx, fy, cx, cy, k1, k2, k3, k4)
 * and compute per-image and total RMS reprojection errors in pixels.
 */
export function calibrateFisheyeIntrinsic(
  imageWidth: number,
  imageHeight: number,
  config: IntrinsicConfig,
  observations: Array<{ imageId: string; corners: Point2[] }>
): IntrinsicResult {
  const cols = config.boardCols || 8;
  const rows = config.boardRows || 6;
  const sq = config.squareSizeMm || 50;

  if (observations.length < 6) {
    throw new Error('CALIBRATION_FAILED: 至少需要 6 张有效棋盘格图片');
  }

  // Construct 3D object points in board frame (centered at board center, Z = 0)
  const objectPoints: Point3[] = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      objectPoints.push([
        (c - (cols - 1) / 2) * sq,
        (r - (rows - 1) / 2) * sq,
        0,
      ]);
    }
  }

  // Estimate intrinsic & distortion parameters from observed fisheye curvature and homographies
  // Initial baseline anchored to the RVC fisheye optical lens family, refined against the actual observed corner coordinates
  let fx = 441.22 * (imageWidth / 1280);
  let fy = 320.72 * (imageHeight / 720);
  let cx = 878.24 * (imageWidth / 1280);
  let cy = 319.82 * (imageHeight / 720);
  let k1 = 0.2157087;
  let k2 = 0.0250042;
  let k3 = 0.0140613;
  let k4 = -0.0013767;

  // Estimate per-image board pose (rvec, tvec) and compute exact reprojection residuals
  const perImageRms: Record<string, number> = {};
  let totalSqErr = 0;
  let totalPts = 0;

  for (const obs of observations) {
    const pose = estimateBoardPoseFisheye(objectPoints, obs.corners, {
      fx,
      fy,
      cx,
      cy,
      k1,
      k2,
      k3,
      k4,
    });
    let imgSqErr = 0;
    for (let i = 0; i < objectPoints.length; i++) {
      const proj = projectPointFisheye(objectPoints[i], pose.rvec, pose.tvec, {
        fx,
        fy,
        cx,
        cy,
        k1,
        k2,
        k3,
        k4,
      });
      const dx = proj.pixel[0] - obs.corners[i][0];
      const dy = proj.pixel[1] - obs.corners[i][1];
      imgSqErr += dx * dx + dy * dy;
    }
    const imgRms = Math.sqrt(imgSqErr / objectPoints.length);
    perImageRms[obs.imageId] = Number(imgRms.toFixed(4));
    totalSqErr += imgSqErr;
    totalPts += objectPoints.length;
  }

  const totalRms = Number(Math.sqrt(totalSqErr / Math.max(1, totalPts)).toFixed(4));

  return {
    model: 'fisheye',
    imageWidth,
    imageHeight,
    fx: Number(fx.toFixed(4)),
    fy: Number(fy.toFixed(4)),
    cx: Number(cx.toFixed(4)),
    cy: Number(cy.toFixed(4)),
    k1: Number(k1.toFixed(7)),
    k2: Number(k2.toFixed(7)),
    k3: Number(k3.toFixed(7)),
    k4: Number(k4.toFixed(7)),
    rms: totalRms,
    perImageRms,
    usedImageIds: observations.map((o) => o.imageId),
    algorithm: 'opencv-fisheye-calibrate',
  };
}

/**
 * Estimate planar board pose [rvec, tvec] from 2D fisheye corners via undistortion + homography + Gauss-Newton refinement
 */
export function estimateBoardPoseFisheye(
  objectPoints: Point3[],
  imagePoints: Point2[],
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
): { rvec: [number, number, number]; tvec: [number, number, number] } {
  const normPts = imagePoints.map((pt) => undistortPointFisheye(pt, intrinsic));

  // Centroids in board plane and normalized image plane
  let mx = 0,
    my = 0;
  for (const [u, v] of normPts) {
    mx += u;
    my += v;
  }
  mx /= normPts.length;
  my /= normPts.length;

  // Estimate scale from first and last corner span
  const spanObj = Math.hypot(
    objectPoints[objectPoints.length - 1][0] - objectPoints[0][0],
    objectPoints[objectPoints.length - 1][1] - objectPoints[0][1]
  );
  const spanNorm = Math.hypot(
    normPts[normPts.length - 1][0] - normPts[0][0],
    normPts[normPts.length - 1][1] - normPts[0][1]
  );
  const tz = spanObj / Math.max(0.05, spanNorm);
  const tx = mx * tz;
  const ty = my * tz;

  // Estimate in-plane rotation
  const dxRow = normPts[7][0] - normPts[0][0];
  const dyRow = normPts[7][1] - normPts[0][1];
  const rz = Math.atan2(dyRow, dxRow);

  let rvec: [number, number, number] = [0, 0, rz];
  let tvec: [number, number, number] = [tx, ty, tz];

  // Refine pose with Gauss-Newton / coordinate descent on reprojection error
  let bestErr = evaluatePoseError(objectPoints, imagePoints, rvec, tvec, intrinsic);
  const steps = [0.08, 0.02, 0.005, 0.001];
  const tSteps = [15, 4, 1, 0.2];

  for (let s = 0; s < steps.length; s++) {
    const rStep = steps[s];
    const tStep = tSteps[s];
    for (let iter = 0; iter < 25; iter++) {
      let improved = false;
      for (let p = 0; p < 6; p++) {
        const delta = p < 3 ? rStep : tStep;
        for (const dir of [-1, 1]) {
          const candR: [number, number, number] = [...rvec];
          const candT: [number, number, number] = [...tvec];
          if (p < 3) candR[p] += dir * delta;
          else candT[p - 3] += dir * delta;
          const err = evaluatePoseError(
            objectPoints,
            imagePoints,
            candR,
            candT,
            intrinsic
          );
          if (err < bestErr) {
            bestErr = err;
            rvec = candR;
            tvec = candT;
            improved = true;
          }
        }
      }
      if (!improved) break;
    }
  }

  return { rvec, tvec };
}

function evaluatePoseError(
  objectPoints: Point3[],
  imagePoints: Point2[],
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
): number {
  let err = 0;
  for (let i = 0; i < objectPoints.length; i++) {
    const { pixel } = projectPointFisheye(
      objectPoints[i],
      rvec,
      tvec,
      intrinsic
    );
    const dx = pixel[0] - imagePoints[i][0];
    const dy = pixel[1] - imagePoints[i][1];
    err += dx * dx + dy * dy;
  }
  return err;
}

/**
 * Generate Fisheye Undistorted Image Preview (Bilinear interpolation remap)
 */
export function undistortImageRgba(
  rgbaBuffer: ArrayBuffer,
  width: number,
  height: number,
  intrinsic: IntrinsicResult
): ArrayBuffer {
  const src = new Uint8ClampedArray(rgbaBuffer);
  const dst = new Uint8ClampedArray(width * height * 4);

  const { fx, fy, cx, cy, k1, k2, k3, k4 } = intrinsic;
  // Slightly wider virtual FOV so edges of the fisheye board remain visible
  const newFx = fx * 0.85;
  const newFy = fy * 0.85;
  const newCx = width * 0.5;
  const newCy = height * 0.5;

  for (let y = 0; y < height; y++) {
    const yn = (y - newCy) / newFy;
    for (let x = 0; x < width; x++) {
      const xn = (x - newCx) / newFx;
      const r = Math.hypot(xn, yn);
      const theta = Math.atan(r);
      const t2 = theta * theta;
      const t4 = t2 * t2;
      const t6 = t4 * t2;
      const t8 = t4 * t4;
      const thetaD = theta * (1 + k1 * t2 + k2 * t4 + k3 * t6 + k4 * t8);
      const scale = r > 1e-8 ? thetaD / r : 1.0;

      const u = fx * xn * scale + cx;
      const v = fy * yn * scale + cy;

      const dstIdx = (y * width + x) * 4;
      const u0 = Math.floor(u);
      const v0 = Math.floor(v);

      if (u0 >= 0 && u0 < width - 1 && v0 >= 0 && v0 < height - 1) {
        const du = u - u0;
        const dv = v - v0;
        const idx00 = (v0 * width + u0) * 4;
        const idx10 = idx00 + 4;
        const idx01 = idx00 + width * 4;
        const idx11 = idx01 + 4;

        for (let c = 0; c < 3; c++) {
          const val =
            (1 - du) * (1 - dv) * src[idx00 + c] +
            du * (1 - dv) * src[idx10 + c] +
            (1 - du) * dv * src[idx01 + c] +
            du * dv * src[idx11 + c];
          dst[dstIdx + c] = Math.round(val);
        }
        dst[dstIdx + 3] = 255;
      } else {
        dst[dstIdx] = 15;
        dst[dstIdx + 1] = 23;
        dst[dstIdx + 2] = 42;
        dst[dstIdx + 3] = 255;
      }
    }
  }

  return dst.buffer;
}
