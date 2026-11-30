export type Point2 = [number, number];
export type Point3 = [number, number, number];

export type CalibrationErrorCode =
  | 'DECODE_FAILED'
  | 'SIZE_MISMATCH'
  | 'CHESSBOARD_NOT_FOUND'
  | 'CORNER_SUBPIX_FAILED'
  | 'CALIBRATION_FAILED'
  | 'HIGH_REPROJECTION_ERROR';

export type ImageItemStatus = 'pending' | 'success' | 'failed' | 'excluded';

export interface ChessboardImageItem {
  id: string;
  name: string;
  hash: string;
  width: number;
  height: number;
  sizeBytes: number;
  dataUrl: string;
  status: ImageItemStatus;
  included: boolean;
  corners?: Point2[];
  reprojectedCorners?: Point2[];
  rms?: number;
  errorCode?: CalibrationErrorCode;
  errorMessage?: string;
  poseLabel?: string;
}

export interface IntrinsicConfig {
  boardCols: number; // default 8
  boardRows: number; // default 6
  squareSizeMm: number; // default 50
  subPixWindow: number; // default 5
  maxIterations: number; // default 30
  epsilon: number; // default 0.001
  rmsThresholdTotal: number; // default 0.5
  rmsThresholdSingle: number; // default 1.0
}

export interface IntrinsicResult {
  model: 'fisheye';
  imageWidth: number;
  imageHeight: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  k1: number;
  k2: number;
  k3: number;
  k4: number;
  rms: number;
  perImageRms: Record<string, number>;
  usedImageIds: string[];
  algorithm: 'opencv-fisheye-calibrate';
}

export interface ReprojectionPointError {
  pointIndex: number;
  world: Point3;
  image: Point2;
  projected: Point2;
  errorPixel: number;
  errorMm: number;
}

export interface ExtrinsicResult {
  rvec: [number, number, number];
  tvec: [number, number, number];
  rmsMm: number;
  rmsPixel: number;
  maxErrorPixel: number;
  maxErrorMm: number;
  orderValid: boolean;
  reprojectionErrors: ReprojectionPointError[];
  algorithm: 'fisheye-pnp' | 'undistort-pnp';
}

export interface TrajectoryConfig {
  frameCount: number; // 77 or 73
  targetModuleFrameCount: number; // e.g. 73 for sva-rvc check
  frameMismatchMode: 'interpolate' | 'keep';
  startAngle: number; // -1.0
  endAngle: number; // 1.0
  lengthMm: number; // 4000
  widthPx: number; // 18
  alphaLevels: number; // 16
  stepMm: number; // 10
  canvasWidth: number; // 1280 or 2301
  canvasHeight: number; // 720 or 1319
  trackWidthMm: number; // 1600
  wheelbaseMm: number; // 2700
  rearOffsetMm: number; // -1000
  colorHex: string; // #ffffff or #00f5d4 / #ffb703
  clipBottomTip: boolean;
  alignBaseline: boolean;
  baselineY: number;
  drawDistanceTicks: boolean;
}

export interface TrajectorySegment {
  start: number;
  end: number;
  b: number;
  g: number;
  r: number;
  a: number;
}

export interface TrajectoryRow {
  y: number;
  segments: TrajectorySegment[];
}

export interface TrajectoryFrame {
  index: number;
  steeringAngle: number;
  rows: TrajectoryRow[];
  segmentCount: number;
  outOfBoundsCount: number;
  bbox: {
    x0: number;
    x1: number;
    y0: number;
    y1: number;
  };
}

export interface TrajectoryFrameSummary {
  index: number;
  rows: number;
  segments: number;
  bbox: {
    x0: number;
    x1: number;
    y0: number;
    y1: number;
  };
}

export interface FramesJsonManifest {
  schemaVersion: 1;
  frameCount: number;
  canvas: {
    width: number;
    height: number;
  };
  frames: TrajectoryFrameSummary[];
}

export interface ProjectJsonSchema {
  schemaVersion: 1;
  projectName: string;
  createdAt: string;
  mirror: boolean;
  camera: {
    imageWidth: number;
    imageHeight: number;
    model: 'fisheye';
    intrinsic: {
      fx: number;
      fy: number;
      cx: number;
      cy: number;
    };
    distortion: {
      k1: number;
      k2: number;
      k3: number;
      k4: number;
    };
  };
  extrinsic: {
    rvec: [number, number, number];
    tvec: [number, number, number];
    worldPoints: Point3[];
    imagePoints: Point2[];
  };
  trajectory: {
    frameCount: number;
    startAngle: number;
    endAngle: number;
    lengthMm: number;
    widthPx: number;
    alphaLevels: number;
  };
}

export interface CornerResult {
  found: boolean;
  corners: Point2[];
  errorCode?: CalibrationErrorCode;
  errorMessage?: string;
}

export type WorkerRequest =
  | { type: 'init' }
  | {
      type: 'detectCorners';
      imageId: string;
      width: number;
      height: number;
      mirror: boolean;
      config: IntrinsicConfig;
      rgbaBuffer: ArrayBuffer;
    }
  | {
      type: 'calibrateIntrinsic';
      imageWidth: number;
      imageHeight: number;
      config: IntrinsicConfig;
      observations: Array<{ imageId: string; corners: Point2[] }>;
    }
  | {
      type: 'undistortPreview';
      imageId: string;
      width: number;
      height: number;
      intrinsic: IntrinsicResult;
      rgbaBuffer: ArrayBuffer;
    }
  | {
      type: 'calibrateExtrinsic';
      worldPoints: Point3[];
      imagePoints: Point2[];
      intrinsic: IntrinsicResult;
      algorithm: 'fisheye-pnp' | 'undistort-pnp';
    }
  | {
      type: 'generateTrajectory';
      config: TrajectoryConfig;
      intrinsic: IntrinsicResult;
      extrinsic: ExtrinsicResult;
    }
  | { type: 'encodeBin'; frames: TrajectoryFrame[] }
  | { type: 'verifyBin'; payload: ArrayBuffer; expectedFrames: TrajectoryFrame[] };

export type WorkerResponse =
  | { type: 'initialized'; backend: 'opencv-wasm' | 'fisheye-math-engine' }
  | { type: 'progress'; step: string; percent: number }
  | { type: 'cornerResult'; imageId: string; result: CornerResult }
  | { type: 'intrinsicResult'; result: IntrinsicResult }
  | { type: 'undistortResult'; imageId: string; width: number; height: number; rgbaBuffer: ArrayBuffer }
  | { type: 'extrinsicResult'; result: ExtrinsicResult }
  | { type: 'trajectoryResult'; frames: TrajectoryFrame[]; summaries: TrajectoryFrameSummary[] }
  | { type: 'binEncoded'; payload: ArrayBuffer; perFramePayloads: ArrayBuffer[] }
  | {
      type: 'binVerified';
      valid: boolean;
      totalBytes: number;
      frameCount: number;
      totalSegments: number;
      error?: string;
    }
  | { type: 'error'; code: string; message: string };
