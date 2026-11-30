import {
  ExtrinsicResult,
  FramesJsonManifest,
  IntrinsicResult,
  Point2,
  Point3,
  ProjectJsonSchema,
  TrajectoryConfig,
  TrajectoryFrameSummary,
} from './types';

export function buildProjectJson(
  projectName: string,
  mirror: boolean,
  intrinsic: IntrinsicResult,
  extrinsic: ExtrinsicResult,
  worldPoints: Point3[],
  imagePoints: Point2[],
  trajectory: TrajectoryConfig
): ProjectJsonSchema {
  return {
    schemaVersion: 1,
    projectName,
    createdAt: new Date().toISOString(),
    mirror,
    camera: {
      imageWidth: intrinsic.imageWidth,
      imageHeight: intrinsic.imageHeight,
      model: 'fisheye',
      intrinsic: {
        fx: intrinsic.fx,
        fy: intrinsic.fy,
        cx: intrinsic.cx,
        cy: intrinsic.cy,
      },
      distortion: {
        k1: intrinsic.k1,
        k2: intrinsic.k2,
        k3: intrinsic.k3,
        k4: intrinsic.k4,
      },
    },
    extrinsic: {
      rvec: extrinsic.rvec,
      tvec: extrinsic.tvec,
      worldPoints,
      imagePoints,
    },
    trajectory: {
      frameCount: trajectory.frameCount,
      startAngle: trajectory.startAngle,
      endAngle: trajectory.endAngle,
      lengthMm: trajectory.lengthMm,
      widthPx: trajectory.widthPx,
      alphaLevels: trajectory.alphaLevels,
    },
  };
}

export function buildFramesJsonManifest(
  width: number,
  height: number,
  summaries: TrajectoryFrameSummary[]
): FramesJsonManifest {
  return {
    schemaVersion: 1,
    frameCount: summaries.length,
    canvas: { width, height },
    frames: summaries,
  };
}

/**
 * Generate Desay SV compatible `calibration_params_decrypt.xml` / `calibration_params.xml`
 */
export function buildCalibrationParamsXml(
  intrinsic: IntrinsicResult,
  extrinsic?: ExtrinsicResult
): string {
  const extBlock = extrinsic
    ? `\n    <!--output params--></output params-->
    <rear_rvec1>${extrinsic.rvec[0].toFixed(12)}</rear_rvec1>
    <rear_rvec2>${extrinsic.rvec[1].toFixed(12)}</rear_rvec2>
    <rear_rvec3>${extrinsic.rvec[2].toFixed(12)}</rear_rvec3>
    <rear_tvec1>${extrinsic.tvec[0].toFixed(10)}</rear_tvec1>
    <rear_tvec2>${extrinsic.tvec[1].toFixed(10)}</rear_tvec2>
    <rear_tvec3>${extrinsic.tvec[2].toFixed(10)}</rear_tvec3>`
    : '';

  return `<?xml version="1.0"?>
<calibration_params>
    <!--input params--></input params-->
    <fx>${intrinsic.fx.toFixed(12)}</fx>
    <fy>${intrinsic.fy.toFixed(12)}</fy>
    <cx>${intrinsic.cx.toFixed(12)}</cx>
    <cy>${intrinsic.cy.toFixed(12)}</cy>
    <k1>${intrinsic.k1.toFixed(12)}</k1>
    <k2>${intrinsic.k2.toFixed(12)}</k2>
    <k3>${intrinsic.k3.toFixed(12)}</k3>
    <k4>${intrinsic.k4.toFixed(12)}</k4>${extBlock}
</calibration_params>
`;
}

/**
 * Generate `world_coordination.xml` matching manual_calib.exe format
 */
export function buildWorldCoordinationXml(worldPoints: Point3[]): string {
  const lines = worldPoints
    .slice(0, 9)
    .map(
      (pt, idx) =>
        `        <x${idx}>${pt[0]}</x${idx}><y${idx}>${pt[1]}</y${idx}>`
    )
    .join('\n');
  return `<?xml version="1.0"?>
<calib_pattern>
    <type>0</type>
    <rear>
        <!--unit: mm-->
${lines}
    </rear>
</calib_pattern>
`;
}

/**
 * Generate `image_coordination.xml` matching manual_calib.exe format
 */
export function buildImageCoordinationXml(imagePoints: Point2[]): string {
  const lines = imagePoints
    .slice(0, 9)
    .map(
      (pt, idx) =>
        `        <x${idx}>${pt[0].toFixed(2)}</x${idx}><y${idx}>${pt[1].toFixed(2)}</y${idx}>`
    )
    .join('\n');
  return `<?xml version="1.0"?>
<image_pattern>
    <rear>
        <!--unit: pixel-->
${lines}
    </rear>
</image_pattern>
`;
}
