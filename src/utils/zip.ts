import JSZip from 'jszip';
import {
  ExtrinsicResult,
  IntrinsicResult,
  Point2,
  Point3,
  TrajectoryConfig,
  TrajectoryFrame,
  TrajectoryFrameSummary,
} from '../core/types';
import {
  buildCalibrationParamsXml,
  buildFramesJsonManifest,
  buildImageCoordinationXml,
  buildProjectJson,
  buildWorldCoordinationXml,
} from '../core/schema';
import {
  encodeFramesToBin,
  parseAndVerifyTrajBin,
} from '../core/worker/trajectory';

/**
 * Render a TrajectoryFrame to a transparent PNG Blob via OffscreenCanvas / HTMLCanvasElement
 */
export async function renderFrameToPngBlob(
  frame: TrajectoryFrame,
  width: number,
  height: number
): Promise<Blob> {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext('2d')!;
  const imgData = ctx.createImageData(width, height);
  const data = imgData.data;

  for (const row of frame.rows) {
    if (row.y < 0 || row.y >= height) continue;
    for (const seg of row.segments) {
      const xStart = Math.max(0, seg.start);
      const xEnd = Math.min(width - 1, seg.end);
      for (let x = xStart; x <= xEnd; x++) {
        const idx = (row.y * width + x) * 4;
        data[idx] = seg.r;
        data[idx + 1] = seg.g;
        data[idx + 2] = seg.b;
        data[idx + 3] = seg.a;
      }
    }
  }

  ctx.putImageData(imgData, 0, 0);
  return new Promise<Blob>((resolve, reject) => {
    canvas.toBlob((blob) => {
      if (blob) resolve(blob);
      else reject(new Error('PNG 编码失败'));
    }, 'image/png');
  });
}

/**
 * Build full RVC Trajectory & Calibration ZIP package following Section 7.1
 * plus Desay SV `monoview_rearData.bin` and XML compatibility files.
 */
export async function exportFullTrajectoryZip(params: {
  projectName: string;
  mirror: boolean;
  intrinsic: IntrinsicResult;
  extrinsic: ExtrinsicResult;
  worldPoints: Point3[];
  imagePoints: Point2[];
  trajectoryConfig: TrajectoryConfig;
  frames: TrajectoryFrame[];
  summaries: TrajectoryFrameSummary[];
  onProgress?: (msg: string, percent: number) => void;
}): Promise<{
  zipBlob: Blob;
  fileName: string;
  roundTripPassed: boolean;
  totalBinBytes: number;
}> {
  const {
    projectName,
    mirror,
    intrinsic,
    extrinsic,
    worldPoints,
    imagePoints,
    trajectoryConfig,
    frames,
    summaries,
    onProgress,
  } = params;

  onProgress?.('正在编码 BIN 数据并执行 Round-Trip 校验...', 10);
  const { combinedBuffer, perFrameBuffers } = encodeFramesToBin(frames);
  const verifyResult = parseAndVerifyTrajBin(
    combinedBuffer,
    frames,
    trajectoryConfig.canvasWidth,
    trajectoryConfig.canvasHeight
  );

  if (!verifyResult.valid) {
    throw new Error(`BIN Round-Trip 校验未通过: ${verifyResult.error}`);
  }

  const zip = new JSZip();

  // 1. project.json
  const projectJson = buildProjectJson(
    projectName,
    mirror,
    intrinsic,
    extrinsic,
    worldPoints,
    imagePoints,
    trajectoryConfig
  );
  zip.file('project.json', JSON.stringify(projectJson, null, 2));

  // 2. calibration/ directory
  const calibFolder = zip.folder('calibration')!;
  calibFolder.file('intrinsic.json', JSON.stringify(intrinsic, null, 2));
  calibFolder.file('extrinsic.json', JSON.stringify(extrinsic, null, 2));
  calibFolder.file(
    'calibration_report.json',
    JSON.stringify(
      {
        generatedAt: new Date().toISOString(),
        intrinsicRmsPx: intrinsic.rms,
        intrinsicPassed: intrinsic.rms <= 0.5,
        extrinsicRmsPx: extrinsic.rmsPixel,
        extrinsicRmsMm: extrinsic.rmsMm,
        extrinsicPassed: extrinsic.rmsPixel <= 2.0 || extrinsic.rmsMm <= 2.0,
        binRoundTripVerified: verifyResult.valid,
        totalFrames: frames.length,
        totalBinBytes: verifyResult.totalBytes,
        totalSegments: verifyResult.totalSegments,
      },
      null,
      2
    )
  );
  // Also include legacy XML files for compatibility with fisheye_calibrate_img.exe / manual_calib.exe / TrajPlatform.exe
  calibFolder.file(
    'calibration_params_decrypt.xml',
    buildCalibrationParamsXml(intrinsic, extrinsic)
  );
  calibFolder.file(
    'world_coordination.xml',
    buildWorldCoordinationXml(worldPoints)
  );
  calibFolder.file(
    'image_coordination.xml',
    buildImageCoordinationXml(imagePoints)
  );

  // 3. bin/ directory (per-frame traj_XXX.bin + combined monoview_rearData.bin)
  const binFolder = zip.folder('bin')!;
  for (let i = 0; i < perFrameBuffers.length; i++) {
    const padIdx = String(i).padStart(3, '0');
    binFolder.file(`traj_${padIdx}.bin`, perFrameBuffers[i]);
  }
  binFolder.file('monoview_rearData.bin', combinedBuffer);
  // Also save center 0-degree static frame as monoview_rvc_rear_staticData.bin
  const midIdx = Math.floor(perFrameBuffers.length / 2);
  if (perFrameBuffers[midIdx]) {
    binFolder.file('monoview_rvc_rear_staticData.bin', perFrameBuffers[midIdx]);
  }

  // 4. png/ directory
  const pngFolder = zip.folder('png')!;
  for (let i = 0; i < frames.length; i++) {
    const padIdx = String(i).padStart(3, '0');
    if (i % 5 === 0 || i === frames.length - 1) {
      onProgress?.(
        `正在渲染透明轨迹 PNG (${i + 1}/${frames.length})...`,
        20 + Math.round(((i + 1) / frames.length) * 60)
      );
    }
    const pngBlob = await renderFrameToPngBlob(
      frames[i],
      trajectoryConfig.canvasWidth,
      trajectoryConfig.canvasHeight
    );
    pngFolder.file(`traj_${padIdx}.png`, pngBlob);
  }

  // 5. frames.json
  const framesManifest = buildFramesJsonManifest(
    trajectoryConfig.canvasWidth,
    trajectoryConfig.canvasHeight,
    summaries
  );
  zip.file('frames.json', JSON.stringify(framesManifest, null, 2));

  // 6. README.txt
  const readmeText = [
    `RVC 网页版标定与轨迹线生成工具 - 导出素材包`,
    `================================================`,
    `工程名称: ${projectName}`,
    `导出时间: ${new Date().toISOString()}`,
    `图像尺寸: ${intrinsic.imageWidth} x ${intrinsic.imageHeight}`,
    `输出画布: ${trajectoryConfig.canvasWidth} x ${trajectoryConfig.canvasHeight}`,
    `轨迹帧数: ${frames.length} 帧 (${trajectoryConfig.startAngle} ~ ${trajectoryConfig.endAngle})`,
    `内参 RMS: ${intrinsic.rms} px`,
    `外参 RMS: ${extrinsic.rmsPixel} px / ${extrinsic.rmsMm} mm`,
    `BIN 校验: Round-Trip 通过 (${verifyResult.totalBytes} 字节, 共 ${verifyResult.totalSegments} 个水平扫描段)`,
    ``,
    `目录结构说明:`,
    `- project.json: 完整工程配置，可在网页端重新导入恢复`,
    `- calibration/: 包含 intrinsic.json, extrinsic.json, calibration_report.json 及兼容旧工具的 XML 标定文件`,
    `- png/traj_000.png ~ traj_${String(frames.length - 1).padStart(3, '0')}.png: 透明背景轨迹帧图片`,
    `- bin/traj_000.bin ~ traj_${String(frames.length - 1).padStart(3, '0')}.bin: 单帧 RcTrajectory::parsetrajBin() 格式二进制文件`,
    `- bin/monoview_rearData.bin: 全帧首尾拼接动态轨迹 BIN 文件 (兼容 sva-rvc / TrajPlatform)`,
    `- bin/monoview_rvc_rear_staticData.bin: 0度静态轨迹 BIN 文件`,
    `- frames.json: 每帧行数、水平段数与包围盒 (bbox) 摘要清单`,
  ].join('\n');
  zip.file('README.txt', readmeText);

  onProgress?.('正在打包压缩流式 ZIP 文件...', 90);
  const zipBlob = await zip.generateAsync({
    type: 'blob',
    compression: 'DEFLATE',
    compressionOptions: { level: 6 },
  });

  const safeName = projectName.replace(/[^a-zA-Z0-9_-]/g, '_') || 'default';
  const timestamp = new Date()
    .toISOString()
    .replace(/[-:T]/g, '')
    .slice(0, 14);
  const fileName = `rvc_trajectory_${safeName}_${timestamp}.zip`;

  onProgress?.('ZIP 导出完成', 100);
  return {
    zipBlob,
    fileName,
    roundTripPassed: verifyResult.valid,
    totalBinBytes: verifyResult.totalBytes,
  };
}
