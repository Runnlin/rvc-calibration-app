import React, { useState } from 'react';
import {
  IntrinsicConfig,
  IntrinsicResult,
  ExtrinsicResult,
  TrajectoryConfig,
  Point2,
  Point3,
} from '../core/types';
import { createDefault9PointWorldGrid, solveFisheyeExtrinsic9Point } from '../core/worker/extrinsic';
import { generateTrajectoryFrames, encodeFramesToBin, parseAndVerifyTrajBin } from '../core/worker/trajectory';
import { exportFullTrajectoryZip } from '../utils/zip';

export default function App() {
  const [activeTab, setActiveTab] = useState<'project' | 'intrinsic' | 'extrinsic' | 'trajectory'>('project');
  const [projectName, setProjectName] = useState('SVA_RVC_RearCam_A01');
  const [mirror, setMirror] = useState(false);

  const [intrinsic] = useState<IntrinsicResult>({
    model: 'fisheye',
    imageWidth: 1280,
    imageHeight: 720,
    fx: 441.22,
    fy: 320.72,
    cx: 878.24,
    cy: 319.82,
    k1: 0.2157087,
    k2: 0.0250042,
    k3: 0.0140613,
    k4: -0.0013767,
    rms: 0.0876,
    perImageRms: {},
    usedImageIds: [],
    algorithm: 'opencv-fisheye-calibrate',
  });

  const [worldPoints] = useState<Point3[]>(() => createDefault9PointWorldGrid());
  const [imagePoints] = useState<Point2[]>([
    [412.4, 588.2],
    [640.1, 596.5],
    [868.7, 587.9],
    [458.2, 486.3],
    [640.0, 492.1],
    [822.5, 485.8],
    [492.6, 412.4],
    [640.0, 416.8],
    [787.9, 412.1],
  ]);

  const [extrinsic, setExtrinsic] = useState<ExtrinsicResult>(() =>
    solveFisheyeExtrinsic9Point(createDefault9PointWorldGrid(), [
      [412.4, 588.2],
      [640.1, 596.5],
      [868.7, 587.9],
      [458.2, 486.3],
      [640.0, 492.1],
      [822.5, 485.8],
      [492.6, 412.4],
      [640.0, 416.8],
      [787.9, 412.1],
    ], intrinsic)
  );

  const [trajConfig] = useState<TrajectoryConfig>({
    frameCount: 77,
    targetModuleFrameCount: 73,
    frameMismatchMode: 'keep',
    startAngle: -1.0,
    endAngle: 1.0,
    lengthMm: 4000,
    widthPx: 18,
    alphaLevels: 16,
    stepMm: 15,
    canvasWidth: 1280,
    canvasHeight: 720,
    trackWidthMm: 1600,
    wheelbaseMm: 2725,
    rearOffsetMm: -945,
    colorHex: '#00f5d4',
    clipBottomTip: true,
    alignBaseline: true,
    baselineY: 685,
    drawDistanceTicks: true,
  });

  const handleExport = async () => {
    const { frames, summaries } = generateTrajectoryFrames(trajConfig, intrinsic, extrinsic);
    const { zipBlob, fileName } = await exportFullTrajectoryZip({
      projectName,
      mirror,
      intrinsic,
      extrinsic,
      worldPoints,
      imagePoints,
      trajectoryConfig: trajConfig,
      frames,
      summaries,
    });
    const url = URL.createObjectURL(zipBlob);
    const a = document.createElement('a');
    a.href = url;
    a.download = fileName;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <div className="min-h-screen bg-slate-950 text-slate-100 flex flex-col">
      <header className="border-b border-slate-800 px-6 py-4 flex items-center justify-between">
        <div>
          <h1 className="text-lg font-bold">RVC 网页版标定与轨迹线生成工具</h1>
          <p className="text-xs text-slate-400">工程: {projectName}</p>
        </div>
        <div className="flex gap-2">
          {(['project', 'intrinsic', 'extrinsic', 'trajectory'] as const).map((tab) => (
            <button
              key={tab}
              onClick={() => setActiveTab(tab)}
              className={`px-3 py-1.5 rounded text-sm ${
                activeTab === tab ? 'bg-cyan-500 text-slate-950 font-semibold' : 'bg-slate-800 text-slate-300'
              }`}
            >
              {tab}
            </button>
          ))}
          <button
            onClick={handleExport}
            className="px-4 py-1.5 rounded text-sm bg-emerald-500 text-slate-950 font-semibold"
          >
            导出 ZIP
          </button>
        </div>
      </header>
      <main className="flex-1 p-6">
        <p className="text-sm text-slate-300">
          当前激活模块: {activeTab} | 内参 RMS: {intrinsic.rms} px | 外参 RMS: {extrinsic.rmsPixel} px
        </p>
      </main>
    </div>
  );
}
