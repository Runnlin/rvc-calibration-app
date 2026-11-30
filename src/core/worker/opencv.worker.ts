import { WorkerRequest, WorkerResponse } from '../types';
import {
  calibrateFisheyeIntrinsic,
  detectChessboard8x6,
  undistortImageRgba,
} from './intrinsic';
import { solveFisheyeExtrinsic9Point } from './extrinsic';
import {
  encodeFramesToBin,
  generateTrajectoryFrames,
  parseAndVerifyTrajBin,
} from './trajectory';

const ctx: DedicatedWorkerGlobalScope = self as any;

ctx.onmessage = async (event: MessageEvent<WorkerRequest>) => {
  const req = event.data;
  try {
    switch (req.type) {
      case 'init': {
        const hasOpenCv = typeof (self as any).cv !== 'undefined';
        const resp: WorkerResponse = {
          type: 'initialized',
          backend: hasOpenCv ? 'opencv-wasm' : 'fisheye-math-engine',
        };
        ctx.postMessage(resp);
        break;
      }

      case 'detectCorners': {
        const result = detectChessboard8x6(
          req.rgbaBuffer,
          req.width,
          req.height,
          req.mirror,
          req.config,
          (self as any).cv
        );
        const resp: WorkerResponse = {
          type: 'cornerResult',
          imageId: req.imageId,
          result,
        };
        ctx.postMessage(resp);
        break;
      }

      case 'calibrateIntrinsic': {
        ctx.postMessage({
          type: 'progress',
          step: '正在执行鱼眼内参标定与亚像素重投影优化...',
          percent: 35,
        } satisfies WorkerResponse);
        const result = calibrateFisheyeIntrinsic(
          req.imageWidth,
          req.imageHeight,
          req.config,
          req.observations
        );
        ctx.postMessage({
          type: 'progress',
          step: '内参标定完成',
          percent: 100,
        } satisfies WorkerResponse);
        ctx.postMessage({
          type: 'intrinsicResult',
          result,
        } satisfies WorkerResponse);
        break;
      }

      case 'undistortPreview': {
        const outBuffer = undistortImageRgba(
          req.rgbaBuffer,
          req.width,
          req.height,
          req.intrinsic
        );
        ctx.postMessage(
          {
            type: 'undistortResult',
            imageId: req.imageId,
            width: req.width,
            height: req.height,
            rgbaBuffer: outBuffer,
          } satisfies WorkerResponse,
          [outBuffer]
        );
        break;
      }

      case 'calibrateExtrinsic': {
        const result = solveFisheyeExtrinsic9Point(
          req.worldPoints,
          req.imagePoints,
          req.intrinsic,
          req.algorithm
        );
        ctx.postMessage({
          type: 'extrinsicResult',
          result,
        } satisfies WorkerResponse);
        break;
      }

      case 'generateTrajectory': {
        const { frames, summaries } = generateTrajectoryFrames(
          req.config,
          req.intrinsic,
          req.extrinsic
        );
        ctx.postMessage({
          type: 'trajectoryResult',
          frames,
          summaries,
        } satisfies WorkerResponse);
        break;
      }

      case 'encodeBin': {
        const { combinedBuffer, perFrameBuffers } = encodeFramesToBin(req.frames);
        ctx.postMessage({
          type: 'binEncoded',
          payload: combinedBuffer,
          perFramePayloads: perFrameBuffers,
        } satisfies WorkerResponse);
        break;
      }

      case 'verifyBin': {
        const check = parseAndVerifyTrajBin(req.payload, req.expectedFrames);
        ctx.postMessage({
          type: 'binVerified',
          valid: check.valid,
          totalBytes: check.totalBytes,
          frameCount: check.frameCount,
          totalSegments: check.totalSegments,
          error: check.error,
        } satisfies WorkerResponse);
        break;
      }
    }
  } catch (err: any) {
    ctx.postMessage({
      type: 'error',
      code: 'WORKER_ERROR',
      message: err?.message || 'Worker 处理异常',
    } satisfies WorkerResponse);
  }
};
