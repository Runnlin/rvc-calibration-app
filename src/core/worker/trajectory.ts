import {
  ExtrinsicResult,
  IntrinsicResult,
  Point2,
  Point3,
  TrajectoryConfig,
  TrajectoryFrame,
  TrajectoryFrameSummary,
  TrajectoryRow,
  TrajectorySegment,
} from '../types';
import { projectPointFisheye } from '../../utils/geometry';

function hexToRgb(hex: string): { r: number; g: number; b: number } {
  const clean = hex.replace('#', '').trim();
  if (clean.length !== 6) return { r: 255, g: 255, b: 255 };
  const num = parseInt(clean, 16);
  return {
    r: (num >> 16) & 255,
    g: (num >> 8) & 255,
    b: num & 255,
  };
}

/**
 * Generate Vehicle Steering Trajectory Frames and Rasterize into Horizontal Scanline Segments
 * Explicitly follows the 4-stage coordinate pipeline in Section 6.1 & 6.2:
 * World (mm) -> Camera (mm) -> Ideal Pinhole -> Fisheye Distorted Pixels -> Display Canvas Scanlines
 */
export function generateTrajectoryFrames(
  config: TrajectoryConfig,
  intrinsic: IntrinsicResult,
  extrinsic: ExtrinsicResult
): { frames: TrajectoryFrame[]; summaries: TrajectoryFrameSummary[] } {
  const frameCount = Math.max(1, Math.round(config.frameCount));
  const { startAngle, endAngle, lengthMm, widthPx, alphaLevels } = config;
  const stepMm = Math.max(10, config.stepMm || 20);
  const canvasW = config.canvasWidth || intrinsic.imageWidth;
  const canvasH = config.canvasHeight || intrinsic.imageHeight;
  const scaleX = canvasW / intrinsic.imageWidth;
  const scaleY = canvasH / intrinsic.imageHeight;

  const halfTrack = (config.trackWidthMm || 1600) * 0.5;
  const wheelbase = config.wheelbaseMm || 2700;
  const yStartWorld = -3100; // Near rear bumper ground start (mm)
  const rgb = hexToRgb(config.colorHex || '#ffffff');

  const frames: TrajectoryFrame[] = [];
  const summaries: TrajectoryFrameSummary[] = [];

  for (let f = 0; f < frameCount; f++) {
    const t = frameCount === 1 ? 0.5 : f / (frameCount - 1);
    const steeringNorm = startAngle + t * (endAngle - startAngle);
    // Max wheel steering angle ~32 deg (0.558 rad)
    const deltaRad = steeringNorm * 0.52;

    const rowsMap = new Map<
      number,
      Array<{ start: number; end: number; b: number; g: number; r: number; a: number }>
    >();

    let outOfBoundsCount = 0;
    const sampleCount = Math.max(10, Math.floor(lengthMm / stepMm));

    // Sample left and right wheel trajectory ribbons + distance tick marks
    const leftPts: Array<{ px: Point2; distRatio: number }> = [];
    const rightPts: Array<{ px: Point2; distRatio: number }> = [];

    for (let s = 0; s <= sampleCount; s++) {
      const dist = s * stepMm;
      const distRatio = dist / lengthMm; // 0 (near bumper) -> 1 (far end)

      let xlWorld: number;
      let ylWorld: number;
      let xrWorld: number;
      let yrWorld: number;

      if (Math.abs(deltaRad) < 1e-4) {
        xlWorld = -halfTrack;
        ylWorld = yStartWorld - dist;
        xrWorld = halfTrack;
        yrWorld = yStartWorld - dist;
      } else {
        // Ackermann turning radius around rear axle center
        const R = wheelbase / Math.tan(deltaRad);
        const phi = dist / Math.abs(R);
        const sign = R >= 0 ? 1 : -1;

        const rLeft = R - halfTrack;
        const rRight = R + halfTrack;

        xlWorld = R - rLeft * Math.cos(sign * phi);
        ylWorld = yStartWorld - Math.abs(rLeft) * Math.sin(phi);

        xrWorld = R - rRight * Math.cos(sign * phi);
        yrWorld = yStartWorld - Math.abs(rRight) * Math.sin(phi);
      }

      const projL = projectWorldToDisplay(
        [xlWorld, ylWorld, 0],
        intrinsic,
        extrinsic,
        scaleX,
        scaleY
      );
      const projR = projectWorldToDisplay(
        [xrWorld, yrWorld, 0],
        intrinsic,
        extrinsic,
        scaleX,
        scaleY
      );

      leftPts.push({ px: projL, distRatio });
      rightPts.push({ px: projR, distRatio });
    }

    // Rasterize left and right wheel trajectory ribbons into horizontal segments
    outOfBoundsCount += rasterizePolylineToRows(
      leftPts,
      widthPx,
      alphaLevels,
      rgb,
      canvasW,
      canvasH,
      config.clipBottomTip,
      config.alignBaseline,
      config.baselineY,
      rowsMap
    );
    outOfBoundsCount += rasterizePolylineToRows(
      rightPts,
      widthPx,
      alphaLevels,
      rgb,
      canvasW,
      canvasH,
      config.clipBottomTip,
      config.alignBaseline,
      config.baselineY,
      rowsMap
    );

    // Optional distance rungs (at 25%, 60%, 100% distance) connecting left and right tracks
    if (config.drawDistanceTicks) {
      const rungIndices = [
        Math.floor(sampleCount * 0.25),
        Math.floor(sampleCount * 0.6),
        sampleCount,
      ];
      for (const idx of rungIndices) {
        if (idx >= 0 && idx < leftPts.length) {
          const pL = leftPts[idx];
          const pR = rightPts[idx];
          const rungSamples: Array<{ px: Point2; distRatio: number }> = [];
          const steps = 24;
          for (let k = 0; k <= steps; k++) {
            const u = k / steps;
            // Draw inner tick marks (20% width on left and right + full top closing bar)
            if (idx === sampleCount || u <= 0.18 || u >= 0.82) {
              rungSamples.push({
                px: [
                  pL.px[0] + u * (pR.px[0] - pL.px[0]),
                  pL.px[1] + u * (pR.px[1] - pL.px[1]),
                ],
                distRatio: pL.distRatio,
              });
            }
          }
          rasterizePolylineToRows(
            rungSamples,
             Math.max(4, Math.round(widthPx * 0.45)),
            alphaLevels,
            rgb,
            canvasW,
            canvasH,
            config.clipBottomTip,
            config.alignBaseline,
            config.baselineY,
            rowsMap
          );
        }
      }
    }

    // Convert rowsMap into sorted TrajectoryRow[] and merge overlapping intervals
    const sortedYs = Array.from(rowsMap.keys()).sort((a, b) => a - b);
    const frameRows: TrajectoryRow[] = [];
    let totalSegments = 0;
    let minX = canvasW - 1;
    let maxX = 0;
    let minY = canvasH - 1;
    let maxY = 0;

    for (const y of sortedYs) {
      const rawSegs = rowsMap.get(y)!;
      if (rawSegs.length === 0) continue;
      rawSegs.sort((a, b) => a.start - b.start);
      const merged: TrajectorySegment[] = [];
      for (const seg of rawSegs) {
        const clampedStart = Math.max(0, Math.min(canvasW - 1, Math.round(seg.start)));
        const clampedEnd = Math.max(
          clampedStart,
          Math.min(canvasW - 1, Math.round(seg.end))
        );
        if (
          merged.length > 0 &&
          clampedStart <= merged[merged.length - 1].end + 1 &&
          Math.abs(seg.a - merged[merged.length - 1].a) <= 16
        ) {
          merged[merged.length - 1].end = Math.max(
            merged[merged.length - 1].end,
            clampedEnd
          );
        } else if (merged.length < 255) {
          merged.push({
            start: clampedStart,
            end: clampedEnd,
            b: seg.b,
            g: seg.g,
            r: seg.r,
            a: seg.a,
          });
        }
      }

      if (merged.length > 0) {
        frameRows.push({ y, segments: merged });
        totalSegments += merged.length;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
        for (const m of merged) {
          if (m.start < minX) minX = m.start;
          if (m.end > maxX) maxX = m.end;
        }
      }
    }

    if (frameRows.length === 0) {
      minX = 0;
      maxX = 0;
      minY = 0;
      maxY = 0;
    }

    const bbox = { x0: minX, x1: maxX, y0: minY, y1: maxY };
    frames.push({
      index: f,
      steeringAngle: Number(steeringNorm.toFixed(4)),
      rows: frameRows,
      segmentCount: totalSegments,
      outOfBoundsCount,
      bbox,
    });
    summaries.push({
      index: f,
      rows: frameRows.length,
      segments: totalSegments,
      bbox,
    });
  }

  return { frames, summaries };
}

function projectWorldToDisplay(
  worldPt: Point3,
  intrinsic: IntrinsicResult,
  extrinsic: ExtrinsicResult,
  scaleX: number,
  scaleY: number
): Point2 {
  const { pixel } = projectPointFisheye(
    worldPt,
    extrinsic.rvec,
    extrinsic.tvec,
    intrinsic
  );
  return [pixel[0] * scaleX, pixel[1] * scaleY];
}

function rasterizePolylineToRows(
  pts: Array<{ px: Point2; distRatio: number }>,
  widthPx: number,
  alphaLevels: number,
  rgb: { r: number; g: number; b: number },
  canvasW: number,
  canvasH: number,
  clipBottomTip: boolean,
  alignBaseline: boolean,
  baselineY: number,
  rowsMap: Map<number, TrajectorySegment[]>
): number {
  let outOfBounds = 0;
  const halfW = Math.max(1, widthPx * 0.5);
  const maxYAllowed = alignBaseline
    ? Math.min(canvasH - 1, baselineY || Math.floor(canvasH * 0.94))
    : clipBottomTip
      ? Math.floor(canvasH * 0.96)
      : canvasH - 1;

  for (let i = 0; i < pts.length - 1; i++) {
    const p0 = pts[i];
    const p1 = pts[i + 1];

    const yMin = Math.floor(Math.min(p0.px[1], p1.px[1]) - 1);
    const yMax = Math.ceil(Math.max(p0.px[1], p1.px[1]) + 1);

    for (let y = yMin; y <= yMax; y++) {
      if (y < 0 || y >= canvasH) {
        outOfBounds++;
        continue;
      }
      if (y > maxYAllowed) continue;

      const dy = p1.px[1] - p0.px[1];
      const u =
        Math.abs(dy) < 1e-4 ? 0.5 : Math.max(0, Math.min(1, (y - p0.px[1]) / dy));
      const cx = p0.px[0] + u * (p1.px[0] - p0.px[0]);
      const ratio = p0.distRatio + u * (p1.distRatio - p0.distRatio);

      // Quantize alpha into `alphaLevels` steps (e.g. 16 levels from near=245 to far=90)
      const rawAlpha = 1.0 - 0.62 * ratio;
      const quantizedLevel =
        Math.round(rawAlpha * Math.max(1, alphaLevels - 1)) /
        Math.max(1, alphaLevels - 1);
      const baseAlpha = Math.max(32, Math.min(255, Math.round(quantizedLevel * 245)));

      const startX = Math.round(cx - halfW);
      const endX = Math.round(cx + halfW);

      if (startX < 0 || endX >= canvasW) {
        outOfBounds++;
      }

      if (endX < 0 || startX >= canvasW) continue;

      let rowSegs = rowsMap.get(y);
      if (!rowSegs) {
        rowSegs = [];
        rowsMap.set(y, rowSegs);
      }

      // Inner core segment + 1px anti-aliased edge segments on left & right
      if (endX - startX >= 4) {
        const edgeAlpha = Math.max(16, Math.round(baseAlpha * 0.45));
        rowSegs.push({
          start: startX,
          end: startX,
          b: rgb.b,
          g: rgb.g,
          r: rgb.r,
          a: edgeAlpha,
        });
        rowSegs.push({
          start: startX + 1,
          end: endX - 1,
          b: rgb.b,
          g: rgb.g,
          r: rgb.r,
          a: baseAlpha,
        });
        rowSegs.push({
          start: endX,
          end: endX,
          b: rgb.b,
          g: rgb.g,
          r: rgb.r,
          a: edgeAlpha,
        });
      } else {
        rowSegs.push({
          start: startX,
          end: endX,
          b: rgb.b,
          g: rgb.g,
          r: rgb.r,
          a: baseAlpha,
        });
      }
    }
  }

  return outOfBounds;
}

/**
 * Encode a single TrajectoryFrame or array of TrajectoryFrames into Little-Endian binary format
 * strictly compatible with `RcTrajectory::parsetrajBin()` (Section 6.5):
 *
 * Per frame:
 *   u16 total_rows
 *   repeat total_rows:
 *     u16 y
 *     u8  segment_count
 *     repeat segment_count:
 *       u16 start_x
 *       u16 end_x
 *       u8  b
 *       u8  g
 *       u8  r
 *       u8  a
 */
export function encodeFramesToBin(frames: TrajectoryFrame[]): {
  combinedBuffer: ArrayBuffer;
  perFrameBuffers: ArrayBuffer[];
} {
  const perFrameBuffers: ArrayBuffer[] = [];
  let totalByteLength = 0;

  for (const frame of frames) {
    let frameBytes = 2; // u16 total_rows
    for (const row of frame.rows) {
      frameBytes += 3 + row.segments.length * 8; // u16 y + u8 seg_count + N * (u16 start + u16 end + 4 bytes bgra)
    }

    const buf = new ArrayBuffer(frameBytes);
    const view = new DataView(buf);
    let offset = 0;

    view.setUint16(offset, frame.rows.length, true);
    offset += 2;

    for (const row of frame.rows) {
      view.setUint16(offset, row.y, true);
      offset += 2;
      const segCount = Math.min(255, row.segments.length);
      view.setUint8(offset, segCount);
      offset += 1;

      for (let s = 0; s < segCount; s++) {
        const seg = row.segments[s];
        view.setUint16(offset, seg.start, true);
        offset += 2;
        view.setUint16(offset, seg.end, true);
        offset += 2;
        view.setUint8(offset, seg.b & 0xff);
        view.setUint8(offset + 1, seg.g & 0xff);
        view.setUint8(offset + 2, seg.r & 0xff);
        view.setUint8(offset + 3, seg.a & 0xff);
        offset += 4;
      }
    }

    perFrameBuffers.push(buf);
    totalByteLength += frameBytes;
  }

  const combined = new Uint8Array(totalByteLength);
  let writePos = 0;
  for (const fb of perFrameBuffers) {
    combined.set(new Uint8Array(fb), writePos);
    writePos += fb.byteLength;
  }

  return {
    combinedBuffer: combined.buffer,
    perFrameBuffers,
  };
}

/**
 * Parse binary trajectory stream (`RcTrajectory::parsetrajBin()` exact parser)
 * and verify round-trip consistency against expected frames.
 */
export function parseAndVerifyTrajBin(
  buffer: ArrayBuffer,
  expectedFrames?: TrajectoryFrame[],
  canvasWidth = 4096,
  canvasHeight = 4096
): {
  valid: boolean;
  totalBytes: number;
  frameCount: number;
  totalSegments: number;
  decodedFrames: TrajectoryFrame[];
  error?: string;
} {
  const view = new DataView(buffer);
  const totalBytes = buffer.byteLength;
  let offset = 0;
  let frameIndex = 0;
  let totalSegments = 0;
  const decodedFrames: TrajectoryFrame[] = [];

  try {
    while (offset < totalBytes) {
      if (offset + 2 > totalBytes) {
        return {
          valid: false,
          totalBytes,
          frameCount: frameIndex,
          totalSegments,
          decodedFrames,
          error: `Frame ${frameIndex}: 读取 total_rows 时发生字节截断 (offset=${offset})`,
        };
      }
      const totalRows = view.getUint16(offset, true);
      offset += 2;

      const rows: TrajectoryRow[] = [];
      let frameSegs = 0;
      let minX = canvasWidth;
      let maxX = 0;
      let minY = canvasHeight;
      let maxY = 0;

      for (let r = 0; r < totalRows; r++) {
        if (offset + 3 > totalBytes) {
          return {
            valid: false,
            totalBytes,
            frameCount: frameIndex,
            totalSegments,
            decodedFrames,
            error: `Frame ${frameIndex}, Row ${r}: 读取行头 (y, segment_count) 时字节越界`,
          };
        }
        const y = view.getUint16(offset, true);
        const segCount = view.getUint8(offset + 2);
        offset += 3;

        if (y >= canvasHeight) {
          return {
            valid: false,
            totalBytes,
            frameCount: frameIndex,
            totalSegments,
            decodedFrames,
            error: `Frame ${frameIndex}: 行坐标 y=${y} 超出画布高度 ${canvasHeight}`,
          };
        }

        const segments: TrajectorySegment[] = [];
        for (let s = 0; s < segCount; s++) {
          if (offset + 8 > totalBytes) {
            return {
              valid: false,
              totalBytes,
              frameCount: frameIndex,
              totalSegments,
              decodedFrames,
              error: `Frame ${frameIndex}, Row y=${y}: 读取段 ${s} 时字节不足`,
            };
          }
          const start = view.getUint16(offset, true);
          const end = view.getUint16(offset + 2, true);
          const b = view.getUint8(offset + 4);
          const g = view.getUint8(offset + 5);
          const rCol = view.getUint8(offset + 6);
          const a = view.getUint8(offset + 7);
          offset += 8;

          if (start > end || end >= canvasWidth) {
            return {
              valid: false,
              totalBytes,
              frameCount: frameIndex,
              totalSegments,
              decodedFrames,
              error: `Frame ${frameIndex}, Row y=${y}: 段区间 [${start}, ${end}] 非法或越界`,
            };
          }

          segments.push({ start, end, b, g, r: rCol, a });
          if (start < minX) minX = start;
          if (end > maxX) maxX = end;
        }

        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
        frameSegs += segCount;
        totalSegments += segCount;
        rows.push({ y, segments });
      }

      decodedFrames.push({
        index: frameIndex,
        steeringAngle: 0,
        rows,
        segmentCount: frameSegs,
        outOfBoundsCount: 0,
        bbox:
          rows.length > 0
            ? { x0: minX, x1: maxX, y0: minY, y1: maxY }
            : { x0: 0, x1: 0, y0: 0, y1: 0 },
      });
      frameIndex++;
    }

    if (offset !== totalBytes) {
      return {
        valid: false,
        totalBytes,
        frameCount: frameIndex,
        totalSegments,
        decodedFrames,
        error: `存在未解析残留字节: parsed=${offset}, total=${totalBytes}`,
      };
    }

    // Round-trip comparison if expectedFrames provided
    if (expectedFrames) {
      if (decodedFrames.length !== expectedFrames.length) {
        return {
          valid: false,
          totalBytes,
          frameCount: frameIndex,
          totalSegments,
          decodedFrames,
          error: `帧数不一致: decoded=${decodedFrames.length}, expected=${expectedFrames.length}`,
        };
      }
      for (let i = 0; i < expectedFrames.length; i++) {
        const dec = decodedFrames[i];
        const exp = expectedFrames[i];
        if (dec.rows.length !== exp.rows.length) {
          return {
            valid: false,
            totalBytes,
            frameCount: frameIndex,
            totalSegments,
            decodedFrames,
            error: `Frame ${i} 行数不一致: decoded=${dec.rows.length}, expected=${exp.rows.length}`,
          };
        }
        for (let r = 0; r < dec.rows.length; r++) {
          const dr = dec.rows[r];
          const er = exp.rows[r];
          if (dr.y !== er.y || dr.segments.length !== er.segments.length) {
            return {
              valid: false,
              totalBytes,
              frameCount: frameIndex,
              totalSegments,
              decodedFrames,
              error: `Frame ${i}, Row ${r} 段数量或行号不一致`,
            };
          }
          for (let s = 0; s < dr.segments.length; s++) {
            const ds = dr.segments[s];
            const es = er.segments[s];
            if (
              ds.start !== es.start ||
              ds.end !== es.end ||
              ds.b !== es.b ||
              ds.g !== es.g ||
              ds.r !== es.r ||
              ds.a !== es.a
            ) {
              return {
                valid: false,
                totalBytes,
                frameCount: frameIndex,
                totalSegments,
                decodedFrames,
                error: `Frame ${i}, Row y=${dr.y}, Seg ${s} 数据不匹配`,
              };
            }
          }
        }
      }
    }

    return {
      valid: true,
      totalBytes,
      frameCount: frameIndex,
      totalSegments,
      decodedFrames,
    };
  } catch (err: any) {
    return {
      valid: false,
      totalBytes,
      frameCount: frameIndex,
      totalSegments,
      decodedFrames,
      error: err?.message || 'BIN 解析异常',
    };
  }
}
