# RVC 网页版标定与轨迹线生成工具 (RVC Web Calibration & Trajectory Studio)

纯浏览器本地运行的 RVC 摄像头鱼眼内参标定、地面 9 点外参标定与转向轨迹线生成工具，无需后端服务器，图片与标定数据全程不离开本地浏览器。

## 核心特性

1. **内参标定 (8×6 棋盘格鱼眼模型)**
   - 支持拖拽导入 BMP/JPG/PNG 棋盘格标定图（校验同源分辨率、通道与哈希），支持摄像头镜像全局水平翻转还原。
   - Web Worker 异步执行 8×6 内角点检测与亚像素精化 (`cornerSubPix`)、Kannala-Brandt 鱼眼标定 (`fx, fy, cx, cy, k1, k2, k3, k4`)。
   - 计算每张图 RMS 与总体 RMS 重投影误差，提供矫正预览 (`*_undistort`) 与 **1px 红线标尺直线度检验工具**。
2. **外参标定 (地面 9 点物理坐标映射)**
   - 内置三套地面 9 点世界坐标模板（设计文档默认模板、说明书 `750/50/-750` 模板、车尾 `500/1500/2500mm` 模板）及自定义编辑。
   - 支持画布手动点选/拖拽微调与自动高对比靶点识别，支持 `undistort-pnp` 与 `fisheye-pnp` 求解 `rvec / tvec`。
   - 实时叠加手动点与重投影点偏差矢量，展示单点像素/毫米误差与 9 点顺序拓扑校验。
3. **平台化轨迹线生成与预览**
   - 显式四层坐标转换链路：`车体世界坐标 (mm) -> 摄像头坐标 -> 针孔理想坐标 -> 鱼眼畸变像素 -> RVC 显示画布坐标`。
   - 支持车轮轨迹 (`wheel`) 与车身轨迹 (`body`)、多图元分层叠加（竖线引导线、距离标识横线、红色盲区点状/实线、车底阴影区）、多段颜色混色渐变 (`is_fuse`)、左右打角比例缩放因子 (`Degree zoom ratio left/right`)、底部尖角裁剪与基线对齐。
   - 提供 **俯视图 (Bird's-Eye View) + 摄像头叠加视图 (Camera View)** 双视图联动预览，以及 77 帧 / 73 帧 (`sva-rvc` `TRAJ_IMAGE_COUNT` 兼容预检) 帧率播放器。
4. **导出与 BIN 逆向回读校验**
   - 严格对齐 `RcTrajectory::parsetrajBin()` 小端 `BGRA` 水平扫描段格式，内置导出前 **BIN Round-Trip 逐字节/逐段校验**。
   - 一键导出包含 `project.json`、`calibration/` (JSON + `calibration_params_decrypt.xml` + `world_coordination.xml`)、`png/traj_XXX.png`、`bin/traj_XXX.bin`、`bin/monoview_rearData.bin`、`frames.json` 的完整 ZIP 包。
   - 支持拖入板端已有 `.bin` 文件直接解析回放，快速排查板端显示异常。

## 本地运行与构建

### 1. 启动 OpenCV Python 后端（用于真实棋盘格角点检测与鱼眼内参标定）

需本地安装 Python 3 与 `opencv-python` / `numpy`：

```bash
python3 backend/server.py
# 默认监听 http://127.0.0.1:8765，可通过 RVC_BACKEND_PORT 修改端口
```

启动后直接打开 `standalone_rvc_calibration_studio.html` 即可进行角点识别与鱼眼内参标定。

### 2. 前端开发与构建

```bash
npm install
npm run dev
# 构建静态生产包
npm run build
```
