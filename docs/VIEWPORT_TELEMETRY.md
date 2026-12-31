# Retina 视图修复与逐步计时

本轮修复原生 viewer 的右侧绘图范围，并加入本地 Render FPS 与服务端最后一次固定物理步的计时。新二进制已编译，纯逻辑/真实双进程测试通过；**两个尺寸的 GPU 截图尝试均在 OpenGL 上下文创建阶段失败，因此没有真实截图，也不能把单元测试当作真机画面验收。** 未结束用户正在使用的既有进程。

## 原因与修改

本机 Macroquad 0.4.16 的 `window.rs:58–66` 将 framebuffer 尺寸除以 DPI，返回逻辑 `screen_width/height`；`quad_gl.rs:763–771` 却把自定义 viewport 原值直接交给 GPU。原 `Orbit::camera` 直接传逻辑坐标，在 2× Retina 上造成实际绘图区宽、高各为预期一半，面积为四分之一。

现在 UI 和鼠标继续使用逻辑坐标；每帧根据实际 framebuffer 的横纵尺寸，将同一舞台边界换算成物理 viewport 与 scissor。共享边界取整、限制在 framebuffer 内；viewport 为左下原点，Macroquad 的 scissor 为左上原点。aspect 使用最终物理宽高比。3D 绘制结束后先 flush，再清除 scissor，避免左侧/底部 UI 受到裁剪。窗口 resize 会重新计算，最小化或空舞台不强制画 1 像素。

回归值：

| 逻辑窗口 | framebuffer | 物理 viewport `(x,y,w,h)` |
| --- | --- | --- |
| 1280×840 | 2560×1680 | `(520,180,2040,1352)` |
| 1024×768 | 2048×1536 | `(520,180,1528,1208)` |

相机输入与布局共用半开命中边界，排除侧栏、标题栏和底栏；必须在舞台内按下鼠标才开始拖动，按下首帧不混入之前的鼠标位移。较短窗口会紧凑排列调试按钮并隐藏放不下的只读状态/PID，避免覆盖交互控件。常规尺寸保留左侧布局。

文件：`crates/physics-viewer/src/layout.rs`、`performance.rs`、`native.rs`、`options.rs`、`client.rs`、`headless.rs`；物理埋点在 `src/solver.rs`、`src/native_server.rs`，协议与测试见 [协议扩展](PROTOCOL_V1.md)。只增加计时，不改变解算算术。

## FPS 与物理计时口径

| 显示值 | 实际采样边界 |
| --- | --- |
| Render FPS | viewer 每次真实渲染循环记录一次单调时钟，至少 500 ms 后按实际帧数/实际时间求平均；不从 tick 或 dt 推算，暂停物理仍更新。初始不足采样窗口显示 `--`。 |
| Step | server 中单个固定步，从重力速度更新前到积分及约束临时存储释放结束的 wall-clock；不含协议、传输、渲染、独立调试检测或之后的 World 校验。 |
| Broad | 该步 Solver 实际调用的 CollisionPipeline 的 Broad Phase 统计，含 AABB 构建、过滤、规范化和排序。 |
| Narrow | 同一实际管线的缓存维护、Parry manifold 查询和接触转换；不是显示用 observer 的重算时间。 |
| Solve | 接触行准备、关节/接触约束迭代；不是 total 减去其它项的估计。FreeFlight 没有约束解算，严格为 0。 |

重力 kick 和 pose drift 的 integration 另行埋点并编码；total 与各组件之和的差是其余清理、管线/时钟等开销，不计为 solver。界面显示毫秒，协议携带 u64 纳秒。计时自身也有开销，单步样本不是性能基准。

多步请求只显示最后一个固定步；暂停/读取保持相同样本，Reset 清空并显示 `--`。外部未埋点的 Solver 报无样本，不捏造分项。`step_profiled` 与原 `step` 共用算法路径，测试逐项核对姿态与速度完全相同。

协议使用显式启用的 v1 可选扩展 `SetTelemetry` / type=9 TELEMETRY，载荷 48 B，绑定当前 generation 和 header tick；默认服务端不开启，旧客户端不会多收到包。新版 viewer 默认启用，可用 `--no-telemetry` 连接不支持扩展的旧 producer。已用保存的旧二进制实测：旧 consumer→新 server 和新 consumer（关闭 telemetry）→旧 server 均成功完成真实一步，见 [前者日志](../results/old-consumer-new-server.log)、[后者日志](../results/new-consumer-old-server.log)。

一个实际 release 样本（不是 FPS、不是往返延迟）保存在 [viewport-telemetry-samples.json](../results/viewport-telemetry-samples.json)：堆叠 tick=600，total `96,917 ns`，broad `208 ns`，narrow `708 ns`，solver `95,750 ns`，integration `125 ns`。FreeFlight 的样本 solver 为 `0 ns`。不提供尚未实际取得的硬件 FPS 数字。

## 真实检查与限制

统一测试现为 **103 passed、0 failed**，包括 Retina/1×/fractional resize/裁剪、真实原生相机字段、短窗口按钮范围、FPS 采样、Telemetry 编解码与事务、暂停/重置/批次及 profiled/unprofiled 状态一致性。原有测试继续保留。格式、Clippy 与 release 构建通过；[check_native.py](../scripts/check_native.py) 通过真实五组双进程运行，并核对二进制 48 B telemetry 与摘要中的纳秒值一致。记录见 [测试日志](../results/viewport-tests.log)、[Clippy](../results/viewport-clippy.log)、[headless](../results/viewport-headless.log)。

两尺寸原生检查脚本：

```sh
python3 scripts/check_native_viewport.py
```

它只创建自己的新进程，在 1280×840 与 1024×768 下调用同一原生入口，尝试推进 120 步后自动截帧退出；成功时检查 PNG 的物理尺寸、sidecar 的 viewport/scissor/aspect、实际 FPS 与物理样本，不会使用旧截图。当前环境两次都退出 101，Miniquad `macos.rs:1039` 的 `glpixelformat_obj.is_null()` 断言失败。原始结果为 [report.json](../results/native-viewport/report.json)、[1280×840 错误](../results/native-viewport/1280x840.stderr.log)、[1024×768 错误](../results/native-viewport/1024x768.stderr.log)。

另外尝试了界面测试通道：Terminal 控制被工具安全策略拒绝，自建测试 App 未能通过该通道启动。未用其它自动化绕过限制。**真实窗口 resize、Retina framebuffer 像素、相机手感、计数字体位置尚未现场验证；没有生成或伪造截图。** 用户原有窗口不受本次测试清理影响。

## 重启与复现

需要同时更新 viewer 与 server，现有已运行进程不会自动加载新二进制：

```sh
cargo build --offline --release -p physics-lab -p physics-viewer --bin physics-server --bin physics-viewer
cargo run --offline --release -p physics-viewer -- --window-width 1280 --window-height 840 --scene chain --count 20 --iterations 40
```

也可在正常桌面终端执行上述两尺寸脚本。成功捕获后会生成 `results/native-viewport/{1280x840,1024x768}.png` 及对应 JSON，包含实际 DPI、framebuffer、viewport、scissor、aspect、Render FPS 和最后一步计时，便于继续验收。
