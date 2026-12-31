# 本地 3D 可视化

本文件记录旧版 WebGL 基线。新的主要入口已改为独立原生双进程，见 [NATIVE_VIEWER.md](NATIVE_VIEWER.md)；新版本不使用本文件描述的网页/HTTP 入口。

该视图在现有 Rust 实验平台上绘制真实刚体状态，不另建物理引擎。WebGL 负责箱体、网格、相机与调试线；Rust 负责 World、Broad Phase、固定 Parry 窄相位、Solver 和时间积分。无新增 Cargo/npm 依赖，无 CDN 或外部资源。

## 启动与操作

```sh
cargo run --offline --release --bin viewer
```

打开终端显示的本机地址，默认 [http://127.0.0.1:8765](http://127.0.0.1:8765)。停止服务用 Ctrl+C。端口占用时：

```sh
cargo run --offline --release --bin viewer -- --port 8766
```

修改场景、Broad Phase、Solver、数量或迭代次数后，点击“应用并重置”。每次从相应场景的同一初态开始，便于比较。

- **播放/暂停**：推进或停止真实模拟；播放速度改变每次请求的固定步数，不改变物理时间步。
- **单步**：暂停并推进恰好一步 `1/120 s`。
- **重置**：恢复当前已应用配置的初态。
- **相机**：拖拽旋转，滚轮缩放，Shift + 拖拽平移；“适应视图”重新取景。
- **调试图层**：可分别显示距离关节、AABB 与候选连线、接触点与法向，不改变物理状态。

堆叠场景初始间隙较小，很快落稳；长链场景更容易观察持续运动。PGS 处理接触与关节，FreeFlight 作为忽略约束的对照会穿过地板，长链也会失去连接约束。界面没有宣称所有算法有相同物理行为。

侧栏数值来自当前姿态的独立观察检测：当前候选对/接触点数、当前最大穿透和当前最大绝对关节距离误差，均非历史峰值。独立 observer 不改变 Solver 的持久接触历史；相同步重复读取快照会直接使用缓存。当前观察接触特征不必与 Solver 在上一步积分前的接触快照逐点一致。

## 文件与接口

| 文件 | 用途 |
| --- | --- |
| `src/viewer.rs` | 受限模拟会话、实际 Solver 步进、独立观察管线和 JSON 序列化。 |
| `src/bin/viewer.rs` | 仅监听 `127.0.0.1` 的轻量 HTTP 服务，内嵌白名单前端资源。 |
| `web/index.html` | 中文实验设置、图层、实时指标和播放控件。 |
| `web/viewer.js` | 原生 WebGL 绘制、相机、串行请求与播放控制，不进行物理积分。 |
| `web/viewer.css` | 桌面与窄屏布局。 |
| `tests/viewer_acceptance.rs` | 与原引擎逐步比较、观察隔离、重置和参数边界。 |
| `scripts/check_viewer.py` | 构建真实可执行文件，启动临时端口，检查完整 HTTP 入口，结束后停止临时服务。 |

新二进制名为 `viewer`；`Cargo.toml` 保留 `default-run = "physics-lab"`，原有 `cargo run --offline -- ...` CLI 命令仍有效。前端资源编译进二进制，编辑后需重新构建并重启服务。

| 请求 | 功能 |
| --- | --- |
| `GET /api/state` | 读取当前世界快照，不步进。 |
| `POST /api/reset?scene=chain&broad=sap&solver=pgs&count=20&iterations=40` | 验证配置并从确定初态重建会话；无效配置保持原会话。 |
| `POST /api/step?steps=1` | 推进 `1..=240` 个固定物理步并返回快照。 |

API 请求体为空，参数在查询中。快照包括配置、步数、时间、`dt`，以及刚体、碰撞体、关节、候选对、接触与统计。位置、关节锚点、接触点和法向在世界空间；四元数为 `[x,y,z,w]`。目前只暴露现有箱体堆叠与长链，加入其他几何需要扩展绘制协议。

## 检查方法

```sh
cargo fmt --all -- --check
cargo clippy --offline --all-targets -- -D warnings
cargo test --offline --all-targets
node --check web/viewer.js
python3 scripts/check_viewer.py --release
```

最后一项需要允许本机服务监听端口。脚本检查：实际静态资源与标准 JSON、读取不步进、恰好单步、重置、非法请求不改变状态、PGS 落地、FreeFlight 解析自由落体，以及 20 节链运行 600 步后的 NxN/SAP 完整物理快照一致。

## 本轮实际验收

2026-12-30，使用与基础验收相同的本机 Rust/Cargo 环境：

- `cargo test --offline --all-targets`：44 passed、0 failed。其中原有基础集成测试 35 项，可视化会话测试 4 项，服务路由单元测试 5 项。
- `cargo fmt --all -- --check`、`cargo clippy --offline --all-targets -- -D warnings`、`node --check web/viewer.js` 通过；release viewer 编译通过。
- `python3 scripts/check_viewer.py --release` 通过全部实际 HTTP 检查。PGS 箱体最终 y≈0.5；FreeFlight 在 t=1 s 达到 y≈−4.395875；20 节链推进 600 步后，NxN/SAP 的 bodies、colliders、joints、pairs、contacts 和 stats 均相同。
- `cargo run --offline -- --help` 仍进入原 CLI，验证新增二进制未破坏默认入口。

本机日志保存在 [viewer-tests.log](../results/viewer-tests.log)、[viewer-clippy.log](../results/viewer-clippy.log)、[viewer-http.log](../results/viewer-http.log)、[viewer-cli.log](../results/viewer-cli.log)、[viewer-javascript.log](../results/viewer-javascript.log)。这些位于原先已忽略的 `results/` 中，可用上述命令重新生成。

已在 Codex 内置浏览器打开 `http://127.0.0.1:8765/` 并实际观察 WebGL 画面：箱体的透视、表面与地板网格显示正常，20 节链能随 Rust 模拟运动；确认了重置回第 0 步、暂停时单步到第 1 步、播放/暂停、场景和 NxN 切换、AABB/候选图层、接触法向，以及相机拖拽旋转、滚轮缩放和适应视图。检查时页面控制台未报告错误，最后保留了长链演示页面。

浏览器的暂停/单步会等待已发送的播放请求完成，因此暂停时可能还有一个批次落地；默认批次为 4 步。WebGL 不可用或上下文丢失时会显示错误；这些故障、窄屏/触屏、Shift 平移及其他浏览器尚未逐项现场验证，不能把本次桌面浏览器检查视为跨设备保证。

## 使用边界

交互入口限制动态体数量不超过 64、PGS 迭代次数不超过 200，固定时间步 `1/120 s`、重力 `(0,-9.81,0)`。UI 数量从 1 开始；会话 API 也支持空场景 `count=0`。画面速度受本机计算与请求往返影响，是观察工具，不是渲染或物理性能基准。后台标签页会暂停播放，不补算离开期间的墙钟时间。

这是单个本机实验会话；打开多个页面会共享和控制同一状态。服务顺序处理请求，不是多用户服务。不完整连接有 2 秒读取超时。若未来实验发生非有限物理状态，步进会停止并报告错误，失败前已执行的步不回滚，应重置实验。

当前仅绘制内置箱体场景，不支持任意模型导入。物理框架尚无 XPBD、全局矩阵解算器、CCD、睡眠或高级关节；20 节链仍有明显瞬态伸长，详见 [基础验收记录](VALIDATION.md)。可视化不改变这些限制。
