# 原生双进程可视化 v1

状态：本文保留原生双进程首版的架构与验收。后续已修正 Retina viewport 并加入 FPS/逐步耗时，可选协议扩展及最新 **103 项测试**见 [VIEWPORT_TELEMETRY.md](VIEWPORT_TELEMETRY.md)。最新两尺寸 GPU 截图尝试因环境无法创建 OpenGL 上下文而失败，尚无真实画面验收。

## 进程与依赖边界

```mermaid
flowchart LR
    V["physics-viewer 独立进程\n显示、相机、控制与 f32 状态缓存"]
    P["physics-server 独立进程\n原 World / Parry / BroadPhase / Solver\nf64 物理计算"]
    V -->|"HELLO / CONTROL\n二进制消息"| P
    P -->|"SCENE_DEF / FRAME_STATE\nDEBUG_DATA / ACK / ERROR"| V
```

首版用子进程 stdin/stdout pipe 承载协议，**只是可替换的 v1 验证适配器**。长期采用 UDS、共享内存或本地 TCP 尚未决定。本版不监听网络、不使用浏览器或 WebGL、不把 JSON 作为进程间协议。headless JSON 摘要和截图旁的 JSON 是验收报告，实际 IPC 始终为二进制。

`physics-protocol` 为零第三方依赖的独立 crate。`physics-viewer` 仅依赖它和本机缓存中的 `macroquad = 0.4.16`，后者使用 `miniquad = 0.4.11`；没有 Parry 或 `physics-lab` 依赖，不能调用本项目的物理解算器。物理服务端复用原核心，不依赖旧网页入口。

已实际检查依赖图：

```text
physics-viewer
├── macroquad 0.4.16
└── physics-protocol 0.1.0

physics-protocol 0.1.0
```

双方核心协议驱动依赖 `Transport` trait；管道的子进程连接和退出处理封装在适配器内。改变传输时需实现/选择新的适配器，World、窄相位、Solver、显示状态模型与握手/事务驱动不需重新设计。

## 构建与无窗口运行

在项目根目录执行。所有新图形依赖均来自已有本机 Cargo 缓存，已实际离线构建；没有下载或安装软件。空缓存机器不能据此保证离线构建。

```sh
cargo build --offline --release -p physics-lab -p physics-viewer --bin physics-server --bin physics-viewer

cargo run --offline --release -p physics-viewer -- --headless --scene chain --broad sap --solver pgs --count 20 --iterations 40 --steps 600

python3 scripts/check_native.py
```

`--headless` 和 `--help` 在任何窗口、Miniquad、GPU 初始化之前分流。viewer 启动同目录下的 `physics-server`，通过 HELLO_ACK 核对服务端 PID 与实际 child PID；也可用 `--server PATH` 指定服务端位置。headless 完成请求后发送 Shutdown、等待 ACK 并回收直接子进程。

`check_native.py` 只构建这两个原生二进制，不构建或启动旧网页服务。它分别执行堆叠、NxN 长链、SAP 长链、自由落体与 2048 动态体实验，验证 viewer 是脚本启动的实际进程、server 是另一个 PID，并解析原始二进制快照，核对 32 B/动态体及与文本摘要的 f32 位模式一致。

原有 `cargo run --offline -- ...` 仍进入 `physics-lab` CLI；`default-run` 保持不变。旧 `web/`、`src/bin/viewer.rs` 与 [网页说明](VIEWER.md) 保留为历史基线，新原生入口不使用它们。

## 协议与状态语义

完整字节布局见 [PROTOCOL_V1.md](PROTOCOL_V1.md)。关键契约为：

- 每包 24 B 头：`PHYS`、version u16、type u16、payload_length u32、sequence u32、simulation_tick u64。逐字段小端编解码，不发送 native struct 内存。
- 每个方向 sequence 从 1 递增，覆盖全部消息；重复、间隙、回绕、半包与错误长度使连接失败。ACK/ERROR 显式关联请求 sequence。
- HELLO 协商 v1；初次连接为 generation=1、tick=0。CONTROL 必须带当前代数与当前 tick；重置成功后代数 +1、tick 回到 0，连接 sequence 继续递增。
- SCENE_DEF 仅在连接与场景变化时发送，包含静态/动态体、碰撞体局部变换、箱体几何、稳定 ID 和关节拓扑。
- FRAME_STATE 只包含动态体，记录为 `id u32 + position f32[3] + rotation f32[4]`，恰好 32 B；静态体不逐帧重复。数组必须恰好完整覆盖当前场景的动态 ID 集合。
- 内部物理保持 f64，显示边界才转 f32；有限 f64 转换后溢出为 f32 Inf 时拒绝发送，不写回物理世界。
- 接触/法向、关节、AABB、候选对通过独立 DEBUG_DATA 和 mask 按需发送。它们来自服务端独立观察管线，不改变 Solver 的持久窄相位历史，也不要求与积分前的接触特征逐点相同。
- CONTROL 事务以 ACK 或 ERROR 结束。消费者验证每种命令的响应顺序、目标 tick/代数、重置配置和调试 mask；收到一个孤立 ACK 不能假装完成 Step。

首次握手给出默认堆叠的 generation=1；headless 将命令行配置作为一次明确 Reset 应用，因此摘要中通常是 generation=2。相同数值 ID 可以在新代数复用；显示器按 ID 映射，不能把数组下标或 ColliderId 当成 BodyId。

## 有界性与失败处理

单包载荷上限 4 MiB；协议最多 16,384 个 Body、32,768 个 Collider/Joint、65,536 个接触/候选调试条目，组合载荷仍受 4 MiB 限制。场景生成参数另限制 `count<=4096`、PGS 迭代数 `1..=200`、每次 Step `1..=240`。调试条目在复制到协议数组之前检查数量和总字节预算，超限明确报错，不静默截断。

首版严格单请求在途，命令/结果通道容量各为 1；默认 v1 事务最多 4 包，显式开启 Telemetry 时最多 5 包，由请求提供背压。当前没有持续推流、无界队列或隐式丢帧，也没有实现共享内存 latest-frame 丢弃策略。今后增加推流/丢帧时需明确新语义，不能直接违反本版严格 sequence 与 ACK 契约。

消费者请求超时为 10 秒；Shutdown ACK 后最多等待服务端退出 2 秒。正常关闭和异常 Drop 都回收直接 child；worker 最多观察 250 ms，若外部异常 `--server` 的后代持有 pipe，超时后分离该 worker，避免 join 无限等待。此策略不等于清理任意不受控后代或进程组。生产者/消费者目前为互相信任的本机程序，本版不是多用户远程服务。

无效配置、过期代数/tick、非法步数不会执行物理步。若实际物理步出现非有限状态，失败前已执行的部分步不回滚，服务端标记故障；应重置或重启，不输出无效显示帧。本版消费者遇到协议/服务错误会停止连接并报告，未实现自动重连或进程崩溃恢复。

## 首版已执行的验收

验收环境沿用本机 macOS arm64、Rust/Cargo 1.100.1。完整命令：

```sh
cargo fmt --all -- --check
cargo clippy --offline --workspace --all-targets -- -D warnings
cargo test --offline --workspace --all-targets
python3 scripts/check_native.py
cargo tree --offline -p physics-viewer --prefix none --depth 1
```

全 workspace 测试 **77 passed、0 failed**：原有基础与网页基线 44 项保留；新增物理服务端 2 项单元 + 6 项真实子进程测试；协议 18 项；原生 viewer 7 项。最后的截图退出逻辑测试为纯逻辑测试，不初始化 GPU。

原始 f64 对照测试由独立测试进程消费真实 physics-server 的管道，每 120 步解码一帧，对 20 节链分别使用 NxN/SAP 运行到 600 步。位置和四元数逐项等于原引擎独立计算后的 `as f32` 值，重复观察不改变后续物理结果。测试还检查 static omission、场景代数、旧命令、HELLO 版本/PID、真实服务的畸形头、超限长度、重复序号和截断退出。

协议测试包括任意分段、多包粘连、所有截断边界、重复/跳跃/耗尽序号、未知版本/类型、reserved 与数组长度、无效 ID/拓扑、NaN/Inf、非单位四元数、局部变换及调试映射、部分写失败、组合调试总上限与 f32 位模式/量化。合成的 16,384 动态体 FRAME_STATE 总包长 **524,320 B**，不是 16K 物理场景的性能测试。

实际 release 两进程 smoke 结果：

| 场景 | 步数 | 动态体 | 单个状态包长 | 检查 |
| --- | ---: | ---: | ---: | --- |
| stack / SAP / PGS 20 | 600 | 5 | 192 B | 首层 y≈0.498784，符合原解算器状态。 |
| chain / NxN / PGS 40 | 600 | 20 | 672 B | 与 SAP 的完整动态状态相同。 |
| chain / SAP / PGS 40 | 600 | 20 | 672 B | 20 个距离关节，物理与显示进程 PID 不同。 |
| stack / SAP / FreeFlight | 120 | 1 | 64 B | y≈−4.395875，显示量化误差小于 1e-6。 |
| stack / SAP / FreeFlight（调试关闭） | 1 | 2048 | 65,568 B | 大场景消费成功、静态体未重复入帧。 |

本机原始输出、摘要及快照保存在 [native-smoke/](../results/native-smoke)；脚本可重生成。`.phys` 是当前场景/帧/调试的快照容器，不是包含握手和所有中间代数的完整连接日志，不能直接作为一个新 ClientState 的完整会话回放。

统一检查日志为 [native-tests.log](../results/native-tests.log)、[native-clippy.log](../results/native-clippy.log)、[native-format.log](../results/native-format.log)、[native-headless.log](../results/native-headless.log)、[native-dependencies.log](../results/native-dependencies.log)。`results/` 仍由原 `.gitignore` 排除，没有把运行输出当作源码依赖。

## 醒来后进行的可见窗口检查

**以下命令会创建并前置原生窗口，本轮没有执行。** 推荐先检查普通交互，再执行可自动退出的截图：

```sh
cargo run --offline --release -p physics-viewer -- --scene chain --count 20 --iterations 40

mkdir -p results
cargo run --offline --release -p physics-viewer -- --scene stack --count 5 --capture results/native-stack.png --capture-after-ticks 120 --exit-after-capture
```

普通模式初始暂停。Space 播放/暂停，N 单步，R 重置，F 适应视图；1/2 切换堆叠/长链，B 切换 Broad Phase，S 切换 Solver，`[`/`]` 调整数量，`-`/`=` 调整迭代数；C/J/A/P 切换接触、关节、AABB、候选图层；Esc 退出。拖拽旋转、滚轮缩放、右键或 Shift 拖拽平移。界面也有原生绘制按钮，当前采用英文标签。

自动截图模式会推进实际物理 tick，达到指定 tick 后从原生 framebuffer 导出 PNG，并在旁边保存对应状态 JSON；成功时 `--exit-after-capture` 自动退出，错误/取消/60 秒未完成会非零退出。该代码已编译、退出逻辑已测试，**实际 framebuffer 像素、GPU 后端、窗口前置/关闭、相机交互、HiDPI/多显示器与截图文件尚未真机验证**，因此本轮不提供或伪造原生画面截图。

本轮没有新增物理解算算法。XPBD、全局矩阵、CCD、睡眠、高级关节以及现有长链精度限制继续见 [基础验收](VALIDATION.md)。新原生显示不会改变这些物理边界，也未据单次 smoke 结果声明性能优势。
