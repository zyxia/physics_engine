# physics_engine

**Physics Lab：Rust 3D 物理算法实验平台**

在同一套世界数据和固定窄相位上，独立替换 Broad Phase 与 Solver，研究算法的行为和误差。当前使用 `f64`、Rust 2024 edition、锁定的 `parry3d-f64 = 0.31.1`，提供 CLI 与原生双进程 3D 可视化入口，保留原有 [开源物理引擎调研.html](开源物理引擎调研.html) 和旧 WebGL 基线。

原生双进程、Retina 布局计算、Render FPS 采样与真实逐步耗时已接入。视图修正与计时口径见 [视图与计时修正](docs/VIEWPORT_TELEMETRY.md)，新版 SDF 迭代实验与验证范围见 [三角形–SDF 说明](docs/TRIANGLE_SDF.md)。基础物理数值见 [验收记录](docs/VALIDATION.md)，架构见 [NATIVE_VIEWER.md](docs/NATIVE_VIEWER.md)。

## 刚体数学库 math

运行 `cargo run --offline -p math --example rigid_body` 查看矩阵和一步积分，`cargo test --offline -p math` 验证公式。[独立库](crates/math/src/lib.rs) 复用主引擎的双精度 glam，不接入现有求解器。

- [Andrews 与 Erleben §1.2、§1.10.1 式 (71)–(75)](https://siggraphcontact.github.io/assets/files/SIGGRAPH21_friction_contact_notes.pdf#page=36) 中，`q` 是质心位置和单位四元数（共 7 维，展开为位置加 wxyz），`u` 是世界系线速度和角速度（6 维）。`q.h() * u` 用 7×6 的 H 得到 7 维导数，积分后只归一化姿态。多刚体用 `apply_h` 逐块计算。
- [§1.4.1 式 (13)–(17)](https://siggraphcontact.github.io/assets/files/SIGGRAPH21_friction_contact_notes.pdf#page=15) 的 `J` 是 1×12 的法向接触行。法向从 A 指向 B，`j.transpose() * [λ]` 给出两刚体的线冲量和角冲量。
- 判断接近或分离用 `contact_normal_velocity(r_a, r_b, n, [u_a, u_b])`，正值表示分离。它先消去共同平移速度，再加入转动贡献。通用点积 `j * [u_a, u_b]` 遇到很大的共同速度时可能丢失符号。库保留近零速度原值，调用方可按相对运动尺度设置判定容差，避免用共同速度放大阈值。
- 物理运算要求输入与结果有限，法向须为单位向量。外部数据可用 `Q::try_new`、`U::validate`、`q.try_qdot(u)` 和 `q.try_integrate(u, dt)` 获取错误。普通接口遇到非法参数或溢出会 panic，矩阵与原始数组相乘保留浮点运算语义。

## 三角形–球 SDF 独立实验

从选定顶点或重心出发，用投影梯度和回溯逐步求解。原生窗口显示已接受的轨迹、当前 φ、法线、步长、残差和停止状态。φ 为负时能确认重叠。若 φ 为正且尚未收敛，判定为 `unresolved`。

```sh
cargo run --offline --release -p triangle-sdf-demo
cargo run --offline --release -p triangle-sdf-demo -- --headless --scene interior
```

窗口默认暂停。按 `N` 单次迭代，Space 播放或暂停，方向键与 W/S 移动球，`+/-` 改半径，Tab 换初值，`1..8` 换场景。计算使用 `f64`，绘制时转 `f32`。这是独立几何查询，不接入刚体动力学。操作与验证范围见 [TRIANGLE_SDF.md](docs/TRIANGLE_SDF.md)。

## 原生双进程可视化

新版使用独立 `physics-server` 与 `physics-viewer` 原生二进制进程。server 运行现有 f64 物理；viewer 仅接收二进制显示状态并绘制，不依赖 Parry、浏览器或旧网页。协议为显式小端序 [v1](docs/PROTOCOL_V1.md)，首版 stdin/stdout pipe 是可替换验证适配器，长期传输方式尚未定案。

```sh
cargo build --offline --release -p physics-lab -p physics-viewer --bin physics-server --bin physics-viewer
python3 scripts/check_native.py
```

上面的检查不会打开窗口。可单独查看 headless 结果：

```sh
cargo run --offline --release -p physics-viewer -- --headless --scene chain --count 20 --iterations 40 --steps 600
```

准备观察窗口时运行下面的命令；它会创建原生窗口，并自动启动独立物理进程：

```sh
cargo run --offline --release -p physics-viewer -- --scene chain --count 20 --iterations 40
```

Space 播放/暂停，N 单步，R 重置，F 适应视图；1/2 切场景，B/S 切算法，C/J/A/P 切调试图层。相机支持旋转、缩放和平移。自动截图入口、协议限额、退出策略及未验证项见 [原生可视化说明](docs/NATIVE_VIEWER.md)。

右上显示本地 Render FPS，底部显示最后一次固定物理步的 Step/Broad/Narrow/Solve 毫秒值；暂停保留物理样本。可用 `--window-width 1024 --window-height 768` 复现另一尺寸，`--no-telemetry` 关闭可选协议扩展。两尺寸截图检查入口为 `python3 scripts/check_native_viewport.py`，会打开自己的原生窗口并自动退出。

统一测试现在使用：

```sh
cargo test --offline --workspace --all-targets
cargo clippy --offline --workspace --all-targets -- -D warnings
```

## 旧版浏览器可视化（保留基线）

以下网页入口仅作为历史基线保留，新原生版本不使用它：

```sh
cargo run --offline --release --bin viewer
```

然后打开 [http://127.0.0.1:8765](http://127.0.0.1:8765)。支持堆叠与长链、NxN/SAP、PGS/FreeFlight、动态体数量和迭代次数；修改配置后点击“应用并重置”。可播放/暂停、单步、调整播放速度、重置实验，拖拽旋转、滚轮缩放、Shift + 拖拽平移相机。

调试图层可显示距离关节、AABB 与候选连线、接触点与法向；侧栏显示当前姿态的候选数、接触数、穿透和关节误差。视图数据来自实际 Rust 模拟，不在 JavaScript 中重新实现物理。调试检测使用独立管线，不影响 Solver 的持久接触历史。

端口占用时可用 `cargo run --offline --release --bin viewer -- --port 8766`。服务只监听本机，Ctrl+C 停止；同一服务的多个页面共享同一个实验会话。WebGL 和系统浏览器之外无需安装前端依赖，不访问 CDN。原有不带 `--bin` 的 CLI 用法保持不变。详细说明与可视化验收见 [VIEWER.md](docs/VIEWER.md)。

可通过实际 HTTP 入口检查静态资源、单步、重置、落地/自由落体、20 节链和算法等价：

```sh
python3 scripts/check_viewer.py --release
```

## 运行

在项目目录执行；`--offline` 依赖本机已有 Cargo 缓存，仓库没有 vendor 依赖。

```sh
cargo test --offline --workspace --all-targets
cargo run --offline -- --help
cargo run --offline --
cargo run --offline -- stack nxn pgs 600 5 20
cargo run --offline -- chain sap pgs 600 20 40
cargo run --offline -- stack sap free 120 1 0
```

默认命令等价于 `stack sap pgs 600 5 20`。时间步固定为 `1/120 s`，重力固定为 `(0, -9.81, 0)`，预测接触距离为 `0.02`。场景按米、千克、秒理解。

```text
physics-lab [stack|chain] [sap|nxn] [pgs|free] [steps] [count] [iterations]
```

`count` 是动态箱子或链节数量，另有一个固定地板或固定锚点；允许为 0。`steps` 必须为正整数，`pgs` 的 `iterations` 必须为正整数。`free` 忽略迭代数，CSV 中固定报告为 0。非法参数以退出码 2 和用法提示结束。

标准输出只有两行 CSV：表头与汇总值。各刚体的最终位置、旋转、线速度和角速度输出到标准错误，便于分别保存：

```sh
mkdir -p results
cargo run --offline --quiet -- chain sap pgs 600 20 40 > results/chain.csv 2> results/chain.bodies.log
```

可用 release 构建减少调试开销；需要比较耗时时应固定编译配置、硬件、场景和采样方法，重复测量。当前单次运行记录不构成性能结论。

```sh
cargo build --offline --release
cargo run --offline --release -- stack sap pgs 600 5 20
```

## 模块边界

| 文件 | 职责与契约 |
| --- | --- |
| `src/world.rs` | `World`、刚体、碰撞体、材质、距离关节；无 Solver 专属数据。 |
| `src/broad_phase.rs` | `BroadPhase` 插件、规范化候选对、过滤；内置 NxN 与 SAP。 |
| `src/collision.rs` | 唯一共享窄相位：Parry 持久 contact manifolds，转换为统一世界空间 `Contact`。 |
| `src/solver.rs` | `Solver` 插件控制积分、约束顺序和碰撞查询时机；内置 PGS 与 FreeFlight。 |
| `src/scenes.rs` | 确定的堆叠、距离关节链和箱体质量/惯量辅助构造。 |
| `src/main.rs` | CLI 参数、固定实验设置、状态检查和统计输出。 |
| `src/native_server.rs`、`src/bin/physics-server.rs` | 新版独立物理进程、f64→f32 显示边界、可替换 Transport 事务服务。 |
| `crates/physics-protocol/` | 零第三方依赖协议 v1、显式小端编解码、边界/身份/代数/tick 校验。 |
| `crates/physics-viewer/` | 仅依赖协议与 Macroquad 的原生显示进程，含 headless 与二进制管道适配器。 |
| `crates/triangle-sdf-demo/` | 独立原生三角形–球 SDF 实验，显示真实投影梯度轨迹、当前 phi、残差与状态。 |
| `src/viewer.rs` | 旧网页基线的会话、真实 Rust 步进、独立观察管线和 JSON 快照。 |
| `src/bin/viewer.rs` | 旧网页基线的本机 HTTP 服务、资源白名单及 API 路由。 |
| `web/index.html`、`viewer.js`、`viewer.css` | 旧 WebGL 绘制、相机、播放控制和调试图层；新原生版本不使用。 |
| `tests/*_acceptance.rs` | 世界、碰撞、解算器及真实可执行入口的统一验收。 |

`BodyId` / `ColliderId` 为 append-only 索引，添加对象不改变现有 ID。尚无删除与 ID 复用；ID 只对所属 World 或其克隆有效，类型没有阻止跨 World 混用。一个刚体可以有多个碰撞体，碰撞体的 `local_pose` 相对刚体坐标系。

刚体原点是质心，局部坐标轴是惯量主轴，`inverse_inertia` 存储主惯量倒数；世界空间惯量响应随旋转变化。添加碰撞体或修改其形状不会自动重新计算质量、质心或惯量，研究者须保持这些量一致。只有固定体与动态体，没有运动学体。固定体质量/惯量倒数与速度均为 0。

构造和添加方法校验有限状态、单位旋转、质量/惯量倒数、材质和关节锚点。直接使用公共字段或 `body_mut` / `collider_mut` 做实验时，调用者须保持不变量；可调用 `world.validate()` 检查。CLI 每步检查，包括角速度和旋转。几何尺寸合法性和几何与惯量的一致性不由 `World::validate()` 推断。

距离关节使用两侧刚体局部锚点，约束世界锚点间距。零长度使用三轴锚点重合约束；非零长度锚点恰好重合时，使用确定的世界 X 轴解除方向奇异性。

## 替换算法

新增 Broad Phase 只需实现 `BroadPhase::candidates(&[Proxy], &mut Vec<Pair>)`，不改 World 或窄相位。输出向量在管线调用前清空，插件向其追加保守候选对：可以有多余候选，但不能遗漏满足过滤条件的 AABB 重叠。管线会验证 ID、过滤同刚体/固定对/掩码、统一对的方向、排序并去重，使窄相位处理顺序稳定。排序不能弥补漏报，新增算法仍需运行等价测试。

内置 NxN 和 SAP 都精确返回扩张 AABB 的合格重叠集合。SAP 每次重建索引并完整排序，尚无跨帧增量更新。过滤规则为：不同刚体、至少一侧动态、双方 `group & other.mask != 0`；有关节的刚体仍允许互相碰撞。

新增 Solver 只需实现 `Solver::step(&mut World, &mut CollisionPipeline, dt, gravity)`。算法缓存和预处理放在 Solver 自身，碰撞查询使用 `collision.detect(world)`；World 无需增加解算器字段。以下为现有接口的最小使用方式：

```rust
use physics_lab::{Vec3, scenes,
    broad_phase::{BruteForce, SweepAndPrune},
    collision::CollisionPipeline,
    solver::{FreeFlight, Pgs, Solver}};

let mut world = scenes::stack(5);
let mut collision = CollisionPipeline::new(Box::new(BruteForce), 0.02);
let mut solver: Box<dyn Solver> = Box::new(Pgs::default());
solver.step(&mut world, &mut collision, 1. / 120., Vec3::new(0., -9.81, 0.));

collision.replace_broad_phase(Box::new(SweepAndPrune::default()));
solver = Box::new(FreeFlight);
solver.step(&mut world, &mut collision, 1. / 120., Vec3::new(0., -9.81, 0.));
```

公平比较时，从同一 `World::clone()` 分叉，并各建 CollisionPipeline / Solver，执行相同检测历史和时间步。中途替换算法适合检查接口，但不能拿已经改变的世界状态与初始分支直接比较。

## 固定窄相位与积分

窄相位统一调用 Parry 的 `DefaultQueryDispatcher::contact_manifolds`，不随 Broad Phase 或 Solver 切换。`Contact` 的点与法向均在世界空间，法向由候选对 A 指向 B，负 `separation` 表示穿透；`(point_b - point_a).dot(normal)` 与分离距离一致。材质摩擦使用几何平均，恢复系数取较大值。

每对保留 manifolds 和 workspace；候选对消失或过滤后移除缓存，形状替换或 `SharedShape::make_mut` 编辑会使对应缓存自动失效。`reset_cache()` 可主动清除历史；深重叠时冷查询与持久查询可能选择不同的有效接触特征，逐点等价比较应保持相同历史。Parry 不支持的形状对跳过并计入 `unsupported`，不能当作没有碰撞；已测箱体、球体、旋转/偏移和 compound，未穷举所有 Parry 几何组合。

预测距离会扩张双方 AABB，因此可能出现无接触的保守候选。最终 Contact 仍只保留分离距离不超过 `0.02` 的点。此预测接触不提供连续碰撞保证。

PGS 当前每步执行：重力更新速度 → 检测 → 多次迭代距离关节与接触 → 积分位置/旋转。接触具有角响应、非负法向冲量、库仑摩擦圆盘投影、速度层穿透稳定化和恢复系数；恢复反弹仅对法向接近速度超过 `1 m/s` 的碰撞启用，避免低速抖动。默认 20 次迭代、稳定化系数 `0.2`、穿透容差 `0.001`。

FreeFlight 使用相同的重力、半隐式 Euler 积分和固定窄相位，但忽略所有接触与关节冲量，作为自由落体对照，会穿过地板。

## 统计口径与验收

`CollisionStats` 是最后一次 `detect` 的统计快照；当前两个 Solver 每步各检测一次，CLI 对这些快照求和。未来 Solver 若使用子步或多次查询，须增加聚合口径，现有汇总不会自动涵盖其全部查询。

| CSV 字段 | 含义 |
| --- | --- |
| `candidate_samples` / `contact_samples` | 每步检测的候选对数/接触点数之和，同一对或点跨步重复计数。 |
| `max_detected_penetration` | 各步检测快照的最大穿透；当前位于积分前。 |
| `final_penetration` | 最后一步积分后，额外检测最终姿态所得的最大穿透。 |
| `max_post_step_joint_error` / `final_joint_error` | 每步积分后的最大绝对关节距离误差 / 最终误差。 |
| `unsupported_samples` / `final_unsupported` | 循环内不支持的形状对次数 / 最终额外检测中的数量。 |
| `broad_ms` | 循环内 AABB 构建、候选算法、过滤、规范化与排序耗时之和。 |
| `narrow_ms` | 循环内缓存维护、Parry manifold 查询与 Contact 转换耗时之和。 |
| `total_ms` | 整个步进循环耗时，含解算、状态检查、误差统计等；不含编译、建场景、最终额外检测与打印。 |

最大穿透只描述被采样到的接触，不检测两次采样间的穿越；FreeFlight 已穿过地板后，也可能报告最终穿透为 0。请同时检查位置和测试预期。

```sh
cargo fmt --all -- --check
cargo clippy --offline --workspace --all-targets -- -D warnings
cargo test --offline --workspace --all-targets
cargo test --offline --test solver_acceptance -- --nocapture
```

验收阈值是固定场景回归标准，不是任意规模、质量比、时间步的稳定性保证。20 节自碰撞链在 `600` 步、`40` 次迭代下，峰值距离误差约 `0.145120`，相对静长 `0.5` 仍然很大；测试上界为 `0.2`。长时间自碰撞轨迹会分叉，不能据不同迭代数的峰值宣称误差单调改善，也不承诺跨硬件/编译器逐位复现。

## 尚未实现

- XPBD、全局矩阵/直接解算器、跨帧冲量 warm start、split impulse；持久接触几何缓存不等于冲量 warm start。
- CCD、自动子步、睡眠/唤醒、island 并行、运动学体、对象删除和带代数的句柄。
- 铰链/滑动等高级关节、限位、马达、断裂约束、柔体和流体。
- 自动由多个碰撞体计算质心与完整惯量张量；目前要求质心原点与惯量主轴坐标系由调用者提供。
- 一般非球形刚体自由旋转所需的陀螺项，因此不保证其角动量/能量守恒；PGS 速度稳定化也可能引入能量。
- 全面几何支持验证、高速/极端质量比/超长链稳定性证明、系统性能基准。当前结果仅证明列出的离散固定场景通过验收。
