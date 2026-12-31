# 基础框架验收记录

验收日期：2026-12-30（UTC）。本记录来自本项目中的实际离线编译、测试和 CLI 运行；没有外部下载、GUI 或其他项目改动。基线 `cargo test --offline --all-targets` 可编译，但 0 项测试。

本文件保留第一轮基础框架验收。后续新增的本地 3D 可视化及对应检查见 [VIEWER.md](VIEWER.md)。

最新原生双进程版与二进制协议见 [NATIVE_VIEWER.md](NATIVE_VIEWER.md) 和 [PROTOCOL_V1.md](PROTOCOL_V1.md)，原有物理验收继续保留。

## 环境与构建

```text
平台：macOS 27.2.1 (26B131), arm64
rustc 1.100.1 (20ddd0171 2026-11-25)
cargo 1.100.1 (3acc79c0c 2026-11-05)
parry3d-f64 = 0.31.1（原 Cargo.toml 精确版本与 Cargo.lock）
```

实际执行并成功退出（退出码均为 0）：

```sh
cargo fmt --all -- --check
cargo clippy --offline --all-targets -- -D warnings
cargo test --offline --all-targets
cargo test --offline --test solver_acceptance -- --nocapture
cargo build --offline --release
```

没有新增依赖。`--offline` 成功使用本机缓存，不表示空 Cargo 缓存的机器也能离线构建。未测试其他操作系统、CPU 架构或 Rust 版本。release 构建与下述 release CLI 已实跑；完整测试套件使用默认 debug 配置。

本机完整输出保存在 `results/format.log`、`results/clippy.log`、[results/tests.log](../results/tests.log)、[results/solver_evidence.log](../results/solver_evidence.log)、`results/release_build.log`。`results/` 已由原 `.gitignore` 排除，属于可重新生成的本地运行产物；本文件保留可随项目分享的结论和命令。

## 35 项测试

| 测试文件 | 实际结果 | 验收内容 |
| --- | --- | --- |
| [cli_acceptance.rs](../tests/cli_acceptance.rs) | 4 passed / 0 failed | 真实可执行文件默认入口、CSV 解析、NxN/SAP 汇总等价、FreeFlight/chain、帮助与错误参数。 |
| [collision_acceptance.rs](../tests/collision_acceptance.rs) | 11 passed / 0 failed | 96 个乱序 AABB 与边界相切、同场景同历史候选/接触等价、过滤、法向/接触点/旋转/局部/compound 变换、形状变更缓存、预测距离、异常插件输出、Unsupported 计数、极值摩擦材质混合。 |
| [solver_acceptance.rs](../tests/solver_acceptance.rs) | 13 passed / 0 failed | 重力落地、5 层堆叠、解析自由落体、同 World/管线替换 Solver、摩擦、偏心碰撞角响应、恢复系数、单摆/偏心锚点/零长/重合关节、20 节链及 PGS 参数。 |
| [world_acceptance.rs](../tests/world_acceptance.rs) | 7 passed / 0 failed | ID 稳定及多碰撞体、旋转主惯量的解析冲量响应、固定体不动、实验性修改校验、倒数溢出/无效锚点拒绝、确定场景构造。 |

库与二进制自身的 unit test target 为 0 项；实质验收由上述 35 项 integration tests 执行。`should_panic` 用例是预期拒绝非法状态，不是测试失败。最终整套测试中 CLI 组约 `0.79 s`、碰撞组 `0.01 s`、Solver 组 `0.79 s`、World 组 `<0.01 s`；这些仅是当次测试输出，不是引擎性能基准。

测试中的物理数值与判据：

| 固定配置 | 实测 | 回归判据 |
| --- | --- | --- |
| 箱体从 y=3 落到地板，600 步、PGS 20 次 | 最终质心 y≈`0.499999997`，速度≈`1.08e-9` | y 距 `0.5` 小于 `0.003`，速度小于 `0.001`，固定地板不动。 |
| 5 层堆叠，600 步、PGS 20 次 | 检测峰值穿透 `0.0018434737455923773` | 穿透小于 `0.01`，每层高度/侧移/末速度在测试容差内。 |
| 单个中心锚点摆，1200 步、PGS 20 次 | 峰值距离误差 `0.0032893767388032513` | 小于 `0.01`，固定锚点不动。 |
| 水平初速 2 的箱体，120 步，摩擦 0 | 位移≈`2`，末速 `2` | 与无摩擦水平匀速解析结果误差小于 `1e-10`。 |
| 同一滑动实验，摩擦 0.5 | 位移 `0.39942609836840387`，末速≈`-1.82e-10` | 位移在 `(0.1, 0.8)`，末速绝对值小于 `0.01`。 |
| 绕 Z 旋转 0.3 rad 的箱体偏心撞地 | 一步后 ω.z=`-1.2798589525491535` | 产生方向正确的非零角响应，并减小下落速度。 |
| 20 节链，600 步、PGS 40 次 | 峰值距离误差 `0.14512028043435854` | 小于 `0.2`；NxN/SAP 每一步的所有姿态、线速度、角速度严格相等且有限。 |

上述误差阈值只针对列出的固定配置。长链静长为 `0.5`，峰值误差约占 29%，不能称为高精度解。更大迭代数在长时间自碰撞场景中也不保证峰值单调减小。

## 真实 CLI 运行

以下命令均实际成功退出。共同设置：`dt=1/120`、重力 `(0,-9.81,0)`、预测距离 `0.02`；除标明 release 的一项外均为默认 debug 构建。

```sh
cargo run --offline --quiet --
cargo run --offline --quiet -- stack nxn pgs 600 5 20
cargo run --offline --quiet -- chain sap pgs 600 20 40
cargo run --offline --quiet -- chain nxn pgs 600 20 40
cargo run --offline --quiet -- stack sap free 120 1 0
cargo run --offline --quiet -- chain sap pgs 1200 20 20
cargo run --offline --release --quiet -- chain sap pgs 600 20 40
```

表中“峰值穿透”取自步内检测（当前在积分前）；“最终穿透”来自最后一步积分后的额外检测；关节误差均在积分后计算。所有运行的 `unsupported_samples` 与 `final_unsupported` 均为 0。

| 命令配置 | 候选采样和 | 接触点采样和 | 峰值/最终穿透 | 峰值/最终关节误差 |
| --- | ---: | ---: | --- | --- |
| 默认 stack / SAP / PGS / 600 / 5 / 20 | 2995 | 16076 | `0.001843 / 0.001307` | `0 / 0` |
| stack / NxN / PGS / 600 / 5 / 20 | 2995 | 16076 | `0.001843 / 0.001307` | `0 / 0` |
| chain / SAP / PGS / 600 / 20 / 40 | 34 | 62 | `0.041022 / 0.007103` | `0.145120 / 0.004354` |
| chain / NxN / PGS / 600 / 20 / 40 | 34 | 62 | `0.041022 / 0.007103` | `0.145120 / 0.004354` |
| stack / SAP / FreeFlight / 120 / 1 / 0 | 73 | 276 | `1.995794 / 0` | `0 / 0` |
| chain / SAP / PGS / 1200 / 20 / 20 | 122 | 162 | `0.017565 / 0` | `0.132918 / 0.005958` |
| release: chain / SAP / PGS / 600 / 20 / 40 | 34 | 62 | `0.041022 / 0.007103` | `0.145120 / 0.004354` |

额外实际对比：默认堆叠与 NxN 堆叠，以及 SAP 长链与 NxN 长链，除 Broad Phase 名称和时间字段外全部 CSV 值一致；两组最终刚体状态日志分别逐字节一致。测试还逐步检查链的完整状态，避免仅比较最终摘要。

FreeFlight 最终质心 y=`-4.395875000000008`，速度 y=`-9.810000000000011`，与半隐式 Euler 解析式一致，已经穿过地板。因此最终穿透 0 不能用来证明没有穿透或穿越。

本机 CSV / 状态日志配对：

- [default.csv](../results/default.csv)、[default.bodies.log](../results/default.bodies.log)
- [stack_nxn.csv](../results/stack_nxn.csv)、[stack_nxn.bodies.log](../results/stack_nxn.bodies.log)
- [chain_sap.csv](../results/chain_sap.csv)、[chain_sap.bodies.log](../results/chain_sap.bodies.log)
- [chain_nxn.csv](../results/chain_nxn.csv)、[chain_nxn.bodies.log](../results/chain_nxn.bodies.log)
- [free_flight.csv](../results/free_flight.csv)、[free_flight.bodies.log](../results/free_flight.bodies.log)
- [chain_1200.csv](../results/chain_1200.csv)、[chain_1200.bodies.log](../results/chain_1200.bodies.log)
- [release_chain.csv](../results/release_chain.csv)、[release_chain.bodies.log](../results/release_chain.bodies.log)

原始 CSV 保留实际时间字段。这里只运行了一轮，没有预热、重复采样、置信区间或隔离硬件负载，不能据这些数据给 NxN、SAP 或 Solver 做性能排名。

## 本轮修正与未覆盖边界

实际发现并修正：

1. 同一 ColliderId 的 compound 替换为 ball 后，持久缓存原会留下旧 manifold。现在跟踪 SharedShape 身份并持有引用，形状替换及 `make_mut` 写时复制编辑都会重建缓存。
2. 零长度关节原先在锚点重合时完全跳过，现在使用三轴约束；正长度而锚点重合时使用确定方向，避免永久死区。
3. 极大但有限摩擦系数先相乘会溢出，改为各自开方后相乘；质量/惯量取倒数溢出、非有限关节锚点及无效姿态在构造/添加时拒绝。
4. CLI 原来只检测位置/线速度有限性，且穿透与关节统计未说明采样时点。现在检查旋转/角速度，明确字段口径，补最终姿态检测，并分离 CSV 与刚体状态日志。

架构边界保持：World 不存 Solver 专属状态；只有一个固定 Parry 窄相位；Broad Phase 和 Solver 分别通过 trait 替换。现有 `Cargo.toml` / `Cargo.lock` 依赖配置保留，没有另建项目。

尚未实现 XPBD、全局矩阵/直接解算器、CCD、睡眠、自动子步、高级关节、运动学体、对象删除、跨帧冲量 warm start、split impulse 和一般刚体自由旋转的陀螺项。尚未验证全形状组合、高速穿越保证、极端质量比或任意规模稳定性；当前 20 节链仅为固定参数下的有限、有界误差回归。未来多次 `detect` 的子步 Solver 还需扩展 CLI 统计聚合。详细契约见 [README](../README.md)。

原调研 HTML 已在工作开始和结束校验，未修改：53,709 字节，SHA-256 为：

```text
fd561b5be458dc3b89d6a8b9fc937ca9f2a5209a39b1531671a1db9e829b4649
```
