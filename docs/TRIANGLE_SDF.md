# 三角形与球 SDF：逐步迭代实验

`triangle-sdf-demo` 是独立的 Rust 原生几何实验。从选定初值出发，使用球 SDF 的梯度、三角形投影与回溯，逐步寻找 SDF 值更小的三角形查询点。画面展示真实接受的迭代轨迹、当前 `phi`、残差和停止状态。

计算使用 `f64`，绘制时转为 `f32`。本实验没有刚体动力学或 IPC，不改动现有 World、Parry、Broad Phase、Solver 与物理进程协议。

## 运行

在仓库根目录启动窗口。

```sh
cargo run --offline --release -p triangle-sdf-demo
```

窗口默认暂停。按 `N` 尝试一次更新，按空格播放或暂停。无窗口入口使用同一套迭代代码。

```sh
cargo run --offline --release -p triangle-sdf-demo -- --headless
cargo run --offline --release -p triangle-sdf-demo -- --headless --iterations 1
cargo run --offline --release -p triangle-sdf-demo -- --headless --scene edge --seed 1
cargo run --offline --release -p triangle-sdf-demo -- --help
```

`--seed 0..2` 选择三个顶点之一作为初值，`--seed 3` 选择重心。可用 `--center X Y Z`、`--radius R`、`--initial-step LENGTH`、`--tolerance EPS` 改参数。

用 `--trace-out` 保存纯文本轨迹。

```sh
mkdir -p results/triangle-sdf
cargo run --offline --release -p triangle-sdf-demo -- --headless --trace-out results/triangle-sdf/manual-run.txt
```

## 如何读迭代

球心为 `c`、半径为 `r`，当前三角形查询点为 `x_k`。初值直接取选定的顶点或重心。每个候选点只采样一次，接受后沿用它的 φ、距离和梯度。

```text
φ(x) = ||x − c|| − r
g_k = (x_k − c) / ||x_k − c||
y = P_T(x_k − α g_k)
```

`P_T` 把试探点投影回有限三角形。回溯检查实际目标值下降，接受后才增加 `k` 并加入轨迹。`backtracks` 记录本次更新接受前减小步长的次数。暂停时窗口仍会重绘，迭代计数保持不变。

默认初始步长为 `1`、最多接受 `128` 次更新、停止容差为 `1e-9`。残差为 `||P_T(x−τg)−x||/τ`，其中 `τ` 取三角形最长边长度，点退化时取 `1`。计算残差只用当前点已有的梯度做一次投影。残差达到容差才报告 `Converged`。达到次数上限为 `IterationLimit`，回溯没有接受候选为 `LineSearchStalled`。

| 当前结果 | 判读 |
| --- | --- |
| `phi < 0` | `overlap`，当前点已在球内，可确认重叠。 |
| `phi = 0` 且状态不是 `Converged` | `on surface`，当前点在球面上。 |
| `phi > 0`，尚未收敛 | `unresolved`，当前点在球外，不能据此证明整个三角形分离。 |
| 已收敛，`0 <= phi <= 1e-10` | `near tangent`，按显示容差接近相切。 |
| 已收敛，`phi > 1e-10` | `separated`，在所设残差容差下判为分离。 |

在默认场景按三次 `N`，沿两段箭头看最近接受的一步。蓝色 **P** 是这一步开始时的 `current.point`，黄色 **Q** 是 `unprojected = P − α grad(P)`，绿色 **Q′** 是 [closest_point 返回的 point](../crates/triangle-sdf-demo/src/iteration.rs#L172)。左侧显示三点坐标、接受的 α 和回溯次数。初始态只有种子点。回溯期间被拒绝的试算不会出现在图中。

再按一次 `N` 会看到[第 4 步](../results/triangle-sdf/projection.log)回溯一次，接受 α = 0.5。橙色连线保留迭代轨迹，粉色球面点和白色外法线对应最新的 Q′。

查询点到达球心时，梯度不存在，报告 `CenterSingularity`。残差 `0` 是该状态的停止约定。正半径时没有唯一的径向球面点。半径为零时球面点为 `c`，法线仍不存在。

## 控件与场景

| 控件 | 操作 |
| --- | --- |
| `N` / `N Step` | 暂停并尝试一次更新。 |
| 空格 / `Play` / `Pause` | 播放或暂停。 |
| `R` / `R Reset` | 从当前种子重新开始并暂停。 |
| `Tab` | 循环切换四个初值并重新开始。 |
| 左 / 右、上 / 下 | 球心沿 `X`、`−Z/+Z` 每次移动 `0.05`。 |
| `W` / `S` | 球心沿 `+Y/−Y` 每次移动 `0.05`。 |
| `+` / `−` | 半径增减 `0.05`，最小为零。 |
| `[` / `]` | 初始步长减半或加倍并重新开始。 |
| 左拖、右拖或 `Shift` + 左拖、滚轮 | 旋转、平移、缩放相机。 |
| `F` / `F Fit` | 适配当前几何。 |
| `Esc` | 退出。 |

数字键 `1..8` 依次选择 `interior`、`separated`、`tangent`、`edge`、`vertex`、`center`、`collinear`、`point`。最后两个场景使用共线或重合顶点。场景名用于选择固定输入，当前结果以实际迭代状态为准。

改变球位置、半径或步长会清空旧轨迹并暂停。切换场景还会适配相机。鼠标相机操作限于右侧绘图区；窗口尺寸与 framebuffer 尺寸分开换算，支持 resize 和 HiDPI。

## 验证与限制

默认场景从顶点 A 出发。[实测轨迹](../results/triangle-sdf/interior.txt)中，第 2 步 φ 仍为 `+0.161627`，判定为 `unresolved`。第 3 步 φ 降至 `−0.448180`，这时就可以确认重叠。求解继续到第 25 步，φ 为 `−0.45`，残差为 `8.02e-10`，状态变为 `Converged`。

[八个预设的 release 运行](../results/triangle-sdf/matrix.log)均退出成功。逐行核对了轨迹点的 φ 和法线。`vertex` 和 `point` 从选定的初值就满足停止条件，因此为 0 步。`center` 在第 3 步到达球心，状态为 `CenterSingularity`。

[工作区测试](../results/triangle-sdf/tests.log)共通过 125 项，包含本实验的 14 项数学测试、4 项命令行测试和 4 项原生窗口逻辑测试。[格式检查](../results/triangle-sdf/fmt.log)、[Clippy](../results/triangle-sdf/clippy.log) 和 [release 构建](../results/triangle-sdf/build.log)均通过。

```sh
cargo fmt --all -- --check
cargo test --offline --workspace --all-targets
cargo clippy --offline --workspace --all-targets -- -D warnings
cargo build --offline --release -p triangle-sdf-demo
```

在有图形设备的桌面环境中，以下命令打开原生窗口并保存 PNG 和同名文本报告。若算法提前停止，就截取停止时的状态。

```sh
cargo run --offline --release -p triangle-sdf-demo -- --capture results/triangle-sdf/native-projection.png --capture-after-iterations 3 --exit-after-capture
```

[本次截帧](../results/triangle-sdf/native-entry.log)在创建 OpenGL 像素格式时失败，进程退出码为 101。当前执行环境未生成截图，未实测画面、鼠标键盘、窗口缩放和 Retina 显示。

当前只实现解析球 SDF。极端输入可能超出浮点表示范围并返回错误。原生显示限制坐标绝对值与半径不超过 `10000`，更大输入使用 `--headless`。

先读 [iteration.rs](../crates/triangle-sdf-demo/src/iteration.rs) 中的 `new` 和 `step`，再看 [geometry.rs](../crates/triangle-sdf-demo/src/geometry.rs) 中的球查询与投影。[report.rs](../crates/triangle-sdf-demo/src/report.rs) 输出轨迹，[native.rs](../crates/triangle-sdf-demo/src/native.rs) 绘制并处理输入，[presets.rs](../crates/triangle-sdf-demo/src/presets.rs) 保存固定输入。

方法背景见 [SIGGRAPH 2021 §2.3.2](https://siggraphcontact.github.io/assets/files/SIGGRAPH21_friction_contact_notes.pdf#page=54) 和 [Macklin 等，2020](https://mmacklin.com/sdfcontact.pdf)。本实验采用世界空间投影与回溯。
