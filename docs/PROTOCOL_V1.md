# Physics binary protocol v1

状态：本项目第一版可验证协议。物理生产者与显示消费者运行在两个独立进程；渲染器消费状态，不积分物理。当前适配器使用子进程 stdin/stdout 管道，仅作为 v1 验证载体。UDS、共享内存或本地 TCP 的长期选择尚未确定，协议不把它们锁死。

协议 crate 为 `crates/physics-protocol`，零第三方依赖，不引用 Parry、窗口系统、WebGL、JSON 或模拟算法。所有多字节字段逐项使用 `to_le_bytes` / `from_le_bytes`，**不直接发送 native struct、指针、usize、Rust enum 内存或原生对齐填充**。

## 1. 帧头与流边界

每包 = 固定 24 字节头 + 恰好 `payload_length` 字节载荷。所有整数及 IEEE-754 浮点数均为小端序。

| 字节偏移 | 字段 | 类型/大小 | v1 约束 |
| ---: | --- | --- | --- |
| 0 | magic | 4 字节 | ASCII `PHYS`，即 `50 48 59 53` |
| 4 | version | u16 / 2 | 固定 `1` |
| 6 | type | u16 / 2 | 见下表，不接受未知值 |
| 8 | payload_length | u32 / 4 | 不包括 24 字节头，不超过 4 MiB |
| 12 | sequence | u32 / 4 | 每个发送方向独立，从 1 开始逐包加 1 |
| 16 | simulation_tick | u64 / 8 | 当前场景代数中的物理积分步数 |

长度不含任何隐式 padding。编码中显式列出的 reserved 字段必须为 0。消息载荷后不允许多余字节。

| type | 消息 | 通常方向 |
| ---: | --- | --- |
| 1 | HELLO | 消费者 → 生产者 |
| 2 | HELLO_ACK | 生产者 → 消费者 |
| 3 | SCENE_DEF | 生产者 → 消费者 |
| 4 | FRAME_STATE | 生产者 → 消费者 |
| 5 | CONTROL | 消费者 → 生产者 |
| 6 | ACK | 生产者 → 消费者 |
| 7 | ERROR | 生产者 → 消费者 |
| 8 | DEBUG_DATA | 生产者 → 消费者 |
| 9 | TELEMETRY（显式启用的可选扩展） | 生产者 → 消费者 |

`sequence` 计算全部消息，包括 ACK、ERROR 和 DEBUG_DATA；双方的序列号独立，不是请求/响应共用一个计数器。重复、遗漏、乱序、0 或 u32 回绕均为连接错误。到 `u32::MAX` 后不能继续发送，须建立新连接。`request_sequence` 才用于关联一条 CONTROL 与其 ACK/ERROR。

`simulation_tick` 不使用墙钟时间，也不是渲染帧号。同一代中 FRAME_STATE tick 可以相等（重新读取当前状态），不能回退。场景重置后代数递增、tick 回到 0。模拟秒数为 `tick * SCENE_DEF.dt`。

字节流允许任意分段和多包粘连，消费者必须按头长度拼接；不能把一次 `read` 当作一包。包间干净 EOF 是正常断开，半头或半载荷 EOF 是截断错误，不能把已收到部分的数据当作完整帧。

## 2. 公共值类型

- `vec3`：3 个 f32，12 字节。
- `quat`：4 个 f32，顺序 **x, y, z, w**，16 字节。
- `pose`：position vec3，接着 rotation quat，共 28 字节。
- `array<T>`：u32 元素数量，接着数量个连续记录。
- `config`：scene u8、broad u8、solver u8、reserved u8、count u32、iterations u32，共 12 字节。

scene：1=Stack，2=Chain。broad：1=NxN，2=SAP。solver：1=PGS，2=FreeFlight。场景动态体参数 `count <= 4096`；PGS 迭代数为 `1..=200`，FreeFlight 可为 `0..=200`。count 是内置场景生成参数，消息中各数组另有各自明确数量。

全部显示浮点值必须有限，四元数平方范数与 1 的差不超过 `1e-3`；接触法向使用相同的单位长度容差。四元数正负号不做规范化，因为 q 与 −q 表示同一旋转。坐标单位按项目场景的米、秒理解。

内部物理仍为 f64，只有协议显示值转换为 f32。转换不是无损的，例如 `100000001_f64 as f32` 已不能保留个位差异。接收和再次编码应保留原有 f32 位模式（包括 −0 和有限 subnormal），不应将显示值写回内部 f64 模拟。远离原点、很大尺度或极小差值可能产生可见量化；本版没有浮动原点方案。

ID 均为 u32。0 是合法对象 ID。Body、Collider、Joint 的 ID 各自独立，代数内唯一且稳定，不要求连续，不依赖数组下标。相同数值 ID 可以在新场景代数中复用。所有关联必须显式按 ID 映射，不能把 ColliderId 当作 BodyId。

## 3. HELLO / HELLO_ACK

HELLO（8 字节）：min_version u16、max_version u16、process_id u32。版本范围须为正且 min<=max，PID 必须非 0。

HELLO_ACK（8 字节）：selected_version u16、reserved u16、process_id u32。v1 selected_version 必须为 1。生产者只接受支持范围包含 1 的 HELLO，回复自己的 PID；客户端检查服务端 PID 与自身不同，从实际进程身份确认计算与显示分离。

当前包头解码器只支持 version=1。HELLO 中的版本范围用于明确兼容协商，不意味着 v1 解码器能够解析任意未来版本的帧头。无重叠版本的 HELLO 可以收到关联 ERROR 后断开；未知帧头版本直接拒绝并关闭。

新连接的顺序为：

```text
consumer: HELLO(seq=1, tick=0)
producer: HELLO_ACK(seq=1, tick=0)
producer: SCENE_DEF(seq=2, generation=1, tick=0)
producer: FRAME_STATE(seq=3, generation=1, tick=0)
```

客户端在收到合法 HELLO_ACK 和 SCENE_DEF 之前，不接受 FRAME_STATE。HELLO_ACK 只出现一次。

## 4. SCENE_DEF

仅在初次连接及成功重置场景后发送，不能每个物理步重复发送。字段依次为：

```text
generation u32
config (12 bytes)
dt f64
array<BodyDef>
array<ColliderDef>
array<JointDef>
```

固定开销 36 字节，包括三个数组的 count。dt 必须有限且为正。

BodyDef（36 字节）：id u32、dynamic u8（仅 0/1）、reserved u8、reserved u16、世界 pose（28 字节）。它定义初始刚体位姿，静态体之后不在 FRAME_STATE 中重复发送。

ColliderDef（52 字节）：id u32、body_id u32、geometry_kind u16、reserved u16、half_extents vec3、local_pose（28 字节）。v1 geometry_kind=1 表示 Cuboid，半尺寸必须逐轴有限且为正。local_pose 相对所属刚体；消费者组合刚体世界 pose 和 local_pose 后绘制。v1 未实现其他几何，遇到未知 kind 不能猜测记录长度。

JointDef（40 字节）：id u32、body_a u32、body_b u32、local_a vec3、local_b vec3、rest_length f32。两侧 body 必须已定义且不同，锚点有限，静长有限且非负。

generation=0 保留不用；新连接从 1 开始，后续必须严格加 1。SCENE_DEF 的头 tick 必须为 0。接收后清除旧 frame/debug 和旧代 ID 映射，新一代首个 FRAME_STATE 也必须为 tick=0；不能在定义新场景前接收新代帧。代数 u32 耗尽时须新建连接，不能回绕。

## 5. FRAME_STATE

```text
generation u32
dynamic_body_count u32
repeat dynamic_body_count times:
    body_id u32
    position vec3
    rotation quat
```

每刚体严格 **32 字节**；载荷大小为 `8 + count * 32`。只发送动态体，不发送速度、几何、拓扑、静态体或调试数据。

客户端必须验证 ID 集合**恰好等于**当前 SCENE_DEF 的动态 BodyId 集合：禁止重复、静态、未知及遗漏 ID。不能仅按数组长度匹配。数组顺序不承担身份语义。generation 必须是当前已定义代数，同代 tick 不回退。

## 6. CONTROL / ACK / ERROR

CONTROL 公共前缀：generation u32、command u16、reserved u16，共 8 字节，后接命令特有字段：

| command | 操作 | 附加字段 |
| ---: | --- | --- |
| 1 | Reset | config，共 12 字节 |
| 2 | Step | steps u32，服务器语义要求 `1..=240` |
| 3 | Snapshot | 无 |
| 4 | SetDebug | mask u32 |
| 5 | Shutdown | 无 |
| 6 | SetTelemetry（可选扩展） | enabled u8（0/1）、reserved u8、reserved u16，共 4 B |

generation 指客户端当前场景代数，Reset 也发送旧/当前代数；成功后生产者加 1。CONTROL 头中的 tick 应为消费者最近确认的物理 tick，生产者验证请求的代数和 tick，拒绝过期控制。没有文本/JSON 参数。

每个客户端最多一条 CONTROL 在途，必须等关联 ACK 或 ERROR 后再发下一条。响应语法：

```text
Step / Snapshot: FRAME_STATE + [DEBUG_DATA if mask != 0] + [TELEMETRY if enabled] + ACK
Reset: SCENE_DEF(new generation, tick=0) + FRAME_STATE + [DEBUG_DATA] + [TELEMETRY if enabled] + ACK
SetDebug: DEBUG_DATA + ACK
SetTelemetry: TELEMETRY + ACK
Shutdown: ACK, then process exits
```

ACK 为事务结束标志，字段为 request_sequence u32、generation u32、kind u16、reserved u16，共 12 字节；kind 与 command 编号相同。其代数与 tick 对应刚发送的最终状态。客户端事务层还须检查 ACK 关联请求、操作种类和预期 tick（例如成功 Step 的最终 tick 恰好为请求 tick+steps），不能只检查非回退。

ERROR：request_sequence u32、code u16、reserved u16、text_length u32、UTF-8 文本（最大 1024 字节）；code 非 0。ERROR 结束对应失败事务，不代表一帧。结构合法但不适用于当前会话的控制（如过期代数/tick、非法 Step 数量）可以回复 ERROR 后保留连接；消息结构、版本、长度、未知枚举、非法数值或序列号错误属于致命协议错误，关闭字节流，不尝试扫描下一段 magic 重新同步。

错误码 u16 保留给生产者定义，当前建议 1=InvalidControl、2=Generation/StateMismatch、3=Simulation、4=Handshake；消费者必须能够显示未知非零错误码。物理步失败不自动承诺回滚已经执行的部分步；生产者应停止并让使用者重置，不伪造成功 ACK。

## 7. DEBUG_DATA

调试数据是独立可选消息，不改变 FRAME_STATE 的 32 字节记录。按需 mask 位：1=CONTACTS、2=JOINTS、4=AABBS、8=PAIRS；未知位拒绝，0 表示关闭并清空所有图层。

```text
generation u32
mask u32
array<DebugContact>
array<DebugJoint>
array<DebugAabb>
array<Pair>
```

固定开销 24 字节（含四个 count）。未启用的图层对应数组必须为空。

| 记录 | 字段 | 大小 |
| --- | --- | ---: |
| DebugContact | collider_a u32、collider_b u32、point_a vec3、point_b vec3、normal vec3、separation f32 | 48 B |
| DebugJoint | id u32、world_a vec3、world_b vec3、absolute_error f32 | 32 B |
| DebugAabb | collider_id u32、min vec3、max vec3 | 28 B |
| Pair | collider_a u32、collider_b u32 | 8 B |

所有调试点、锚点、AABB 和法向均在世界空间。接触法向由 collider_a 指向 collider_b，负 separation 表示穿透；同一对可以有多个接触。Pair 和接触的两个 ColliderId 必须满足 a<b；候选 Pair 不能重复。AABB 逐轴 min<=max，其显示值可包含生产者实际 broad phase 的预测扩张。Joint ID 和 AABB ColliderId 数组内不可重复。

DEBUG_DATA generation/tick 必须对应当前 FRAME_STATE，不能将旧代或旧帧图层叠加在新位姿上。所有 Collider/Joint 引用必须存在于场景定义。SetDebug 即便 mask=0 也发送空 DEBUG_DATA，明确清空图层。调试检测不应改变 Solver 自身的窄相位历史；物理进程使用独立观察管线。

## 7a. 可选的 TELEMETRY 扩展

兼容策略：原 v1 的 24 B 头、HELLO/HELLO_ACK、SCENE_DEF、FRAME_STATE 和旧命令的字节布局保持不变。新服务端在每条新连接默认关闭 telemetry，未发送 `SetTelemetry(true)` 的旧客户端不会收到 type=9，原有默认事务仍最多 4 包。支持该扩展的客户端显式请求启用后，最大事务扩为 5 包：Scene + Frame + Debug + Telemetry + ACK。关闭时回复一次空采样 TELEMETRY + ACK 清除显示，然后不再随 Frame 发送。

该可选扩展不表示旧生产者认识 opcode=6；将新 viewer 指向不支持扩展的旧服务端时，可能因未知控制命令关闭连接，需要匹配支持该扩展的服务端。没有用扩大原 HELLO 载荷或忽略未知消息来伪装兼容，版本协商头仍为 v1。

TELEMETRY 载荷固定 **48 B**，加头总包长 72 B：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| generation | u32 | 当前场景代数。 |
| sampled | u8 | 0/1，是否有当前 tick 对应的已完成物理步样本。 |
| reserved | u8 + u16 | 均为 0。 |
| total_ns | u64 | 单个固定物理步的实际单调 wall-clock 区间。 |
| broad_ns | u64 | 该步实际求解管线的 AABB、候选算法、过滤与规范化阶段。 |
| narrow_ns | u64 | 同一实际求解管线的缓存维护、Parry 查询和 Contact 转换。 |
| solver_ns | u64 | PGS 约束行准备与关节/接触迭代区间，FreeFlight 为 0。 |
| integration_ns | u64 | 重力 kick 与姿态 drift 两个实际积分区间之和。 |

头 `simulation_tick` 必须等于当前 FRAME_STATE 的 tick，generation 也必须相同；不能把旧代/旧 tick 的采样附着于新状态。多步 Step 只保留最后一个固定步，不是整批请求、平均值或渲染帧时间。Pause/Snapshot 复用最近一步采样，不重新对观察管线或传输计时。Reset 清空样本，tick=0 时 `sampled=false`；未采过样本或显式关闭时也为 false，所有 duration 为 0，UI 应显示 unavailable/—，不能把这些 0 当作已测耗时。

只有启用时才调用真实 `Solver::step_profiled`。PGS/FreeFlight 的既有 `step` 与 `step_profiled` 共用同一执行代码，不改变物理算术或对象布局；外部 Solver 可不实现该可选方法，默认执行其原 step 并返回无采样，服务端不会估算一个假的 solver 时间。

各组件均在真实阶段边界直接测量，broad/narrow 不来自独立调试 observer。total 包含上述步骤、计时与其他步内 bookkeeping，**不含** World 完成后的验证、序列化、管道往返、调试重算或渲染。约束临时存储在 drift 后按原顺序释放，其释放属于 total 的其余部分。组件非负，checked 求和不超过 total；差值表示未归入组件的其他步内开销，不将它反推为 solver 时间。纳秒转毫秒时除以 1,000,000；壁钟数据可能包含系统调度等待，不是 CPU cycle 或性能保证。渲染 FPS 在 viewer 本地测量，不发送到这条物理采样消息中。

## 8. 有界内存、背压与传输替换

| 硬限制 | 数值 |
| --- | ---: |
| 单包载荷 | 4,194,304 字节（4 MiB） |
| BodyDef / BodyState 数量 | 16,384 |
| ColliderDef / DebugAabb 数量 | 32,768 |
| JointDef / DebugJoint 数量 | 32,768 |
| DebugContact / Pair 数量 | 65,536 |
| ERROR 文本 | 1024 UTF-8 字节 |
| 内置场景配置动态体参数 | 4096 |

解码先校验帧头，再分配最多 4 MiB 载荷。每个数组在分配前验证 count 上界、`count * record_size` 的 checked 乘法，以及剩余载荷是否足够。逐数组合法不代表组合载荷可以超过总上限，编码器也逐次限制全包大小。大数据测试使用 16,384 个 BodyState，完整包为 **524,320 字节**，没有重复发送静态数据。

公开适配器 API：

```rust
trait Transport {
    fn send(&mut self, tick: u64, message: &Message) -> Result<u32>;
    fn receive(&mut self) -> Result<Option<Packet>>;
}
```

`FramedTransport<R: Read, W: Write>` 组合 `PacketReader` 与 `PacketWriter`，可用于 child stdin/stdout、文件、内存及其他双向字节流；每次 send 返回本方向 sequence，并在完整包后 flush。任何 write/flush 失败都会 poison writer，因为对端可能已读到部分包，不能使用同一 sequence 无声重试。reader 在致命错误后同样不可继续使用。

管道适配器本身是阻塞读写，v1 不含网络监听、共享内存布局或通用读写超时。一个在途 CONTROL 加事务式响应提供背压，不能使用无界命令/帧队列。v1 不在部分消息中丢字节、不跨 SCENE_DEF 丢弃帧，也不擅自丢弃 ACK/ERROR。未来异步流式传输的完整帧丢弃、重同步、延迟和共享内存所有权策略需要另行明确；当前不宣称已经解决。

`ClientState` 是只存状态的消费者校验器，不算物理：握手、消息方向、服务方向 sequence、连续代数、首帧 tick0、非回退 tick、完整动态身份映射、debug 引用、telemetry 的代数/tick 与整数计时约束和 ACK tick 一致性由它检查。单条 CONTROL 的预期响应序列、telemetry 是否已显式启用与 ACK/ERROR 请求关联由上层客户端事务层检查。

## 9. 实际检查

```sh
cargo test --offline -p physics-protocol
cargo clippy --offline -p physics-protocol --all-targets -- -D warnings
```

原 v1 基线实际执行结果（2026-12-30）：协议测试 18 passed、0 failed。新增可选 telemetry 后实际执行为 **20 passed、0 failed**（1 项计数器耗尽单元测试、19 项集成验收），Clippy 成功退出且无警告。测试耗时不是协议吞吐性能基准。上述执行均无窗口、无网络监听。

协议测试覆盖：准确 24 字节黄金头、全部消息/命令 roundtrip、32 字节动态记录、坏 magic/version/type/sequence、reserved/尾字节/UTF-8、无效长度/数量、NaN/Infinity/非单位四元数/几何拓扑、任意短读和粘连、每个截断边界、重复/跳跃序列号、计数器耗尽、partial write 后不可重试、握手/代数/身份/静态过滤、debug mask/映射/单位/tick、f64→f32 量化与 f32 位模式，以及 16,384 刚体大帧和组合 debug 总大小限制。

Telemetry 新增测试覆盖固定 48 B 布局、bool/reserved/截断、u64 求和溢出、组件和不得大于 total、无样本必须全零，以及当前场景/tick 映射和新帧清缓存。物理侧另有真实子进程测试验证暂停复用样本、重置清空、多步取最后一步、默认关闭不改变旧 v1 响应、FreeFlight solver=0；profiled 与原 step 的刚体姿态/速度逐项相同，broad/narrow 纳秒数逐项等于实际 Solver 管线统计。

本规范不声称原生 GPU 窗口或跨操作系统测试已经完成。双进程真实入口、原始 Rust 状态对照及窗口验收分别由项目原生可视化验收记录列出；不能用 codec 单元测试替代它们。
