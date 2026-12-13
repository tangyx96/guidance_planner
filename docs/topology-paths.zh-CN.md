# Guidance Planner 拓扑路径生成、去重与筛选

本文按函数解读 `2c41883` 的实现。ROS1 和 ROS2 示例都通过 `GlobalGuidance` 传入机器人起点、动态障碍预测和目标，再调用 `Update()` 取得多条引导轨迹。轨迹的拓扑类别由各自的**时空几何路径**确定，三次样条在完整路径筛选之后生成。 [ROS1 示例](../src/ros1_example.cpp#L112) · [ROS2 示例](../src/ros2_example.cpp#L123)

## 1. 单帧调用链与数据约定

```text
SetStart + LoadObstacles + (SetGoals 或 LoadReferencePath)
└─ GlobalGuidance::Update
   ├─ PRM::LoadData                                装载环境、投影起点和目标
   ├─ PRM::Update                                  构建时空 Visibility-PRM
   │  ├─ Graph::Initialize / PRM::SampleNewPoints
   │  └─ 逐样本判断可见性
   │     ├─ AddGuard
   │     └─ [CheckGoalConnection] → AddSample        可行性检查、连接器局部去重
   ├─ GraphSearch::Search × 目标数                   DFS 枚举完整路径
   ├─ PathSelectionCost → KeepTopologyDistinctPaths 全局排序、拓扑去重、限制输出数
   ├─ PRM::PropagateGraph                            保存下一帧可复用的节点
   ├─ CubicSpline3D → [Optimize]                     拟合和可选优化
   └─ IdentifyPreviousHomologies                     匹配上一帧类别，默认选 outputs_[0]
```

| 概念 | 代码里的含义 |
| --- | --- |
| `k` | `SpaceTimePoint::Time()` 保存的时间索引。以当前帧为原点，起点 `k=0`，目标 `k=N`。插值或跨帧传播后可为小数。 |
| `DT`、`CONTROL_DT` | `DT=T/N` 是预测时间步长，`CONTROL_DT=1/clock_frequency` 是重规划周期。也可通过 `SetPlanningFrequency(f)` 更新后者。 |
| `PosTime()`、`MapToTime()` | 分别得到 `(x,y,k)` 和 `(x,y,k*DT)`。可见性与 H-signature 使用前者，时空长度和部分可视化使用后者。 |
| `GUARD` | 稀疏覆盖自由空间的节点。主流程中起点也是 guard。 |
| `CONNECTOR` | 桥接两个端点的节点。典型链路为 `起点 → C → G → C → 目标`，也可只有 `起点 → C → 目标`。 |
| `GOAL` 与 `Goal::cost` | 图中的终端节点以及输入给规划器的目标代价。两个不同位置的目标可以有相同代价。 |
| `GeometricPath` | 有序 `Connection` 序列。边引用节点，来自图搜索的路径随本帧图使用。 |
| `OutputTrajectory` | 输出对象，携带几何路径、样条、`topology_class`、颜色和历史选中标记。输出数组下标和拓扑类别 ID 是两个量。 |

当前的 `SpaceTimePoint` 类型别名是 `SpaceTimePointDim<2,2>`，存储 `(x,y,k)`。代码保留了三状态版本的部分分支，只有切换类型别名后才会把航向放进节点状态。配置 `dynamics/connections: Dubins` 只切换边类型。 [时空类型](../include/guidance_planner/types/type_define.h) · [时间转换](../include/guidance_planner/types/space_time_point.h) · [配置读取](../src/config.cpp)

## 2. 准备输入

### `GlobalGuidance::SetStart`、`LoadObstacles`

`SetStart` 保存平面起点、航向 `yaw` 和速度向量 `v*(cos(yaw), sin(yaw))`。初始速度用于起点处的局部加速度检查和输出时间样条的边界条件。参考线入口可随后用参考线在当前位置的切向角覆盖 `orientation_`，速度向量仍来自 `SetStart`。 [起点设置](../src/global_guidance.cpp#L284)

动态障碍用当前中心 `positions_[0]`、未来中心 `positions_[1..N]` 和一个固定半径表示。若输入少于 `N+1` 个位置，`LoadObstacles` 取最后两项的位移，逐步外推至索引 `N`。补齐分支需要已有至少两个位置。更长的序列原样保留。静态障碍是二维半空间，允许侧为 `Aᵀp ≤ b`。 [障碍输入](../src/global_guidance.cpp#L109) · [障碍与目标类型](../include/guidance_planner/types/types.h)

### `SetGoals`、`LoadReferencePath`、`SampleAlongReferencePath`

- `SetGoals` 拷贝调用方给出的目标状态和代价。
- `LoadReferencePath` 从 `s_start` 到 `s_best = s_start + N*DT*reference_velocity_` 均匀取纵向索引 `i`，在每处用参考线单位切向逆时针旋转 90° 得到左法向。横向索引 `j` 从 `-floor(grid_vert/2)` 到 `floor(grid_vert/2)`，目标偏移为 `(left-right)/2 + j*v_step`，其中 `width=left+right`，多列时 `v_step=width/(grid_vert-1)`。首行只放 `j=0`，投影和过滤前共有 `1+(grid_long-1)*grid_vert` 个目标。纵向行数至少为 2，横向列数须为正奇数，纵向步长须大于 0.05。
- 左宽 3 米、右宽 1 米且横向三列时，各列相对参考线的左法向偏移为 `-1、+1、+3` 米。中列 `j=0` 位于走廊中点，首行也用这个横向位置。若只设一列，间距置零，唯一一列同样位于走廊中点。
- 参考线目标代价是 `2*abs(grid_long-1-i) + abs(j)`。例如三行三列时，三行依次是 `[4]`、`[3,2,3]`、`[1,0,1]`，末行的中心索引代价最低。所有目标最终都在 `k=N`，纵向索引只决定位置和代价。
- `SampleAlongReferencePath` 只绑定走廊采样函数，可配合 `SetGoals` 使用。 `LoadReferencePath` 同时设置目标并绑定采样函数。在同一轮输入中，`SetGoals` 和 `LoadReferencePath` 二选一。 `Update()` 进入下一轮时会清除 `goals_set_` 标记。设置目标和切换采样器是两个独立操作。

[目标网格](../src/global_guidance.cpp#L182) · [仅设置走廊采样](../src/global_guidance.cpp#L142)

### `PRM::Init`、`PRM::LoadData`

`Init` 创建 `Graph`、普通 `Environment` 和 `Sampler`，按 `homotopy/comparison_function` 选择比较器。精确匹配 `UVD`、`Winding`、`None` 时进入对应分支，其他字符串走 `Homology`。同一个实例服务于建图、完整路径去重和类别跟踪。 [PRM 初始化](../src/prm.cpp#L30)

`LoadData` 把障碍拷贝给环境，将起点置于 `k=0` 并以 `0.1` 投影裕量调整位置。它不在投影后对起点调用 `InCollision`。对每个目标，在 `k=N` 先按 `0.5` 裕量投影，再做一次点碰撞检查，仍碰撞的目标被丢弃。余下的目标保留原成本、按成本升序排列，再用投影后的起点和目标更新均匀采样边界。 [数据装载](../src/prm.cpp#L78)

## 3. Visibility-PRM 如何生成图

### `PRM::Update`、`Graph::Initialize`、`Graph::AddNode`

每帧重置比较器缓存、节点图和样本槽位，然后启动以 `sampling/timeout` 毫秒为预算的计时器。主流程走多目标 `Graph::Initialize(start, goals)`，放入 ID 为 `-1` 的起点 guard，再放入 ID 依次为 `-2,-3,…` 的目标并回写 `Goal::node`。初始化结束时没有边。另一个单目标重载把目标建成 `GUARD`，主流程使用的参数是目标向量。 [PRM 建图入口](../src/prm.cpp#L154) · [图初始化](../src/graph.cpp#L17)

`nodes_` 用 `std::list` 保存节点，`AddNode` 复制节点后返回稳定的地址，邻接表持有这些地址。 `Graph::Clear` 会使旧图节点地址失效，并把连接器的自增 ID 计数复位。 `AddGuard` 用样本下标作为节点 ID，`AddSample` 用 `GetNodeID()` 分配连接器 ID。两者各自生成非负整数，源码未划分独立 ID 区间。DFS 的访问检查、邻居替换和路径结构相等都使用节点 ID，排查分支异常时需要核对实际 ID。 [图存储](../include/guidance_planner/graph.h) · [ID 分配](../src/graph.cpp#L81)

### `Sampler::SetRange`、`DrawSample` 和三种采样函数

| 函数 | 取样方式 |
| --- | --- |
| `SetRange` | 起点和有效目标的轴对齐包围盒，每轴最小值再减 `sampling/margin / 2`，最大值再加相同长度。 |
| `SampleUniformly` | 在盒内独立均匀抽样 `x,y`，时间调用 `random_generator_.Int(N-2)+1`，用于生成中间时刻的样本。 |
| `SampleAlongPath` | 在绑定的 `[s_start,s_best]` 上抽取纵向参数，横向偏移从 `[-left,right]` 抽取。位置为参考线点加偏移乘参考线正交向量，时间仍单独抽取。空参考线回落到均匀采样。 |
| `SampleUniformlyWithOrientation` | 先做均匀采样，再给航向分量赋 `0.785398 - π/2 + π*U`。只有三状态时才通过 `PRM::Init` 选中。 |

`DrawSample(i)` 通过绑定函数写入第 `i` 个预分配槽位，返回该槽位引用。 `Clear()` 重建槽位，`Sample::success` 初始为真。 `Reset()` 重置随机生成器，`PRM::Reset()` 会先把种子加 1 并清空旧节点。 [采样器](../src/sampler.cpp) · [样本类型](../include/guidance_planner/sampler.h)

### `PRM::SampleNewPoints`

1. 用 OpenMP 对 `n_samples_` 个槽位批量调用 `DrawSample`。
2. 复用槽位排在前面。若 `i < previous_nodes_.size()`，用旧节点的位置和时间覆盖刚抽到的值。
3. 如果点在障碍里，先投影再检查，仍碰撞则记 `success=false`。循环继续处理其他槽位。
4. 复用点若成功且发生投影，写回 `previous_nodes_[i].point_`，使之后从旧节点重建连接器时采用同一个点。

并行采样全部返回后，`PRM::Update` 依下标串行建图。它先跳过失败槽位，再检查计时器，超时就结束插点；单次可见性检查或比较调用不会由该计时器打断。此预算覆盖采样和建图经过的时间，完整路径搜索、去重和样条计算在其后执行。 [样本生成](../src/prm.cpp#L292)

### `Environment::InCollision`、`ProjectToFreeSpace`、`IsVisible`

这三项检查用途各异，尤其需要区分点和边。

| 操作 | 动态障碍 | 静态半空间 |
| --- | --- | --- |
| `InCollision(point, margin)` | 在 `round(k)` 取中心，平面距离严格小于 `radius+margin` 时判碰撞。 | 任一 `Aᵀp > b` 即碰撞，与 margin 无关。 |
| `ProjectToFreeSpace(point, margin)` | 按传入的整数 `k` 逐障碍径向推出到 `radius*(1+margin)`。时空点重载隐式把小数 `k` 截断再取障碍位置，只回写平面位置。 | 留有投影分支，具体更新语句处于注释中。 |
| `IsVisible(a,b)` | 委托 `IsVisibleRayCast`，比较候选时空直线段与每个障碍的 `N` 段预测中心线。 | RayCast 只遍历动态预测。 |

RayCast 以 `(x,y,k)` 构造 `a+b*t` 和 `c+d*s`，从两条无限直线求最近点参数，将两参数各自截断到 `[0,1]`，再检查 `||(a-c)+b*t-d*s|| < radius`。它遍历整个预测窗的中心线段，也适用于 UVD 的跨路径连线。代码没有针对分母 `-(|b|²|d|²-(b·d)²)` 为零的平行或退化段单独分支，也没有在钳位某个参数后重新求解另一个。备选的 `IsVisibleRaySampling` 和 `IsVisible2D` 没有接入主入口。选用 Dubins 时，建图可见性仍检查**端点之间的直线**，而 Dubins 曲线用于路径表示、取点和积分。 [环境碰撞与可见性](../src/environment.cpp#L16) · [投影](../src/environment.cpp#L135)

### `FindVisibleGuards`、`IsGoalVisible`、`CheckGoalConnection`

`FindVisibleGuards` 扫描已插入的 `GUARD`，包括起点，按 `IsVisible(sample, guard)` 收集。 `IsGoalVisible` 同样检查到某个目标节点的时空直线。 `PRM::Update` 先找当前目标表中的第一个可见目标，再按下表决策。

| 可见 guard 数 | 至少一个可见目标 | 本样本的处理 |
| ---: | :---: | --- |
| 0 | 否 | 调用 `AddGuard`。只有通过附加 `0.1` 加法裕量的点碰撞检查才入图。 |
| 2 | 否 | 调用 `AddSample`，尝试桥接两个 guard。 |
| 1 | 是 | 从第一个可见目标开始继续扫，依次检查可见性与 `CheckGoalConnection`。找到第一个有效目标后调用 `AddSample`，尝试桥接该 guard 和这个目标。 |
| 其他 | 任意 | 跳过。包括只看到一个 guard、只看到目标、看到三个 guard，以及同时看到两个 guard 和目标。 |

`CheckGoalConnection` 构造 `guard → 样本 → goal` 的局部路径并调用 `GeometricPath::isValid`，成功则返回这个目标。每个样本最多提交一个目标；调用 `AddSample` 后，若所选目标与下一目标代价相同，会交换 `goal_nodes_` 中的两个指针。交换之后未来样本和 DFS 可见到新的顺序。 `AddSample` 即使丢弃了这个样本，此交换仍可能发生。 [建图分支与目标尝试](../src/prm.cpp#L154) · [guard 扫描](../src/prm.cpp#L486)

## 4. 局部可行性与连接器去重

### `GeometricPath`、`Connection::isValid`、`GeometricPath::isValid`

`GeometricPath(nodes)` 复制指针序列，按 `Time()` 升序排序，给相邻节点分别创建 `StraightConnection` 或 `DubinsConnection`。即使输入节点在空间上看起来前后颠倒，边的起止顺序仍由时间决定。对相同时间的节点，此排序没有额外的平局规则。 [路径构造](../src/types/paths.cpp#L13)

`AddSample` 用临时节点先构造两条边，局部检查的具体顺序如下。

1. `GeometricPath::isValid` 要求至少两条边，并逐边调用 `Connection::isValid`。Dubins 边还要求最短 Dubins 曲线构造成功。
2. `connection_filters/forward` 开启时，归一化端点位移与起始朝向向量的点积须 `≥ 0`。检查基于平面方向，与 DFS 的时间方向检查是两回事。
3. `connection_filters/velocity` 开启时，要求 `平均速度 = ||p_b-p_a|| / (abs(k_b-k_a)*DT) < max_velocity`。分子始终取直线端点距离，且阈值为严格小于。相同时间索引没有专门的除零分支。
4. 两端节点的类型须为非 `CONNECTOR`。局部路径的中间节点是此次候选连接器。
5. `connection_filters/acceleration` 开启时，用首点、第一条边终点和末点在物理时间上的三点拟合二维样条。首点 `k=0` 时带上机器人初速度。首末时间间均匀取 10 个评估点，只要一个点的加速度范数 `> max_acceleration` 即拒绝。

有效性结果缓存在本路径对象中。这里的三点临时样条仅用于建图门槛检查，完整路径拼接后不会在 DFS 或去重阶段再逐段检查。特别是跨 guard 拼接出的相邻局部路径，搜索阶段没有重新检查连接处的加速度。 [边检查](../src/types/connection.cpp#L18) · [三点路径检查](../src/types/paths.cpp#L66)

### `PRM::AddSample`、`Graph::GetSharedNeighbours`

`AddSample` 的输入是已通过可见性组合筛选的两个端点和一个候选样本。通过临时路径的 `isValid` 后，按新点或上一帧点构造真正的候选连接器。随后求两个端点的邻接表交集，典型情况是找到同时连接这两个端点的已有 connector。交集按节点 ID 匹配，代码另有一个“两邻居本身都是 GOAL”时视为匹配的分支，返回的是第一个端点侧的邻居。主流程以 guard/goal 为端点，常规邻接项为 connector。两个不同目标仍用各自的节点及邻接表，局部流程通常只比较共同端点之间的连接。 [局部候选](../src/prm.cpp#L328) · [邻接表交集](../src/graph.cpp#L58)

对每个公共邻居构造两条三节点路径 `端点 A → 候选 C → 端点 B`、`端点 A → 已有 C → 端点 B`，调用 `AreHomotopicEquivalent`。

- 没有等价邻居时，`AddNewConnector` 把候选复制入图，并在两个端点和连接器之间双向记录引用。
- 遇到第一个等价邻居时调用 `FirstPathIsBetter`。候选更优则 `ReplaceConnector` 先建新节点与其两条出边，再由两个端点调用 `Node::ReplaceNeighbour` 改写指向旧连接器的邻接项。旧连接器设为 `replaced_`，留在节点容器中直到下次清图。候选分数相同或更差则保留旧连接器。
- 发现第一个等价邻居就停止。若配置 `None`，每次等价判断均为假，局部可行性与可见性分支依然执行。

[连接器插入与替换](../src/prm.cpp#L501) · [节点替换](../src/types/node.cpp#L26)

### `FirstPathIsBetter`、`Length3D`、`RelativeSmoothness`

局部比较先看两条路径是否都以 `GOAL` 为末点且目标成本不同，满足时低成本优先。其余情况比较 `RelativeSmoothness() = Length3D() / ||p_end-p_start|| - 1`。结果严格小于旧值才替换，首末平面距离为零时该公式没有单独分支。 `Length3D` 对直线边求 `(x,y,t)` 中端点距离，对 Dubins 边求预采样点在 `(x,y,t)` 中的折线长度。 `Length2D` 则使用每条边的平面长度累计值，供归一化取点。

例如端点平面距离为 `4`、两条同类连接的时空长度分别为 `6` 和 `7` 时，局部分数分别是 `0.5` 和 `0.75`，前者胜出。完整路径的排序使用第 6 节的另一条公式。 [局部择优](../src/prm.cpp#L590) · [长度与平滑度](../src/types/paths.cpp#L201) · [Dubins 长度](../src/types/connection.cpp#L100)

## 5. 拓扑等价比较器

`PRM::AreHomotopicEquivalent(a,b)` 将两条 `GeometricPath` 和当前 `Environment` 传给比较器，记录 `homotopy_comparison` 耗时。返回值 `true` 表示按所选判据等价。这个布尔值在建图阶段用于局部替换，在全局筛选时用于丢弃候选，在跨帧阶段用于继承类别。 [比较入口](../src/prm.cpp#L548)

### `Homology::AreEquivalent` 与 `GetCost`

默认的 Homology 对每个**动态障碍**计算独立的 H-signature 差。若路径是 `A` 和 `B`，当前障碍是 `o`，实际累加为

```text
δ_o = H_o(A) + H_o(A 的终点 → B 的终点) - H_o(B)
等价条件为对每个 o 都满足 abs(δ_o) < 0.1
```

同一对端点的局部路径和同一起点的完整路径可以按该式形成闭合回路，终点相同时中间补边退化为一点。不同目标时显式加入终点连线，允许在同一比较中考虑不同目标的路径。公式没有首点补边；跨帧路径即使首点不同也沿用此式。任一障碍差值达到阈值时常规调用立即返回假，`compute_all=true` 则继续计算余下障碍并最终返回假。动态障碍列表为空时循环零次，Homology 判等价。

`GetCost` 用同一逐障碍差值计算 `sqrt(sum_o abs(δ_o))`，即绝对差之和再开平方。 `GlobalGuidance::GetHomotopicCost` 由输出下标取路径，`PRM::GetHomotopicCost` 将比较器直接转为 `Homology*`，因此该接口以比较器确为 Homology 为前提。这条查询不参与默认输出排序。 [等价判断与连续差异](../src/homotopy_comparison/homology.cpp#L45) · [查询入口](../src/prm.cpp#L560)

#### `ComputeObstacleLoops`、`LoadObstacle`

- 每帧第一次需要比较时构造障碍闭合骨架。时间坐标用预测下标 `k`。先放障碍初始平面位置对应的 `k=-1` 点。
- `predictions_are_constant_velocity=false` 时加入 `positions_` 的所有项，包括 `k=0`；为真时只追加末项，使首个延伸点到末项形成一条长边。这一开关控制 Homology 的骨架，RayCast 仍按 `0..N` 的分段中心线检查。
- 在末项位置沿时间再升高一格，沿负 `x` 平移 `HSIGNATURE_RANGE=250`，再降到 `k=-1`。 `ObstacleHValue` 使用从最后一点回起点的边闭合骨架。
- `LoadObstacle(i)` 将第 `i` 个骨架复制到当前积分使用的向量。这里的 `i` 是数组下标，障碍的 `id_` 未用于索引缓存。障碍半径参与可见性和点碰撞，H-signature 使用中心线。

[障碍骨架](../src/homotopy_comparison/homology.cpp#L260) · [积分常量](../include/guidance_planner/homotopy_comparison/homology.h)

#### `PathHValue`、`GSLHValue`、`ObstacleHValue`、`SegmentHValue`

1. `PathHValue` 从 `GetIntegrationNodes()` 取时空折线。直线边贡献端点，Dubins 边用步长约 `0.05` 的归一化弧长预采样点，后续边跳过其首个采样点。每对相邻积分点单独积分。
2. `GSLHValue(λ)` 在路径段上取 `r=(1-λ)*start+λ*end`，切向 `dr=end-start`，求当前障碍贡献。积分区间为 `[0,1]`。
3. `SegmentHValue` 对障碍骨架上的一段取 `p_i=start_obstacle-r` 和 `p_j=end_obstacle-r`，由叉积构造障碍段对应的向量场并与 `dr` 点乘。 `ObstacleHValue` 叠加骨架各段和闭合边，再乘 `1/(4π)`。
4. 每条机器人路径段调用 GSL 的 `gsl_integration_qag`，使用 Gauss 15、绝对容差 `0.1`、相对容差 `0`、子区间上限 `20`。沿路径求和之后，将结果存入该路径的逐障碍数组。 `NumericalIntegration` 的梯形近似在当前调用处被注释。
5. 单条路径积分可复用，两条路径之间的终点连线仍逐对重新积分。缓存随 `PRM::Update` 开始时的 `Clear()` 清空。

[积分回调](../src/homotopy_comparison/homology.cpp#L211) · [逐路径积分](../src/homotopy_comparison/homology.cpp#L319) · [积分节点](../src/types/paths.cpp#L157)

单个障碍段在源码中可展开为以下计算。若路径经过骨架或遇到退化的向量，公式里的范数分母可能趋近于零，源码通过 GSL 错误处理链进入 `IntegrationException` 分支的情形与路径去重给出“等价”有不同含义。

```text
v = end_obstacle - start_obstacle
d = cross(v, cross(p_i, p_j)) / ||v||²
field = (cross(d, p_j)/||p_j|| - cross(d, p_i)/||p_i||) / ||d||²
segment_value = dot(field, dr)
```

### `WindingAngle::AreEquivalent` 与 `ComputeWindingAngle`

`GetKParameterized` 输出机器人平面位置序列，先放入首点，从全局整数 `k=1` 起按各边端点线性插值，最后放入末点。对从 `k=0` 到 `N` 的完整路径，它可以按下标和障碍预测对齐。该取点函数对 Dubins 边仍用端点线性插值。局部连接也会走同一个比较器，且其起点可能晚于 `0`、终点早于 `N`。实现没有重新对齐非零起始时间，也固定读到 `N-1`，短局部路径因此存在索引越界风险。

对逐障碍的相对坐标 `robot[k]-obstacle[k]` 求 `atan2(y,x)`。循环读取 `k=0..N-1`，在 `k>1` 时用 `RosTools::angularDifference(prev_angle,angle)` 累加相邻方位角的差，因此计入的是从 `1→2` 到 `N-2→N-1` 的增量。这个角差函数处理跨越 `±π` 的跳变；`0→1` 和 `N-1→N` 不计入。结果按路径和障碍数组下标缓存。

- `abs(λ) ≥ pass_threshold` 时，把该路径记为绕过这个障碍。
- 两条路径都绕过同一障碍且 `sgn(λ)` 相反时，立即判不同。
- 开启 `use_non_passing` 时，额外区分一条路径绕过零个障碍、另一条绕过至少一个障碍的情形。若两条路径各自绕过一些障碍，但在同一障碍上没有达到上述反号条件，仍可能等价。

例如关掉 `use_non_passing`，一个障碍对应三条路径的 `λ` 分别为 `+2`、`0`、`-2`，阈值为 `1.74`。正负两条互异，中间一条却与两者分别等价。因此该判据可能不具备传递性，先保留中间路径会同时淘汰两侧，先保留一侧则还可以保留另一侧。 [绕行角判定](../src/homotopy_comparison/winding_angle.cpp#L23) · [逐时刻取点](../src/types/paths.cpp#L172)

### `UVD::AreEquivalent`、`GeometricPath::operator()(s)`

在 `s∈[0,1]` 均匀取 20 个参数，含两端。每条路径独立把 `s` 乘上自身平面总长度，定位到一条边，再用该边的局部比例取点。所以 `A(s)` 和 `B(s)` 可能对应不同的 `k`。每对点交给 `Environment::IsVisible`，全部连线可见则等价，有一对不可见便返回假。这个实现以固定采样密度近似判断对应连线的可见性，使用动态障碍 RayCast，不缓存结果。 [UVD](../src/homotopy_comparison/uvd.cpp#L12) · [按弧长取点](../src/types/paths.cpp#L39)

### `NoHomotopyComparison::AreEquivalent` 与路径缓存键

`None` 恒返回假，因此建图不做等价替换，完整路径仍排序和截断，跨帧匹配不会继承旧类别。 `Homology`、`Winding` 的缓存是 `unordered_map<GeometricPath, vector<double>>`。散列用有序节点 ID，目标在散列表中统一散列为 `-10`。结构相等函数检查连接数、对应起点 ID 和末边终点 ID，有“两对应边的起点都是 GOAL”时跳过该轮比较的特例。在通常以 GOAL 结束的路径上，两个不同终点 ID 仍可区分缓存项。共享散列值、路径结构相等和拓扑判等是三种不同的判断。 [None 比较器](../include/guidance_planner/homotopy_comparison/homotopy_comparison.h) · [路径散列](../include/guidance_planner/types/paths.h) · [结构相等](../src/types/paths.cpp#L298)

缓存键拷贝路径时共享 `Connection` 对象，连接对象仍持有原节点指针。 `AddSample` 构造的 `new_path` 引用栈上的 `new_node`；`AddNode` 会另行拷贝节点。因此局部候选缓存键可能在 `AddSample` 返回后持有失效的节点地址，之后对该键做散列或相等比较存在生命周期风险。比较器按帧清空缓存只能隔离帧之间的节点和障碍变化。 [局部候选生命周期](../src/prm.cpp#L328) · [路径拷贝](../include/guidance_planner/types/paths.h)

## 6. DFS、完整路径排序和全局去重

### `GraphSearch::Search`、`HasBeenVisited`

`GlobalGuidance::Update` 为每个 `goal_nodes_[g]` 分配一个结果容器，使用 OpenMP 并行执行各目标的搜索。每次从 `L={start_node_}` 开始，`L` 为当前递归路径，`T` 为该目标已找到的路径。当进入递归时发现 `T.size() >= n_paths_`，当前调用立即返回。

每层先扫邻接表，跳过时间比当前节点早的邻居和本分支访问过的 ID。若看到当前目标，临时放入 `L`，从 `L` 构造一条 `GeometricPath` 放入 `T`，再弹出目标。随后第二遍邻接扫描递归进入其余符合条件的邻居，返回时弹出刚加入的节点。 `HasBeenVisited` 只在线性扫当前栈时比较 ID，因此其他分支可以再使用同一节点。两次扫描都允许相同时间索引。DFS 命中顺序由邻接表决定，目标直连优先于递归展开。

设有效目标数为 `G`、`n_paths=K`，每目标最多记录 `K` 条，因此合并后最多 `G*K` 条候选。搜索没有成本排序、拓扑比较或可行性复检。若先找到的 `K` 条都落在同一类别，图中更晚才能找到的其他类别不会被补搜。 [搜索调用](../src/global_guidance.cpp#L297) · [DFS 实现](../src/graph_search.cpp#L14)

### `GlobalGuidance::PathSelectionCost`

对合并的路径按以下标量用 `std::sort` 升序排列。目标代价由 `Goal::FindGoalWithNode` 以末节点 ID 查找。

```text
cost(path) = 1000 * goal.cost - path.Length3D()
```

例如 `goal.cost=0` 时，时空长度为 `7` 的路径得 `-7`，会排在长度为 `5`、得 `-5` 的路径前面。不同代价经 `1000` 放大后仍和长度合成一个标量，因而并非严格先按目标代价分组再排序。等分路径没有规定稳定顺序。局部的 `RelativeSmoothness` 不参与这一步。 [全局排序代价](../src/global_guidance.cpp#L546) · [目标代价查找](../include/guidance_planner/types/types.h)

### `GlobalGuidance::KeepTopologyDistinctPaths`

输入是已排序候选列表。空列表直接返回。非空时先保留首条作为代表，之后从左到右扫描，逐个与已保留路径调用比较器。候选只要与一个代表等价就被淘汰；与所有代表都判异才加入。当保留数达到全局 `K` 时停止扫描。最终用保留结果覆盖 `paths_`，相对顺序沿用排序后的顺序。若共扫描 `P` 条、保留上限为 `K`，这一步最多量级为 `O(P*K)` 次拓扑比较，每次比较的代价由比较器、路径分段与障碍数决定。 [完整路径去重](../src/global_guidance.cpp#L691)

例如 `K=3`，排序后由低分到高分得到 `A1、A2、B1、B2、C1、D1`，假定同字母等价、异字母均判异。依次保留 `A1`，淘汰 `A2`，保留 `B1`，淘汰 `B2`，保留 `C1` 后停止，`D1` 不参与比较。输出即 `A1、B1、C1`。如果只找到 A、B 两类则实际输出 2 条。 `K=0` 经主流程传给 DFS 时，递归入口立即返回，候选为空。

## 7. 跨帧传播、样条输出与类别跟踪

### `PRM::PropagateGraph`、`PropagateNode`

在全局筛选后，遍历**整个图**的节点，跳过 `replaced_` 和负 ID 的起点、终点。对 connector 在筛选后的路径中找第一条包含该 ID 的路径，再把节点按值复制到 `previous_nodes_`。未入最终输出的连接器也可复制。下一帧重建连接器时，从复制节点取点和类型，用当前图重新分配 ID 和邻接关系。 [传播入口](../src/prm.cpp#L392)

若启用动态传播且没有收到一次性 `DoNotPropagateNodes()` 标记，新时间取 `k'=k-CONTROL_DT/DT`。若 `k'<1`，guard 被移除；有路径的 connector 用 `0.5*(第一条边终点时间+本节点原时间)/(EndTimeIndex-StartTimeIndex)` 作参数重采样；没有路径的 connector 留下平移后的点。该公式用时间构造比例，但 `path(s)` 实际按平面弧长比例求值。关闭动态传播或跳过一次传播，仍会按值复用点，只跳过时间平移与相关重采样。传播完成后清除一次性标记。 [节点传播](../src/prm.cpp#L421)

### `CubicSpline3D::ConvertToTrajectory`、`Optimize`、`ComputePath`

每条保留的几何路径对应一条样条。 `ConvertToTrajectory` 保留首末控制点，在 `[0,N]` 按配置均匀布置目标时间索引，对每个内部索引用二分法沿几何路径查找 `path(s)(2)≈k`。控制点存储的物理时间为 `k*DT`。 `defineSplineFromControlpoints` 用 `x(t),y(t)` 构造时间样条，起始一阶导数为当前速度分量，末端二阶导数为零。 `ComputePath` 对各时间段采样估计累计弧长，再拟合按距离参数化的平面路径。通过 `GetTrajectory()` 和 `GetPath()` 分别取两种表示。 [轨迹构造](../src/cubic_spline.cpp#L35) · [距离参数化](../src/cubic_spline.cpp#L450)

若启用 `Optimize`，优化内部控制点的四项代价为原几何路径偏差、平滑度、邻近动态障碍斥力和速度跟踪。它求解无约束的二次问题，`project_from_obstacles` 开启时再对内部控制点作离散径向投影，最后重建两种样条。默认主流程没有用优化后的样条重做碰撞检查、可行性筛选、拓扑比较或排序。 [样条优化](../src/cubic_spline.cpp#L121)

### `OutputTrajectory`、`StandaloneGeometricPath`、`IdentifyPreviousHomologies`

输出构造器保存几何路径的节点值，把保存的 connector ID 加上 `10000`（原 ID 小于该值时），使上一帧节点与新图中重新分配的 ID 更易区分。 `StandaloneGeometricPath` 从几何路径构造时会保存节点值，但其内部 `path` 起初用原节点构造。隐式转换为 `GeometricPath&` 时，才基于自己拥有的 `saved_nodes_` 重建节点引用。跨帧比较走该转换。 [输出构造](../src/global_guidance.cpp#L23) · [路径节点副本与转换](../src/types/paths.cpp#L350)

`IdentifyPreviousHomologies` 用本帧环境比较当前路径和历史几何路径，按当前输出顺序逐条处理。

1. 初始化容量为 `2*n_paths_` 的 ID 池，标记历史类别 ID 为已用。颜色池以 `n_paths_` 重置。
2. 对当前输出从头扫描历史项，首次等价时继承其 `topology_class` 和 `previously_selected_`，清除 `is_new_topology_`。原色可用则认领，同色已用则取新色。
3. 未命中时取最小可用新 ID，最后分配颜色。匹配计数达到历史项数后，余下输出直接按新类别处理。实现没有把已匹配历史项移出候选，同一个历史项可被多条当前轨迹匹配，因此类别继承不是一一对应。
4. 匹配只更新类别标记、颜色与选中历史，对 **当前输出顺序** 没有重新排序。上一帧几何也没有在这里整体平移或补连起点。

[跨帧匹配](../src/global_guidance.cpp#L485) · [ID 分配器](../src/types/paths.cpp#L388)

### `Update` 输出分支、`OverrideSelectedTrajectory` 和失败处理

当前 `Update` 直接把 `outputs_[0]` 设为默认选中轨迹，顺序来自 `PathSelectionCost` 与全局去重。 `OrderOutputByHeuristic` 和 `OrderOutputByLearning` 的调用处于注释状态，所以 `selection_weights`、历史选中标记和 `use_learning` 不改变默认排序。有实现的启发式函数会组合目标成本、样条速度与加速度惩罚并调整历史选中项，当前只作为未接入主流程的函数保留。 [输出分支](../src/global_guidance.cpp#L426) · [启发式排序](../src/global_guidance.cpp#L555)

默认把整组输出复制到 `previous_outputs_`，只标记首项为选中。启用 `track_selected_homology_only` 时只缓存首项用于下一帧比较。 `OverrideSelectedTrajectory(topology_class,set_none)` 接收类别 ID，在线性搜索后更新 `selected_id_` 和历史选中标记，`set_none=true` 则取消选中。该函数按当前输出下标访问历史数组，追踪模式只留首项时，不能假定任意输出都有对应的历史槽位。 `GetGuidanceTrajectory(i)` 接收的是输出下标，默认取 `0`。 [覆盖选择和读取](../src/global_guidance.cpp#L752)

无候选时，`Update()` 会清空当前与历史输出，把 `selected_id_` 设为 `-1` 并返回 `false`。搜索阶段日志中的 “using last path” 不代表实际回退。若捕获 GSL 的 `IntegrationException`，异常分支清空几何路径和样条并返回 `false`，清理范围不同于无候选分支。调用方可用 `Update()` 的返回值和 `NumberOfGuidanceTrajectories()` 判读结果。 [失败分支](../src/global_guidance.cpp#L387) · [积分异常处理](../src/global_guidance.cpp#L473)

## 8. 配置与定位入口

以下名称相对于 `guidance_planner/`。两份示例配置都使用 4 条输出、Homology、直线边。ROS1 配置 `T=4.0`、`N=20`、50 个样本、10 ms，ROS2 配置 `T=4.8`、`N=12`、1000 个样本、200 ms。启动参数可以覆盖示例值。 [ROS1 参数](../config/params.yaml) · [ROS2 参数](../config/ros2_params.yaml)

| 看到的现象 | 对应配置或函数 |
| --- | --- |
| 目标被排除 | `LoadData` 的目标投影及末时刻点碰撞；参考线模式再看 `goals/longitudinal`、`goals/vertical`。 |
| 可用样本少、图稀疏 | `sampling/n_samples`、`sampling/timeout`、`sampling/margin`、`seed`；逐项追踪 `SampleNewPoints` 和可见性分支。 |
| 样本可见但连接器未插入 | `CheckGoalConnection`、`AddSample`，以及 `connection_filters/{forward,velocity,acceleration}`、`max_velocity`、`max_acceleration`。 |
| 替换连接器后完整路径仍重复 | 局部只比较公共端点，完整路径由 `KeepTopologyDistinctPaths` 再比较一次；检查 `homotopy/comparison_function`。 |
| 输出少于期望，图看起来还有其他路 | 比较每目标 DFS 限额与最终上限 `homotopy/n_paths`，再看最终候选是否被判为同类。 |
| 使用 Homology 时两路被合并 | 查逐障碍 `δ_o`、终点补边、`predictions_are_constant_velocity`。障碍列表为空时 Homology 会合并全部候选。 |
| 使用 Winding 时绕行判断不符直觉 | 查 `homotopy/winding/pass_threshold`、`use_non_passing`、逐时刻取点及累计角度的区间。 |
| 改了样条代价但首选顺序一样 | `spline_optimization/*` 作用于保留下来的路径。首选顺序由几何路径代价与拓扑去重决定。 |
| 重规划后类别 ID 变化 | 分开查 `enable/dynamically_propagate_nodes` 的图节点传播与 `homotopy/track_selected_homology_only` 的历史匹配范围。 |

调试时可用 `debug/output` 看样本接受、连接器替换和输出类别日志，用 `debug/visuals` 区分几何路径与平滑输出。 `visuals/visualize_all_samples` 显示成功采样点，`visuals/show_indices` 显示的是类别 ID，`visuals/visualize_homology` 请求所选比较器的可视化。 [可视化入口](../src/global_guidance.cpp#L850) · [PRM 可视化](../src/prm.cpp#L622)
