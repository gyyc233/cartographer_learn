- [map builder](#map-builder)
  - [AddTrajectoryBuilder 函数](#addtrajectorybuilder-函数)
    - [局部 builder 和全局 builder 的拼装](#局部-builder-和全局-builder-的拼装)
  - [LoadState 离线状态恢复](#loadstate-离线状态恢复)
- [collated\_trajectory\_builder](#collated_trajectory_builder)
  - [数据流](#数据流)
- [global\_trajectory\_builder](#global_trajectory_builder)
  - [InsertionResult 与 MatchingResult](#insertionresult-与-matchingresult)
- [local\_trajectory\_builder\_2d](#local_trajectory_builder_2d)
  - [激光数据处理过程](#激光数据处理过程)
- [pose\_graph\_2d](#pose_graph_2d)
  - [ComputeConstraintsForNode 给一个新节点，建立它和子图们的图关系，并安排该算的回环/约束搜索](#computeconstraintsfornode-给一个新节点建立它和子图们的图关系并安排该算的回环约束搜索)
  - [ComputeConstraint单个 node-submap pair 怎么决定搜全局还是局部](#computeconstraint单个-node-submap-pair-怎么决定搜全局还是局部)
  - [HandleWorkQueue 约束搜索完后，进入优化](#handleworkqueue-约束搜索完后进入优化)
  - [INTRA\_SUBMAP INTER\_SUBMAP 区别](#intra_submap-inter_submap-区别)
- [RunOptimization 全局位姿优化](#runoptimization-全局位姿优化)
- [ComputeLocalToGlobalTransform 求某条轨迹的 global\_T\_local](#computelocaltoglobaltransform-求某条轨迹的-global_t_local)
- [前端和后端相连](#前端和后端相连)


## map builder

将完整的 SLAM 堆栈连接起来，包括用于本地子地图的 轨迹构建器 (TrajectoryBuilders) 和用于 回环闭合的 位姿图

- 前端 TrajectoryBuilder
- 后端 PoseGraph
- 传感器数据整理器 Collator
- 状态序列化 / 反序列化

MapBuilder = PoseGraph + Collator + N个TrajectoryBuilder + 保存/加载状态

### AddTrajectoryBuilder 函数

#### 局部 builder 和全局 builder 的拼装

CollatedTrajectoryBuilder 传感器时间对齐后再派发
-> GlobalTrajectoryBuilder2D 把局部 SLAM 结果接到 pose graph
-> LocalTrajectoryBuilder2D 真正做前端 scan matching、submap 插入

MapBuilder 在装配时就先规定：
任何进入轨迹的数据，先过 collator，再进入真正的 SLAM builder

这也是 Cartographer 很工程化的一点：
它不把“数据是有序的”当成默认前提

轨迹 builder 加完后，MapBuilder 还会顺手做两件事

1. 决定是否启用 pure localization trimmer 纯追踪
2. 如果配置里带了 initial_trajectory_pose，就把这条新轨迹挂到已有轨迹上

它表达的是：

- 这条轨迹不是凭空开始的
- 它可以有一个相对于另一条轨迹的初始位姿关系

这个能力常用于：

- 多次建图结果拼接
- 冻结地图上的重定位
- 多轨迹联合优化

最后会把这条轨迹的传感器集合与轨迹参数保存，序列化 / 反序列化状态时，必须知道当初这条轨迹是怎么建起来的，否则 .pbstream 里只有图结构，没有轨迹配置，恢复出来就会缺上下文

### LoadState 离线状态恢复

1. 读出 pose graph proto 和 trajectory 配置
2. 重新分配 trajectory id，并建立 old -> new 的 remap
3. 把所有 constraint / submap / node 里的旧 trajectory id 全部改成新 id
4. 逐条把 submap、node、trajectory data、IMU、odometry、landmark 重新塞回 pose graph
5. 根据是否 load_frozen_state，决定后续怎么恢复约束关系

恢复地图不是简单读文件，而是把“图的结构和运行语义”重新接回系统

## collated_trajectory_builder

对传感器数据做 collate，然后再传给统一的 TrajectoryBuilderInterface

任何进入某条 trajectory 的数据，都先别急着做 SLAM，先整理时序。

因为现实里的数据流有几个麻烦：

- 激光、IMU、odometry 频率不同
- 到达顺序未必等于时间顺序
- 一条 trajectory 可能依赖多个 sensor
- 某类传感器暂时没到，会影响“谁可以先被处理”

CollatedTrajectoryBuilder 是装饰器模式，自己继承了 TrajectoryBuilderInterface，所以对外看起来就是一个标准 trajectory builder

但它内部又包了一个真正干活的：wrapped_trajectory_builder_

这就是典型的包装器思路：

- 对外接口不变
- 中间插一层附加逻辑
- 最后再把数据转交给内部真实 builder

关键成员

- sensor_collator_：外部给它的 collator
- collate_landmarks_：landmark 是否也参与时序整理
- collate_fixed_frame_：fixed frame pose 是否也参与整理
- trajectory_id_：这层包装对应哪条 trajectory
- wrapped_trajectory_builder_：真正处理数据的下游 builder

这说明它的责任其实很收敛：

- 注册“这条轨迹期待哪些 sensor”
- 收数据
- 交给 collator 排序/阻塞控制
- 排好后转发给真正 builder

### 数据流

MapBuilder::AddTrajectoryBuilder() 
    创建 CollatedTrajectoryBuilder 
    包住 GlobalTrajectoryBuilder2D/3D

而 CollatedTrajectoryBuilder 做的事是：

1. 声明这条 trajectory 需要哪些 sensor
2. 接收上游传感器数据
3. 交给 collator 统一时序管理
4. collator 排好后回调回来
5. 再把数据交给 wrapped_trajectory_builder_


## global_trajectory_builder

GlobalTrajectoryBuilder 是前后端之间的桥

它一头接收 collate 好的各种传感器数据，另一头把局部 SLAM 的结果转成 pose graph 能吃的节点、约束原料和辅助观测

局部建图器 + PoseGraph = 全局轨迹构建器

核心函数 AddSensorData(TimedPointCloudData)

1. 调用 local_trajectory_builder_ 前端局部建图 去畸变、scan matching、submap 插入这些事情都在 local builder
2. 如果有 insertion result，就把节点加入 pose graph
   1. matching_result 是前端产物，pose_graph_->AddNode(...) 是后端入口
   2. constant_data：节点的局部数据；trajectory_id_：节点属于哪条轨迹；insertion_submaps：节点被插进了哪些 submap

原始点云 -> 局部 SLAM -> 可选写入 pose graph -> 可选通知外部

### InsertionResult 与 MatchingResult

MatchingResult 表示：这次局部 SLAM 已经完成了一次匹配结果

它至少包含：

- 时间
- local_pose
- 局部坐标下的 range data
- 可选的 insertion_result

InsertionResult 表示这次结果不仅算出来了，而且确实被插进 submap、并形成了一个该进 pose graph 的节点

不是每次 matching 都一定会产生 insertion
一个典型原因就是 motion filter：位姿变化太小，就不必生成新节点

MapBuilder
-> 创建 CollatedTrajectoryBuilder
-> 包住 GlobalTrajectoryBuilder
-> GlobalTrajectoryBuilder 再调 LocalTrajectoryBuilder
-> 并把结果喂给 PoseGraph

也就是说，从结构上看：

MapBuilder：负责装系统
CollatedTrajectoryBuilder：负责整理时序
GlobalTrajectoryBuilder：负责前后端桥接
LocalTrajectoryBuilder：负责局部 SLAM
PoseGraph：负责全局优化

## local_trajectory_builder_2d

连接 local SLAM 栈（即位姿外推器、扫描匹配等）不进行闭环检测

这个文件是 2D 前端的核心，是把输入的激光点云和姿态先验，变成局部坐标系下的位姿估计，并在合适的时候写入活动子图

它关心的是：

- 当前这一帧我在哪
- 这帧是否值得插入 submap
- 给后端一个局部节点原料

InsertionResult MatchingResult 两个结构体非常重要

前端输出层次：

先得到一次 MatchingResult，表示局部匹配完成
如果这次没有被 motion filter 丢掉，才会带一个 InsertionResult

1. ScanMatch()：2D 前端的局部位姿求解器
2. AddRangeData() -> AddAccumulatedRangeData()
3. AddAccumulatedRangeData: 一批点云如何变成局部位姿
4. InsertIntoSubmap()
   1. 把通过 scan matching 得到位姿的当前帧点云插入活跃 submap；如果运动太小就跳过；如果插入成功，就打包生成一个 trajectory node 数据和对应 submap 列表，交给后端继续建图和优化

InsertIntoSubmap 通常发生在 local slam 完成当前帧匹配后

```bash
传感器数据
  -> 时间同步
  -> 重力对齐
  -> 体素滤波
  -> pose extrapolation 预测
  -> scan matching 得到 pose_estimate
  -> InsertIntoSubmap
  -> 生成 InsertionResult
  -> GlobalTrajectoryBuilder 把 node 加入 PoseGraph
```

### 激光数据处理过程

1. 多 range sensor 数据先 collate
2. 确认 extrapolator 已经可用
3. 按每个点的时间做位姿外推，去运动畸变
4. 按量程规则生成 returns(击中) / misses(射线终点)
5. 累积到一定数量后，做重力对齐和裁剪
6. 用预测位姿 + scan matcher 得到局部位姿
7. 更新 extrapolator
8. 把数据变到 local map frame
9. 通过 motion filter 判断要不要插子图
10. 生成 MatchingResult，必要时带 InsertionResult


## pose_graph_2d

主线：前端不断输入 节点+插入过的子图，后端把它们组织成约束图，并周期性做全局优化

职责

1. 维护节点、子图、约束这些图数据
2. 异步调度约束计算
3. 在合适时机触发优化
4. 把优化结果回写成全局位姿

pose_graph_2d

- 实现了SPA(Sparse Pose Adjustment)的位姿闭环方法,它被拓展用于子地图：
- 每个节点与一个或者多个子图匹配（为每次匹配添加一个约束）
- 节点和子地图的位姿都要优化
- 所有约束都在子地图i与节点j之间

### ComputeConstraintsForNode 给一个新节点，建立它和子图们的图关系，并安排该算的回环/约束搜索

放在 AddWorkItem 中异步执行的任务，给新加入的节点建立约束，并判断是否该触发一次全局优化

1. 初始化新节点关联 submap 的 global pose
2. 给“新节点和它插入过的 submap”添加 INTRA_SUBMAP 内部约束，submap-node T
   1. submap_T_node = submap_T_local * local_T_node
3. 给“新节点和已有 finished submap”异步搜索回环/匹配约束
4. 如果有新完成的 submap，则让旧节点也去和这个新完成 submap 搜索约束

```text
新 node 进来
  1. 初始化相关 submap 的 global pose
  2. 计算 node 的 local/global 2D pose
  3. 把 node 加入 optimization problem
  4. 给 node 和 insertion_submaps 加 INTRA_SUBMAP 约束
    1. insertion_submaps 如果还没有 finished，它和当前 node 不会走 scan matching 搜索约束，而是直接添加确定的 INTRA_SUBMAP 约束
  5. 新 node 和旧 finished submaps 搜索 INTER_SUBMAP 约束
  6. 如果有新 finished submap，让旧 nodes 和它搜索 INTER_SUBMAP 约束
  7. 判断是否需要触发全局优化
```

在 ComputeConstraintsForNode 里有两类 submap：

```text
1. insertion_submaps
   当前 node 直接插入过的 submap
   用来添加 INTRA_SUBMAP 约束
   通常状态是 kNoConstraintSearch

2. finished_submap_ids
   pose graph 中已经 finished 的旧 submap
   用来和当前 node 做 ComputeConstraint
   可能产生 INTER_SUBMAP / 回环约束
```

在 2D Cartographer 里，前端通常维护两个 active submap：`insertion_submaps = [老 active submap, 新 active submap]`

```text
新 submap:
  正在积累 scan，肯定没 finished。

老 submap:
  也可能还没 finished；
  如果这一帧是它接收的最后一帧，那么插入后它可能刚刚 finished。
```

什么时候 insertion_submaps 里的 submap 会变 finished

一般是 insertion_submaps.front()，也就是较老的那个 active submap,在当前scan插入后，如果他累计的range data达到阈值，finished_submap_data.state = SubmapState::kFinished; 从这之后，它才成为 finished submap，可以参与后续约束搜索

### ComputeConstraint单个 node-submap pair 怎么决定搜全局还是局部

这里的 node-submap 没有直接插入关系，尝试通过 scan match 看是否匹配上

```text
if submap not finished:
    return

if node 和 submap 同 trajectory:
    做 local constraint search
else if 两条 trajectory 最近连接过:
    做 local constraint search
else if global sampler 命中:
    做 global constraint search
else:
    不做约束搜索
```

异步交给 constraint_builder_ 执行 MaybeAddConstraint 或者 MaybeAddGlobalConstraint，匹配成功会生成 INTER_SUBMAP 外部约束

### HandleWorkQueue 约束搜索完后，进入优化

通常是在 DrainWorkQueue 判断需要优化后，等待 ConstraintBuilder2D 把 pending constraints 算完，然后回调进入这里

1. 把 constraint builder 回来的新约束并入 data_.constraints
2. 调 RunOptimization()，优化出更一致的 global_T_node global_T_submap
   1. 所有 node 的 local pose / global pose 初值
   2. 所有 submap 的 global pose
   3. INTRA_SUBMAP 内部约束
   4. INTER_SUBMAP 外部约束
   5. landmark / GPS / fixed frame pose 等其他约束
3. 触发全局优化回调
4. 继续 drain 后续队列

### INTRA_SUBMAP INTER_SUBMAP 区别

INTRA_SUBMAP 是前端插入时天然产生的局部约束；INTER_SUBMAP 是后端在 finished submap 上搜索匹配得到的外部约束，主要负责回环、跨轨迹连接和全局一致性

|类型	|node 是否插入过该 submap	|是否需要搜索匹配	|常见来源	|作用|
|---|---|---|---|---|
|INTRA_SUBMAP	|是	|否	|local SLAM 插入关系	|保持局部连续性|
|INTER_SUBMAP	|通常否	|是	|constraint builder scan matching	|回环、跨轨迹、全局定位|

## RunOptimization 全局位姿优化

PoseGraph2D 执行全局优化，并把优化结果写回 data_ 的函数

RunOptimization() 先用所有约束调用 Solve() 优化 node/submap/landmark 的 global pose；然后把优化后的 2D node pose 加回重力姿态写成 3D global pose；对尚未进入优化问题的新节点做 global 坐标系外推迁移；最后更新 landmark 和 submap 的全局优化结果缓存

optimization_problem_->Solve 输入

```text
data_.constraints:
  node-submap 约束，包括 INTRA_SUBMAP 和 INTER_SUBMAP

GetTrajectoryStates():
  每条轨迹的状态，例如 active/frozen 等

data_.landmark_nodes:
  landmark 约束相关数据
```

solve 会优化

```text
submap global pose
node global pose
landmark global pose
```

在2D中主要是

```text
global_T_submap
global_T_node
```


## ComputeLocalToGlobalTransform 求某条轨迹的 global_T_local

通过某条轨迹最后一个已优化 submap 的 global pose 和它固定的 local pose，反推出该轨迹当前的 global_T_local；如果还没有 submap，就使用初始轨迹位姿或单位变换

## 前端和后端相连

- LocalTrajectoryBuilder2D 产出 TrajectoryNode::Data + insertion_submaps
- GlobalTrajectoryBuilder 调 pose_graph_->AddNode(...)
- PoseGraph2D::AddNode() 把节点登记并异步安排约束搜索
- ComputeConstraintsForNode() 加局部约束、安排回环搜索
- RunOptimization() 全局求解
- ComputeLocalToGlobalTransform() 更新 local/global 关系

前端负责“在局部地图里把当前位姿搞准”，后端负责“把所有局部结果拼成全局一致地图”

1. 后端图的基本元素是 node-submap 约束，不是单纯 node-node。
2. 节点入图和约束计算是分开的，后者异步执行。
3. INTRA_SUBMAP 约束来自前端局部结果，是地基。
4. INTER_SUBMAP 约束来自 constraint builder，是回环和全局一致性的关键。
5. optimize_every_n_nodes 决定优化触发节奏。
6. PoseGraph2D 负责维护 local_to_global。
7. 优化完不仅更新核心变量，也会把结果回写给整套运行时状态

