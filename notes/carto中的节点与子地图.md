
# 节点 TrajectoryNode

节点可以理解为“某一时刻的一帧局部 SLAM 结果”

通常每插入一帧有效激光数据，就会生成一个节点。它保存：

- 时间 time
- 这一帧的点云数据
- 重力对齐信息 gravity_alignment
- 这帧 scan matching 后估计出的位姿 pose_estimate

节点 = 机器人在某个时刻的一个位姿 + 当时看到的点云


# 子地图 submap

子地图可以理解为“一小段时间内累计出来的局部地图”

一个 submap 里通常包含：

- 概率栅格地图 ProbabilityGrid
- submap 在 local/global 坐标系下的位姿
- 已插入的 range data 数量
- 是否 finished

```text
submap_0：由 node_0 ~ node_89 的 scan 累积而成
submap_1：由 node_45 ~ node_134 的 scan 累积而成
submap_2：由 node_90 ~ node_179 的 scan 累积而成
```

注意 submap 通常会重叠，因为 Cartographer 经常维护两个 active submaps，一帧 scan 可能同时插入两个 submap

# 二者关系

- 在 local slam 阶段：当前scan -> scan matching 得到 pose -> 生成 node -> 插入 active submaps
- 在 pose graph 后端，节点 和 子地图 作为优化变量/约束对象

后端会建立约束

```text
这个 node 是插入过这个 submap 的
这个 node 和远处某个 submap 匹配上了，可能是回环
```
