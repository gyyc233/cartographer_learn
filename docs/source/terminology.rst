.. Copyright 2017 The Cartographer Authors

.. Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

..      http://www.apache.org/licenses/LICENSE-2.0

.. Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

===========
Terminology
===========

This documents a few common patterns that exist in the Cartographer codebase.

Frames
======

global map frame
  This is the frame in which global SLAM results are expressed. It is the fixed
  map frame including all loop closure and optimization results. The transform
  between this frame and any other frame can jump when new optimization results
  are available. Its z-axis points upwards, i.e. the gravitational acceleration
  vector points in the -z direction, i.e. the gravitational component measured
  by an accelerometer is in the +z direction.

  全局 SLAM 的最终坐标系。后端 pose graph 优化、回环闭合完成后，地图和轨迹在这个 frame 下表达。它代表“全局一致”的结果
  其 z 轴指向上方，即重力加速度向量指向 -z 方向，即加速度计测量的重力分量在 +z 方向。

local map frame
  This is the frame in which local SLAM results are expressed. It is the fixed
  map frame excluding loop closures and the pose graph optimization. For a given
  point in time, the transform between this and the global map frame may change,
  but the transform between this and all other frames does not change.

  局部 SLAM 的工作坐标系。前端 scan matching、位姿外推、插入子图，基本都先在这个层面算，短时间内比较连续、平滑，适合实时定位

  这是本地 SLAM 结果所表达的坐标系。它是固定的地图坐标系，不包括回环闭合和位姿图优化。
  在给定时刻，该坐标系与全局地图坐标系之间的变换可能会变化，但它与所有其他坐标系之间的变换不会变化

submap frame
  Each submap has a separate fixed frame.
  
  每个子图自己的局部坐标系，Cartographer 不直接把所有扫描都塞进一个全局大图，而是先分批构建很多 submap。
  每个 submap 都有自己的 frame，这样局部建图更稳定，也方便后面做回环和约束

tracking frame
  The frame in which sensor data is expressed. It is not fixed, i.e. it changes
  over time. It is also different for different trajectories.

  传感器数据所表达的框架。是传感器当前所在的运动坐标系，最贴近机器人本体。激光、IMU、里程计这些观测，最终都和它有关

gravity-aligned frame
  Only used in 2D. A frame colocated with the tracking frame but with a
  different orientation that is approximately aligned with gravity, i.e. the
  gravitational acceleration vector points approximately in the -z direction. No
  assumption about yaw (rotation around the z axis between this and the tracking
  frame) should be made. A different gravity-aligned frame is used for different
  trajectory nodes, e.g. yaw can change arbitrarily between gravity-aligned
  frames of consecutive nodes.

  仅用于二维。一个与跟踪帧重合但具有不同方向的坐标系，大致与重力对齐，即重力加速度矢量大致指向-z方向。
  不应对偏航（此帧与跟踪帧之间绕z轴的旋转）做任何假设。
  不同的轨迹节点使用不同的重力对齐坐标系，例如连续节点的重力对齐坐标系之间的偏航可以任意变化。

Transforms
==========

local_pose
  Transforms data from the tracking frame (or a submap frame, depending on
  context) to the local map frame.

  将数据从跟踪坐标系（或子地图坐标系，取决于上下文）转换到本地地图坐标系。

global_pose
  Transforms data from the tracking frame (or a submap frame, depending on
  context) to the global map frame.

  将数据从跟踪坐标系（或子地图坐标系，取决于上下文）转换到全局地图坐标系。

local_submap_pose
  Transforms data from a submap frame to the local map frame.

  将数据从子图坐标系转换到本地地图坐标系。

global_submap_pose
  Transforms data from a submap frame to the global map frame.

  将数据从子图坐标系转换到全局地图坐标系
