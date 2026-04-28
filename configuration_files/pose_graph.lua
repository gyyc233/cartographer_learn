-- Copyright 2016 The Cartographer Authors
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

POSE_GRAPH = {
  optimize_every_n_nodes = 90, -- 每增加90个节点，触发一次位姿图优化 数值越大越省算力，但闭环修正越不及时；太小则计算更频繁
  -- 约束构建器参数
  constraint_builder = {
    sampling_ratio = 0.3, -- 子图内采样 30% 的扫描做匹配，平衡精度与速度
    max_constraint_distance = 15., -- 只考虑距离 15 m 内的子图对做闭环
    min_score = 0.55, -- 匹配得分 ≥ 0.55 才接受为约束
    global_localization_min_score = 0.6, -- 全局定位得分低于 0.6 的子图对不考虑做闭环
    loop_closure_translation_weight = 1.1e4, -- 闭环约束在优化中的权重（旋转权重大，更信任闭环的旋转）
    loop_closure_rotation_weight = 1e5,
    log_matches = true, -- 记录匹配信息

    -- 2D匹配器 快速相关扫描匹配
    fast_correlative_scan_matcher = {
      linear_search_window = 7., -- 线性搜索窗口(m)
      angular_search_window = math.rad(30.), -- 角度搜索窗口(rad)
      branch_and_bound_depth = 7, -- 分支定界深度
    },
    -- 再用ceres精匹配
    ceres_scan_matcher = {
      occupied_space_weight = 20., -- 占用空间权重
      translation_weight = 10., -- 平移权重
      rotation_weight = 1., -- 旋转权重
      -- Ceres求解器参数
      ceres_solver_options = {
        use_nonmonotonic_steps = true, -- 是否使用非单调步长
        max_num_iterations = 10, -- 最大迭代次数
        num_threads = 1, -- 线程数
      },
    },

    -- 3D匹配器 快速相关扫描匹配
    fast_correlative_scan_matcher_3d = {
      branch_and_bound_depth = 8, -- 分支定界深度
      full_resolution_depth = 3, -- 全分辨率深度
      min_rotational_score = 0.77, -- 最小旋转得分
      min_low_resolution_score = 0.55, -- 最小低分辨率得分
      linear_xy_search_window = 5., -- 线性xy搜索窗口(m)
      linear_z_search_window = 1., -- 线性z搜索窗口(m)
      angular_search_window = math.rad(15.), -- 角度搜索窗口(rad)
    },
    -- 再用ceres精匹配
    ceres_scan_matcher_3d = {
      occupied_space_weight_0 = 5.,
      occupied_space_weight_1 = 30.,
      translation_weight = 10.,
      rotation_weight = 1.,
      only_optimize_yaw = false,
      ceres_solver_options = {
        use_nonmonotonic_steps = false,
        max_num_iterations = 10,
        num_threads = 1,
      },
    },
  },

  -- 匹配器平移，旋转权重，影响哪些候选约束被接受
  matcher_translation_weight = 5e2,
  matcher_rotation_weight = 1.6e3,

  -- 优化问题参数
  optimization_problem = {
    huber_scale = 1e1, -- Huber损失函数的缩放参数，降低异常点影响

    -- 加速度权重，约束imu
    acceleration_weight = 1.1e2,
    -- 旋转权重，约束imu
    rotation_weight = 1.6e4,

    -- 局部slam权重
    local_slam_pose_translation_weight = 1e5,
    local_slam_pose_rotation_weight = 1e5,

    -- 里程计权重
    odometry_translation_weight = 1e5,
    odometry_rotation_weight = 1e5,

    -- 固定参考系（如 GPS/固定位姿）权重
    fixed_frame_pose_translation_weight = 1e1,
    fixed_frame_pose_rotation_weight = 1e2,
    fixed_frame_pose_use_tolerant_loss = false,
    fixed_frame_pose_tolerant_loss_param_a = 1,
    fixed_frame_pose_tolerant_loss_param_b = 1,

    log_solver_summary = false,
    use_online_imu_extrinsics_in_3d = true, -- 3D时使用在线IMU外参
    fix_z_in_3d = false,
    -- Ceres求解器参数
    ceres_solver_options = {
      use_nonmonotonic_steps = false,
      max_num_iterations = 50,
      num_threads = 7,
    },
  },

  max_num_final_iterations = 200, -- 最终一次优化最多迭代 200 次
  global_sampling_ratio = 0.003, -- 全局约束搜索时的采样比例，很小以控制计算量
  log_residual_histograms = true, -- 输出残差直方图，便于分析约束质量
  global_constraint_search_after_n_seconds = 10., -- 建图开始 10 秒后再做全局约束搜索
  
  -- 2D子图裁减
  --  overlapping_submaps_trimmer_2d = {
  --    fresh_submaps_count = 1,
  --    min_covered_area = 2,
  --    min_added_submaps_count = 5,
  --  },
}
