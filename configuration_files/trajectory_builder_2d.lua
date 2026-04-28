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

TRAJECTORY_BUILDER_2D = {
  use_imu_data = true, -- 是否使用imu数据
  min_range = 0., -- 深度数据的最小最大范围
  max_range = 30.,
  min_z = -0.8, -- 点云在z轴方向上的裁减范围
  max_z = 2.,
  missing_data_ray_length = 5., -- 传感器数据超出有效范围最大值时，按此值来处理（未观测区的射线长度，用于占据/空闲推断）
  num_accumulated_range_data = 1, -- 每次子图插入前累积的激光帧数（1=不累积）
  voxel_filter_size = 0.025, -- 点云滤波尺寸(m)

  -- 自适应体素滤波器参数
  adaptive_voxel_filter = {
    max_length = 0.5, -- 体素长度(m)
    min_num_points = 200, -- 体素内的最小点数
    max_range = 50., -- 体素的最大范围(m)
  },

  -- 闭环检测自适应体素滤波器参数
  loop_closure_adaptive_voxel_filter = {
    max_length = 0.9, -- 体素长度(m)
    min_num_points = 100, -- 体素内的最小点数
    max_range = 50., -- 体素的最大范围(m)
  },

  -- 是否使用实时回环检测来进行前端的扫描匹配
  use_online_correlative_scan_matching = false,

  -- 实时回环检测扫描匹配器参数
  real_time_correlative_scan_matcher = {
    linear_search_window = 0.1, -- 线性搜索窗口(m)
    angular_search_window = math.rad(20.), -- 角度搜索窗口(rad)
    translation_delta_cost_weight = 1e-1, -- 平移代价权重
    rotation_delta_cost_weight = 1e-1, -- 旋转代价权重
  },

  -- Ceres扫描匹配器参数
  ceres_scan_matcher = {
    occupied_space_weight = 1., -- 占用空间权重
    translation_weight = 10., -- 平移权重
    rotation_weight = 40., -- 旋转权重，这里更强调旋转的一致性
    ceres_solver_options = {
      use_nonmonotonic_steps = false, -- 是否使用非单调步长
      max_num_iterations = 20, -- 最大迭代次数
      num_threads = 1, -- 线程数
    },
  },

  -- 运动滤波器参数
  -- 只有超过“5 秒 / 0.2 m / 1°”之一时才会插入新位姿/新扫描，用于减少冗余帧、降低计算量
  motion_filter = {
    max_time_seconds = 5., -- 最大时间(s)
    max_distance_meters = 0.2, -- 最大距离(m)
    max_angle_radians = math.rad(1.), -- 最大角度(rad)
  },

  -- TODO(schwoere,wohe): Remove this constant. This is only kept for ROS.
  imu_gravity_time_constant = 10.,

  -- 位姿外推参数
  pose_extrapolator = {
    use_imu_based = false, -- 未使用IMU外推，而是恒定速度模型（IMU外推模型更准确，但计算量更大）
    -- 恒定速度模型参数
    constant_velocity = {
      imu_gravity_time_constant = 10., -- 重力时间常数(s)
      pose_queue_duration = 0.001, -- 位姿队列持续时间(s)
    },
    -- IMU外推模型参数
    imu_based = {
      pose_queue_duration = 5., -- 位姿队列持续时间(s)
      gravity_constant = 9.806, -- 重力常数(m/s^2)
      pose_translation_weight = 1., -- 位移权重
      pose_rotation_weight = 1., -- 旋转权重
      imu_acceleration_weight = 1., -- 加速度权重
      imu_rotation_weight = 1., -- 角速度权重
      odometry_translation_weight = 1., -- 里程计位移权重
      odometry_rotation_weight = 1., -- 里程计旋转权重
      solver_options = { -- Ceres求解器参数
        use_nonmonotonic_steps = false, -- 是否使用非单调步长
        max_num_iterations = 10, -- 最大迭代次数
        num_threads = 1, -- 线程数
      },
    },
  },

  -- 子图参数
  submaps = {
    -- 每次子图插入前累积的激光帧数（90=累积90帧激光数据后再插入子图）
    num_range_data = 90, -- 每个 2D 子图由 90 帧激光数据构成
    -- 2D 子图网格参数
    grid_options_2d = {
      grid_type = "PROBABILITY_GRID", -- 网格类型
      resolution = 0.05, -- 网格分辨率(m)
    },
    -- 激光数据插入器参数
    range_data_inserter = {
      range_data_inserter_type = "PROBABILITY_GRID_INSERTER_2D", -- 激光数据插入器类型 2D概率栅格
      -- 2D概率栅格插入器参数
      probability_grid_range_data_inserter = {
        insert_free_space = true, -- 是否插入空闲空间
        hit_probability = 0.55, -- 命中概率
        miss_probability = 0.49, -- 未命中概率
      },
      -- TSDF激光数据插入器参数，该模块在概率栅格模式下不会使用
      tsdf_range_data_inserter = {
        truncation_distance = 0.3, -- 截断距离(m)
        maximum_weight = 10., -- 最大权重
        update_free_space = false, -- 是否更新空闲空间
        normal_estimation_options = { -- 法线估计参数
          num_normal_samples = 4, -- 法线采样点数
          sample_radius = 0.5, -- 法线采样半径(m)
        },
        project_sdf_distance_to_scan_normal = true, -- 是否投影SDF距离到扫描法线
        update_weight_range_exponent = 0, -- 距离权重指数
        update_weight_angle_scan_normal_to_ray_kernel_bandwidth = 0.5, -- 角度权重核带宽
        update_weight_distance_cell_to_hit_kernel_bandwidth = 0.5, -- 距离权重核带宽
      },
    },
  },
}
