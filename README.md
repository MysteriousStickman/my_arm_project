自己机械臂的控制项目，厂家自带资料：
- 机器人描述URDF: `alicia_d_descriptions` 
    - 查看描述文件: `ros2 launch alicia_d_descriptions display.launch.py`
- 机器人驱动SDK: `alicia_d_driver`

经过可视化发现原厂urdf的x轴朝机械臂正后方，因此需要修改urdf
- 将原始的`base_link`改名为`base_link_model`，
- 新建空的`base_link`，新建关节，并将`base_link_model`固定到`base_link`上，z轴旋转180度
- 将原来的`joint1`中的`link1`固定到`base_link_model`上

# 制作 MoveIt 配置包

本项目直接使用厂家的 `alicia_d_descriptions` 和 `alicia_d_driver`，自己生成并维护 `moveit_config`。以下步骤用于从厂家的 URDF 重新生成当前配置。

## 1. 启动 Setup Assistant 并加载 URDF

```bash
cd my_arm_project
source /opt/ros/humble/setup.zsh
# 工作空间已经构建过时再执行：source install/setup.zsh
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

- 新建配置时选择 `Create New MoveIt Configuration Package`。
- 加载厂家 URDF：`alicia_d_descriptions/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf`。
- 修改现有配置时选择 `Edit Existing MoveIt Configuration Package`，目录为 `src/moveit_config`。
- 生成配置前先提交或备份已有文件。Setup Assistant 可能覆盖 SRDF、关节限制、控制器配置和手工修改。

## 2. Self-Collisions

- 点击 `Generate Collision Matrix`。
- 使用默认采样参数即可。该步骤生成 SRDF 中允许忽略的自碰撞 link 组合。

## 3. Virtual Joints

添加机器人与世界坐标系之间的固定虚拟关节：

- Name：`virtual_joint`
- Parent Frame：`world`
- Child Link：`base_link`
- Type：`fixed`

`virtual_joint` 只负责连接 `world` 与机器人，不要加入 `arm` 规划组。运行时由 `my_robot_bringup` 发布 `world -> base_link` 静态 TF。

## 4. Planning Groups

机械臂规划组：

- Group Name：`arm`
- Kinematic Solver：`kdl_kinematics_plugin/KDLKinematicsPlugin`
- 使用 `Add Kin. Chain`，不要使用 `Add Joints` 逐个添加 Joint1 到 Joint6。
- Base Link：`base_link`
- Tip Link：`gripper_center`

生成后的 SRDF 必须包含：

```xml
<group name="arm">
    <chain base_link="base_link" tip_link="gripper_center"/>
</group>
```

`gripper_center` 是机械臂位姿规划使用的工具中心点（TCP）。因此 `tf2_echo base_link gripper_center` 获取的姿态，可以作为 `goToPoseTarget` 的目标姿态。

夹爪规划组：

- Group Name：`gripper`
- 使用 `Add Joints` 添加 `Gripper`、`finger` 和 `right_finger`，与当前 SRDF 保持一致。
- 控制器只向主动关节 `Gripper` 发送命令；`right_finger` 是 mimic joint，`finger` 是固定关节。

## 5. Robot Poses 和其他页面

- Robot Poses：按需添加 `home`、`pose_1`、`pose_2`、`gripper_open`、`gripper_half` 和 `gripper_closed`。
- 重新创建 Planning Group 会删除原组关联的命名姿态，生成前需要再次检查。
- End Effectors：当前代码直接以 `gripper_center` 为 chain tip，不依赖 SRDF 的 end-effector 标签，可以跳过。
- Passive Joints：当前没有需要额外声明的被动关节，可以跳过。
- 3D Perception：当前没有接入深度相机，可以跳过。
- ROS 2 Controllers：创建 `arm_controller` 和 `gripper_controller`，类型均为 `FollowJointTrajectory`。

## 6. ros2_control URDF Modifications

厂家的硬件接口为 Joint1 至 Joint6 和 Gripper 导出了 `position`、`velocity` command/state interface，因此在该页面为这些主动关节选择：

- Command Interfaces：`position`、`velocity`
- State Interfaces：`position`、`velocity`

Setup Assistant 生成的 `Alicia_D_v5_6_gripper_50mm.ros2_control.xacro` 使用 mock hardware，主要服务于 `moveit_config` 自带的 demo。项目日常启动使用 `my_robot_bringup/config/alicia_d.urdf.xacro`，由 `use_fake_hardware` 决定使用 mock hardware 还是厂家驱动。

## 7. Configuration Files 和生成包

- 在 Configuration Files 页面填写作者信息。
- 输出目录选择：`src/moveit_config`。
- 如果是在已有包上重新生成，只选择确实需要更新的文件，并在生成后检查 `git diff`。
- 确认 `config/kinematics.yaml` 的顶层键是 `arm`，并使用 KDL：

```yaml
arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
```

## 8. 生成后恢复本项目参数

Setup Assistant 可能把以下文件恢复成默认值，需要重新检查。

`config/joint_limits.yaml`：

- `default_velocity_scaling_factor: 0.05`
- Joint1 至 Joint5 的 `max_velocity: 5.0 rad/s`
- Joint6 的 `max_velocity: 3.0 rad/s`
- Gripper 的 `max_velocity: 0.05 m/s`（当前 25 mm 单侧行程的保守规划上限）
- 只保留主动关节，不为 `right_finger` 配置独立限制。

`config/ros2_controllers.yaml`：

- `controller_manager.ros__parameters.update_rate: 200`
- 控制器名称必须是 `arm_controller`、`gripper_controller` 和 `joint_state_broadcaster`。
- `arm_controller` 控制 Joint1 至 Joint6；`gripper_controller` 只控制 Gripper。
- 两个轨迹控制器的 command/state interfaces 均为 `position`、`velocity`。
- `arm_controller` 使用 `state_publish_rate: 200.0`、`action_monitor_rate: 20.0`、`open_loop_control: false` 和 `allow_integration_in_goal_trajectories: true`。
- `constraints.stopped_velocity_tolerance: 0.01`，`constraints.goal_time: 3.0`；Joint1 至 Joint6 的 `constraints.JointN.goal: 0.01`（rad）。

`config/moveit_controllers.yaml`：

- MoveIt 控制器名称必须同样是 `arm_controller` 和 `gripper_controller`。
- `action_ns` 必须是 `follow_joint_trajectory`。
- arm 关节为 Joint1 至 Joint6，gripper 关节只包含 Gripper。

## 9. 构建与验证

```bash
source /opt/ros/humble/setup.zsh
colcon build --packages-up-to my_robot_bringup
source install/setup.zsh
ros2 launch my_robot_bringup my_robot.launch.py use_fake_hardware:=true
```

启动后检查：

```bash
ros2 control list_controllers
ros2 param get /commander robot_description_kinematics.arm.kinematics_solver
ros2 run tf2_ros tf2_echo base_link gripper_center
```

预期结果：三个 controller 为 `active`，commander 使用 KDL，TF 能持续输出 `base_link -> gripper_center`。日常测试统一使用 `my_robot_bringup`，不需要再单独启动 `moveit_config/demo.launch.py` 或 `commander_node`。

## 新建自己的机器人启动脚本：`my_robot_bringup`
删除src、include,新建config、launch。
对于config，实际上就是在已有的urdf的基础上新增`ros2_control`字段，在该字段内定义hardware部分，厂家原始提供的driver作为一个plugin放入其中。
- config：
    - 将moveit_config中的`alicia_d.ros2_control.xacro`拿过来，并重新整理一下，主要是对于硬件部分添加是否开启真实硬件选项
        - `use_fake_hardware=true`: 开启仿真
        - `use_fake_hardware=false`: 开启真机
    - `alicia_d.urdf.xacro`: 引入机械臂原始urdf,并添加`ros2_control`字段
- launch
    - `my_robot.launch.py`,开启各节点：
        - `robot_state_publisher`: 机器人状态发布节点
        - `world_to_base`: 静态坐标转换节点。主要是在moveit助手中添加了`virtual_joint`
        - `controller_manager`: 启动控制管理器
        - `joint_state_broadcaster`: 开启关节状态广播器
        - `arm_controller`: 开启机械臂控制器
        - `gripper_controller`: 开启夹爪控制器
        - `move_group`: MoveIt move_group 规划节点
        - `rviz`: 开启可视化
        - `commander`: 自定义启动后端
            - 基于moveit控制包，封装了一层控制脚本，由多线程执行器，并行规划组，action，planning_scene_interface(环境碰撞规划) 组成
            - **暂时只支持任务级控制，给定末端目标位姿，或关节位姿**。moveit基于**环境碰撞及自碰撞**进行路径规划与笛卡尔路径规划，支持 Action 取消与停止请求。
            - TODO: 后续有需要需学习MoveIt Servo，实现连续实时伺服控制。

## 速度参数的分层和统一入口

所有调速入口集中在本项目的 `my_robot.launch.py`；厂家驱动的启动同步改动见下文。

- 控制速度参数：
    - `velocity_scaling_factor`：速度缩放比例，范围 `(0.0, 1.0]`。项目默认 `0.05`，表示使用各关节速度上限的 5%；真机初次调试可设为 `0.01`，最大为 `1.0`。`0.01` 是推荐的低速调试值，不是代码规定的最小值。
        - `velocity_scaling_factor` 由 `my_robot.launch.py` 传给 `commander_node`，Commander 同时应用到 `arm` 和 `gripper` 规划组。
    - `speed_deg_s` 只用于真机，单位为 `deg/s`。本项目的 bringup 将它作为 `default_speed_deg_s` 硬件参数传给厂家插件；厂家插件使用同一个速度控制六个机械臂关节。项目默认 `5.0`，驱动将其限制在约 `4.39～439.45 deg/s`，并按步长换算为协议值；超出范围会被截断。`439.45` 是驱动参数的上限，不代表真机安全速度或实测最大速度。
    - 两者关系: 
        - `velocity_scaling_factor`是moveit规划的速度缩放比例，各关节规划速度上限为其 max_velocity 乘以该缩放比例。
        - `speed_deg_s` 是发送给真机驱动的关节速度参数，并不代表实际运动速度。
        - 要求：**真机硬件速度上限应覆盖 MoveIt 规划轨迹中的最大关节速度，避免硬件速度限制低于规划速度**。
- 其他说明：
    - `moveit_config/config/joint_limits.yaml` 中的 `max_velocity` 是各关节绝对规划上限，不作为日常调速旋钮。旋转关节单位是 `rad/s`，直线移动的 Gripper 单位是 `m/s`。
    - 当前所有关节都设置为 `has_acceleration_limits: false`，没有可信的绝对加速度上限。因此本项目暂不暴露 `acceleration_scaling_factor`，以后取得厂家加速度数据并配置 `max_acceleration` 后再恢复。
    - 夹爪的 MoveIt 规划上限为 `0.05 m/s`，默认 5% 缩放后是 `0.0025 m/s`，25 mm 行程的规划时间约为 10 秒。
    - 真机夹爪协议仍由厂家驱动使用固定原始速度 `5500`。厂家插件没有暴露夹爪速度参数，仓库也没有提供该值到 `m/s` 的换算关系。因此本项目目前只能控制夹爪的 MoveIt 规划时间，不能承诺真机夹爪协议层速度可调；在厂家提供接口或协议说明前应单独谨慎测试夹爪。

`velocity_scaling_factor` 决定 MoveIt 轨迹的时间和速度；`speed_deg_s` 是真机厂家协议的速度。仿真只使用前者，真机两者都要保守设置。

例如：`velocity_scaling_factor:=0.01` 时，Joint1～Joint5 的规划速度上限为 `0.05 rad/s`（约 `2.86 deg/s`），Joint6 为 `0.03 rad/s`（约 `1.72 deg/s`）；搭配 `speed_deg_s:=5.0` 可作为低速调试起点。实际运动速度需在真机上验证。

## 自定义控制后端：commander
基于**多线程执行器、并行规划组、Action、自定义消息接口**实现控制后端。TODO:补充action名称及接口
- arm规划：
    - action name: `goToPoseTarget`：
        - 消息接口：
            - 请求
            - 结果
            - 反馈
    - joint_target控制，逆运动学达到目标角度
- gripper规划：
    - grriper_move: 夹爪移动

## 前端测试:test_action
如何获取目标位姿？
- 启动机器人描述脚本：`ros2 launch alicia_d_descriptions display.launch.py`
- 手动调整joint,然后在另一个终端：`ros2 run tf2_ros tf2_echo base_link gripper_center`

如何获取机器人组件大小？
- `python src/test_action/python_demo/check_stl.py --stl_path stl_path`


## 真机实时反馈与 RViz 的只读核对
串口权限生效:`newgrp dialout`

重新设置设备零位后，先核对实物与模型，再接入规划执行。`read_only.launch.py` 用厂家 SDK 读取真实关节位置并发布 `/joint_states`，同时启动 `robot_state_publisher` 和 RViz。它不启动 ros2_control、MoveIt 或 Commander，没有运动控制订阅接口。

启动前停止旧的 `display.launch.py`、关节滑块、`sdk_snapshot_display`、独立 SDK 读取程序和其他占用串口的程序。该阶段只保留真实反馈一个 `/joint_states` 来源。

```zsh
cd ~/workspace/learn_ros_moveit/my_arm_project
source install/setup.zsh
ros2 launch my_robot_bringup read_only.launch.py \
  port:=/dev/ttyACM0 \
  expected_serial:=ADFS2604226S4262
```

默认使用 `~/miniconda3/envs/alicia_d_sdk/bin/python` 运行 SDK，ROS 使用系统 Python。可通过 `sdk_python:=/其他环境/bin/python`、`sdk_path:=/SDK源码目录` 修改；SDK 目录默认从当前工作空间查找同级 `Alicia-D-SDK`。SDK 环境需要已经能够运行厂家状态读取示例。`gripper_type` 默认 `50mm`，可选 `100mm`。

串口发送只允许版本查询和关节/夹爪位置查询两种完整报文；指定端口不可用时不会自动寻找其他设备。序列号不匹配、读取超时或没有新的有效关节反馈帧时停止读取并关闭该启动流程，不发布默认零值或用命令代替反馈。接收超时使用单调时钟，不受系统时间校正影响。打开串口仍沿用厂家的 DTR/RTS 行为，设备固件自身的复位或开机动作不由这个程序控制。

启动成功后应出现 `First measured joint state published on /joint_states`，随后每约 5 秒输出 `Feedback active` 和累计发布数量。只有发布者计数，没有这两类日志，不能说明已收到真实反馈。

核对时在另一个加载 ROS 环境的终端执行：

```zsh
ros2 topic info /joint_states
ros2 topic echo /joint_states --once
ros2 topic hz /joint_states
```

应只有一个发布者 `alicia_read_only_state`，正常目标读取频率约 10 Hz。六轴单位为 rad；50mm 夹爪的单侧位移按 `Gripper = (1 - 原始值 / 1000) * 0.025` 换算，0 为全开、0.025 m 为闭合。`right_finger` 由 URDF mimic 关系生成，不另发虚构位置、速度或力矩。

先在静止姿态核对模型。该入口不卸力，也不让真机移动；不要为观察 RViz 而强扳已使能的关节。动态方向与反馈跟随需要另行安排小幅、单轴验证。仅静态吻合不能验证关节方向、整个工作空间精度、实际限位或碰撞安全，也不能替代真机驱动启动同步和失联处理。

停止时在 launch 终端按 `Ctrl+C`；只读程序关闭串口，不改变扭矩状态，也不是机械臂的停车或急停接口。

离线验证（不打开串口）：

```zsh
/usr/bin/python3 -m unittest discover -s src/my_robot_bringup/test -v
```

## 真机接入改动与验证进度

保留厂家插件架构，本次改动集中在三处，Commander 的控制逻辑和实测环境碰撞几何保持原样：

| 文件 | 改动要点 |
| --- | --- |
| `alicia_d_driver/src/alicia_d_hardware_interface.cpp` | `on_activate()` 在开启扭矩前读取并校验六轴和夹爪反馈，用实测位置初始化硬件状态和初始控制目标，避免发送默认零位目标；连接失败或反馈无效时拒绝激活。 |
| `my_robot_bringup/launch/my_robot.launch.py` | 三个控制器按成功顺序启动，再启动 MoveIt、Commander 和 RViz；任一控制器启动失败则退出 launch。 |
| `moveit_config/config/ros2_controllers.yaml` | 六轴到位位置容差设为 `0.01 rad`（约 `0.57°`），轨迹结束后允许等待 `3 s`；用于到位判定，不改变电机控制精度。 |

MoveIt 和 RViz 通过 `/joint_states` 获取真实当前姿态，关节不必处于零位。已验证启动保持、实物与 RViz 姿态对应，以及 RViz 和 Commander 的 Joint1 小幅规划执行；当前小幅测试偏差在上述容差内，到位误差后续单独处理。

每个操作终端均需 `source install/setup.zsh`。启动真机前退出旧的模拟 launch、只读读取程序和关节 GUI，避免同名控制器、串口或 `/joint_states` 冲突。

## 最终启动方式
仿真： 只需设置 MoveIt 规划速度。
```bash
ros2 launch my_robot_bringup my_robot.launch.py \
  use_fake_hardware:=true \
  velocity_scaling_factor:=0.05
```
真机： 同时设置 MoveIt 规划速度和厂家插件的机械臂速度。
```bash
ros2 launch my_robot_bringup my_robot.launch.py \
  use_fake_hardware:=false \
  port:=/dev/ttyACM0 \
  velocity_scaling_factor:=0.01 \
  speed_deg_s:=5.0
```
# TODO:List
- 真机到位误差与重复定位精度
- 如何引入深度相机
- 如何进行相机标定
- 当前commander实现的是任务级控制，给定末端位姿，机械臂规划执行。之后考虑加入基于MoveIt Servo的连续伺服控制。
