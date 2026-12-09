# 七轴 MuJoCo 仿真

`MuJoCoBridge` 在仿真配置中替代硬件组件。它给 `ArmConfig` 提供七轴角度、角速度和已施加力矩，再由命令伙伴组件将 `ArmSolver` 的输出施加到 MuJoCo。`PositionTest` 提供固定目标，待反馈有效后使能，达到指定仿真时长时输出结果并退出。

模型从 `arm_description` 的 `JGarm.urdf` 读取。仿真保留 `Link8`、`Link9` 和两个滑动关节，从 MoveIt 的 `Gripper_open` 开位启动（`joint8=-0.032 m`、`joint9=+0.032 m`）。固定目标测试和容器内 Qt 仿真将两指固定在开位。仿真使用独立力矩上限并关闭接触，隔离网格重叠对位置跟踪的影响。默认每 1 ms 推进一步，七轴力矩分两组交替更新，各轴每 2 ms 更新一次。

## 在当前 devcontainer 中运行

当前容器的默认终端是 zsh。使用 `setup.zsh` 和 `local_setup.zsh`，从 `/workspaces/RMCS/rmcs_ws` 加载已编译的仿真版本。

```zsh
cd /workspaces/RMCS/rmcs_ws
source /opt/ros/jazzy/setup.zsh
source install/local_setup.zsh
source /tmp/jrmcs-mujoco-core/install/local_setup.zsh
source /tmp/jrmcs-mujoco-bridge/install/local_setup.zsh
```

## 宿主机 MuJoCo 官方窗口

在 devcontainer 的 zsh 中加载上面的环境，启动 jRMCS 闭环。`simulate.yaml` 让宿主机的 `simulate` 推进物理，`controller_list` 选择控制项。关节反馈、物理重力和力矩在本机回环地址的 UDP 17971、17972 端口交换。更新后重建 `rmcs_core` 和 `rmcs_mujoco_bridge`，并用下方脚本重新打开官方窗口，使两端使用相同的报文格式。

```zsh
export ROS_DOMAIN_ID=221 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
config="$(ros2 pkg prefix --share rmcs_mujoco_bridge)/config"
ros2 run rmcs_executor rmcs_executor --ros-args \
  --params-file "$config/position_test.yaml" \
  --params-file "$config/interactive.yaml" \
  --params-file "$config/simulate.yaml" \
  -r /robot_description:=/mujoco/robot_description -r /joint_states:=/mujoco/joint_states
```

在宿主机终端启动已经安装的官方窗口。脚本把 JGarm 转成临时 MJCF，加载力矩回调并调用原有的 `bin/simulate`。七轴按 MATLAB 的全零位启动。

```zsh
bash /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/run_simulate.sh \
  /sim-workspaces/mujoco-3.17.0 \
  /home/hanner/micromamba/envs/mujoco_env/bin/python
```

模型从全零位启动，初始关闭物理重力和接触。做有重力测试时，先用 **Space** 暂停，取消 **Physics → Disable Flags → Gravity** 的勾选，再恢复步进。默认重力向量为 `(0, 0, -9.81) m/s²`。若要模拟不同安装倾角，在暂停时修改 **Physics → Gravity** 的三个分量，再恢复步进。暂停期间窗口仍向 jRMCS 发送反馈，使补偿能在恢复步进前跟上重力变化。全零位的 J2 和 J4 位于限位，运行中突然开启重力可能因软限位越界使反馈失效。

纯重力悬停可用 `-p 'controller_list:=[gravity]' -p 'gripper_enabled:=false'` 启动，从静止、可承载的姿态观察角度变化。临时 MJCF 保留 URDF 的几何和惯性数据精度，两指通过高刚度齿条约束反向同步。

重力拖动测试可用 `-p 'controller_list:=[gravity, friction]'` 启用摩擦补偿。向 `arm_solver` 填入七轴辨识系数 `friction_viscous`（N·m·s/rad）和 `friction_coulomb`（N·m），两者默认零。补偿使用实测速度，`0.01 rad/s` 内为零，`friction_scale` 默认 `0.25`。仿真对比时在同一份带摩擦的 MJCF 上切换补偿项，保持外力和重力工况一致。

展开右侧 **Control**，用 `rmcs_J1`～`rmcs_J7` 设置目标角。用 `rmcs_gripper` 设置闭合比例，`0` 为全开、`1` 为全闭，中间数值保持对应开度。单个虚拟电机通过齿条约束带动两指反向同步，`ArmSolver` 根据反馈下发力矩。夹爪采用仿真专用的 10 mm 节圆半径和 0.05 N·m 力矩上限。可以在 **Joint** 查看 `joint8` 和 `joint9` 的位置，手动改动 **Joint** 会直接摆放模型。退出窗口后，在容器终端按 `Ctrl+C` 结束 jRMCS。

## MoveIt 规划并执行

使用本机官方 `simulate` 和同一个 JGarm 模型。MoveIt 通过 `FollowJointTrajectory` 下发七轴时间轨迹，夹爪通过 `GripperCommand` 下发单侧滑块位置（`0` m 为闭合，`0.032` m 为全开）。启动文件将 `joint8` 设为 `joint9` 的反向 mimic，状态反馈以实测的 `joint9` 为准。这个模式由 `TrajectoryTarget` 提供关节和夹爪目标，`ArmSolver` 计算力矩。初始为七轴全零、夹爪全开，接触和重力沿用官方窗口启动值。

`JGarm` 的 IK 由 `arm_moveit_config/JGarmKinematics` 提供。插件将 TCP 目标转换到 `Link7`，调用 jRMCS 的解析解和 AdaptiveHybrid，再用 TCP 回代检查解的精度。

重建下方的 `rmcs_core` 和仿真包后，在 devcontainer 的 zsh 中启动闭环。

```zsh
source /opt/ros/jazzy/setup.zsh
source /workspaces/RMCS/rmcs_ws/install/local_setup.zsh
source /tmp/jrmcs-mujoco-bridge/install/local_setup.zsh
export ROS_DOMAIN_ID=224 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
config="$(ros2 pkg prefix --share rmcs_mujoco_bridge)/config/moveit.yaml"
ros2 run rmcs_executor rmcs_executor --ros-args --params-file "$config" \
  -r /robot_description:=/mujoco/robot_description
```

在宿主机打开官方窗口，传入 `moveit` 仿真配置。该配置为七轴补入仿真估算的关节侧等效电机惯量，匹配每轴 500 Hz 的力矩更新，改善肩部近奇异位姿的持位稳定性。

```bash
bash /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/run_simulate.sh \
  /sim-workspaces/mujoco-3.17.0 \
  /home/hanner/micromamba/envs/mujoco_env/bin/python moveit
```

再用另一个宿主机 Bash 终端加载 MoveIt 的 Jazzy 环境。首次运行或 IK 插件更新后，将配置和插件构建到宿主机的临时 overlay。

```bash
cd /sim-workspaces/jRMCS
source /opt/ros/jazzy/setup.bash
colcon --log-base /tmp/jrmcs-moveit-host/log build \
  --base-paths rmcs_ws/src/arm_description rmcs_ws/src/arm_moveit_config \
  --build-base /tmp/jrmcs-moveit-host/build --install-base /tmp/jrmcs-moveit-host/install \
  --merge-install --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source /tmp/jrmcs-moveit-host/install/local_setup.bash
export ROS_DOMAIN_ID=224 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 launch arm_moveit_config mujoco.launch.py
```

RViz 中选择 `JGarm` 或 `Gripper` 规划组，`JGarm` 的拖动手柄绑定到 `tcp`。执行时将 Start State 设为 `<current>`，再点击 `Plan & Execute`。先点 Plan 预览时，Execute 会校验该轨迹的首点与实时关节反馈是否相符，起点改变后应重新规划。夹爪可选 `Gripper_open` 与 `Gripper_closed`。七轴轨迹按 MuJoCo 仿真时间采样，执行时请保持物理步进。命令行验收可在启动时加 `use_rviz:=false`。

### 固定工位装配交接回归

使用新版模型的默认 TCP。MuJoCo 使用 `moveit` 模式，MoveIt 和 jRMCS 使用同一个隔离 ROS 域。回归采用固定的几何工位、开位夹爪和无重力仿真。

在宿主机启动图形验收：

```bash
bash /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/run_assembly_handoff.sh
```

启动器会复用已有安装或在首次运行时构建。在 MuJoCo 接通反馈后倒数 5 秒，结束后保留窗口和日志。关闭窗口或按 Ctrl+C 释放进程和 UDP 17971/17972。加 `--headless` 运行无窗口版，修改源码后加 `--build`。已有安装可用 `RMCS_MOVEIT_INSTALL` 和 `RMCS_HANDOFF_INSTALL` 指定，后者为 devcontainer 内路径。日志目录的 `trajectory.json` 保存实测七轴角、采样时间和任务阶段。

在执行器终端按前文加载重新构建的 overlay，加上 `assembly_handoff.yaml`：

```bash
config_dir="$(ros2 pkg prefix --share rmcs_mujoco_bridge)/config"
ros2 run rmcs_executor rmcs_executor --ros-args \
  --params-file "$config_dir/moveit.yaml" \
  --params-file "$config_dir/assembly_handoff.yaml" \
  -r /robot_description:=/mujoco/robot_description
```

在宿主机同域运行 `/usr/bin/python3 .script/check_arm_handoff.py`。脚本用实际仿真关节反馈执行接近、8 mm 点动入位、接管保持、25 mm 约束滑移和撤离。球形障碍只加入 MoveIt 规划场景，用来检验拒绝规划。取消后使用当前反馈重规划。

`/trajectory_target/set_trajectory_control` 接收 `std_srvs/SetBool`。请求 `false` 交给键盘点动，`true` 交给轨迹动作。服务返回请求受理结果，`/trajectory_target/control_mode` 在执行器锁存实测关节角后确认 `jog` 或 `trajectory`。交接期间拒绝新点动及轨迹，正在执行的轨迹先通过 action 取消。

### 终端键盘点动

按上面的方式启动 MoveIt 和 MuJoCo，并加载已重新构建的仿真 bridge。在宿主机的 Kitty 终端整段复制以下命令，由 Bash 加载 ROS Jazzy 环境，再用系统 Python 启动：

```bash
bash -c '
source /opt/ros/jazzy/setup.bash || exit
export ROS_DOMAIN_ID=224 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
exec /usr/bin/python3 /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/tcp_jog.py
'
```

- `W/S` 控制 TCP 沿基座 `−X/+X` 前后，`A/D` 沿 `−Y/+Y` 左右。求解每步的 TCP 目标位姿，再校验关节空间过渡。
- 单独按 `Q/E` 时，TCP 保持朝向，沿基座 ±Z 作笛卡尔直线升降。连续升降或松键后继续升降时，J4 保持在伸直奇异点的同一侧，肘平面相对首次升降偏转最多 30°。每次按住时，J5 指令角相对该次起点最多偏移 `±0.15 rad`。若 1 mm 步长无法保持这些条件，依次缩至 0.5 mm 和 0.25 mm 重试，仍无完整路径时持位。
- `R/T` 以 TCP 为旋转中心，绕基座 Z 方向左转或右转。
- 按住持续运动。松键、空格或窗口失焦后持位，Esc 或 Ctrl+C 退出。

点动沿用自定义 IK 和 MoveIt 碰撞检查，每次从上一有效目标继续求解。单次 IK 的各关节变化及目标相对实测的领先量都限制在 `0.075 rad`，越过该范围时持位。点动与七轴 MoveIt 轨迹互斥。MuJoCo 启动入口也限制了 RViz 拖动时相邻 IK 解的各轴变化量，拖动过快或姿态无连续解时保留上一构型。

## engery 工件抓取

### 从 Home 取件并放置整轮

在宿主机执行下面这一条命令。它启动独立的 MoveIt、jRMCS 和 MuJoCo 场景，然后自动运行 **Home → qq 右端取件 → 试抬 → 承托台 → 放稳 → Home**。终端会打印六个阶段和失败位置。可加 `--headless` 做无窗口验收。

```bash
bash /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/run_engery_task.sh
```

启动器默认使用 devcontainer 内 `/tmp/jrmcs-engery-task/install` 的 bridge，以及宿主 `/tmp/jrmcs-moveit-host/install` 的 MoveIt。若 bridge 安装目录已清理，按「重建仿真包」操作，把 build、install 和 log 基目录放到 `/tmp/jrmcs-engery-task`，可加 `-DRMCS_MUJOCO_BUILD_VIEWER=OFF`。场景使用 ROS 域 `215` 和 UDP `17981/17982`，可与原抓取演示的配置区分。

`engery_task_scene.json` 定义 `qq` 右端取料姿态和独立承托台。两端使用相同的分箱障碍几何，`qq` 的 CAD 网格用于显示。空载进场和回 Home 由 MoveIt 规划。接近、取出、直立搬运、放置和撤离使用固定工装路径，执行前由 MoveIt 检查关节过渡，搬运检查包括附着后的工件轮廓。MuJoCo 中工件保留自由关节，夹持和放置都依靠实际接触。场景使用独立的夹爪传动比、折算惯量和力矩限额，供仿真验收使用。

整轮通过要求工件从 `qq` 实际离台，双指接触和相对 TCP 位姿满足保持判据，且最终放稳在独立承托台。张开命令需要承托接触反馈；机械臂回到七轴全零 Home 后还会复核工件位置、直立和静置状态。开始下一轮时重新启动任务，重新把工件置于 `qq` 的取料位。

完整任务使用 `Link8.STL` 和 `Link9.STL` 的原始指面碰撞。MuJoCo 使用原网格的凸包，滑动摩擦系数取 0.65 作为仿真假设。MoveIt 和 MuJoCo 的 `joint_tcp` 都位于 `Link7` 下的 `(0, 0, -0.14649) m`。相对指尖标定点向腕部移动 9 mm，取料高度下调 6 mm，让原夹爪进入工件颈部并避开顶盖。工件轮廓附着在任务模型的 `tcp` 上。任务启动时用 MoveIt 正运动学对照 MuJoCo 的 TCP 反馈。

一键脚本从 `engery_task_scene.json` 读取 TCP 坐标。若分别启动各进程，宿主机的 MoveIt 命令需要带上对应的参数：

```bash
ros2 launch arm_moveit_config mujoco.launch.py use_rviz:=false 'tcp_xyz:=0 0 -0.14649'
```

空载规划的速度、加速度比例和各段动作时间由场景配置的 `timing` 控制。日志分别记录 MoveIt 规划耗时与整轮墙钟耗时。

### 从预抓取位开始的短程演示

`engery` 场景读取外部工件包的 STL、质量和惯量。工件由台面支撑，夹爪从侧面夹持中间约 52 mm 宽的颈部。接触模型使用三段圆柱近似工件、两个高摩擦接触垫近似指尖。工件有自由关节，靠接触跟随夹爪。该场景的接触检查限于工件、台面和指垫。

抓取程序通过 jRMCS 的 `FollowJointTrajectory` 和 `GripperCommand` 依次完成张开、接近、持位夹紧、抬升。轨迹使用固定工装对应的关节目标，MuJoCo 提供物理步进和反馈。jRMCS 观察到持续双指接触后才完成夹持动作，并保留夹紧目标。验收要求工件实际离台至少 40 mm，抬升后双指还要持续接触 0.5 s。带载段用场景专用关节终点容差，因为当前重力模型只包含机械臂自身。

1. 在 devcontainer 的 zsh 终端加载抓取版 `rmcs_mujoco_bridge`，再使用 `moveit.yaml` 启动 jRMCS。下面用的是本次验证的 `/tmp/jrmcs-engery/install`。若该目录不存在，按下文重建仿真包，并将第三个 `source` 改为新构建的安装目录。

   ```zsh
   (
     source /opt/ros/jazzy/setup.zsh &&
     source /workspaces/RMCS/rmcs_ws/install/local_setup.zsh &&
     source /tmp/jrmcs-engery/install/local_setup.zsh &&
     export ROS_DOMAIN_ID=213 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST &&
     export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 &&
     share="$(ros2 pkg prefix --share rmcs_mujoco_bridge)" &&
     ros2 run rmcs_executor rmcs_executor --ros-args --params-file "$share/config/moveit.yaml"
   )
   ```

2. 在宿主机启动抓取场景，使窗口持续步进。第 4 个参数是 `engery` 的包目录，可按本机位置更换。无窗口验证可设置 `RMCS_SIM_HEADLESS=1`。

   ```bash
   bash /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/run_simulate.sh \
     /sim-workspaces/mujoco-3.17.0 \
     /home/hanner/micromamba/envs/mujoco_env/bin/python engery \
     /sim-workspaces/groud/engery
   ```

3. 在另一个宿主机终端执行一次抓取。该固定工装演示可直接访问 jRMCS 动作，复跑前重置 MuJoCo 场景。

   ```bash
   bash -c '
     source /opt/ros/jazzy/setup.bash || exit
     export ROS_DOMAIN_ID=213 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
     export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
     exec /usr/bin/python3 /sim-workspaces/jRMCS/simulation/rmcs_mujoco_bridge/engery_pick.py
   '
   ```

## 容器内 Qt 窗口

打开两个 devcontainer 的 zsh 终端。第一个终端加载上面的环境并启动连续仿真。`interactive.yaml` 沿用固定目标测试的模型和增益，将目标来源替换为滑条指令。

```zsh
export ROS_DOMAIN_ID=221 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
config="$(ros2 pkg prefix --share rmcs_mujoco_bridge)/config"
ros2 run rmcs_executor rmcs_executor --ros-args \
  --params-file "$config/position_test.yaml" --params-file "$config/interactive.yaml" \
  -r /robot_description:=/mujoco/robot_description -r /joint_states:=/mujoco/joint_states
```

第二个终端需要单独加载 ROS 和仿真包的环境，然后打开窗口。当前容器使用 Mesa 软件渲染。

```zsh
source /opt/ros/jazzy/setup.zsh
source /tmp/jrmcs-mujoco-bridge/install/local_setup.zsh
export ROS_DOMAIN_ID=221 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LIBGL_ALWAYS_SOFTWARE=1 ros2 run rmcs_mujoco_bridge mujoco_viewer
```

拖动滑条改变目标角，窗口中的机械臂跟随 `/mujoco/joint_states` 的实测仿真角。连续模式从七轴零位开始，默认以 `0.5 rad/s` 限制目标变化，新目标在关节端点留出 `0.05 rad` 的余量。视口内左键旋转、右键平移、滚轮缩放。关闭窗口结束显示，在第一个终端按 `Ctrl+C` 停止仿真。

## 固定目标基准测试

在独立的 ROS 域中比较三种工况。先跑无重力 PD，再打开物理重力，最后叠加 `ArmSolver` 的重力补偿。各次使用相同的初始位姿、目标、控制增益和力矩上限。

```zsh
config="$(ros2 pkg prefix --share rmcs_mujoco_bridge)/config/position_test.yaml"
export ROS_DOMAIN_ID=221 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run rmcs_executor rmcs_executor --ros-args --params-file "$config"
ros2 run rmcs_executor rmcs_executor --ros-args --params-file "$config" -p 'gravity:=true'
ros2 run rmcs_executor rmcs_executor --ros-args --params-file "$config" \
  -p 'gravity:=true' -p 'controller_list:=[pd, gravity]'
```

每轴报告有符号的最终位置误差 `实际角−目标角`、越过目标方向的最大超调、已施加力矩峰值，以及达到仿真力矩上限的采样比例。输出 `Position test completed` 表示仿真跑完整段。两环增益在 `ArmSolver` 构造函数内逐轴设置，仿真力矩限额在 YAML 中设置。

## 重建仿真包

MuJoCo SDK 位于宿主机 `/sim-workspaces/mujoco-3.17.0`，本次验证使用复制到容器内的 `/tmp/jrmcs-mujoco-sdk`。重建容器后，先重新挂载或复制 SDK，再将 `MUJOCO_ROOT` 设为容器内路径，该目录应包含 `include/mujoco` 和 `lib/libmujoco.so`。

在新的 zsh 终端中，从当前源码构建 `rmcs_core` 和仿真包，在 `rmcs_ws` 下执行：

```zsh
cd /workspaces/RMCS/rmcs_ws
source /opt/ros/jazzy/setup.zsh
source install/local_setup.zsh
../.script/build-rmcs --packages-select rmcs_core
source install/local_setup.zsh
colcon --log-base /tmp/jrmcs-mujoco-bridge/log build \
  --base-paths ../simulation/rmcs_mujoco_bridge \
  --build-base /tmp/jrmcs-mujoco-bridge/build \
  --install-base /tmp/jrmcs-mujoco-bridge/install \
  --merge-install \
  --cmake-args -DMUJOCO_ROOT=/tmp/jrmcs-mujoco-sdk -DCMAKE_BUILD_TYPE=Release
source /tmp/jrmcs-mujoco-bridge/install/local_setup.zsh
```

重建后使用同一终端运行前面的仿真命令，此时 `rmcs_core` 来自工作区的 `install`。

窗口使用当前 devcontainer 已安装的 Qt 5 和 X11。只需要固定目标基准测试时，可加 `-DRMCS_MUJOCO_BUILD_VIEWER=OFF` 跳过窗口编译。
