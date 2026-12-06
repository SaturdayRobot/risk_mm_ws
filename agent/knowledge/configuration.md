# 当前配置与实际加载

核对日期：2026-12-06。本页描述源码与安装事实，运行按冻结快照解释。以下SHA为2026-11-26历史验收版本；最新提速配置身份以reports/speed_sync_20261129_01/verification.json为准；此前运动验收使用reports/active_world_speed_20261129_01/source_install_identity_final.json。历史 patrol.yaml 源/安装 SHA256 均为 `8efb9f54b41d4fe35efc5866f6b7cd3a97f1efe049775030ba842bec7f15174c`（优化预算100 ms），remani.yaml 均为 `0d32414a81b6585beb9e3921b5111bd72c4835b46fc7cdc737e523f720d7bfee`（seed42）。DEV-27数值/执行结果见[固定简单路线验收汇总](../../reports/patrol_numerics_20261124_01/numerical_model_acceptance_dev27.json)，DEV-29独立显示层的适用范围见本页末节；最新服务要求、已通过范围和未达总目标的差距统一见[当前进度](../current_work_progress.md)，不把固定路线成功解释为复杂环境或泛化完成。

## 配置责任

除另注明，下表 YAML 位于 `src/mm_bringup/config/`。

| 来源 | 负责内容 | 不应混入的责任 |
| --- | --- | --- |
| [robot.yaml](../../src/mm_bringup/config/robot.yaml) | 模型名、六关节顺序、唯一 stow 和展示初态 | 模式姿态库、动态限速 |
| [manual_control.yaml](../../src/mm_bringup/config/manual_control.yaml) | 控制方向标定、GUI 默认速度、驱动频率/自动臂因果滤波、手动限速/超时 | 公共规划安全结论 |
| [remani.yaml](../../src/mm_bringup/config/remani.yaml) | 原搜索/优化、显式可复现随机 seed、软代价、ESDF 与四轮模型扩展 | 执行器硬限制、应用巡检调度 |
| [coupled_execution.yaml](../../src/mm_bringup/config/coupled_execution.yaml) | 公共验证硬限制、单目标显式时间策略 | 原算法收敛保证 |
| [patrol.yaml](../../src/mm_bringup/config/patrol.yaml) | 世界身份、显式巡检点、通过速度、预算、前进约束 | 自动模式切换、已验证路线声明 |
| [goal_presets.yaml](../../src/mm_bringup/config/goal_presets.yaml) | GUI 单目标任务预设，world/base_control/rad | 自动运动、ARM_FIRST 姿态库 |
| [simulation_collision.yaml](../../src/mm_bringup/config/simulation_collision.yaml) | 仿真接触代理、轮胎、摩擦 | 修改原 URDF collision 网格 |
| [ros2_control.yaml](../../src/mm_bringup/config/ros2_control.yaml) | 500 Hz、六臂位置、四转向位置、四轮速度控制器 | 轨迹规划或模式选择 |
| [supervisor.yaml](../../src/mm_bringup/config/supervisor.yaml) | 研究内核的风险/策略/门控参数 | 已完成在线风险切换的证据；当前 ROS 链未接通 |
| [MoveIt joint_limits.yaml](../../src/rangermini_moveit_config/config/joint_limits.yaml) | 独立收臂服务的关节限速 | 覆盖 COUPLED 的公共限速 |

## 加载顺序和身份

[gazebo.launch.py](../../src/mm_bringup/launch/gazebo.launch.py) 从 **install/share** 查找资源，参数按 `remani.yaml → coupled_execution.yaml → 启动组装字典` 注入。组装字典包含 URDF 导出的安装/轴/限位/碰撞点和轮位、方向标定、文件路径、模型/世界指纹及 use_sim_time；同名后项覆盖前项。

手动/GUI 参数由 C++ 按已安装配置读取。GUI 提交三项速度 `[底盘 m/s, 偏航 rad/s, 关节 rad/s]`；后端核对并冻结到任务，零值使用配置默认，非零不能超过硬上限。修改输入作废旧 Execute，执行期间不能在线改变已验证轨迹的限速。

核对实际效果要区分：`src` 的意图 → `install` 的已安装值 → `reports/<session>/inputs` 与任务目录的冻结输入 → 进程启动参数/实际反馈。只改源码 YAML 不会更新已运行节点；只看某份 YAML 也不能确定有效值。

`model_signature` 由 URDF、robot/remani/simulation_collision/coupled_execution/manual_control/arm_first 配置、SRDF 和导出数据组成。当前 patrol 输入另在任务目录保存快照；模型/地图版本不匹配时旧候选与执行代号不可复用。

核对记录中的DEV-27会话已冻结安装输入，见 `reports/gazebo_20261124_192255/inputs`；DEV-29显示配置另存该会话的 `rviz_display/20261124_194750/inputs`，不回写原启动快照。服务存活与是否允许运行按进度和用户最新指令判断，源码/安装一致不能替代实际进程和输入身份。

## 不同层的速度限制

| 参数 | REMANI 源优化配置 | 公共验证硬上限 | 手动 GUI 上限 / 默认 |
| --- | --- | --- | --- |
| 底盘线速度 | 从模型/原轮约束派生，不等同 GUI 速度 | 1.0 m/s，任务可更低 | 1.0 / 1.0 m/s |
| 偏航速度 | 原平坦输出切线推导与可行性代价 | 1.8 rad/s，任务可更低 | 1.8 / 1.8 rad/s |
| 臂关节速度 | 2.0 rad/s | 2.0 rad/s，任务可更低 | 2.0 / 2.0 rad/s |
| 臂关节加速度 | 3.0 rad/s² | 3.6 rad/s² | 无单独 GUI 输入 |
| 轮速 | 软参数 10.0 rad/s | 当前四轮 10 rad/s | 10 rad/s |
| 轮加速度 | 软参数 4.0 rad/s²，预留余量 | 当前四轮 5.0 rad/s² | 4.0 rad/s² |
| 转向关节速率 | 四轮可行性另查 | 1.8 rad/s | 1.8 rad/s |

URDF 与上述三层不同：臂 3.14 rad/s、轮 10 rad/s、转向 2 rad/s。MoveIt 单独收臂服务为 2.0 rad/s、3.0 rad/s²。不要把某层的低值或通过结果移作另一层的保证。

驱动（自动/手动）ROS timer频率500 Hz，Gazebo clock发布500 Hz，主执行器20 ms提交目标；自动臂目标在原速率限制前使用10 ms因果滤波。命令超时0.30 s，反馈超时0.50 s；方向标定为pi。耦合驱动另有 0.15 s ROS 时间命令看门狗，见 `src/mm_bringup/src/sim_control.cpp`。

## 地图、碰撞与原算法参数

| 参数 | 当前源值 | 含义 |
| --- | --- | --- |
| grid_map.resolution | 0.10 m | 距离场分辨率 |
| grid_map.obstacles_inflation | 0.05 m | 按体素离散膨胀，非精确连续 5 cm |
| 底盘采样半径 / 臂采样半径 | 0.04 / 0.03 m | URDF 导出与 MMConfig |
| optimization.safe_margin | 0.13 m | 源优化底盘障碍代价在 0.17 m 激活；此前 0.03 的旧值不再适用 |
| safe_margin_mani / self_safe_margin | 0.02 / 0.01 m | 臂环境与自碰撞余量 |
| ground_safe_dis / ground_safe_margin | 0.03 / 0.02 m | 臂最低高度与地面代价 |
| validation.collision_padding | 0.01 m | 公共完整网格外部 padding |
| search.min_turning_radius | 0.30 m | 搜索基础参数 |
| optimization.four_wheel_min_turning_radius | 0.30 m | 明确增加的四轮曲率软项，代码默认 0 关闭 |
| search.max_search_time | 2.0 s | 搜索预算，不能当作实际耗时或成功保证 |
| search.max_mani_search_time | 0.08 s | 机械臂采样搜索配置 |
| optimization.weight_obstacle / weight_manipulator_self | 20000 / 1000 | 保留的碰撞代价权重 |
| weight_base_feasibility / weight_manipulator_feasibility / weight_time | 100 / 150 / 1 | 可行性与时间权重 |
| constrain_points_perPiece / dense_sample_resolution | 8 / 4 | 原优化采样相关配置，不为提速随意削减 |

底盘源几何阈值为 `0.04 + 0.10 + (safe ? 0.13 : 0)` m；硬源检查 safe=false 时仍为 0.14 m。优化代价为 `0.04+0.13=0.17` m。两条路径不同，仅提前障碍代价未解决历史转弯失败；后续初始化、四轮软模型和时间映射修复的效果限于报告所覆盖的固定任务，不构成任意转弯可行性保证。

REMANI 来源及新增项见 [provenance](../../docs/provenance.md)。普通单目标保留源差速硬/软运动学检查；巡检显式保留源几何检查，硬运动学由公共四轮验证负责。DEV-10 源码将巡检软代价同步为同几何的四轮速度、轮加速度与转向率（此前仍为差速软项）；软阈值为 3.5 rad/s、4.0 rad/s²、公共转向率上限的 0.9，基座线速和原曲率项保留。四轮轮位来自 controller.wheel_positions，按 planning frame 重表达；未提供当前几何则拒绝。13 包已构建，固定第二段四轮梯度/公共模型误差 2.70e-9/8.83e-9、完整目标梯度误差 4.02e-6；四轮软模型已同 DEV-11/13/14 初始化和 through 修正完成第一次全路线离线验证，硬限制未改。这是预先声明的固定模型选择，禁止拒绝后隐式切换。

## 巡检与时间处理

用户最新要求允许几百毫秒响应，本轮成功任务完整规划与验证以 1 秒内为工程目标；不把原 100 ms 优化预算当作整体响应上限。机械臂主动协同要求记录于 agent.md；当前生产关节限速/巡检目标尚未改变。显式离线 `test_coupled_planning.py --check-initial-gradient` 设置 `optimization.check_initial_gradient=true`，在优化计时开始前核对全部初始变量的解析/有限差分梯度，日志含独立诊断耗时；默认 false，生产 YAML 不启用。

patrol 源配置：通过速度 0.15 m/s、优化预算 100 ms、forward_only=true、Dubins shot 半径 0.40 m；三个目标见 [模型与世界](robot_model.md)。REMANI 使用的 `search.random_seed` 位于 remani.yaml，源码与安装当前均为 42。省略此参数会保留随机设备初始化。DEV-06 首段显式加入 0.2 s、0.002 m 的 C² 起步曲线到达 REMANI 非奇异 0.02 m/s 切向边界；中间点保留非零底盘通过速度，最终返回任务捕获的实测起态。实际执行以DEV-27相应GUI报告为证，历史DEV-14/16离线通过不能代替执行或新版验收。当前目标与边界仍偏保守，参见模型知识中的任务能力边界。

单目标时间策略由 coupled_execution.yaml 明确启用 `local`，最大倍数 8、代码局部最小 0.5、端点至少 1；`uniform` 仅显式选择，无失败回退。巡检使用独立 `through` 映射，端点一阶时间导数为 1、二阶为 0，最大段内放慢倍数 **3，当前写在 patrol.cpp**。两者不能混用来破坏移动交接导数。

当前through窗口对每端分别采用 `min(T/4,max(0.2,2*该端线速/(wheel_acceleration*wheel_radius)))` 秒，0.15 m/s 的起窗为 0.6 s，返航 0.02 m/s 末窗为 0.2 s；四节点 C2、端点导数、最大倍率 3 与 2 ms/20 ms 验证均保留。它来自DEV-16对旧共用端点窗口的修复，不是可行性保证；其离线及后续执行验收分别见进度原始节点，不能从参数本身推断复杂路线稳定。

预算到达可产生待检查候选，但不代表收敛或可执行。计时须包含搜索/优化/源检查，并另外记录时间映射、公共验证及端到端墙钟。

离线 probe 的 `planning_validation_wall_s` 从 C++ planner 调用前到最终公共验证返回后直接取 steady_clock；包含搜索、优化、源检查、候选诊断构造、原始公共检查、时间映射和最终公共验证。进程/模型/地图初始化与独立回归不在此字段内，不能据此声称 GUI 请求端到端或实际执行已达标。仅原生记录该字段的报告提供直接计时，旧报告的分项和另列。

DEV-09 修正 MINCO 初始时间：关节限速所需时间和首末 1.5 倍余量真正传入生成器；非停止通过目标的最终片采用弦长/指定末端切向速度，保留关节时间下限，避免套用搜索停止轮廓。优化返回后按 L-BFGS 返回的变量重建多项式；它是同一候选状态同步，不重新搜索。普通停止短末片使用后述DEV-27合并与恢复片数规则；实施与验证效果统一见进度，不据此宣称所有初值无内部反向。

DEV-11/13 对四轮最终转弯目标（通过或停车切向）准备单个 MINCO seed：末内点与目标 heading 相差超过 1e-3 rad 时，先合并末端过密点，末片弦长至少覆盖 `four_wheel_min_turning_radius`（当前 0.30 m、至少保留两片），合并搜索时间并保留 1.5 倍末片余量；再沿粗 MINCO 曲线等时细分末片、恢复原优化片数和每片 K=8 的总代价样点数。A* 输出、目标 p/v/a、源/公共/时间硬验证间隔不变，直行保留 DEV-09。DEV-12 版正常离线三个巡检点已通过、返航未通过；DEV-13 已构建，DEV-14 配合时间映射后返航离线通过。这是初始化规则，不是安全容差。

DEV-13 校正 MMConfig 低速几何导数：原 yaw/旋转函数的方向在 norm>=1e-6 保持 atan2，因此其导数使用实际速度而非抬高到 0.02 m/s 的速度；既有 norm<1e-6 的常量朝向分支使用零导数。模型几何、方向标定、非奇异速度参数与硬限不改变。probe 独立低速有限差分已通过，yaw/旋转最大相对误差约 4.01e-9/2.09e-9。

## 尚未配置化的代码常量

这些值目前在 C++ 中，不应声称都能从 YAML 调节。改动时同时更新来源和本表。

| 来源 | 当前约束 |
| --- | --- |
| `risk_mm_runtime/include/risk_mm_runtime/validation.hpp` | 公共网格采样间隔 0.02 s；缺少覆盖时的臂默认值仍为 0.35/0.7，正常 launch 覆盖为 0.8/1.6 |
| `.../execution.hpp` | 到位容差 XY 0.04 m、yaw 0.05 rad、臂 0.03 rad；跟踪门限 0.10 m/0.35 rad/0.08 rad；对齐 8 s、终点收敛 5 s |
| `.../src/execution.cpp` | 队列交接 p/v/a 容差 1e−4 / 1e−4 / 0.002；实测停车连续确认 3 次 |
| `.../src/patrol.cpp` | 巡检点位置 0.08 m、臂 0.04 rad；持续低于 0.005 m/s 超过 0.2 s 记一次停车；新段起始 jerk 为零、保持 C2 |
| `.../src/runtime.cpp` | 场景租期 0.5 s、执行 tick 20 ms |
| `scripts/validation/test_patrol.py` | 验收还要求通过速度>0.02 m/s、返航误差<0.04 m；默认每段规划至最终验证完整直接响应最大 1000 ms，另要求初始臂速度<0.02 rad/s 连续0.2秒ROS时间且反馈时间戳一致 |
| `src/planning/remani_adapter/src/planner.cpp` | 静止 forward-only 起步曲线时长 0.2 s、位移为 REMANI 非奇异速度乘时长的一半（当前 0.002 m）；不是 YAML 参数 |

`remani.yaml` 中的 `fsm.global_plan` / `fsm.planning_horizon` 仍被原搜索适配读取，不代表旧 FSM 已编译或内部模式决策已启用。`ros2_control.yaml` 的“执行适配器尚待接通”注释是历史过期文字，当前已有单目标执行证据；判断接入状态要看代码和进度。

DEV-20 执行接管保持：`SimControl::reserve` 保留接管前已发布的臂位置目标，避免把重力下的实测偏差变成指令阶跃；实测停车与起态/所有权检查保留。执行起态仍由真实反馈捕获；ALIGNING 必须再次等到停止，不放宽门限。构建与实测结果见进度。

DEV-22 运行层为批量候选验证和执行每tick实测碰撞检查在启动时各建独立 MeshScene 工作实例，采用完全相同的冻结 WorldScene、URDF/SRDF 与 padding，避免共享可变MoveIt状态锁阻塞执行；场景/版本门控、mesh采样、0.15秒命令看门狗均不变。巡检报告 `planning_validation_ms` 以steady_clock直接测量planner调用至最终公共验证返回（含through），不含启动初始化、异步调度排队或GUI请求传输；验收使用该字段，失败也保留耗时。

DEV-23 静止转向对齐：任务保留实测 start_steer；共用 initialSteeringAlignment 从首个非零平坦速度确定初始轮角，静止任务先固定整机位姿/轮位置、以原转向率上限完成对齐并按20 ms完整mesh采样，移动边界不插入。执行ALIGNING使用同一目标并等待实测停车/轮角；轨迹p/v/a和全部后续验证不变。报告 initial_alignment_s、initial_steer，巡检另存 measured_start_steer；不再把旧轮角至切向的角差挤进首个运动样本。

uniform时间估计也从共用初始对齐目标开始计算运动段轮角速率；对齐阶段仍独立按同一硬限制验证，不把静止轮角调整重复计入首个运动样本，独立缩放回归断言和倍率上限保持。

DEV-26单纯拉长普通stop末片的试改经固定输入失败后已撤回；当前DEV-27复用已有合并/粗MINCO/恢复片数规则，普通差速模型最终停止任务也在末端空间不足0.30m时使用，四轮巡检选择条件保持。目的是避免短末片内部反向与低速奇异；单个初值、K=8总采样、差速和公共硬gate保留，效果以新报告为准。

普通源差速硬检查沿用上游 feasibilityCheck 的既有5%容差：轮速阈值为3.5×1.05=3.675rad/s，轮加速度为4×1.05；软代价目标仍3.5/4。此次未修改该门控，3.688rad/s仍被正确拒绝。公共整机四轮硬限制独立保持10/5及pi/2。

## RViz巡检显示层

Gazebo启动使用 `mm_bringup/rviz/inspection.rviz`（Fixed Frame=world），独立模型展示仍用 `rangermini_description/rviz/display.rviz`（base_link）。`mm_bringup/config/visualization.yaml` 只由独立C++ `inspection_visualization` 消费：local_window_m=6、distance_range_m=1、publish_hz=2、max_trace_points=10000；世界、巡检文件和实际网格分辨率由同一launch组装传入。它没有运动发布器或规划/执行服务客户端，参数不进入规划、公共验证或执行，也不参与机器人模型签名。

全局 `/inspection/global_costmap` 反解实际 `/grid_map/esdf` 的强度（原发布器将[-3,3]m距离编码为[0,1]），将距离按显示范围归一化为0..100；局部 `/inspection/local_costmap` 是同一全局数据随车裁剪，窗外/未知为-1。它们是显示用ESDF距离热力图，不是Nav2或新的规划代价栈。原ESDF话题切片高度来自 `grid_map.esdf_slice_height`（当前-0.1m），GridMap查询会夹取到现有网格首层；显示不改这个规划网格、源几何或任何hard gate。实际三维几何由同WorldScene的79个盒轮廓补充，不能用二维显示代替整机验证。

`/inspection/validated_route` 累积同任务连续收到的已验证段，`active_path` 按实际状态目标选择当前执行段，`measured_path` 来自真实ground_truth/odom，均world并以低频latched话题供RViz晚加入。`world_markers`/`task_markers` 显示真实世界轮廓、巡检点/方向、捕获起点、局部窗和状态。状态/地图过期或map_ready=false时，距离热力图全部变为未知并显示UNKNOWN/STALE；不把历史轨迹当作正在执行。

验收边界：DEV-29已构建、接入现有会话并实际加载新RViz配置；现有报告只覆盖静止状态的地图数值、局部裁剪一致性、路径/标记消息和截图。局部随车窗口、当前运动段与整条巡检路线的动态显示尚未验收，用户随后要求停止开发。新增显示不增加避障、感知或泛化能力；该限制对应2026-11-24暂停；2026-11-25用户已授权继续，动态结果仍须新增证据，见进度。

## 复杂任务离线验证入口（2026-11-25）

`test_coupled_planning.py` 的 `--world-file` 与 `--world-metadata-file` 必须成对显式提供，加载本地SDF及完整空间元数据并核对SHA256；缺省仍使用原工厂世界，不在失败后换地图。原始文件路径/世界身份写入报告，机械臂、四轮硬限制、完整源/公共采样不变。模型签名描述机器人，所选世界通过独立world SHA256/map_revision标识。

新增C++离线 `scene_state_probe input.yaml report.yaml` 使用现有WorldScene＋MeshScene与调用方明确提供的URDF/SRDF/padding批量检查九维状态；输出逐状态有效性及拒绝原因、模型/世界文件哈希、检查墙钟，状态拒绝属于数据，由验收脚本核对预期正反例。该程序没有规划/执行接口，不把离散状态检查称为路径安全；用途是复杂变姿任务几何必要性与固定臂同轨迹对照。运行层和生产YAML不加载任何新增姿态库。

机械臂采样适配参数（2026-11-25，生产YAML尚未启用）：`search.manipulator_reachable_sampling`默认false，仅在同一采样器中裁剪提议区间到原关节速度给定时间内可达的URDF范围；`search.manipulator_extension_fraction`默认0.3、必须在(0,1]，只改变树扩展的保守步长，原0.35rad/s关节速度、0.7rad/s²及边/源/公共限制不变。离线 `--arm-sampling global|reachable` 和 `--arm-extension-fraction` 有明确消费者并写入报告；切换在任务开始前显式完成，不因失败自动改变。

DEV-20261125-04的截断正态提议未改善固定三seed结果，已撤回；当前reachable仍为可达盒均匀分布。原失败报告保留，不能以试改期间构建报告宣称当前通过。

DEV-20261125-06：既有短末片合并/粗MINCO细分规则覆盖四轮直行最终停止端（此前只覆盖四轮末yaw变化或普通差速停止）；移动通过端保持原判据。仍为单种子/单次优化，恢复原片数与K=8，所有硬验证保持。

DEV-20261125-05：Gazebo launch支持成对显式world_file/world_metadata_file、patrol_file和预先显式arm_sampling/arm_extension_fraction；缺省仍为原工厂/生产参数。启动脚本先核对源/安装YAML和launch一致，将自定义世界与任务复制到本次inputs再传入；仿真出生位姿用--pose明确给出，不标记为实测。GUI和显示读取同一所选世界/任务，采样覆盖进入model_signature的model_data，启动命令/输入保留有效值。离线路线入口同样支持成对世界/metadata和patrol，逐段传递完整p/v/a边界。已构建并贯通原/自定义离线路线；尚未新场景仿真，不作执行成功声明。

DEV-20261125-07：同一粗MINCO/细分恢复规则覆盖初速度不高于0.02m/s且空间短于现有0.30m模型尺度的起步首片，按原搜索时间与关节时间下限合并；末片规则保留。逐合并片记录原片数量，再等时细分还原原总片数及K=8密度，只有单个初始化与一次L-BFGS。离线--arm-search-budget-ms显式映射既有search.max_mani_search_time（生产80ms不改），与100ms优化预算分开报告。报告措辞改为当前REMANI移植/物理数值适配，不将其当作锁定原版的同条件计时。

DEV-20261125-08取代DEV-07一般短首片试改：只有单段、严格共线、零平面a/jerk边界且主动臂偏移>0.15rad的四轮任务，使用同一个满足精确p/v/a/jerk的七次标量进度反求原几何配对点时间。其速度Bernstein系数为[k0,k0,k0,7-3k0-3k1,k1,k1,k1]，要求中间系数至少为min(k0,k1)，保证初值不低于端点较小切向速度；总时间满足原关节时间下限/基座软速度，无法准备则明确拒绝。该域内首末短片可合并再细分同一粗曲线，恢复原片数/K=8；域外仅保留DEV-06之前的终端初始化。它不是新增候选回退，优化/源几何/公共/through全部照常，尚未用构建或代码事实替代验收。

离线--arm-soft-margin-m只覆盖既有optimization.safe_margin_mani（生产仍0.02m，source球半径0.03m与完整mesh padding0.01m不变），用于同条件检查更早障碍代价是否改善有限预算候选；它不修改源几何拒绝阈值，也不因失败自动选择余量。

DEV-20261125-10：coupled_execution.yaml新增有消费者validation.mesh_workers=4（1..4），只控制候选批量完整网格检查的独立实例数。四轮逆解/轮位积分及全部20ms/边界样点仍按时间生成，再全部送同URDF/SRDF/padding/world的FCL实例并行核对，拒绝按原时间顺序报告；静止对齐/终端制动检查保留，执行tick仍使用独立单实例。probe可用--mesh-workers显式对照1/4。scene_state_probe支持batch_workers与initial_wheel_position以作同状态正反例对照。线程/并行不构成连续安全保证；51正反状态与1648冻结状态串并行判定逐项一致，批量几何约3倍加速，完整任务与执行仍按进度验收。

DEV-20261125-11：源safe=false自碰撞使用同一双精度原点树的布尔半径查询，保留车臂0.07m/臂臂0.06m阈值及全部SRDF/owner排除，先车臂后臂臂；safe=true参考邻居列表路径保留。环境ESDF、优化目标、原点数及公共网格不变。--compare-self-collision只在离线probe以seed20261125、4002个全范围/局部/任务状态逐项比较原查询bool/类别及独立耗时，普通任务不运行诊断。删除无消费者的planningEnvironmentCollision/obstacleHit，非删除任何在用的验证。4002状态bool/类别对照0差异，独立365.09→17.96ms；该查询对照不代替完整规划/执行验收。

DEV-20261125-13：cooperation/route工具的--optimizer-budget-ms显式覆盖既有solve_budget_ms，保存冻结有效预算与override；生产patrol仍100ms，只有明确选定的离线实验使用200ms。硬限制、采样/源检查和through倍率不变，无失败后自动增加预算。

DEV-20261125-14：已有check_initial_gradient离线分支对同一次初始化x用1e-6/1e-7/1e-8/1e-9相对差分步长检查全部变量，报告各尺度最大误差与独立诊断耗时后恢复x。生产仍默认false，未改变目标项、优化预算、硬门控或正常响应；多尺度用于区分病态初值的有限差分误差与解析梯度错误。

DEV-20261125-15取代共线专用准备：对单方向四轮、零平面a/jerk边界且臂中间状态超出起终关节区间>0.15rad的任务，按累积基座搜索弦长准备同一七次共同进度；首末空间跨度还覆盖原关节时间下限×端点速度×1.5，合并后按原重数细分恢复片数/K=8。标量速度下界为min(0.02,起速,末速)的Bernstein充分条件，总时间只在该构造域内求解；非正弦长/非有限时间/无法准备明确拒绝，未证明整个时间域无解。曲线XY不宣称由此保证单调或硬可行，仍须原优化、源10ms、公共20ms及through2ms全核对。普通端点臂插值保留原初始化，不引入姿态库/拒绝后回退。

DEV-16/19显式仿真参数：arm_soft_margin_m/arm_search_budget_ms由launch覆盖实际后端，进入model_signature；启动脚本冻结ELF及对应源码SHA到inputs/code_identity.json。实验环线patrol_execution200.yaml明确200ms，生产patrol仍100ms；当前新任务性能与有限失败按实际会话记录。

本轮实验边界（DEV-21）：生产配置仍100ms优化、global/0.3、臂软余量0.02m；实际DART会话显式200ms/reachable0.6/0.08m。固定实测起态改0.12m仍源拒绝，未部署。成功离线与真实GUI失败分别保留，不据此放宽源/公共限制。

DEV-22离线源几何回放：已有coupled_probe的显式probe.source_geometry_input_file读取冻结validation.json三层状态，先核对world_signature/model_signature，再以同一MMConfig/完整ESDF逐点给出源臂环境见证及同点软代价，并与现有源环境checker逐状态对照。仅诊断、无搜索/优化/执行；diagnostic_wall_s不能用于规划性能。搜索节点无时间覆盖，记录的轨迹离散点也不能等同10ms完整多项式复验。


DEV-24取消首端合并试改因北侧/理想首段回归失败已撤回，现恢复DEV-15合并规则。DEV-25仅增加remani_objective日志器的首/返回目标函数分项DEBUG记录，默认关闭；不改变计算或候选选择。

DEV-25源代理见证：冻结实测失败点距SDF实体盒约0.20m但源ESDF约0.028m，栅格覆盖/ceil膨胀具有额外保守性。该点距离不是完整机器人mesh通过证明；本轮未改地图精度/膨胀/硬阈值。显式400ms实验任务已在冻结复杂环线通过3轮GUI，适用范围仍限定该任务；生产仍100ms，泛化/完整原REMANI对照未完成，实际版本与时延见进度。



DEV-28两种倍率过渡窗试验均失败已撤回，through仍原固定2v/a窗口、最大3及原全验证。DEV-29复用种子空间准备覆盖无大臂绕障（detour≤0.15rad）的四轮移动起边界，起速须>non_singular；主动臂原common-progress条件保持，粗MINCO后恢复原片数/K8。

静态链接构建事实（DEV-32）：REMANI/运行库默认.a，修改库必须串行重建并安装包括mm_bringup在内的消费者；仅重建coupled_probe不更新simulation_runtime。start_gazebo --check-build只检查、不启动/停止服务；正常启动也检查CMake实际.a依赖与ELF Build ID/时间关系，将库SHA记入code_identity。缺少build证据或库更新但前端未重链拒绝启动。配置一致和源/ELF各自快照不能替代链接一致。

DEV-33巡检mission逐段task_*字段冻结原九维起态及v/a/jerk、实际轮角/轮位、限速、模型/地图和移动/停止边界；planned_goal继续保留。只报告保存，不改运动接口或规划行为。DEV-30 GUI测量CSV使用Python float/int落JSON，并按GUI接受的mission过滤，防止ROS numpy标量导致报告失败；--patrol-timeout-s只调观察等待，原响应/安全验收不变。

DEV-35 RViz动态验收可显式--mission-id指定本轮编号，避免重复任务观察误用旧完成状态；当前三轮明确id并保留原报告。原生RViz相机全景操作仅作用当前会话，未写回install或改变规划显示数据。

单目标与巡检预算须区分：普通requestPlan恢复optimization.solve_budget_ms（未配置时0，即不以预算终止）；巡检从所选patrol文件设置预算。当前3轮594–848ms证据仅巡检完整规划/through/最终验证；随后操作者coupled_4/5单目标实际规划3.263/5.032s，均执行成功但未毫秒化，不混入巡检统计。

DEV-20261126-01实现（有限离线结果以进度为准）：external四轮种子先尝试简化冗余关节往返，保留全部base节点及原搜索累计时间；按0.01m/0.01rad及至少4分段检查替代关节连接的源几何，只修改同一种子的臂内点。不是新增姿态库，MINCO后的源/公共/through门控不变。KinoAstar非法起终几何直接返回，source_validation分别记start_geometry_rejected/goal_geometry_rejected，不再浪费后续搜索预算。

DEV-20261126-02：非法起终源几何覆盖近距调臂/不走base search入口；候选不生成时probe也保存planning_validation_wall_s，范围为planner调用至源/搜索拒绝（含诊断构造、不含初始化），公共验证未运行仍为null。成功任务的原完整计时范围不变。种子简化耗时计入既有search_wall_s，未新增配置。

种子简化的0.05rad常量位于poly_traj_optimizer.cpp：只在原累计逐边关节L∞变化比拟用直连至少多0.05rad时进行该替代检查；它是冗余度判据，不是碰撞或执行容差。该步骤不改底盘节点和原搜索时间，之后仍执行既有首末片空间准备及原片数恢复规则。

## 新夹具物理来源（2026-11-27 S0-A）

`test_coupled_cooperation.py`从当前`mm_bringup`安装资源的`s6_factory_inspection_v1.world`读取物理参考，将完整世界冻结到新报告`inputs/physics_reference.world`，逐场景复制gravity与physics；不另维护一份ODE/DART数值表。参考缺失、非DART、关键参数不完整/非有限均拒绝，未作隐式回退。生成metadata记录新世界SHA、physics/gravity结构SHA、来源世界SHA与生成器SHA，版本`<case>_dart_v2`。碰撞几何、任务起终、模型和硬限制不因本次工具修改改变。

`scripts/validation/test_fixture_physics.py`仅作无ROS场景回归，需显式提供冻结旧世界目录；比较所有非物理元素、来源/版本和拒绝无效参考。该工具不执行动态仿真。新/旧报告分别保存，不能继续引用旧ODE世界SHA作为新DART任务身份。

2026-11-27 S0-B/S0-C验收工具：`test_proxy_coverage.py`读取实际安装URDF和当前load_model导出，默认1mm细分精度、每组20000次细分及1nm浮点保护，只输出表面覆盖上下界/未归属部件，不改变在线点集或安全门槛。`test_stationary_hold.py`只读同一隔离会话，默认2秒ROS预热＋10秒测量，记录原始时标、臂和轮组反馈；XY/yaw/臂漂移门槛5mm/0.01rad/0.01rad，瞬时臂速度0.01rad/s及底盘停稳门槛沿用本次协议。它们是试验判据，不修改运行层到位或停止规则。工厂与新夹具的不同结果分别保留，不能用平均漂移抹去速度超门槛样本。

## C++部件环境下界（2026-11-27 DEV-04/05，已构建及专项离线验收）

新增`ConstraintGeometry`读取与公共网格相同URDF/SRDF及浮动根，逐个collision构造局部实体AABB，完整FK后保留为有向盒；覆盖各个可动转向/轮胎，机器人URDF与REMANI球点不变。实际消费者为`scene_state_probe`的显式`compute_constraint_geometry=true`，同时必须给出`required_clearance_m`和`normalization_scale_m`，可明确给出`geometry_numerical_guard_m`（缺省1e-8m）；无新增无人消费的生产YAML。输出逐部件障碍/地面/已知范围下界及固定尺度归一化，轮胎对支撑面的豁免与公共网格共享同一名单。

环境下界直接用SDF实体盒几何，未把规划ESDF当作精确距离；源底盘额外项经源码核对为`map_resolution_`。新环境结果不包含自碰撞、估计误差、反馈新鲜度或时间保持，不能单独触发模式许可。该运行库变更需要重链全部静态消费者，当前状态见进度。

2026-11-27 DEV-05待验收：两例8mm近表面障碍在padding=.01网格检查下通过、padding=0原网格下拒绝，反例保留。公共检查现要求原padding检查和原几何robot-world检查同时通过，ACM和四轮接地关系一致，不放宽任何门槛；不把三角网格padding当作严格实体膨胀。该修改属于固定公共验证规则，非失败后规划回退。构建与回归状态见进度。

DEV-04/05验收：13包已重建，18个collision、16种全关节状态、40对独立凸距离和63项专项通过；显式轮态缺失/非有限、尺度无效及错世界身份均拒绝。组合几何签名覆盖URDF/SRDF、局部包络及实际世界盒体/支撑面/已知范围，原世界SHA同时保留。运行参数和消息定义未改变，原C路线与动态验收状态见进度。

2026-11-29状态集合收紧已构建并离线验收：scene_state_probe的constraint_state_box显式提供position_half_width[9]、steer_half_width[4]、wheel_half_width[4]和root_z_roll_pitch_half_width[3]。沿URDF链的固定长度与局部包络半径计算点位移界，逐项从环境下界扣除，不改变必要间隙和归一化尺度。负界、非有限界和超关节限位的状态盒拒绝。调用方声明的误差界与实测辨识分开，构建/验证状态见进度。

状态盒专项9项通过，含160组独立扰动和零误差退化。半宽为声明输入，传入全部坐标，不是自动从实测残差推导；实测标定仍属S2，后续必须保留有效时标和模型条件。正式证据见进度所链报告。

2026-11-29快速仿真配置（已构建/一致性与入口仿真验证，整路线未通过）：manual默认base/yaw/arm=0.75m/s、1.4rad/s、1.5rad/s；public臂1.8rad/s/3.6rad/s²、yaw1.8rad/s、转向1.8rad/s；原车轮10rad/s和5rad/s²不变。优化软轮速7.5rad/s、臂1.5rad/s/3.0rad/s²；通过目标0.35m/s。新场景s7_active_inspection_v1及patrol_active_v1需显式选定，未作为已通过默认任务。源/安装九项一致，控制节点实际限值已冻结到reports/active_world_speed_20261129_01/live_sim_control.yaml；原低速标定及历史速度证据不适用于新响应范围。采图不停车是用户最新验收要求，独立C++采图记录链已接通并记录到实际移动帧，作业目标成像质量尚待验收。

移动采图：Gazebo launch默认启用独立moving_image_recorder，可通过record_images:=false显式关闭。1Hz JPEG85质量、最多2000帧、有界4帧队列；时标对应的过去里程计/六关节均需≤0.15s，时间回跳暂停当次记录。输出会话images/capture_*/frames.jsonl，保存图像时间、底盘位姿/速度/偏航速率和六关节位置；/inspection/capture_status报告成功/移动帧、过期拒绝、队列丢帧及写盘失败。预算耗尽只停止记录，不影响运动，不自动删除证据。采图器无运动发布者或服务客户端，ROS合成专项已验证，真实Gazebo验证见进度。

本轮最终采用原种子构造算法，逐节点臂姿恢复试改未通过已撤回；源码SHA与试改前逐字节一致。新高速完整环线第二段源几何拒绝，400ms/2秒预算及任务v2失败均保留，不能迁移历史低速整路线通过状态。首次单目标穿梁预算设置被拒绝（未声明参数），实际未覆盖预算；之后使用原单目标设置，源加速度拒绝；0.6m入口运动则完成。

2026-11-29用户进一步提速：manual默认base/yaw/arm=1.00m/s、1.80rad/s、2.00rad/s；手动/公共/优化/MoveIt臂速度统一2.00，优化软轮速10.00。臂加速度仍为优化/MoveIt3.0、公共3.6rad/s²，转向1.8、轮加速度原值。GUI范围取manual与公共限速最小值，先前2.00默认会被1.80截断，新配置消除此不一致；当前运行节点不热加载这些YAML，用户需重启同一会话并重新规划，旧候选不可复用。构建/安装与验证状态见DEV-20261129-04；旧版0.75/1.40/1.50运动/采图证据保持原范围。

DEV-20261129-04：2包配置安装通过，4份YAML源码/安装相同，GUI默认值与实际min范围均[1.00,1.80,2.00]。其他字段与本轮改前快照逐项一致，六静态消费者检查通过。未重启或控制用户会话，也未实测2.00rad/s运动。重启并重新Plan后方可使用新配置。

## 2026-11-29 GUI规划修正的当前约定

CoupledRuntime初始化固定使用已有四轮优化/公共硬验证分支，单目标与巡检一致；源几何、公共网格、关节/四轮限制及原时间调整门控继续保留。接受单目标时保存request.yaml，含完整实测起态、轮态、目标、限速、身份及时间设置；与GUI当前姿态在全部九维均不超过1e-4的请求给出明确的重复目标说明。

静止source head实际采用non_singul_v=0.02m/s，种子准备读取同一有效速度；直线单调路径也使用已有共同进度初始化。Kino距离采样与时长使用相同0.7倍加速度，末端取精确终时刻；曲率距离同时识别正/倒退直线。RRT保留前后段原方向，桥接方向按曲线体航向计算；倒退平滑与原碰撞检查使用同一航向转换。

搜索shot和RRT统一消费既有search.min_turning_radius=0.3m，显式forward-only任务的半径继续传给桥接。reachable采样保留上游给机械臂分配的3倍搜索段时长，并将该时长交给MINCO直接段及桥接保留前后缀；桥接自身仍按实际速度限制计算时长。global保留原时间行为。复杂高速任务默认search.max_mani_search_time=0.20s；显式启动参数优先，旧启动的80ms不会热加载更新。

无效混合提议字段/配置、收紧可达时间、权重/K加密/局部16等试改均未保留。原优化权重、K8、最大时间倍率8、全部碰撞及动力学硬限、用户1.00/1.80/2.00默认速度保持。构建/安装、固定例、实际仿真与GUI状态分别见进度及reports/gui_planning_repair_20261129_01；存在实际起态拒绝和响应慢的失败证据，不能按固定样本通过推断全部路线或稳定泛化。

## 2026-11-29 GUI修复的DEV06候选版本

当前external四轮碰撞损失使用已有5mm平滑L1，软自碰撞配对与硬检查的owner/SRDF一致，覆盖相邻臂组中有效的末端附件配对。硬阈值与排除规则不改。legacy差速保留原三次正部/配对；48组全p/v中央差分最大相对误差4.10414e-8、完整枚举/索引误差0。

reachable搜索边保留原check_num=5样点，以关节0.01rad、底盘粗段0.01m/0.01rad变化增加整倍分段，新增点走原Kino时间曲线；近距分支保留原线性/静止提议。回调以边号/比例映射原时间，搜索前逐点核对原样点XY/yaw≤1e-6；短段余时使用局部实际采样周期。内部3倍机械臂预留时长与输出种子一致，global原行为保留。

补原始起终根的试改未显示稳定收益，已撤回，单次多根RRT仍保留原前沿集合。新候选修正RRT最短yaw差/节点键分隔、桥接检查末端，reachable取得首个可行连接便结束；global原行为保留。生产默认机械臂搜索仍200ms；500ms仅为显式离线对照，不因等待更久自动回退。原K8、权重、单次1000迭代/1e-3、最大时间倍率8及用户1.00/1.80/2.00限速保持。惩罚延续/K32/额外权重/更严格精度等无稳定收益试改均已撤回。原六例存在北侧起态搜索拒绝，实际新仿真未通过。细步长0.10m与repair0.80秒试验不提升生产。

类布局改变必须完整重建消费者。guard核对ELF Build ID、构建/安装.a SHA、build archive/.o时序以及.o.d中本地源码/头文件时序；安装mtime截断到秒以相同SHA确认，不误判。默认检查六消费者，离线test_coupled_planning同样核对probe及全部静态依赖；该工具直接使用正式报告params.yaml，不自动删除临时输入。八项fixture与完整实际guard通过；新root版本完整13包83秒通过。构建、离线、实际仿真与GUI状态分别见进度及reports/gui_planning_repair_20261129_02。

## 2026-11-30 单次优化可行性停止候选

四轮分支在同一次L-BFGS接受迭代的第1次及每5次后，以现有10ms源几何规则检查当前MINCO；几何通过便停止该求解，重新由实际返回x构造，再执行原最终源检查与公共完整mesh/四轮/关节/时间验证。此停止不代表目标最优或已可执行。外部分支delta=0、仍最多1000步和原共享计算预算，legacy保留delta=1e-3。中间几何检查耗时累计至source_check，优化耗时扣除此部分，端到端仍实测墙钟。无第二次求解、模式回退或硬阈值/用户速度变化；当前处于构建/回归阶段，见进度。

2026-11-30补齐候选：接受迭代停止须同时通过现有2ms四轮解析缩放下界、共用mm_model逆解的轮角/有符号轮速增量及关节位置检查；下界消费已有coupled_time_scaling.enabled/max_scale(未启用为1)，四轮/关节软上限提供保守筛选，最终公共规则仍独立检查。traj_opt新增对已存在mm_model的显式构建依赖。当前自碰撞残差5mm外试用C1二次增长，近零平滑/环境损失/legacy保持；完整构建/48梯度专项通过，统一高预算回归4/5合法公共通过，冻结北仍拒绝。相对权重10000未解决冻结例，恢复原1000；未写入生产。实际执行未通过。

2026-11-30初值数据保留修正待验：起终段粗化只准备底盘曲线，恢复分段时按原搜索段时间比例分配，并逐个保留同一次搜索/简化得到的原六关节节点；不再用粗曲线的六关节值替换它们。构建/阶段几何复放与六例最终结果见进度；原密度/K8/权重/速度/硬阈值不变。

2026-11-30默认预算同步：新源码search.max_mani_search_time=3.00秒，reachable首可行连接即返回；search.max_sample_time仍0.15秒，自碰撞权重1000、K8及全部速度/硬限保持。旧启动显式80/200ms继续覆盖，需重启并去掉旧预算或显式3000ms。已同版原0.25m/2秒/repair0.8秒完成5/5合法公共通过，实际运行和默认新参数回归仍待验；初值冻结1596状态由196非法变为0。源码/安装状态见进度。

2026-11-30执行候选修正待验：耦合初始对齐仍由Executor实测停稳且轮角误差<0.025rad确认；动态转向时驱动不再使用“任意轮角误差≥0.04则四轮目标归零”，改以共用逆解给出的轮速沿实测轮朝向投影，再执行原轮加速度限制。自动执行读validation轮加速度5/转向1.8/臂2，手动wheel_accel=4是另一分支，未混用或修改。原跟踪0.10m/0.35rad/臂0.08rad保护保持，实际第二次执行待验。

2026-11-30节点验证：默认3秒/原repair0.15秒统一合法5/5公共通过，非法正确拒绝；单目标北侧已在独立Gazebo完整执行，连续驱动投影构建/实际到达通过，原执行门限未放宽。295组trace中q6 raw速度2.569932rad/s高于任务参考2而低于URDF3.14，同窗位置增量方向与速度字段不一致，待单独核对仿真驱动/反馈时标；不将计划限速当作实测速度上限通过。当前服务已停止，真实GUI点击及整任务仍待验。

2026-11-30工业车间配置：原s6同名世界升级，配套metadata/patrol/goal_presets世界SHA同步；GUI保留原3目标并新增4分区目标。新增patrol_factory_workcells.yaml是显式八点跨区方案，不作为已通过默认任务。开发/留出套件由test_factory_generalization.py按fixtures/factory_generalization.yaml预声明，所有尝试固定同一配置并保存源/状态/布局身份；当前未以此宣称泛化提升。用户速度/模型/碰撞硬阈值均未修改，安装与运行以进度为准。

2026-11-30通用轨迹修正候选：external单向单段且非零端切线/零端加加速度时，共同进度准备按正底盘跨度适用曲线，不依赖臂绕行幅值；六关节原节点仍保留。提前停止的2ms时间下界并入每个MINCO分段边界，拒绝切线范数<1e-6的非正则候选，轮角/轮速增量使用相邻实际采样时间。SampleMani层前缀使用固定宽度全整数有序键，避免单字符索引0与256别名。硬限/权重/倍率8/预算均保持；当前构建及开发回归待验，留出尚未运行。

2026-11-30通用修正阶段验收：完整13包126秒及六消费者通过；冻结开发8/8公共通过，原算法6/8。当前源码已定版进入预声明留出验证，结果见reports/industrial_workshop_20261130_01。此为有限静态任务的离线结果，不升级在线第三章或整巡检状态。

2026-11-30工业版定版验收：通用修正构建/六消费者与开发8/8、留出6/8完成；加工偏移源保守目标拒绝仍保留，未根据留出修改算法/阈值。最终GUI说明配置已安装，源/安装一致。新s6正式服务实际CNC任务完成，移动图像无采图停车；独立199已停止，182未操作。全部有限覆盖/速度反馈剩余范围见进度和工业车间说明。

2026-11-30大厂房候选：WorldScene选定metadata边界在GridMap初始化前配置XY原点/尺寸与既有地面偏移，在线runtime和离线probe共用scene_grid.hpp；保留0.10m分辨率/膨胀/硬阈值。GridMap新增可选origin_x/y，缺省仍原中心语义；RRT底盘采样域取实际网格边界，关节采样/模式不变。新增s8 60×40m扩展原s6作业单元，patrol_factory_hall显式选择；构建/验证待本轮记录，不迁移原s6成功状态。

2026-11-30当前patrol_factory_hall.yaml为开放工艺版16点有序巡检，起点控制位姿[-26,1,0]由启动指定，实际返航使用运行捕获的实测起点；原六独立评价任务已单独保存在世界metadata，不作为巡检顺序。through0.35/优化5秒/forward-only0.4m，源/公共硬限不变；构建/实际通过范围见进度。

2026-11-30烟草版patrol_factory_hall为39点六过道蛇形巡检，起点控制[26,-17.8,pi]，实际返回捕获起点；through0.35/优化5秒/forward-only0.4m保持。through候选提前停止须调用既有实际时间规则保持端点p/v/a，最终公共采样独立，单目标原行为保持；当前重建中。

2026-11-30穿行版更新：patrol_factory_hall已按用户蓝色穿行示例改为42点，交替穿过四排设备间隙，包含方向与任务臂姿，运行追加返回实测起点共43段。世界SDF不变，旧39点已冻结保留；新51完整网格状态合法。through实际时间必要检查完整构建通过，安装/全路线/实际状态见进度。

2026-11-30物理名义时间候选：共同进度从min(搜索预留总时长,2L/v_max,正进度最大时长)起算，原32次关节/基座速度检查可延长，保留原臂节点。原搜索3倍预留仍用于搜索与状态可达域，不强制成为最终长直段初始执行时间；源/公共/through门控保持。当前重建中，效果待测。

2026-11-30最终候选已构建：大厂房任务显式优化预算30秒上限（首可行返回），两段前瞻复用原C2队列并保持单规划线程；默认remani单目标未提高预算。内部through可行性检查两端向中间、失败倍率首违反即停止，成功仍遍历原全样本；最终公开时间调整/公共检查不短路。source/install/六消费者通过，冻结4段曲线同轨迹比较见fast_timing_comparison；整任务实际状态见进度。

2026-11-30loadTaskGoals原1..20任务上限扩展至1..256，GUI与运行层共用同一实际读取函数；42/256合法及0/257/重复ID/非有限负例专项通过。仅输入容量，不增加模式、规划并发或内存无界队列；最多两段已验证前瞻仍固定。最终CMake安装及六消费者/实际状态见进度。

2026-11-30长车间实际跟踪修正：CoupledExecutor运动纵向反馈由0.8/s改为2.5/s，对应名义0.4秒误差衰减；最终settling原0.8保持，所有执行器限幅与基座0.10m/偏航0.35rad/臂0.08rad保护不变。第二次整巡检第2段纵向触限失败保留，效果待实际复验；非第三章自适应控制完成证据。

2026-11-30through端窗待验：保持四节点C2映射/端点s=1、s'=0/最大倍率3；原物理端窗上限根据缓存源轨迹的转向率需求收紧，利用转向角不变、转向率除以s及smoothstep反函数求宽度上界，再执行相同全量2ms约束与公共采样。第9段冻结原版回放确认端窗附近转向率1.098倍拒绝；构建/新回放及整任务以进度为准，不宣称理论安全或第三章自适应完成。

2026-11-30端窗单变量回放未通过（转向率改善后轮加速度1.135倍拒绝），已撤回本轮steeringScale/自适应端窗改动；原四节点through/物理窗口与最大倍率3保持。失败报告保留；仅报告内进行第9段共同可行性权重1000诊断，未改正式权重100。

2026-11-30末端曲率准备待验：原同一MINCO粗种子末端合并空间由一个转弯半径改为两个半径，当前0.8m；仍恢复原优化分段数和机械臂节点，硬限/权重100/through规则不改。先第9段冻结边界回放，实际效果见进度。

2026-11-30末端准备更新待验：跨度2R+2v_end²/(软轮加速度×轮半径)，本任务1.4125m；两半径单例仍未满足0.97余量，不采用放松门槛。保留原through、共同可行性权重100、全部机械臂节点与原优化细分；实际以新回放为准。

2026-11-30物理末端准备已构建/安装/六消费者通过，第9段原权重100冻结回放公共通过1.055秒，端点pva误差3e-15，转向1.557rad/s/轮加速度4.618rad/s²；当前正式s8新实际整路线运行中，完整性能/返航结果见进度，不据单例推断全部任务。

2026-11-30大厂房显式操作预算为reachable0.6/arm_search12000ms，仅由该世界启动命令覆盖；默认remani的3秒不变。第10段12秒上限冻结样本公共通过，3秒及fraction1对照失败均保留。test_factory_hall新冻结同样记录12000ms；未将预算当实测耗时或响应达标。

2026-11-30交付配置核对：正式世界/metadata/42点任务/launch四份源码与安装逐字节一致，six消费者最终检查通过。末端物理跨度＋reachable0.6/显式12000ms同版实际43段公共通过，完整响应p50/p95/max=849.50/3060.77/26031.35ms，32/43低于1秒；用户默认1.00/1.80/2.00保持。1347执行帧均运动、capture_stop_requested为0，独立200停止；q6实测速率一致性/GUI操作/第三章自适应未升级状态。

2026-11-30 GUI坐标范围修正待验：旧±11m硬编码导致新厂房目标x12启动拒绝，现从选定metadata的有限有序map_bounds设置X/Y范围；heading与六关节URDF范围保持。当前只补GUI，不重启用户Gazebo/运行层，不提升整方法状态。

2026-11-30 GUI恢复工具支持控制窗口缺失时单独补开，并从会话selected_inputs保留所选世界、metadata和任务快照；已有窗口重载保留已编辑目标和速度，活动执行时不替换现有窗口。收到新GUI状态后才报告恢复成功，其他受管进程保留，当前后端不重启。

2026-11-30GUI修复实际可见：当前s8地图范围[-31,31]×[-21,21]加载到输入框，42点通过构造检查；只补开用户domain200控制窗，原后端未重启。真实截图READY/IDLE/X26/Y-17.8/默认速度正确，GUI运动尚未验收。原启动快照保留，重开GUI身份记录在该会话gui_restore_verification.json和additional_processes。

2026-11-30s9观测任务编译：observation_goal_probe为C++离线任务生成工具，读取实际URDF相机参数，求相机位置/光轴目标，使用0.02rad关节余量、等价转角规范与完整mesh/目标5射线外部和自遮挡校验；不直接发运动、不更改唯一ARM_FIRST stow。coupled_probe显式source_states_file分支仅做同一源几何诊断，正常规划路径保持；新任务/启动快照必须单独通过验证。

2026-11-30 s9含inspection_observations时，launch将独立采图器配置为5Hz、10000帧上限；无观测任务世界保留1Hz/2000。采图器额外记录同帧past JointState全部关节名/位置用于离线完整轮态核对；实际观测几何检查仍需图像及相同世界身份，不由目标IK通过代替。

2026-12-02 DEV-02构建中：共享七次进度导数的实际最小速度由两个端点与唯一内部驻点计算，用de Casteljau求值及单调时长二分；替代中间Bernstein系数必须为正的充分条件。仍同一初值族/一次优化、原32次关节时间检查、全部硬限与through最大倍率3，独立2050组通过。新核心尚未回归或实测，旧风管通过不能当新核心通过。

2026-12-02诊断与任务配置：test_coupled_planning新增base-search-budget-ms显式消费原C++ search.max_search_time并输出预算，默认/正式仍2秒；下部12秒只作诊断。test_patrol_offline按实际forward_only布尔选择原方向许可，不再无条件附加前进标志；当前正式任务仍显式true。resume-route严格核对模型、ELF/归档、参数和原始轮态，只复用一致的合法前缀，不能跨新核心复用或当独立重复。正式s9 world/metadata、观测规格及四份任务通过CMake安装；用户manual_control未修改。

2026-12-02 DEV03：共同进度实际极值核心已完成DEV02上部与风管同版实际巡检；新静态设备精化核心另行验收。MMConfig类布局改变，mm_config及path_searching/traj_opt/remani_adapter/runtime/bringup已串行重建安装，7静态消费者核对通过。完整外部静态WorldScene绑定近障底盘点精化，虚拟上界/越界/未知保留原拒绝，重配置清除旧绑定；改变网格近场接受集合而非等价原膨胀判定，所有数值阈值不改。1097距离查询与16配对状态通过，冻结下部第4段完整验证2.590589秒；整路线及新核心实际待验。规则与限制见docs/static_equipment_refinement.md；manual_control用户值本轮未修改。

2026-12-02 DEV04待构建：机械臂源环境近障点同样使用完整静态设备距离，原0.03半径/可选safe余量及先行地面检查不变；车臂/臂臂自碰撞、软ESDF与公共验证不变。底盘和机械臂精化计数分别记录；MMConfig布局再次变更，6包及7消费者须重新构建核对。DEV03下部实际与两个局部离线属于扩展前二进制，不自动迁移。

2026-12-02 DEV04构建/专项更新：六包已串行build/install、七消费者一致；564冻结状态有限对照通过，包含真实碰撞负例，机械臂精化60次/清空58次。原全场第7段同一起终/预算/速度完整验证0.770434秒通过，当前新核心全场/实际仍待验。原DEV03报告不跨二进制迁移。

2026-12-02离线边界传输：test_coupled_planning只在写ROS参数时将速度/加速度/jerk中非零IEEE次正规分量（abs<sys.float_info.min）变为浮点0，逐项写ros_boundary_float_canonicalization原值/实际值，原start.json及其他正规小量保持。修正当前ROS解析下溢为字符串的问题，不修改C++运行规划器或运动硬限；组合离线结果仍区分前缀复用。

2026-12-02 DEV05任务接续：full-only新增upper_main_aisle_merge[-2,10.2,0控制航向]，修正上部服务侧退出与原南向gap4连接，full57点/返航58段；局部仍5/9/9点，原42穿行与7观测、所有臂目标/限速/预算/硬限保持。world SDF/SHA不变，metadata的巡检顺序/文件SHA同步；旧56点报告保留，当前待配置安装和完整轨迹续验。

2026-12-02 DEV07待安装：simulation_collision新增head_contact_mesh文件/原始STL SHA/凸包SHA，C++prepare_sim仅head_link采用保守凸网格，严格校验来源和资产哈希、包内路径及与原网格相同AABB。其余接触盒/轮胎、惯性与控制限制保持。配置参与模型指纹，旧候选不跨新身份复用；验证与实际均待随后验收。

2026-12-02 DEV07安装核对通过：prepare_sim输出除head碰撞几何外逐项不变，源/安装资产和配置一致，坏源SHA/资产SHA/包外路径拒绝，7消费者通过。离线probe/resume指纹现在与launch同样纳入显式采样/比例/软余量/预算（ms除1000）覆盖；正常运行需新模型身份/重新规划，旧物理模型的轨迹与运动结果不提升为新模型通过。

2026-12-02会话记录：start_gazebo默认检查7消费者（含observation_goal_probe），inputs中归档已验head接触STL与SOURCE.json，session.contact_mesh_assets记录路径/SHA；坏哈希或provenance阻止启动。归档不参与运动控制，当前实际输入仍以该session冻结内容和进程命令为准。

2026-12-02T15:50:04+08:00 · DEV09待构建：simulation_collision.steering_stop_reserve_rad=1e-6，仅生成Gazebo模型时将四转向止挡从原URDF上下界各内收该量；必须仍覆盖±pi/2，否则拒绝加载。原URDF/公共satisfiesBounds与实测值不改，不增加边界容差；配置进入model_signature。公共拒绝原因增加关节及17位原值，接受条件不变。

2026-12-02T15:52:27+08:00 · DEV09构建/安装与专项通过，实际未验；原公共边界包括4e-14rad观测越限仍拒绝。当前物理止挡±1.570799，其他模型元素与DEV07相同，7消费者通过。

2026-12-02T16:43:54+08:00 · audit_patrol_arm_geometry默认1.0秒固定ROS-time bin首个有效移动帧，同一底盘根姿态/轮态配对实际臂与冻结display_arm，拒绝过期或未来关联（150ms）。此为离线诊断采样策略，不是实时控制参数或连续安全许可；固定臂其他路径不在其结论内。

2026-12-02T16:53:00+08:00 · DEV09本版完整C验收：ff15…c472模型/s9 cfed…7676，57点＋返航58段实际完成、7项移动观测通过，等待0/返回3.961mm；物理head凸包/转向止挡内收已在同任务使用，原URDF硬界保持。辅助scene_state_probe仅新增显式根复放，所有执行共享库和其他可执行程序与冻结实际相同。该结果不提升第三章A/预测自适应、GUI或泛化状态。

2026-12-03T09:20:30+08:00 · A01源码待构建：新增arm_first.yaml（保持0.2s/臂搜索3s/关节边检查0.01rad/底盘预算3000ms/转弯半径0.4m/均匀最大时间倍率8），唯一stow及0.03容差仍从robot.yaml导出；launch与离线模型指纹统一增加该配置文件。record_response为显式诊断开关，默认false；start_gazebo --record-response只记录期望/实际限幅后目标和带时标反馈，不发布额外运动。旧ff15指纹不跨新配置复用。

2026-12-03 A01修复待构建：record_response新增truth_pose_xyzw(位置XYZ＋四元数XYZW)及truth_twist(线XYZ/角XYZ)，直接保留ground_truth/odom字段，与运行层差分measured_velocity分开。辨识模型在20ms控制样本使用实际applied_arm/steer/wheel_velocity，保留0～3样本时延假设，不把限幅器参数当未知被控对象。校准残差界在留出任务前冻结；来源为经验范围，不能直接授予鲁棒安全许可。test_coupled_execution按冻结出生yaw核对方向，默认pi行为保留；可显式--arm-target display，以冻结展示臂目标为COUPLED新任务，不增加ARM_FIRST缩回目标。

2026-12-03辨识/实际更新：A固定两阶段及三种起臂方向已在s9实际执行；A校准任务显式1.4rad/s，用户全局2rad/s不改。原2rad/s改变起臂触发0.080409rad>0.08的失败保留。新14通道标定/留出通过属于冻结经验噪声界（1.2倍校准残差＋数值底限），含14通道输入跨度和回归方差，不作全场扰动界或持续激励证明。record_response原始真值已构建并实际采集；同组7实际任务/数据划分见进度与identification_3_excitation。

2026-12-03底层响应事实核对：原URDF中六臂关节pos_kp/ki/kd依次为1500/30/10、2000/50/15、1200/40/6、600/20/0.5、400/20/0.3、100/10/0.04；pos_max/min_integral_error为±2。实际105212日志明确Found position PIDs，未改这些参数。预测执行模型需核对插件实际积分/饱和语义及记忆状态，不能由一阶留出通过推出该物理模型已完整辨识。

2026-12-03响应数据规则：控制采样和关节反馈采样均须20ms±2ms，反馈龄≤40ms且严格递增，owner跨越/时间跳变重置可用输入窗口；fixed_base只取实际RETRACTING/STOW_HOLD且下一观测也在同域。原始末条无换行截断被拒绝并在报告计数，中间损坏报错，不修改日志。诊断GDB默认关闭，正常收尾传递SIGINT，ASAN为临时构建须恢复。

2026-12-03T16:34:38+08:00 · A05依赖修复待构建：固定A原崩溃已由Valgrind定位到OMPL对象析构非法读取。原path_searching导出系统1.5绝对头/库，arm_first使用ROS1.7头，链接命令同时列出两版库，链接器丢弃未使用的1.7，最终ELF实际加载1.5而头为1.7。两处CMake现要求OMPL≥1.7 CONFIG并统一PUBLIC ompl::ompl imported target，移除全局绝对头/库导出；重建五包显式-Dompl_DIR=/opt/ros/humble/share/ompl/cmake，原Release/三空诊断标志保持。启动7消费者检查同时核对OMPL链接输入和NEEDED；仅查NEEDED不足，第二版链接输入负例已通过。此为依赖/ABI修复，搜索随机流可能随版本改变，旧C/A实测不迁移新ELF，正式结果见进度。

2026-12-03T16:43:55+08:00 · A05统一OMPL五包构建/7消费者通过：实际编译头路径只有/opt/ros/humble/include/ompl-1.7，runtime/probe动态依赖libompl.so.18，唯一实际链接库为ROS1.7.0。CMake中历史OMPL_LIBRARIES缓存变量不作为有效链接依据，当前采用imported target的真实flags/link/ELF证据。冻结回放与实际执行仍待验。

2026-12-03失配见证报告待构建：独立response_identification携带原始JSONL一基行号、零基有效样本对索引、owner、前后ROS/JointState/steady_ns及最新在前的输入历史行号，记录首/最坏冻结预测越界和首次反馈参数集合冲突。原校准、epsilon冻结、时延假设、20ms筛选和保持判据不改；不进入机器人实时链，实测/回放范围见当前进度。

2026-12-03T17:16:53+08:00 · 失配见证已构建/离线验收：仅独立辨识工具更新，机器人8个执行/显示/几何ELF与实际165020完全相同。原两组模型数值逐项不变；wheel_1第二组冲突位于A25/ROS167.88→167.90、日志4724→4725行，命令历史0而实测轮速.02407449→.16900662rad/s，冻结预测上界.11557755。模型与界未改，整机保持/在线切换许可未授予；正式证据见当前进度和mismatch_witness_validation.json。

2026-12-03 PRED04待构建：record_response schema2新增measured_wheel_position，与measured_wheel_velocity来自同一JointState快照；其他字段和控制完全不变，用于离线积分/瞬时反馈核对。旧schema1缺少位置证据，不自动回填。

2026-12-03T17:26:47+08:00 · PRED04已构建/实际：schema2轮位置记录与7消费者通过，172026实际12A/13C+STOP通过并停止。只增加日志字段，无控制/模型配置修改；新原始记录支持同JointState时标轮位移差分。瞬时轮速与20ms平均转速分别统计，不能无滑移逆解当底盘真值。原集合模型两组13/14，增广点模型未获保持许可；报告reports/response_audit_20261203_01。

2026-12-03 TERM01待构建：新增独立terminal_sets_check与header内核，消费已冻结响应模型作必要臂投影条件审计，不更改运行配置或控制。通用盒构造所需M/d必须另有完整状态/几何外包依据，默认不存在整机切换许可；非空接续交集也须核对等待不变性。

2026-12-03T17:46:31+08:00 · TERM01内核已构建/离线通过：真实响应必要条件审计不通过，arm2/3/6含alpha=0正扰动的允许漂移反例；未确认整机集合或授予在线切换许可。独立新工具不改变8个运行ELF，旧实际证据范围保持。

2026-12-03 RESP05：独立memory_identification使用dy=alpha*(u延迟-y)+gamma*(y-y前态)+bias+w，先验alpha[-2,3]、gamma[-2,2]、位置bias±.1/轮速bias±1，0～3采样延迟。经验epsilon规则不变，参数条带外盒不证明精确可行；校准与新会话验证分离、哈希/冻结时间门控。无控制器或运行配置修改，不授予整机保持/在线切换许可。插件安装0.4.10位置PID实际computeCommand误差→SetForce，仍需额外处理积分记忆/饱和和全状态余项。

2026-12-03 RESP07：独立记忆辨识工具增加schema2输入差分项kappa*(u[k-d]-u[k-d-1])，参数顺序alpha/gamma/bias/kappa、kappa先验[-3,3]；0～2步延迟使用原四拍命令历史。schema1三参数与0～3延迟仍可回放。实验scope保持fixed_base且检查stow局部域；epsilon仍仅按校准数据冻结。运行控制器/驱动/唯一stow和全局硬限未更改；新模型须独立验收，不能继承旧模型许可。

2026-12-03 HOLD02源码：stationaryBaseFeedback在保留base_link坐标下使用原纵向2.5/s、偏航1.2/s增益，R和H指向任务冻结start基座位姿，不设终态纠偏死区；经同一四轮逆解及原驱动限幅，不发横移。原.025m/.03rad漂移门控和速度/碰撞/STOP保持。ArmFirstExecutor增加ValidationLimits成员，必须重建所有静态消费者；当前待构建/实际，旧模型仅适用原零底盘参考控制。横向不能直接稳定，有限等待域仍须完整扰动/几何证明。

2026-12-03 HOLD02已构建/实际：runtime/bringup全部消费者重建，7静态/OMPL检查通过，183232实际正负.006m/.006rad位姿阶跃与STOP/C恢复通过；反馈误差下降证据见当前进度和base_hold_feedback_20261203_03。仿真实体名rangermini与model_id不同；GetEntityState响应未带name，验证SetEntityState需显式实体/世界帧。phase_hold辨识域新增名义底盘参考固定但允许非零纠偏，需核对retract候选基座恒定；原fixed_base仍要求零执行参考。新闭环不能继承旧校准。

2026-12-04 TUBE02：MemoryResponseSet新增位置/增量/完整输入历史区间传播及有限rollout；--hold-tube当前候选初始位置±.001rad/增量±.0001rad，恒定参考且历史为参考，10步×.02s检查位置/增量±.03rad。这些是独立候选审计参数，不是运行许可或新的机器人限值。phase_hold声明数据域仍stow位置/命令±.12rad、增量≤.03rad；基座XY≤.025m、yaw≤.03rad、roll/pitch≤.12rad及高度≤.03m，验证已消费，未来预测仍须证实域保持。

2026-12-05T19:16:10+08:00 · ROS通信执行环境：scripts/in_env保持独立环境与ROS_LOCALHOST_ONLY=1，支持外部显式RMW_IMPLEMENTATION（默认rmw_fastrtps_cpp）。当前宿主FastDDS最小双进程消息试验异常，CycloneDDS 1.3.6大消息/跨域专项通过，试验需显式RMW_IMPLEMENTATION=rmw_cyclonedds_cpp。start_gazebo记录RMW与package.xml SHA，响应校准/留出检查同一RMW及8运行ELF；后端改变后的响应数据独立冻结，不迁移旧参数。未改机器人配置或控制律。

2026-12-05T19:29:31+08:00 · CycloneDDS配置：显式选择rmw_cyclonedds_cpp时，scripts/in_env固定加载scripts/config/cyclonedds_local.xml，保留ROS_LOCALHOST_ONLY=1，仅127.0.0.1定向发现，MaxMessageSize=1400B/FragmentSize=1200B。ROS_LOCALHOST_ONLY由RMW添加lo，XML不重复指定接口。默认仍FastDDS。启动复制XML并记录路径/SHA，响应校准/留出比对冻结SHA；已知205域Cyclone参与者创建失败，85域最小通信通过。完整机器人验收另看进度。

2026-12-05T19:39:33+08:00 · 执行时基修正待构建：CoupledRuntime tick与SimControl tick改用各自ROS clock的20ms/配置50Hz timer。源原因是仿真变速下墙钟timer使响应记录形成10/20ms ROS间隔，旧529候选窗只4窗有效。计算预算与耗时仍单调墙钟；原ROS时间看门狗/跳变门控及限幅不变。新旧执行ELF的数据需分别冻结，不修改20ms±2ms时间筛选。

2026-12-05T19:51:46+08:00 · 自动驱动时序修正待构建：apply()将自动限幅/发布与请求接收放在同一调用，背景ROS timer保留手动、反馈队列、故障看门狗。首自动dt=.02，之后由上次自动发布ROS时间计算并保持原[0,.05]上界，同刻不重复时间额度；自动响应日志改在实际发布处记录、同刻去重。原速度/加速度、STOP与.08rad保护不变。旧延迟版本标定不能直接迁移。

2026-12-05T20:00:35+08:00 · 同步自动发布已构建/接口专项通过：同刻调用无额外限幅额度，背景首次命令前和过期/故障零轮条件保留；8项接口报告见进度。实际Gazebo/新校准仍待验，不能据合成消息专项签发整机证书。

2026-12-05T20:04:21+08:00 · H接续门控待构建：CoupledExecutor提供PreparationState，AwaitingStop只表示最新实测速度未满足既有阈值。ARM_FIRST在该状态继续原保持反馈并重置连续确认，原hold_begin不变、总保持5秒不延长；其他拒绝仍取消。类布局变化需完整重链消费者。

2026-12-05T23:32:00+08:00 · ROS时基/同步发布/类型化保持交接同版已构建：7静态消费者、11接口专项、6实际STOP/正负保持反馈以及新12校准/4留出C/A共32任务通过。H原5秒/.03停稳与臂.08跟踪不变；响应361/90样本外盒14/14、点11/14，有限恒定输入候选仍未确认，不授予整机许可。详细原始证据与当前动作见进度。

2026-12-05T23:34:25+08:00 · 显式仿真外力诊断待安装：start_gazebo --disturbance-services映射launch disturbance_services:=true，默认false，仅增加系统已有libgazebo_ros_force_system.so的加载，保存库/包清单SHA。test_arm_first --hold-torque-nm（±2Nm内）/--hold-torque-joint（1..6）在H施加.08秒本地关节轴对应的link扭矩，ROS start明确在当前clock之后.02秒，结束后单列恢复窗；不替换关节PID输入。外力实验不直接并入冻结辨识，实际时窗和作用必须验收。官方接口来源https://github.com/ros-simulation/gazebo_ros_pkgs/wiki/ROS-2-Migration:-Body-Wrench-and-Joint-Effort。

2026-12-05T23:48:31+08:00 · 2ms恒定保持模型源码待构建：memory_identification新增--calibrate-hold/--validate-hold，manifest限定constant_stow_2ms，实际H且外力结束+.001秒之后，原始JointState相邻2ms±1us/至少30对；六臂模型三参数及0..3延迟（恒定输入下相同），先验a[-2,3]/g[-2,2]/b±.1，epsilon=1.2*校准最大残差+1e-5。test_hold_response.py核对恒定已发布stow、模型/运行ELF/RMW/plugin/profile/协议、全新会话且晚于冻结，并生成manifest。这里只新增离线辨识采样尺度，50Hz运行/驱动与保护不变；--hold-tube从模型读取sampling_s，旧模型缺省20ms，位置增量不当作瞬时速度。

2026-12-06T00:19:02+08:00 · 验收原频速度守卫：sampled_arm_velocity.py从会话冻结URDF读取各臂速度帽（当前3.14），C/A motion期收到的原频JointState超限或无效使试验失败并在finally请求本次STOP，统计峰值/首条反例；采样通过不宣称连续上界。C验收--arm-speed显式映射PlanCoupled.speed_limits第三项，0仍为配置默认；03校准准备任务显式1.4rad/s。生产/GUI全局1/1.8/2与C++控制ELF未改，生产2rad/s物理超调尚未解决。

2026-12-06T00:29:23+08:00 · PRED-20261206-03源码待构建：manual_control.rate_hz由50改500，新增automatic_arm_filter_time_s=.010；Gazebo clock publish_rate由100改500。主CoupledRuntime仍50Hz。自动输入先按1-exp(-dt/.010)因果平滑，再经原臂2/转向1.8/轮加速度5限制；apply与timer共用上次真实自动更新时间，同刻无额外额度，首dt=.002。自动所有权期核对冻结URDF臂速度3.14，超限置现有owner_fault/零轮，不宣称避免首次越限。全部速度帽/超时/物理模型不改；manual配置入模型身份，新驱动必须重新校准。

2026-12-06T01:26:05+08:00 · PRED-20261206-05待构建：初始切向向量norm在原非奇异阈值附近4个相对machine-epsilon内归一为原阈值，仅用于Kino搜索标量/方向归类；多项式head原速度和全部实测速率/碰撞硬阈值不改。修复.02构造向量norm=.020000000000000004触发首步越过近距目标的问题；无新YAML/模式/回退。04的e43f模型属于改前冻结ELF，新二进制不自动继承该模型身份。当前驱动500Hz/10ms与50Hz主运行已实际6＋36任务通过，旧待构建条目按各自日期解释。

2026-12-06T01:30:31+08:00 · 当前已构建数值修正：五包88秒、7消费者/23文件移植patch通过；原慢A名义同输入3/3完整公共验证，内部响应.183520～.191543秒、路径.200089201m、名义通行2.600541秒。旧02回放1.297～1.512秒及原实际2.600662秒计算/24.192245秒通行保留。新版本真实回归尚在进行；不能将该固定案例扩展为全场响应保证。

2026-12-06T01:35:35+08:00 · PRED-20261206-05实际范围更新：012934六项检查6/6（5运动完成/1预期STOP），内部计算.164～.490秒、原频URDF速度/跟踪门控及正负反馈通过；500Hz/10ms/全部加载YAML与04相同，新8ELF独立冻结。服务已停，报告startup_boundary_20261206_01/acceptance.json。e43f仍属04旧ELF，不提升为当前在线预测许可；当前无待构建源码，整机/整方法未完成。

2026-12-06T02:52:00+08:00 · 联合响应独立工具待构建：joint_response_identification读取归一化18维[q-stow,v,reported effort]，2ms恒定H/原URDF尺度、参数条带先验[-32,32]/偏置[-1,1]及物理噪声底限1e-5在新采集前冻结；不代表精确PID积分/整机Markov状态或安全许可。机器人配置与8运行程序不应改变，完成状态查进度。

2026-12-06T09:46:18+08:00 · 联合响应已构建专项：原scalar内核数值除wall_s逐项相同，8运行ELF不变；250真参数包含/3000管采样与4负例、旧500＋500/5000通过。新协议额外冻结Gazebo load/System、control_toolbox、force-system四库与3包清单，并在首C后从自有Gazebo实际maps核对；当前只是新18维经验校准/留出流程，尚无整机或在线切换许可。

2026-12-06T10:06:37+08:00 · 联合模型正式同版验收：2394校准/871新留出、点/外盒18/18，36实际任务全部完成且内部计算<1秒（p50/max .307755/.665153秒）。cf3d模型与8ELF/全部YAML/四个实际加载物理库冻结；原全局1/1.8/2与单任务辨识1.4帽保持。参数族六个位置中性方向均有严格可行见证，自动切换/整机许可未确认；无待构建源码或活动服务。

2026-12-06T22:23:06+08:00 · PRED-20261206-08待构建：start_gazebo --record-physics-response显式加载libphysics_response_observer.so，launch record_physics_response默认false，仅给gzserver设置RISK_MM_PHYSICS_RESPONSE为本次新gzip路径。SystemPlugin只读beforePhysicsUpdate/worldUpdateEnd，不发ROS/运动命令；新增库/路径/SHA进入会话证据，不改URDF/PID/速度或模型指纹。运行代码身份仍须核对，默认启动不加载。
