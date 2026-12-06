# 项目知识库

用途：让新 agent 从仓库直接恢复目标、模型、配置和工作状态。这里记录稳定事实及事实来源；进行中的方案和效果只在 [当前进度](../current_work_progress.md) 维护。

本知识库归属独立 `agent/` 目录；每次任务/运行前的必读流程见 [目录入口](../README.md)。

## 阅读入口

| 文档 | 内容与维护责任 |
| --- | --- |
| [agent.md](../agent.md) | 用户最终目标、优先级、完成标准；目标发生变化时更新 |
| [AGENTS.md](../../AGENTS.md) | 每个 agent 必须遵守的开发及记录约定 |
| [模型知识](robot_model.md) | 当前 URDF、坐标、关节、相机、姿态与世界资源 |
| [配置知识](configuration.md) | 配置责任、源码快照、加载顺序、限速层级与硬编码限制 |
| [结构设计](../../docs/architecture.md) | 模块边界、Task/Plan/Trajectory 契约及数据流 |
| [几何误差标定账本](../../docs/geometry_margin_calibration.md) | S0-B原球表面差异保留；新增18个collision实体包络及C++环境下界，16种全关节状态、40对独立距离及63项专项通过，原padding表面保护已补。已加入声明状态集合的位移收紧并通过专项；实测辨识/保持/自碰撞预测待补，原点集和硬阈值未改 |
| [烟草动力车间与完整巡检](../../docs/tobacco_factory_patrol.md) | 用户布局图相对重建、六过道有序巡检、三维管线/横突/悬梁和地图尺度修正；整路线实际状态见进度 |
| [工业车间与场景泛化](../../docs/industrial_workshop_generalization.md) | 原s6四区工业几何升级、完整碰撞同步、冻结开发/留出套件与统一规划测试；实际结果及剩余范围见进度 |
| [复杂世界、快速运动与移动采图](../../docs/complex_world_fast_capture.md) | 新开发世界、同步限速、独立C++采图、复现命令及逐项实测；完整高速第二段失败仍保留，不当作整任务完成 |
| [碰撞配置](../../docs/robot_collision_configuration.md) | 三种碰撞表示、忽略对、接触参数和验证边界 |
| [共同进度时标](../../docs/shared_progress_timing.md) | 七次共同进度的实际极值/单调时长推导与独立2050组检查；曲线机器人仍须公共验证，当前实际范围见进度 |
| [算法来源](../../docs/provenance.md) | 锁定 REMANI、原版与物理适配的差别、patch 与许可 |
| [第三章研究设计](../../docs/chapter3_research_design.md) | 第三章拟用同一边界的两模式配对结果估计联合失效，并在任务失约约束下优化切换时机。含原始文献、算例、采样和消融设计，第四章负责连续运动。当前为研究设计 |
| [第三、四章Word正文](../../docs/references/第三章与第四章_学位论文正文稿.docx) · [Markdown](../../docs/references/第三章与第四章_学位论文正文稿.md) · [PDF](../../docs/references/第三章与第四章_学位论文正文稿.pdf) | 最新两章方法正文，第三章7节、第四章6节。必要分析融入方法，无独立性质证明或求解章节。已按初稿格式合入[整篇Word](../../docs/references/基于环境风险的移动机械臂自适应协同避障研究_初稿.docx)，整篇117页、118项目录及99条文献；[合入前初稿](../../reports/thesis_merge_20261127_01/原初稿_合入前备份.docx)备份保留。其他章节原文未改，实验结果待后续验证 |
| [第三至五章程序与仿真实验执行手册](../../docs/references/第三至五章_程序与仿真实验执行手册.md) | 依据最新正文和审查，按S0—S6组织基线/几何、固定A、集合辨识、转换预测、切换控制、规划消融及留出整任务；含源码落点、验收条件、六类场景、真实命令范围和原始数据要求。已开始S0，实际通过/未通过和剩余条件见当前进度；工具与命令不能替代新控制方法完成 |
| [第三、四章研究闭合与仿真补齐](../../docs/references/第三四章_研究闭合与仿真补齐审查.md) | 最新源码与原始报告审查，六项理论条件、八项补齐任务、六类机制场景和实际开工顺序；指出夹具ODE与生产DART差异，未开展运行修改 |
| [第三章完整理论文稿](../../docs/chapter3_draft.md) | 按学位论文行文整为7节，含风险裕度、集合辨识/滤波、安全转换预测与控制，必要条件随方法阐述。39式、16条来源；与references中的两章合并稿第三章同步 |
| [第三章近期文献与方法依据](../../docs/chapter3_literature_basis.md) | 成熟算法选择、2024—2026相关研究与预印本版本、可借鉴内容和车臂转换证书的拟融合关系；不将文献效果作为本平台结果 |
| [第三章最新理论主线](../../docs/chapter3_predictive_switching_design.md) | 按用户明确的环境表征、安全转换预测和切换控制三部分，设计混合预测反馈与证明链。理论主线已有完整Markdown推导稿，平台条件待标定与验证 |
| [当前进度与方案](../current_work_progress.md) | 唯一动态进度账本；顶部快照、当前方案、每次改动及实际效果 |
| [协作规则](../collaboration.md) | 分工、文件归属、共享资源、集成和交接格式 |

## 从代码定位责任

| 任务 | 主要位置 |
| --- | --- |
| 整机模型与网格 | `src/description/rangermini_description`、`xarm_description` |
| URDF 导出和规划几何 | `src/description/mm_model`、`mm_config` |
| 地图与 ESDF | `src/perception/plan_env` |
| Hybrid A*、机械臂采样与原多项式优化 | `src/planning/path_searching`、`traj_utils`、`traj_opt` |
| C++ 抽象接口和原后端适配 | `src/planning/remani_adapter` |
| 完整世界、公共验证、时间映射、执行和巡检 | `src/runtime/risk_mm_runtime` |
| C++ GUI、仿真驱动、launch 和参数 | `src/mm_bringup` |
| ROS 消息与服务 | `src/common/risk_mm_interfaces` |
| 唯一缩回配置与已有研究内核 | `src/rangermini_moveit_config`、`src/risk_mm`；新正式A在`risk_mm_runtime/src/arm_first.cpp`，实测范围见进度 |
| 验收入口、原始报告 | `scripts/validation`、`reports` |

实际 COUPLED 数据流：GUI/服务 → 运行层冻结 Task/模型/地图/限速 → REMANI 候选 → 明确配置的时间处理与公共验证 → 执行器 → 同一 Gazebo 驱动适配器 → 实测反馈。规划器不直接控制机器人，GUI 不代替验证器判断可执行性。

## 运行接口速查

| 接口 | 作用与边界 |
| --- | --- |
| `/coupled/plan`，PlanCoupled | 九维目标＋任务/模型/地图身份＋三项速度；接受请求后仍需生成和验证候选 |
| `/arm_first/plan`与`/arm_first/execute` | 显式固定A两阶段任务，与C共享驱动/所有权，唯一stow；当前从实测停稳状态接入 |
| `/arm_first/status`，CoupledStatus | A阶段/身份/候选/验证/实际开始与完成；通用`/coupled/status`也发布当前选定模式 |
| `/coupled/execute`，ExecutePlan | 执行同编号的有效已验证单目标，重新检查环境、实测起态和执行所有权 |
| `/coupled/start_patrol`，StartPatrol | 从实测起态启动配置的巡检任务，后续自动规划/验证/执行；实际验收范围见进度 |
| `/simulation/stop`，Trigger | 保持运动、作废待执行代号；不等同退出进程 |
| `/coupled/status`，CoupledStatus | 版本、阶段、候选/验证/实测开始/完成、位姿和原因 |
| `/coupled/patrol_status`，String JSON | 巡检编号、阶段、planned/visited、耗时、停车次数及返航完成字段 |
| `/simulation/gui_status`，String JSON | 原生 GUI 验收的按钮/输入状态；测试不能借此绕过 GUI 发布运动指令 |

字段定义查 [risk_mm_interfaces](../../src/common/risk_mm_interfaces)，具体 JSON 发布查 GUI/运行层源码。服务 accepted、轨迹 READY、实际开始和最终完成是不同事件；通用状态中已有段通过也不表示下一段通过，逐段以 mission 报告为准。

## 事实与证据的优先顺序

1. 用户最新指令和已确认的物理约定决定目标与约束。
2. 对“当前源码是什么”查 `src`；对“实际跑了什么”查该次会话的启动参数、输入快照、二进制版本和实测报告。两者不一致时先记录差异。
3. 知识库中的值是带日期的源码摘要，不是第二份配置；修改应落到对应唯一源文件并同步摘要。
4. `build`/`install`/`log` 是生成目录，不在其中修逻辑。`reports` 是证据，不从某个 passed 文件推断整个版本通过。
5. 文档过期时保留历史事实，在当前快照说明适用版本；失败报告不可改为 passed 或删除来制造成功率。

## 使用与维护

只读/文档任务不启动 ROS 或 Gazebo。需要实施时通过 `scripts/in_env` 构建和运行，具体复现/启动/停止命令见 [README](../../README.md) 和验收脚本；遵守用户最新服务状态要求。

修改坐标、模型或安装关系更新模型知识；修改参数、覆盖关系或代码常量更新配置知识；修改接口/责任更新结构设计；修改上游衍生代码更新来源与 patch。所有逻辑修改同时记录到当前进度，包含未测试或失败的效果。

RViz显示接口：Gazebo的独立C++ `inspection_visualization` 将实际规划ESDF、世界、已验证Path和实测里程计展示为 `/inspection/global_costmap`、`local_costmap`、`validated_route`、`active_path`、`measured_path` 及marker话题。它是只读显示层；地图归一化与话题含义见[配置知识](configuration.md#rviz巡检显示层)。

静态链接构建事实（DEV-32）：REMANI/运行库默认.a，修改库必须串行重建并安装包括mm_bringup在内的消费者；仅重建coupled_probe不更新simulation_runtime。start_gazebo --check-build只检查、不启动/停止服务；正常启动也检查CMake实际.a依赖与ELF Build ID/时间关系，将库SHA记入code_identity。缺少build证据或库更新但前端未重链拒绝启动。配置一致和源/ELF各自快照不能替代链接一致。

- [完整静态场景近场距离精化](../../docs/static_equipment_refinement.md)：已知几何条件、网格接受集合变化、未知拒绝及独立检查范围。

- [论文方法与程序仿真对应及后续实施方案](../../docs/references/论文方法与程序仿真对应及后续实施方案.md)：两章逐节实现核对、理论与代码几何表示差异、控制器计算条件、实验职责及上下文恢复。

- [实测同基座臂姿几何对照](../../scripts/validation/audit_patrol_arm_geometry.py)：从完成任务中按固定ROS-time bin取移动帧，保留实测根姿态/轮态及完整库身份；不测试固定臂其他路径，不作连续安全或实测速率保证。

- C++响应辨识与条件预测计算：`risk_mm_runtime/response_model.hpp`及`response_identification`，验证入口`test_response_identification.py`。区分经验留出覆盖、顺序参数集合一致性、保持判据与完整第三章控制器；失配报告包含可回查原始JSONL的首/最坏预测越界及首次集合冲突，实际范围见当前进度。

- 整机终端集合计算内核：`risk_mm_runtime/terminal_sets.hpp`及`terminal_sets_check`；按完整误差外包的条件构造耦合不变盒。接续交集须另验等待不变性或有界等待，见第三章设计第九节；平台整机证书状态仍见当前进度。

- 带运动记忆的响应模型：`memory_response.hpp`与独立`memory_identification`；`test_memory_response.py`分离校准冻结/新会话验证，局部R/H协议检查声明域；`audit_memory_parameter_feasibility.py`仅作离线相关条带LP与可行点直接核对。外盒覆盖、固定点误差、精确可行性和保持许可分开报告，所有运行控制仍须另接入。

- 恒定H的细时间响应：同一C++辨识工具的`--calibrate-hold/--validate-hold`由`test_hold_response.py`组装实际阶段/原始JointState manifest，`audit_hold_restoration.py`核对独立link扭矩、恒定stow和无外力恢复。2ms模型与原20ms模型分别冻结；当前主执行器50Hz提交目标、驱动500Hz推进已知10ms滤波/速率状态；位置增量、瞬时速度及整机保持许可各有证据要求。

- 固定参数齐次稳定性：`audit_memory_stability.py`复用相关条带，以向外舍入核对a、1−g、2−a+2g的非负对偶下界；四项独立特征值正负例用于核对实现。其结论不提供扰动保持半径，不能替代整机/阶段守卫，推导见第三章设计9.11。

- 固定任务基座反馈：`base_hold.hpp`由R/H执行共用，验收入口`audit_base_hold_feedback.py`；有限等待模型管在`memory_response.hpp`，`memory_identification --hold-tube`检查臂候选，`audit_finite_memory_wait.py`精确核对指定恒定输入反例。新增`test_memory_response_pool.py`保持冻结模型/ELF，检查运行版本、可逆owner命名与原始行映射，合并经验审计不覆盖原单会话失败。

- ROS通信专项：`test_ros_transport.py`使用独立进程检查预先发布的大消息完整传输与相邻domain隔离，无机器人运动接口。`scripts/in_env`允许显式选择系统已安装的RMW；试验启动身份及响应校准/留出须保持相同RMW和运行ELF，实际结果见当前进度。

- 六关节联合观察状态：`affine_state_response.hpp`与`joint_response_identification`复用原`MemoryResponseSet::contract`条带内核；验证入口`test_joint_response.py`在原H阶段/输入/速度审计后冻结18维位置误差、报告速度与effort。GetForce与真实PID积分分别处理，域、经验界、参数外盒与整机许可分开。理论见第三章设计9.12，实际状态查进度。
