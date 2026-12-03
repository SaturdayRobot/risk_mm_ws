# 第三章 环境风险驱动的车臂协调自适应与预测安全切换控制

移动机械臂在狭窄通道、低矮横梁及连续转弯环境中运动时，障碍约束随车体位置和机械臂姿态共同变化。某一缩回构型能够通过通道，并不意味着机器人能够在入口附近完成收臂；当前构型具有足够净空，也不意味着在剩余空间内能够完成制动和方式转换。环境风险因而表现为环境约束与车臂运动能力之间的相互作用，其评价对象应当覆盖转换过程及转换后的可持续运动条件。

围绕这一问题，本章建立环境约束表征、转换安全性预测、协调模式预测切换控制和实测反馈更新相结合的方法。以整机部件间隙及其不确定性下界描述环境约束，通过阶段约束下的鲁棒预测判断转换是否能够安全完成，并在模式选择和连续反馈控制中共同优化转换行为。执行数据用于更新响应参数集合，进而修正后续预测及协调决策。该方法将环境风险落实为控制约束，使自适应具有明确的更新对象和控制作用路径。

![图3-1 环境约束与实测反馈共同驱动的协调预测控制](references/第三四章配图/图3-1_协调预测控制.png)

## 3.1 车臂协调避障问题描述

车臂协调方式决定了底盘与机械臂在不同阶段能够同时使用的运动自由度。方式转换则改变这些自由度的使用规则，并引入停稳、收臂及重新起步等接续条件。第三章研究上述规则在执行不确定性下的适用性与转换控制；第四章研究给定规则下的解耦与全维运动规划。两者分别从转换闭环和名义运动生成出发，共同支撑整机避障。

切换式MPC能够在同一优化问题中描述离散运动方式与连续控制作用[8]。针对移动机械臂，Wang等通过沿预测时域安排任务优先级实现连续任务转换[13]；Sewlia等将窄通道引起的几何模式变化与连续反馈控制相结合[15]。本章在这些研究所体现的混合控制思想上，进一步考察执行响应不确定性对制动、收臂和后续通行的共同影响，以鲁棒转换条件连接环境分析与控制器设计。

### 3.1.1 预测状态与执行响应模型

沿用第二章的广义构型与独立速度，定义

$$
q=\begin{bmatrix}x_b&y_b&\psi&q_a^\top\end{bmatrix}^{\!\top}\in\mathbb R^9,\qquad
u=\begin{bmatrix}v&\omega&\nu_a^\top\end{bmatrix}^{\!\top}\in\mathbb R^8,
\qquad \dot q=S(q)u.
\tag{3-1}
$$

其中，$q_a$、$\nu_a$分别为六关节角与关节速度，$v$、$\omega$为底盘纵向速度与角速度。设$\psi_c=\psi+\gamma_c$为纵向控制坐标的航向，$\gamma_c$为已知固定坐标偏角。底盘在无横向运动的协调转向子集内运行。为描述实际起步、制动及轮组对齐过程，以四轮转向角$\delta$、驱动轮角速度$\Omega$和执行器内部状态$\xi$补充运动状态，构成$x=(q,u,\delta,\Omega,\xi)$。这些分量受第二章的非完整运动学及轮组一致性关系约束。

设采样周期为$T_s$，控制变量$r$为底盘与机械臂实际采用的运动指令。执行过程写为

$$
x_{k+1}=F_{\sigma_k}(x_k,r_k;\theta^\star)+w_k,\qquad
\theta^\star\in\Theta_0,\quad w_k\in\mathcal W.
\tag{3-2}
$$

$\sigma_k$表示执行阶段，$\theta^\star$为当前运行区间内固定的未知响应参数，$\mathcal W$为有效工况内的残差集合。执行延迟通过指令历史或相应内部状态进入$\xi$，使预测方程与实际指令生效时刻一致。模型残差按照实际运动关系定界，位姿、速度与轮态之间的物理一致性由模型及允许状态集合共同保持。

对于具有一阶速度响应的通道，可采用

$$
\begin{aligned}
p_{x,k+1}&=p_{x,k}+T_s v_k\cos\psi_{c,k}+w_k^x,\\
p_{y,k+1}&=p_{y,k}+T_s v_k\sin\psi_{c,k}+w_k^y,\\
\psi_{k+1}&=\psi_k+T_s\omega_k+w_k^\psi,\\
q_{a,k+1}&=q_{a,k}+T_s\nu_{a,k}+w_k^q,\\
u_{k+1}&=D(\alpha)u_k+[I-D(\alpha)]r_k+w_k^u .
\end{aligned}
\tag{3-3}
$$

其中$D(\alpha)$为响应系数对角阵。位姿采用采样初速度积分，采样保持期间的速度变化及高阶积分项计入相应残差。转向与驱动状态依据轮组响应及运动学关系补充，其角度、速率及驱动限制在预测过程中同时施加。对控制坐标中的轮心$(a_\ell,b_\ell)$，局部速度为$(v-\omega b_\ell,\omega a_\ell)$；非零轮心速度给出相应转向与驱动要求，零速时保留实际转向状态及允许的对齐运动。

式（3-2）给出后续集合预测的统一模型，式（3-3）说明其中可辨识执行参数的物理来源。控制器采用的参数范围和残差界分别对应响应不确定性与模型未解释部分，两类因素在预测中共同作用。状态观测记为$\hat x_k$，其误差满足$x_k-\hat x_k\in\mathcal E$，其中$\mathcal E$为包含原点的紧致中心对称集合。

### 3.1.2 协调模式与转换阶段

定义$C$为车臂耦合运动模式，$A$为先停稳收臂、再保持缩回构型行驶的协调模式。模式$A$采用唯一缩回目标$q_a^s$。一次$C\to A$转换及其后续通行按以下阶段组织：

$$
C\ \longrightarrow\ B\ \longrightarrow\ R\ \longrightarrow\ H\ \longrightarrow\ T,
\tag{3-4}
$$

$B$、$R$、$H$、$T$分别表示制动、固定底盘收臂、缩回保持和缩回通行。上述阶段刻画同一模式转换的物理次序，阶段切换由运动状态及其误差范围共同判定。在一个共同任务段内，考虑至多一次$C\to A$转换。

任务条件包括终端集合$\mathcal G$、允许停车区域$\mathcal P$、完成期限以及工具姿态等途中要求。当这些条件允许缩回构型完成该段运动时，模式$A$参与比较。模式$C$允许更一般的同步或串行运动，模式比较针对具体求解与执行条件下的任务代价开展，采用共同的几何、运动及任务标准。

以$\mathcal Z_\sigma$表示阶段$\sigma$的状态—输入允许集合，统一包含环境碰撞、自碰撞、关节、轮组及任务限制。收臂阶段的参考底盘位姿固定，实际漂移受停车容差约束；缩回通行阶段的参考臂姿为$q_a^s$，实际关节位置及速度受保持容差约束。由此，模式的物理定义与实际反馈中的允许偏差具有一致表达。

### 3.1.3 模型适用范围与任务条件

后续分析建立在以下条件下：障碍集合在所研究任务段内固定且已知；整机几何包络及距离近似具有有效误差界；真实响应参数属于非空紧集$\Theta_0$，过程残差与观测误差分别属于$\mathcal W$和$\mathcal E$；指令按所建模的采样保持及延迟关系生效；初始控制方案、终端保持反馈及被采用的后续通行策略满足相应鲁棒约束。计算期间继续执行已确认的后续控制，计算延迟计入有效执行时段。

这些条件分别保证几何表征、模型预测和阶段接续的有效性。参数集合、终端集合及误差界在同一运行条件下确定，这些条件共同确定环境表征、运动预测和协调控制的适用范围。


## 3.2 面向协调转换的环境约束与风险裕度表征

环境分析需要同时回答三个问题：约束作用于哪个部件，允许误差会消耗多少间隙，以及不同运动方向怎样改变这些约束。为此，本节采用构型空间距离作为几何基础，以集合鲁棒化获得不确定性下的间隙保证，并利用固定物理尺度实现无量纲比较。距离场与部件几何的结合已有运动规划研究基础[1]，集合支撑函数则为方向相关的最坏偏移计算提供成熟工具[16]。

Long等将带噪感知及状态估计纳入分布鲁棒安全控制[12]，说明环境评价需要与控制中的不确定性描述保持一致。本章依据有界误差条件计算确定性的间隙下界，使环境表征与后续鲁棒预测采用同一保证形式。

本章将风险表征为运动约束的接近程度及其鲁棒剩余裕度。在给定误差集合下，正裕度表示相应约束仍有可确认的余量，零裕度对应当前保证条件的边界。该表征保持各部件和各约束分量，能够直接进入转换预测；其物理含义由间隙与误差确定。

### 3.2.1 部件几何与构型空间间隙

设静态障碍为闭集$\mathcal O$，真实有符号距离为$d_{\mathcal O}(p)$，外部取正、内部取负，并在所用区域满足1-Lipschitz性质。计算距离$\hat d$与真实距离满足

$$
d_{\mathcal O}(p)\ge \hat d(p)-\varepsilon_d .
\tag{3-5}
$$

以球体并集覆盖底盘、连杆及工具附件，球心为$c_i(q)$、半径为$r_i$。剩余覆盖误差记为$\varepsilon_i^{\rm cov}$，必要表面间隙记为$d_s$。定义计算间隙函数

$$
h_i(q)=
\hat d(c_i(q))-r_i-\varepsilon_i^{\rm cov}
-\varepsilon_d-d_s.
\tag{3-6}
$$

式（3-6）将障碍空间中的距离映射到机器人构型空间。$q$改变时，各部件球心随运动学关系移动，因此同一障碍对底盘与不同连杆产生不同约束。距离近似误差和几何覆盖误差分别收紧间隙，已经包含在球体半径内的误差不再重复计入。

对于球体$i$覆盖的任一实体点$p$，有$\|p-c_i(q)\|\le r_i+\varepsilon_i^{\rm cov}$。真实距离的Lipschitz性质给出$d_{\mathcal O}(p)\ge h_i(q)+d_s$。因此，全部部件满足$h_i(q)\ge0$时，整机表面间隙不小于$d_s$。这一关系将构型空间中的数值约束与实体部件的几何分离联系起来。

自碰撞采用不同连杆球体之间的分离函数

$$
h_{ij}^{\rm self}(q)=
\|c_i(q)-c_j(q)\|-r_i-r_j
-\varepsilon_i^{\rm cov}-\varepsilon_j^{\rm cov}-d_s^{\rm self}.
\tag{3-7}
$$

显式允许接触的结构对按机器人几何语义排除，其余自碰撞分量与环境分量共同组成$H(q)$。上述几何关系表明，构型空间间隙可以作为整机实体安全条件的充分判据，从而使后续约束评价沿用同一几何依据。

### 3.2.2 基于集合支撑函数的不确定性收紧

实际构型由定位、关节测量和执行误差共同决定。设其可能范围为$\mathcal Q$，真实鲁棒间隙定义为

$$
\underline h_i(\mathcal Q)=\inf_{q\in\mathcal Q}h_i^{\rm true}(q),\qquad
h_i^{\rm true}(q)=d_{\mathcal O}(c_i(q))-r_i-\varepsilon_i^{\rm cov}-d_s.
\tag{3-8}
$$

式（3-8）表达真实距离在可能构型范围内的最坏值。计算时建立其下界$\beta_i(\mathcal Q)$，满足$\beta_i\le\underline h_i$。因此，$\beta_i\ge0$足以保证该集合内所有构型的部件间隙。真实距离、计算距离及其鲁棒下界分别承担物理定义、数值查询和控制判定的作用。

取$\mathcal Q=\bar q\oplus\mathcal E_q$。由真实距离的Lipschitz性质，可将球心最大位移转化为间隙损失：

$$
\underline h_i(\mathcal Q)\ge
\beta_i^{L}(\mathcal Q)
:=h_i(\bar q)-\eta_i(\mathcal E_q),\qquad
\eta_i(\mathcal E_q)=\sup_{e_q\in\mathcal E_q}
\|c_i(\bar q+e_q)-c_i(\bar q)\|.
\tag{3-9}
$$

这一关系只要求计算距离在中心处提供有效下界。其证明为$h_i^{\rm true}(\bar q+e_q)\ge h_i^{\rm true}(\bar q)-\eta_i\ge h_i(\bar q)-\eta_i$。在包含全部误差线段的局部坐标域内，球心位移进一步满足

$$
\eta_i(\mathcal E_q)\le
\sup_{\substack{e_q\in\mathcal E_q\\0\le\lambda\le1}}
\|J_i(\bar q+\lambda e_q)e_q\|.
\tag{3-10}
$$

式（3-10）把底盘平移、偏航及各关节误差经部件雅可比映射为空间偏移。数值计算采用右侧的有效上界代替$\eta_i$，即可维持式（3-9）的保守性。自碰撞采用相对球心雅可比$J_i-J_j$作相同处理。构型集合已覆盖的误差在几何评价中统一传播。

当计算间隙在整个误差邻域内二阶可微时，还可利用误差方向减少通用位移收紧的保守程度。令$q=\bar q+D_qe$，其中$D_q$为固定尺度矩阵，$e\in\mathcal E_q^n$无量纲；记$g_i=D_q^\top\nabla_qh_i(\bar q)$。若归一化坐标中Hessian范数不超过$M_i$，由Taylor余项界及支撑函数定义得到

$$
\begin{aligned}
\underline h_i(\mathcal Q)&\ge\beta_i^{S}(\mathcal Q)
:=h_i(\bar q)-\sigma_{\mathcal E_q^n}(-g_i)-\frac{M_i}{2}\bar e_q^2,\\
\sigma_{\mathcal E}(a)&=\sup_{e\in\mathcal E}a^\top e,\qquad
\bar e_q=\sup_{e\in\mathcal E_q^n}\|e\|.
\end{aligned}
\tag{3-11}
$$

线性项的最小值为$-\sigma_{\mathcal E_q^n}(-g_i)$，二阶项由$M_i\bar e_q^2/2$控制。因$h_i^{\rm true}(q)\ge h_i(q)$在整个邻域内成立，上式给出真实鲁棒间隙的有效下界。对于盒集$|e_j|\le b_j$，支撑函数为$\sum_jb_j|g_{i,j}|$；对于椭球$e^\top P^{-1}e\le1$，其值为$\sqrt{g_i^\top Pg_i}$[16]。椭球在此表示确定性的有界误差范围。

支撑函数收紧保留了误差与约束方向之间的关系。相同幅值的误差沿墙面切向和法向传播时，对间隙的影响不同；关节误差作用于不同连杆时，也经各自雅可比产生不同结果。在距离场切换面或二阶界失效的区域，采用式（3-9）的Lipschitz下界。若两种下界均有效，取其较大值仍为有效下界。由此，$\beta_i$的具体计算随局部几何条件变化，其保证标准保持一致。

### 3.2.3 固定物理尺度下的风险裕度归一化

部件间隙具有相同的长度单位，但不同部件的工作空间与任务允许范围存在差异。为形成具有稳定含义的比较量，选取预先确定的正长度尺度$\ell_i$，定义

$$
\zeta_i(\mathcal Q)=\frac{\beta_i(\mathcal Q)}{\ell_i},\qquad
\rho_i(\mathcal Q)=[-\zeta_i(\mathcal Q)]_+,\qquad
\boldsymbol\zeta=(\zeta_1,\ldots,\zeta_{n_h})^\top.
\tag{3-12}
$$

$\zeta_i$表示无量纲剩余裕度，$\rho_i$表示相应的约束违反量。由于$\ell_i>0$，有$\zeta_i\ge0\Leftrightarrow\beta_i\ge0$，归一化保持原安全边界。风险分析保留$\boldsymbol\zeta$及其部件归属，最小分量刻画当前瓶颈；逐项约束保证局部不利条件不会被其他部件的充足间隙抵消。

尺度由物理参考量确定，并在同一任务评价条件下固定。这样，同一间隙在不同环境和不同时刻具有一致的归一化含义。后续评价速度、角度和控制输入时分别采用对应尺度，使转换余量能够在统一的无量纲条件下比较。归一化承担数值尺度协调与解释作用，实际允许间隙仍由$d_s$及其误差收紧决定。

### 3.2.4 约束敏感性与车臂运动的相互限制

几何裕度刻画当前状态，约束敏感性刻画运动对裕度的作用。在距离函数可微的区域，链式法则给出

$$
\nabla_q h_i(q)=J_i(q)^\top\nabla\hat d(c_i(q)),
\qquad
\dot h_i(q)=
\nabla\hat d(c_i(q))^\top J_i(q)S(q)u.
\tag{3-13}
$$

将$J_iS$按底盘与机械臂速度分块，可分析前进、转向和关节变化分别引起的间隙增减。同一底盘动作可能扩大车体侧向间隙，同时缩小肘部与横梁的距离；同一收臂动作也可能改善末端通行条件，却使中间连杆接近侧障。各分量因共享$q,u$而相互约束，其允许动作由这些条件的交集决定。

这种关联是保留部件风险向量的物理依据。局部优化利用距离梯度构造方向修正，整段转换则检验全部部件约束的同时满足。Chen等在反应式全身避障中利用方向信息处理伪平衡问题[14]；本章的方向信息用于几何误差投影和局部优化，有限幅度转换的判断由反馈预测管及终端条件完成。

### 3.2.5 采样保持条件下的时域风险覆盖

控制器在离散时刻更新，部件在相邻时刻之间连续运动。设整个检查区间内$\|\dot c_i\|\le\bar v_i^c$，检查网格包含区间端点、最大间隔为$\Delta$，则沿任一满足该速度界的轨迹有

$$
\inf_t h_i^{\rm true}(q(t))
\ge \min_\ell h_i(q(t_\ell))
-\frac{\bar v_i^c\Delta}{2}.
\tag{3-14}
$$

任一时刻距最近检查点不超过$\Delta/2$，真实距离的Lipschitz性质给出点间变化界，采样点的计算间隙则提供真实间隙下界。对于不确定运动，将式（3-14）中的采样间隙替换为相应状态集合的下界$\beta_i$，并对全部可能轨迹采用有效部件速度界。自碰撞使用相对球心速度界。

由此，环境表征形成从部件几何到时域约束的完整关系：构型集合决定误差传播范围，$\beta_i$评价该范围内的剩余间隙，采样保持收紧覆盖检查点之间的运动。后文以这些量检验制动与收臂全过程，并以其归一化形式评价转换瓶颈。


## 3.3 执行不确定性的集合估计与在线更新

环境几何相同并不意味着转换条件相同。底盘响应较慢时，制动需要更长距离；机械臂响应存在滞后时，收臂的持续时间与扫掠范围也发生变化。因此，转换预测需要同时掌握当前可能状态与实际执行能力。前者决定预测起点，后者决定未来状态的传播范围。

本节采用集合成员估计建立这两类信息。集合成员方法以有界误差和数据一致性为依据，保留所有符合模型及观测的状态或参数[7]。其保证形式与本章对全部允许误差检验转换安全的要求一致。结合鲁棒自适应MPC[2]及自适应预测安全认证[3]，实测数据能够经参数集合更新直接改变控制预测的保守程度。

### 3.3.1 执行响应的参数化描述

从式（3-2）中选取具有明确指令—响应关系的子状态$y$，写为

$$
y_{k+1}=f_0(z_k)+\Phi(z_k)\theta^\star+w_k^y,\qquad
w_k^y\in\mathcal W_y,
\tag{3-15}
$$

$z_k$包含已生效指令及必要状态，$\Phi$给出未知参数对响应的作用。对单个一阶速度响应通道，令$c_k$为已准确记录并按时对齐的指令，则

$$
y_{k+1}=c_k+\alpha^\star(y_k-c_k)+w_k^y,\qquad
0\le\alpha^\star\le\bar\alpha<1.
\tag{3-16}
$$

固定采样周期下，较大的$\alpha$对应更慢的响应。该参数能够直接影响制动和关节变姿所需时间，因而具有可解释的协调控制意义。多通道可采用独立参数区间，存在明确耦合时采用相应联合参数形式；纯时延通过扩展指令历史状态描述。

模型阶次与初始范围$\Theta_0$由有效工况内的响应数据确定，$\mathcal W_y$覆盖未被参数解释的残差。几何模型、关节限位和必要间隙作为既定物理条件，在线数据更新作用于响应参数及状态范围。后续安全结论依赖真实参数保留，参数收敛性则另依可辨识性与输入激励条件。

### 3.3.2 含测量误差的参数一致集合

当观测存在误差时，同一次采样对应一组可能的真实数据。设紧集$\mathcal D_k$包含真实$(y_k,z_k,y_{k+1})$，定义参数一致集合及更新规律

$$
\mathcal C_k=
\left\{\theta\in\Theta_0:
\exists(y,z,y^+)\in\mathcal D_k,\
y^+-f_0(z)-\Phi(z)\theta\in\mathcal W_y\right\},
\qquad
\Theta_{k+1}=\Theta_k\cap\mathcal C_k .
\tag{3-17}
$$

存在量词保留了与至少一组允许真实数据一致的参数。采用数值外包$\overline{\mathcal C}_k\supseteq\mathcal C_k$时，与原参数集合取交仍能同时维持包含性和嵌套性。由此，测量不确定性被显式计入辨识条件。

为给出可直接计算的更新方式，考虑式（3-16）且$\tilde y_k=y_k+n_k$、$|n_k|\le\varepsilon_y$、$|w_k^y|\le\bar w_y$。整理测量残差可得

$$
\begin{gathered}
\tilde a_k=\tilde y_k-c_k,\qquad
\tilde b_k=\tilde y_{k+1}-c_k,\\
|\tilde b_k-\alpha^\star\tilde a_k|
\le\varepsilon_{\rm id},\qquad
\varepsilon_{\rm id}=\bar w_y+(1+\bar\alpha)\varepsilon_y.
\end{gathered}
\tag{3-18}
$$

上述界来自$w_k^y+n_{k+1}-\alpha^\star n_k$的最坏幅值。因此，不等式定义了关于$\alpha$的线性条带，是含噪数据一致集合的保守外包。当$\tilde a_k\ne0$时，区间更新可显式写为

$$
\begin{aligned}
\alpha_k^{\rm lo}
&=\min\left\{\frac{\tilde b_k-\varepsilon_{\rm id}}{\tilde a_k},
\frac{\tilde b_k+\varepsilon_{\rm id}}{\tilde a_k}\right\},\\
\alpha_k^{\rm hi}
&=\max\left\{\frac{\tilde b_k-\varepsilon_{\rm id}}{\tilde a_k},
\frac{\tilde b_k+\varepsilon_{\rm id}}{\tilde a_k}\right\},\\
\Theta_{k+1}&=\Theta_k\cap[\alpha_k^{\rm lo},\alpha_k^{\rm hi}].
\end{aligned}
\tag{3-19}
$$

该表达同时适用于正、负激励。当$\tilde a_k=0$且$|\tilde b_k|\le\varepsilon_{\rm id}$时，该次数据保持原参数范围；若残差超出界限，则当前数据与模型假设不一致。该条带计算使集合辨识能够以区间交集或多面体约束形式进入在线预测。

在所给模型及误差范围内，真实数据为式（3-17）的存在条件提供见证，故真实参数属于每次观测一致集合。由交集更新，$\theta^\star\in\Theta_{k+1}\subseteq\Theta_k$。因此，实测数据能够排除不相容的响应参数，同时保留真实执行模型。该嵌套关系使原控制策略在更新后的参数范围内仍具有可行依据，后续预测可进一步利用收缩后的范围计算转换动作。

### 3.3.3 基于预测—校正的集合状态滤波

状态滤波将模型传播得到的先验范围与当前测量范围结合。设上一周期状态集合为$\mathcal X_{k-1}$，实际采用的反馈规律为$\kappa_{k-1}$，则

$$
\begin{aligned}
\mathcal X_k^-&=
\bigcup_{\substack{x\in\mathcal X_{k-1},\ e\in\mathcal E\\
\theta\in\Theta_{k-1},\ w\in\mathcal W}}
\left\{F_{\sigma_{k-1}}(x,\kappa_{k-1}(x+e);\theta)+w\right\},\\
\mathcal X_k&=\mathcal X_k^-\cap(\hat x_k\oplus\mathcal E).
\end{aligned}
\tag{3-20}
$$

预测步骤对参数、残差及反馈测量误差共同取集合像，校正步骤排除与当前观测不一致的状态。由于$\mathcal E$中心对称，$\hat x_k\oplus\mathcal E$同时可以表示可能真实状态的测量集合。真实状态属于模型先验与测量集合的交集，因此$x_k\in\mathcal X_k$。

这一滤波处理发生在状态层。环境风险采用$\mathcal X_k$的构型投影，停稳判据使用速度与轮态投影，关节到位判据使用相应关节投影，各项条件均依据同一组可能状态。直接平滑距离序列时，历史较大距离可能影响接近障碍时的当前估计；集合预测—校正则通过模型和观测约束确定当前范围，再计算几何下界，保持状态估计与安全评价的包含关系。

数值计算采用具有包含保证的集合表示。为保持滚动控制的可行后续，校正集合同时与上一周期已确认的一步预测外包取交，使新起态范围位于原预测范围之内。状态滤波提供当前不确定性，参数辨识提供响应不确定性，两者共同进入下一周期的反馈预测。


## 3.4 阶段约束下的转换安全性预测

安全转换包含两个相互关联的要求。沿途状态必须满足整机及执行约束，终态则必须具备缩回保持和后续通行的条件。单独检查转换起点与缩回终点，无法覆盖中间连杆扫掠、底盘制动和轮组调整的影响。本节将这些要求统一为阶段约束下的鲁棒到达问题。

多模式运动研究以模式允许状态及模式之间的连接条件描述运动组织[4]。定时到达—避障研究进一步强调安全保持与期限到达的共同满足[11]。本章采用停稳、收臂和通行所决定的阶段守卫，以终端接续集合刻画转换目标，并以鲁棒前驱描述允许的转换起态。

### 3.4.1 停稳与收臂到位的阶段守卫

设允许停车参考为$p_b^s$，停稳与缩回到位集合分别定义为

$$
\begin{aligned}
\mathcal S(p_b^s)
&=\{x:\|p_b-p_b^s\|_{P}\le\epsilon_p,\
|v|\le\epsilon_v,\ |\omega|\le\epsilon_\omega,\
|\Omega_\ell|\le\epsilon_\Omega\},\\
\mathcal Q_s
&=\{x:|q_{a,i}-q_{a,i}^s|\le\epsilon_{q,i},\
|\nu_{a,i}|\le\epsilon_{\nu,i},\ i=1,\ldots,6\}.
\end{aligned}
\tag{3-21}
$$

其中，$\|\cdot\|_P$在局部位姿坐标中采用与平移、角度相匹配的尺度，其他容差分别具有速度或角度单位。$B\to R$要求进入$\mathcal S$，$R\to H$要求进入$\mathcal S\cap\mathcal Q_s$。因此，阶段推进同时依赖位置、实际速度与轮组状态。

在有界误差下，阶段判据采用集合包含关系。例如，$\mathcal X_k\subseteq\mathcal S$表示全部可能真实状态均已满足停稳条件。若该包含尚未成立，控制器继续执行当前阶段中已确认的可行反馈。守卫条件由此把实测不确定性与实际运动次序联系起来。

### 3.4.2 缩回保持集合与通行接续集合

转换终态需要为滚动控制提供持续可行的后续。在停车区域内，取满足整机约束的候选集合$\mathcal K^0\subseteq\mathcal S\cap\mathcal Q_s$，给定底盘停车与机械臂缩回保持反馈$\kappa_H$，按以下关系递推：

$$
\mathcal K^{r+1}=
\left\{x\in\mathcal K^r:
\begin{array}{l}
\forall e\in\mathcal E,\ (x,\kappa_H(x+e))\in\mathcal Z_H,\\
\forall \theta\in\Theta_0,\ w\in\mathcal W,\ e\in\mathcal E,\\
F_H(x,\kappa_H(x+e);\theta)+w\in\mathcal K^r,\\
\text{采样保持区间内的路径约束成立}
\end{array}\right\}.
\tag{3-22}
$$

每次递推保留在全部允许误差作用下仍能留在上一集合中的状态。若得到非空紧集不动点$\mathcal K_H$，则该集合在$\kappa_H$下鲁棒正不变。连续映射和闭性等条件成立时，可按相同包含关系检验递推极限；数值采用的集合则以最终不变包含条件作为接受依据。终端保持的理论基础与鲁棒MPC中的终端不变集一致[5]。

$\mathcal K_H$的非空性由实际保持能力、误差范围和环境间隙共同决定。第3.5.4节给出关节保持误差集的一种构造，底盘保持及整机几何仍在式（3-22）中联合检验。该条件使终端集合具有对应的物理控制作用。

设后续缩回通行反馈的允许起态集合为$\mathcal K_T^{\rm in}$，转换目标定义为

$$
\mathcal K_{\rm ent}=\mathcal K_H\cap\mathcal K_T^{\rm in}.
\tag{3-23}
$$

$\mathcal K_T^{\rm in}$由后续轨迹在相同模型、误差及整机约束下的有效起态范围确定，包含位置、速度、关节及轮态连接条件。$\mathcal K_{\rm ent}$因而同时表达缩回后的保持能力和后续运动的可接续性。等待期间允许在$\mathcal K_H$内保持，真正起步时重新满足$\mathcal K_T^{\rm in}$，任务期限同时计入相应等待时间。

### 3.4.3 安全转换起态的鲁棒前驱描述

以终端接续集合为目标，阶段鲁棒前驱定义为

$$
\operatorname{Pre}_\sigma(\mathcal Y;\Theta)=
\left\{x:\exists\kappa,\
\begin{array}{l}
\forall e\in\mathcal E,\theta\in\Theta,w\in\mathcal W,\\
(x,\kappa(x+e))\in\mathcal Z_\sigma,\
F_\sigma(x,\kappa(x+e);\theta)+w\in\mathcal Y,\\
\text{采样保持区间内的路径约束成立}
\end{array}\right\}.
\tag{3-24}
$$

该定义要求存在基于可用测量的反馈规律，使全部允许参数、过程残差和测量误差下的下一状态进入目标集合，同时满足阶段与区间路径约束。对固定合法阶段序列$\boldsymbol\sigma=(\sigma_0,\ldots,\sigma_{L-1})$，从$\mathcal B_L=\mathcal K_{\rm ent}$向前递推$\mathcal B_j=\operatorname{Pre}_{\sigma_j}(\mathcal B_{j+1};\Theta)$，并在阶段连接处施加相应守卫。对合法时长序列取并集，得到

$$
\mathcal S_{C\to A}^{L}(\Theta)=
\bigcup_{\boldsymbol\sigma\in\Sigma_L}\mathcal B_0^{\boldsymbol\sigma}(\Theta).
\tag{3-25}
$$

式（3-25）给出点态安全转换域的理论描述。对于含估计误差的起态集合$\mathcal X_k$，控制器还需找到一套对该集合共同有效的因果反馈策略。点态分别存在的控制未必能在相同测量信息下统一实现。因此，在线判断采用第3.4节的公共反馈预测管，直接构造覆盖整个$\mathcal X_k$的可行转换见证。其初始状态范围构成安全转换域的可计算内近似。




安全转换域建立了判断标准，在线预测则需要在有限时域内计算候选动作的可能运动范围。管状鲁棒控制以集合覆盖名义轨迹周围的实际运动[5]，预测安全过滤利用满足终端条件的后续控制评价当前动作[6]。van Wijk等也通过扰动下的轨迹管构造备份安全条件[9]。本节采用同一类集合覆盖思想，将参数不确定性、观测反馈和车臂阶段规则纳入转换评价。

### 3.4.4 因果反馈规律与状态集合传播

对给定阶段序列，取局部仿射反馈

$$
r_{j|k}=\kappa_{j|k}(\hat x_{k+j})
=\bar r_{j|k}+K_{j|k}(\hat x_{k+j}-\bar x_{j|k}).
\tag{3-26}
$$

其中$\bar x_{j|k}$、$\bar r_{j|k}$为中心参考，$K_{j|k}$为反馈增益。实际控制由未来可取得的测量决定，因而满足因果性。增益可依据局部模型预先确定，也可在所选有限参数化范围内参与优化，其有效性由后续鲁棒约束共同检验。

初始集合为$\mathcal X_{0|k}=\mathcal X_k$，后续预测满足

$$
\mathcal X_{j+1|k}\supseteq
\bigcup_{\substack{x\in\mathcal X_{j|k},e\in\mathcal E\\
\theta\in\Theta_k,w\in\mathcal W}}
\left\{F_{\sigma_{j|k}}(x,\kappa_{j|k}(x+e);\theta)+w\right\}.
\tag{3-27}
$$

对集合中的每一个状态，实际测量属于$x\oplus\mathcal E$；反馈产生的输入再与参数和过程残差共同决定下一状态。因而，式（3-27）覆盖当前控制规律可能产生的真实运动。这里允许预测中参数在集合内逐步变化，形成对区间内固定真实参数的保守覆盖。

非线性集合像采用区间计算或带余项界的线性化外包。以中心状态、输入和参数线性化时，误差具有$e^+=(A+BK)e+BKe_m+G(\theta-\bar\theta)+w+\rho_{\rm nl}$的形式，$\rho_{\rm nl}$覆盖有效邻域内的高阶项及交叉项。线性部分描述局部误差传播，余项保证整段外包仍包含真实像集。该包含关系是后续安全分析所需的核心数值条件。

### 3.4.5 部件裕度向转换条件的传递

对$\mathcal X_{j|k}$取构型投影$\mathcal Q_{j|k}$，计算第3.2节的间隙下界。进一步加入保持区间运动收紧，得到$\beta_{i,j|k}^{\rm path}$。候选动作满足

$$
\beta_{i,j|k}^{\rm path}\ge0\quad\forall i,j,\qquad
\mathcal X_{j|k}\subseteq\mathcal X_{\sigma_{j|k}},\qquad
\kappa_{j|k}(\mathcal X_{j|k}\oplus\mathcal E)
\subseteq\mathcal U_{\sigma_{j|k}}.
\tag{3-28}
$$

状态与输入集合分别刻画阶段允许范围，具有耦合关系的条件仍按$(x,\kappa(x+e))$逐对检验。阶段守卫在连接时刻施加，终端集合在转换完成时刻施加。由此，环境风险通过部件下界进入路径约束，执行参数经预测管影响下界，而阶段与接续条件限制转换的动作次序和目标。

对已满足集合传播包含条件的候选，为统一解释其约束瓶颈，将几何、速度、角度、输入、守卫及终端条件分别写为固定尺度归一化不等式$g_{\ell,j}\ge0$。例如，几何条件采用$\beta_i/\ell_i$，已确认终端多面体$a_\ell^\top x\le b_\ell$采用$(b_\ell-a_\ell^\top x)/s_\ell$，其中$s_\ell>0$固定。令$\mathcal D_{j|k}^{\Pi}$包含候选$\Pi$在相应检查时段的状态、测量误差及必要的区间时间变量，定义

$$
\widehat\Gamma_{\ell,j}(\Pi)
\le\inf_{z\in\mathcal D_{j|k}^{\Pi}}g_{\ell,j}(z),\qquad
\gamma(\Pi)=\min_{(\ell,j)\in\mathcal I_\Pi}\widehat\Gamma_{\ell,j}(\Pi).
\tag{3-29}
$$

$\widehat\Gamma_{\ell,j}$为对应最坏约束余量的可计算下界，$\mathcal I_\Pi$为该候选所需的全部约束索引。合法序列满足$\gamma(\Pi)\ge0$时，各项条件同时成立；取得最小值的部件、阶段和时刻给出转换瓶颈。若某项下界为负，当前计算尚未提供该候选的鲁棒可行保证，进一步的不可行判定需要相应违反见证。

认证余量将环境分析落实到具体动作。同一初始构型下，不同候选的制动距离、收臂扫掠范围与终端起态不同，其最坏余量因而不同。控制器据此确定允许的动作，再依据共同任务代价安排其优先次序。

### 3.4.6 参数更新与转换可行域的关系

执行参数范围影响状态传播及其最坏约束。在线辨识保留真实参数的同时排除不相容模型，因此能够改变后续转换可行域。

在起态集合、环境、时域及终端条件固定时，对$\Theta_k$中全部参数成立的路径和接续约束，对其子集$\Theta_{k+1}$继续成立。由此，原可行策略在参数更新后仍可采用。

因此，精确可行域满足$\mathcal F(\Theta_k)\subseteq\mathcal F(\Theta_{k+1})$。这一关系说明实测更新的作用位置：在物理间隙和硬限制固定时，更准确的响应范围可减少模型不确定性造成的额外收紧。数值求解保留已确认的控制管，使集合重构及局部优化仍以既有可行后续为基础。


## 3.5 车臂协调模式的自适应预测切换控制

控制器联合处理模式选择、转换发起时刻和当前连续指令。离散阶段确定运动规则，反馈预测管评价执行偏差，任务代价比较符合约束的运动。该结构借鉴切换式MPC[8]和移动机械臂任务转换MPC[13]，并将转换完成期限作为滚动控制的显式约束。

控制目标通过路径约束、有限期限终端条件和缩回保持反馈共同实现。预测稳定过滤研究将可行后续与控制更新结合[10]，本章据此保留已确认的反馈序列，使有限计算时间下的控制更新能够持续推进转换任务。

### 3.5.1 候选模式与约束预测优化

第四章提供模式内名义路线、构型连接和参考轨迹。本章围绕这些参考求解短时反馈修正，形成包括阶段序列、中心轨迹、反馈规律及状态外包的候选$\Pi$。尚处于$C$时，候选包括保持$C$以及在有限前缀后开始制动收臂；已经启动转换时，候选遵循剩余阶段及既定完成期限。

设候选预测长度为$N_\Pi$，采用尺度一致的跟踪、控制变化与剩余任务时间代价

$$
\begin{aligned}
J_k(\Pi)
=&\ \sup_{\theta,w,e}
\left[
\sum_{j=0}^{N_\Pi-1}
\left(
\|x_{j|k}-x_{j|k}^{\rm ref}\|_Q^2+
\|r_{j|k}-r_{j|k}^{\rm ref}\|_R^2+
\|\Delta r_{j|k}\|_D^2
\right)
+V_f(x_{N_\Pi|k})
\right]\\
&\ +c_tT_{\rm rem}(\Pi)+c_{\rm sw}n_{\rm sw}(\Pi).
\end{aligned}
\tag{3-30}
$$

$Q,R,D$按归一化状态与输入确定，$V_f$为终端代价，$T_{\rm rem}$覆盖可确认的转换、行驶及后续任务时间，$n_{\rm sw}$表示剩余模式转换数。对共同任务段比较时，采用相同硬约束、参考定义和时间计算范围。精确最坏代价计算困难时，可采用一致的保守上界进行候选比较。

记当前可行候选集合为$\mathfrak P_k$，控制律为

$$
\Pi_k^\star\in\arg\min_{\Pi\in\mathfrak P_k}J_k(\Pi),
\qquad
r_k=\kappa_{0|k}^\star(\hat x_k).
\tag{3-31}
$$

每个候选均满足以下约束：

$$
\begin{gathered}
\mathcal X_{0|k}=\mathcal X_k,\qquad
\mathcal X_{j+1|k}\supseteq
\mathcal R_{\sigma_{j|k}}(\mathcal X_{j|k},\kappa_{j|k},\Theta_k),\\
\forall x\in\mathcal X_{j|k},\ e\in\mathcal E:
(x,\kappa_{j|k}(x+e))\in\mathcal Z_{\sigma_{j|k}},\\
\text{采样保持区间满足路径约束，阶段转移满足守卫条件},\\
\mathcal X_{N_\Pi|k}\subseteq\mathcal K_{\rm ter}^{\Pi},\qquad
\mathcal K_{\rm ter}^{\Pi}=\mathcal K_C\ \text{或}\ \mathcal K_{\rm ent}.
\end{gathered}
\tag{3-32}
$$

$\mathcal R$为式（3-27）右侧的集合像。保持$C$时，终端$\mathcal K_C$配有在当前任务许可姿态附近的有效保持控制，其构造沿用式（3-22）的包含条件。转换候选的终端为$\mathcal K_{\rm ent}$；启动前$N_\Pi$包含耦合前缀和转换时长，启动后则等于剩余转换步数。这样，候选时域与其物理目标具有一致定义。

离散变量为合法阶段及持续步数，连续变量为中心状态、输入及选定参数化下的反馈增益。认证余量用于接受候选，任务代价用于选择候选。只有保持原方案与替换方案均可行时，代价改善阈值$\delta_J\ge0$才参与替换判定；相同代价保持当前组织。该条件为模式选择提供连续性偏好，同时服从硬约束。

### 3.5.2 绝对完成期限与阶段推进

滚动优化每次都具有有限终端目标，但若该目标随当前时刻同步后移，转换完成仍可能被反复延后。为使已启动动作持续推进，在开始制动的时刻$k_s$确定

$$
k_f=k_s+L,\qquad n_k=k_f-k,\qquad k_s\le k\le k_f .
\tag{3-33}
$$

初始转换策略在$L$步内经合法阶段进入$\mathcal K_{\rm ent}$。此后再优化沿用同一绝对时刻$k_f$，剩余时域每步递减，并保持阶段次序。控制器可提前完成转换，也可在原期限内修正阶段时长；共同的绝对终点使每次局部改进都服务于同一次转换任务。

阶段按所采用策略的合法次序推进，并以当前状态集合整体满足守卫作为允许迁移的条件。进入$\mathcal K_{\rm ent}$意味着完成停稳收臂且具备通行接续条件，采用后续通行前再次检验$\mathcal X_k\subseteq\mathcal K_T^{\rm in}$。转换期限约束作用于停稳收臂任务，完整巡检期限还包含后续运动及必要等待。

### 3.5.3 可行控制序列的移位与保留

在有限计算时间下，上一周期可行策略的剩余部分提供本周期的可行候选。预测安全过滤及稳定过滤研究均将可行后续用于闭环保证[6,10]。本章在移位时保留每步反馈的物理坐标、参考时标、有效状态范围和阶段定义，使原有可行性随执行推进。

设上一策略为$\kappa_{0|k-1},\ldots,\kappa_{N-1|k-1}$，第一步完成后，转换候选直接采用剩余的$n_{k-1}-1$步；保持$C$的固定时域在移位后附加终端保持反馈。新的状态集合属于原一步预测范围，参数集合也因辨识而嵌套收缩，因此原剩余策略仍可作为再优化的初始可行解。

新候选经完整鲁棒检查后替换原后续，达到计算时限时采用已保留后续的当前一步。这一规则将计算性能与约束有效性联系起来：优化用于改善任务代价，当前控制的约束满足由已经确认的预测管支持。观测、环境或模型超出基本条件时，原证书适用区间结束，后续保持或制动行为按其自身状态和几何条件重新判定。

### 3.5.4 缩回保持反馈与鲁棒终端误差集

终端保持反馈使转换结束后仍存在持续可行的控制。对停稳底盘上的单关节，采用式（3-16）的响应模型，令$e_q$为关节位置误差、$\nu$为实际关节速度，取速度指令$\nu^{\rm cmd}=-k_qe_q$，得到

$$
\begin{bmatrix}e_q^+\\\nu^+\end{bmatrix}
=
A(\alpha)
\begin{bmatrix}e_q\\\nu\end{bmatrix}
+w_q,\qquad
A(\alpha)=
\begin{bmatrix}
1&T_s\\
-(1-\alpha)k_q&\alpha
\end{bmatrix}.
\tag{3-34}
$$

$w_q$统一包含位置积分余项、执行残差及位置测量误差经反馈增益作用的项。其界按照$\Theta_0$与$\mathcal E$确定。对$0\le\alpha\le\bar\alpha<1$，若$0<T_sk_q<1$，由二阶Jury判据可知每个固定$A(\alpha)$均为Schur稳定矩阵。

为在整个参数范围内采用统一误差集合，进一步求$P\succ0$与$Q_q\succ0$，使区间端点满足

$$
A(\alpha)^\top P A(\alpha)-P\preceq-Q_q,\qquad Q_q\succ0.
\tag{3-35}
$$

由于$A(\alpha)$对$\alpha$仿射，矩阵二次型的凸性使端点条件覆盖整个区间。若上述条件可行，存在$0<\lambda<1$使$\|A(\alpha)e\|_P\le\lambda\|e\|_P$。令$\bar w_P=\sup_{w_q}\|w_q\|_P$，取

$$
r_f\ge \frac{\bar w_P}{1-\lambda},
\qquad \mathcal E_f=\{e:\|e\|_P\le r_f\}.
\tag{3-36}
$$

则$\|e^+\|_P\le\lambda r_f+\bar w_P\le r_f$，故$\mathcal E_f$鲁棒正不变。该构造把执行误差界与缩回保持容差联系起来：扰动决定保持误差集的下限，反馈收缩能力决定误差放大程度，环境空间和输入限幅决定可采用的上限。

六关节的局部误差集与底盘停车状态共同组成终端候选，再通过式（3-22）检验整机几何、轮组、输入及保持不变性。由此，局部反馈稳定性与整机终端安全性在同一集合条件下结合。


由式（3-35）的共同收缩条件和式（3-36）的扰动界，终端关节误差满足

$$
\|e_k\|_P\le
\lambda^{k-k_0}\|e_{k_0}\|_P+
\frac{1-\lambda^{k-k_0}}{1-\lambda}\bar w_P .
\tag{3-37}
$$

初始误差项按$\lambda^{k-k_0}$衰减，长期误差由$\bar w_P/(1-\lambda)$界定。扰动为零时误差收敛到零，有界扰动下误差趋向相应保持邻域。该结论刻画缩回保持的局部实际稳定性；底盘及整机几何继续由$\mathcal K_H$的不变包含条件保证。


### 3.5.5 滚动预测控制的计算与更新


对合法的制动和收臂时长进行有限枚举，保持参考轨迹及阶段边界的连接关系。每个序列对应一个连续优化子问题，其变量包括中心状态、输入及所选反馈参数。第四章的模式内规划提供中心参考，当前状态集合和执行参数集合确定反馈预测起点及不确定性范围。

连续子问题采用序列二次规划。距离梯度与部件雅可比提供局部约束导数，关节和轮组限制保留在相应阶段内。线性化更新限制于有效邻域，接受候选时重新计算预测外包、非线性余项、采样保持下界及终端包含条件。SQP用于寻找性能更合适的候选，鲁棒检查决定候选是否能够采用。



标量响应参数采用第3.3.2节的区间交集，多参数情况下以固定方向多面体或其他包含外包控制计算规模。状态传播可采用区间外包或带余项的局部集合表示。对于环境约束，依据局部可微条件选择Lipschitz位移下界或支撑函数下界，保留较紧且有效的结果。

预测集合采用简化表示时，与上一可行预测范围及测量范围取交，保持新起态范围和旧剩余策略的一致性。终端集合根据共同参数范围构造，经最终包含条件检验后在在线优化中使用。这样，集合近似服务于计算效率，其外包方向和终端内近似方向分别保持所需的保证关系。


## 3.6 实测反馈驱动的协调自适应机制

协调自适应体现为环境条件和实测执行能力对控制决策的共同作用。机器人运动使当前受限部件及剩余空间变化，响应数据则改变模型中允许的执行范围。两者通过反馈预测管作用于转换可行性和任务代价，最终影响模式选择、开始时刻与连续控制。

### 3.6.1 状态、参数与控制决策的闭环联系

令$\Pi_k^-$为上一策略移位得到的可行后续。将状态集合、参数集合、实际阶段和剩余转换时域作为控制器信息状态，闭环关系写为

$$
\begin{aligned}
(\mathcal X_k,\Theta_k,\sigma_k,\Pi_k^-,n_k)
&\longmapsto
\{\beta_{i,j|k}^{\rm path},\gamma(\Pi),J_k(\Pi)\}_{\Pi}\\
&\longmapsto(\Pi_k^\star,r_k,\sigma_{k+1})
\longmapsto(\mathcal X_{k+1},\Theta_{k+1},\Pi_{k+1}^-,n_{k+1}).
\end{aligned}
\tag{3-38}
$$

转换尚未启动时，剩余时域由候选阶段定义；启动后$n_k$按既定$k_f$递减。观测进入状态滤波，已生效指令及响应数据进入参数一致集合；更新结果共同传播到候选控制管。$\beta_{i,j|k}^{\rm path}$刻画各部件的鲁棒间隙，$\gamma(\Pi)$检验路径及接续条件，$J_k(\Pi)$比较可行候选的任务性能。

该闭环中，状态估计负责当前起态的不确定性，执行辨识负责未来响应的不确定性，模式预测控制负责在这些条件下选择并实施运动。三个环节共享同一模型与误差假设，使实测反馈能够实际改变后续决策。

### 3.6.2 执行能力更新对转换空间的影响

考虑直线、无扰动的一阶制动子模型，取零速度指令、初速度$v_0>0$，且$0<\alpha<1$。采用式（3-3）的离散积分时，$N$步位移为

$$
s_B(N;\alpha)=T_s\sum_{j=0}^{N-1}\alpha^jv_0
=T_sv_0\frac{1-\alpha^N}{1-\alpha},\qquad
\sup_{\alpha\in\Theta_k}s_B(N;\alpha)=s_B(N;\alpha_k^{\max}).
\tag{3-39}
$$

$\alpha_k^{\max}$为当前参数区间上界。该表达说明，响应范围中的最慢模型决定制动位移上界；当数据排除较慢响应时，预测所需空间随之改变。实际车臂转换采用完整模型及残差传播，直线关系揭示了执行辨识影响转换时机的物理路径。

对机械臂，参数更新同样改变收臂持续时间和各中间构型的可能范围。因底盘制动与关节变姿共同消耗环境空间，新的响应范围可能使某一停车位置重新获得转换保证，也可能使更晚的转换时刻满足原有期限。参数集合的嵌套关系使原策略在更新后继续可行，重新优化则在更新后的条件下寻找更合适的控制。

### 3.6.3 适应对象与物理约束的一致性

本章在线变化的量为状态集合、响应参数集合、候选反馈及其模式和时间安排。几何覆盖、关节限位、轮组限制和必要间隙保持其物理定义，终端保持集合采用覆盖$\Theta_0$的共同条件。由此，自适应通过提高对执行能力的认识改善协调行为，并保持已有控制约束。

参数集合是否持续缩小取决于运行数据所含信息。激励充分时数据能够进一步区分响应参数，激励较弱时控制器继续采用当前有效范围。前者影响可能获得的性能改善，后者仍由鲁棒约束支持执行。模型在所研究区间内固定的条件使集合更新具有嵌套性，参数变化或工况变化则对应新的建模区间及相应保证条件。


## 3.7 本章小结

本章建立环境风险约束下的车臂协调自适应预测控制方法。基于部件构型空间距离和集合支撑函数形成方向相关的风险裕度，通过固定物理尺度归一化保留各约束的安全边界；采用集合成员辨识与状态滤波，将实测执行信息转化为一致的响应参数和状态范围。在此基础上，以反馈预测管、阶段守卫和终端接续集合评价转换动作，并联合确定协调方式、转换时机及连续控制。

固定转换期限使滚动优化持续推进已经开始的停稳收臂任务，可行后续保留和共同终端反馈支撑递归可行性。模型与状态包含关系保证预测条件能够传递到真实执行，终端误差反馈进一步给出保持阶段的实际稳定性。由此，环境表征、安全预测、协调控制和实测更新形成环境分析、转换控制与实测更新相互联系的车臂协调方法。

## 本章参考文献

[1] Zucker M, Ratliff N, Dragan A D, et al. CHOMP: Covariant Hamiltonian Optimization for Motion Planning. The International Journal of Robotics Research, 2013, 32(9–10), 1164–1193. [作者公开资料](https://personalrobotics.cs.washington.edu/publications/zucker2013chomp/)

[2] Lu X, Cannon M, Koksal-Rivet D. Robust Adaptive Model Predictive Control: Performance and Parameter Estimation. International Journal of Robust and Nonlinear Control, 2021, 31, 8703–8724. [作者公开稿](https://arxiv.org/abs/1911.00865)

[3] Didier A, Wabersich K P, Zeilinger M N. Adaptive Model Predictive Safety Certification for Learning-based Control. IEEE Conference on Decision and Control, 2021, 809–815. [作者公开稿](https://arxiv.org/abs/2109.13033)

[4] Hauser K, Ng-Thow-Hing V, Gonzalez-Baños H. Multi-Modal Motion Planning for a Humanoid Robot Manipulation Task. 作者公开稿，2007. [原文](https://motion.cs.illinois.edu/papers/Hauser-2007-MultiModal.pdf)

[5] Mayne D Q, Seron M M, Raković S V. Robust Model Predictive Control of Constrained Linear Systems with Bounded Disturbances. Automatica, 2005, 41(2), 219–224. [原论文](https://doi.org/10.1016/j.automatica.2004.08.019)

[6] Wabersich K P, Zeilinger M N. A Predictive Safety Filter for Learning-based Control of Constrained Nonlinear Dynamical Systems. Automatica, 2021, 129, 109597. [作者公开稿](https://arxiv.org/abs/1812.05506)

[7] Milanese M, Vicino A. Optimal Estimation Theory for Dynamic Systems with Set Membership Uncertainty: An Overview. Automatica, 1991, 27(6), 997–1009. [作者机构记录](https://usiena-air.unisi.it/handle/11365/9004)

[8] Chrystian Pool Edmundo Yuca Huanca, Incremona G P, Colaneri P. A Switching Model Predictive Control for Collision-Free Path-Tracking of Mobile Robots. IEEE Conference on Decision and Control, 2024. DOI:10.1109/CDC56724.2024.10886785. [作者公开稿](https://re.public.polimi.it/retrieve/9c9a54b1-4740-46cb-af47-3a213bef9750/smpc_tracking_ugv_CDC24_pub.pdf)

[9] van Wijk D E J, Coogan S, Molnar T G, Majji M, Hobbs K L. Disturbance-Robust Backup Control Barrier Functions: Safety Under Uncertain Dynamics. IEEE Control Systems Letters, 2024, 8, 2817–2822. DOI:10.1109/LCSYS.2024.3514998. [作者公开稿](https://arxiv.org/abs/2409.07700)

[10] Didier A, Zanelli A, Wabersich K P, Zeilinger M N. Predictive Stability Filters for Nonlinear Dynamical Systems Affected by Disturbances. IFAC-PapersOnLine, 2024, 58(18), 200–207. [作者公开稿](https://arxiv.org/abs/2401.11183)

[11] Zhang Y, Jiang T, Cai Z, Ji Y. Safety-Critical Control Under Timed Reach–Avoid Specifications: A Backup Control Barrier Function Approach. IEEE Control Systems Letters, 2026, 10, 109–114. DOI:10.1109/LCSYS.2026.3665795. [作者公开稿](https://personal.hkust-gz.edu.cn/jiyiding/files/publications/journal/26LCSS_BackupCBF.pdf)

[12] Long K, Yi Y, Dai Z, Herbert S, Cortés J, Atanasov N. Sensor-Based Distributionally Robust Control for Safe Robot Navigation in Dynamic Environments. The International Journal of Robotics Research, 2026, 45(2), 328–351，2025年在线发表. DOI:10.1177/02783649251352000. [作者公开稿](https://arxiv.org/abs/2405.18251)

[13] Wang Y, Chen R, Zhao M. Whole-Body Model Predictive Control for Mobile Manipulation with Task Priority Transition. IEEE International Conference on Robotics and Automation, 2025. [作者项目与论文](https://wbmpc.github.io/)

[14] Chen B, Wei Y, Liu R, et al. Safe Expeditious Whole-Body Control of Mobile Manipulators for Collision Avoidance. arXiv:2409.14775v3，2025年修订预印本，2024年首次提交. [作者公开稿](https://arxiv.org/abs/2409.14775)

[15] Sewlia M, Verginis C K, Dimarogonas D V. Trajectory Tracking for Multi-Manipulator Systems in Constrained Environments. arXiv:2512.14206，2025年预印本. [作者公开稿](https://arxiv.org/abs/2512.14206)

[16] Boyd S, Vandenberghe L. Convex Optimization. Cambridge University Press, 2004. [作者公开教材](https://web.stanford.edu/~boyd/cvxbook/bv_cvxbook.pdf)
