# Lesson 7：最优化视角与 QP-MPC

📂 本课页面
- 📈 [from_lp_to_qp_to_lqr-zh.html](from_lp_to_qp_to_lqr-zh.html) —— 这篇项目里**正好有中文版**：LP→QP→LQR 优化谱系，**含"机器人 IK 用 QP 求解"**
- 🧩 [servo_qp_mpc.html](servo_qp_mpc.html) —— 主交互器：在线 QP 求解器，硬约束 ±V_max / ±I_max，并行 LQR 对比
- 🎯 [trajectory_tracking_lqr_mpc.html](trajectory_tracking_lqr_mpc.html) —— 轨迹跟踪：前馈 (feedforward) + 误差坐标

这是你最关心的方向——**今天人形机器人的全身控制 (WBC, Whole-Body Control) 底层就是一个实时 QP，和这一课同源。** 分 7 个模块。前面几课我们把 PID 升级到 LQR，得到了状态反馈 (state feedback) $u=-Kx$；但真实电机的功放只能给 ±12V，真实机械臂的关节有限位、有力矩上限——LQR 对这些**一无所知**。这一课就是用"优化"这把统一的钥匙，正面解决约束问题。

---

## 模块 1：优化谱系 LP → QP → LQR（统一视角）

打开 [from_lp_to_qp_to_lqr-zh.html](from_lp_to_qp_to_lqr-zh.html)。控制的"最优化"其实是一个连续谱，三类问题构成了**表达能力递增**的层级：

| 问题 | 目标函数 | 约束 | 时间 | 解的位置 | 解法 |
|---|---|---|---|---|---|
| **LP（线性规划，Linear Program）** | 线性 $c^\top x$ | 线性 | 静态 | **顶点** | 单纯形 (simplex)、内点 (interior-point) |
| **QP（二次规划，Quadratic Program）** | 二次 $\frac12 x^\top Hx + f^\top x$ | 线性 | 静态 | **可行集内任意位置** | 有效集 (active-set)、内点、OSQP |
| **LQR（线性二次调节器）** | 二次代价 + **动态约束** | 动力学 | 动态（一次求解） | $u=-Kx$ 线性反馈 | Riccati（无约束 QP 的闭式解） |
| **MPC（模型预测控制）** | 二次（动态） | 线性盒/不等式 | 动态（每步求解） | 滚动时域带约束最优 | 每步在线解一个 QP |

### 1.1 LP 的几何：解永远在顶点

LP 的标准形式是 $\min_x c^\top x$ s.t. $Ax=b,\ x\ge0$。它的**可行域是一个凸多面体 (convex polytope)**。Dantzig 1947 年的核心几何洞察是：**若最优解存在，至少有一个最优解落在多面体的顶点（角点）上。**

- **单纯形法 (simplex)**：从一个顶点出发，沿着边"旋转 (pivot)"到相邻的、目标更优的顶点，直到没有相邻顶点能改进——此时即全局最优。它沿着边界走，平均只需 $O(m)\sim O(3m)$ 次迭代（$m$ 是约束数）。
- **内点法 (interior-point, Karmarkar 1984)**：不沿边走，而是**直接从多面体内部穿过去**，沿中心路径 (central path) 逼近最优，多项式时间收敛。

> **直觉**：LP 的解是"全开或全关"式的——顶点意味着尽可能多的约束同时贴边。机器人里这太生硬，相当于电机要么满电压要么零电压（bang-bang），方向盘要么打死要么不打。

### 1.2 QP 多了曲率：解可以在内部

QP 在目标里加了二次项 $\frac12 x^\top Hx$（$H\succeq0$ 半正定保证 QP **凸**，有唯一全局最优、求解器不会卡住）。这个二次项编码了一个根本偏好：**小调整比大调整好**。

对比最小化 $f(x)=\frac12 x^2 + cx$，约束 $-1\le x\le1$：

- 线性推力很大（$c=-5$）：二次项"想"让 $x=0$，但线性项一直把它推到墙上 $x=1$——解在**边界**。
- 线性推力较小（$c=-0.5$）：无约束最优 $x=0.5$ 在**内部**，二次曲率阻止它碰墙。

> **关键认知**：**LP 的解活在约束边界（顶点）上；QP 的解可以活在内部。** 这正是控制想要的——QP 控制器只在**必要时**才碰极限，平时给出适度、平滑的动作（别猛打方向盘）。

### 1.3 LQR 本质就是一个特殊的 QP

LQR 求解 $\min_{u_0,\dots,u_{N-1}} x_N^\top P x_N + \sum_k (x_k^\top Q x_k + u_k^\top R u_k)$ s.t. $x_{k+1}=Ax_k+Bu_k$。决策变量是**整条控制序列**，"约束"是系统动态。Bellman 最优性原理把它分解成反向递推，导出 Riccati 方程和闭式反馈 $u_k=-K_kx_k$。但 Riccati 推导里**没有 $u_{\min},u_{\max}$ 的位置**——它给的是无约束问题的数学最优解，哪怕要求 12V 功放输出 100V 也照给不误。

> **数学分水岭**：**一旦加上不等式约束（$u_{\min}\le u\le u_{\max}$），闭式 Riccati 立刻失效，只能数值解 QP** —— 这就是从 LQR 走向 MPC 的根本原因。

---

## 模块 2：MPC = 把 LQR "condensing（凝聚）" 成每步一个 QP

**模型预测控制 (MPC, Model Predictive Control)** 的三个字拆开就是它的全部：
- **Model（模型）**：用辨识来的离散模型 $x_{k+1}=Ax_k+Bu_k$（Lesson 6）；
- **Predictive（预测）**：向前仿真一个**预测时域 (horizon)** $N$ 步，看未来走向；
- **Control（控制）**：解优化找出最优控制序列。

### 2.1 Condensing 的核心洞见：消去状态

给定 $x_0$ 和控制序列 $U=[u_0^\top,\dots,u_{N-1}^\top]^\top$，所有未来状态都被动力学**完全决定**，可以逐步展开：

$$\begin{aligned}
x_1 &= A x_0 + B u_0 \\
x_2 &= A^2 x_0 + AB u_0 + B u_1 \\
&\vdots \\
x_N &= A^N x_0 + A^{N-1}B u_0 + \cdots + B u_{N-1}
\end{aligned}$$

把预测状态堆成 $\mathbf X=[x_1^\top,\dots,x_N^\top]^\top$，得到紧凑形式：

$$\mathbf X = \mathcal A\, x_0 + \mathcal B\, U, \qquad
\mathcal A = \begin{bmatrix} A \\ A^2 \\ \vdots \\ A^N \end{bmatrix},\quad
\mathcal B = \begin{bmatrix} B & 0 & \cdots & 0 \\ AB & B & \cdots & 0 \\ \vdots & & \ddots & \vdots \\ A^{N-1}B & A^{N-2}B & \cdots & B \end{bmatrix}$$

$\mathcal B$ 是**块下三角 (block lower-triangular Toeplitz)** 的——这是因果性的矩阵表达：$u_k$ 只能影响 $x_{k+1}$ 及以后，绝不回馈过去。（顺带一提：$\mathcal B$ 的积木 $\{B,AB,A^2B,\dots\}$ 和能控性矩阵 $\mathcal C=[B,AB,\dots]$ 同源，但 $\mathcal C$ 是水平拼接、$\mathcal B$ 是织成 Toeplitz 强制因果。）

### 2.2 代入代价，$H$ 和 $f$ 如何浮现

代价 $J = x_0^\top Q x_0 + \mathbf X^\top \bar Q \mathbf X + U^\top \bar R U$，其中 $\bar Q=\text{blkdiag}(Q,\dots,Q,P)$（最后一块是终端代价 $P$），$\bar R=\text{blkdiag}(R,\dots,R)$。代入 $\mathbf X=\mathcal A x_0+\mathcal B U$ 并展开：

$$J = x_0^\top Q x_0 + x_0^\top\mathcal A^\top\bar Q\mathcal A x_0 + 2x_0^\top\mathcal A^\top\bar Q\mathcal B\,U + U^\top(\mathcal B^\top\bar Q\mathcal B+\bar R)U$$

前两项不依赖 $U$，丢掉。**整个动态优化坍缩成一个只关于 $U$ 的标准 QP**：

$$\boxed{\min_U\ \tfrac12 U^\top H U + (F^\top x_0)^\top U \quad\text{s.t.}\quad u_{\min}\le U\le u_{\max}}$$

其中：

$$H = 2(\mathcal B^\top\bar Q\mathcal B + \bar R), \qquad F = 2\,\mathcal B^\top\bar Q\mathcal A$$

这就是 **condensing（凝聚）**：把 $N$ 步动态优化变成 $N\cdot m$ 个变量（$m$ 是输入维数）的静态 QP。两个性质极其重要：

- **Hessian $H$ 只依赖 $A,B,Q,R,N$，与状态无关 → 离线算一次，求解器把它分解 (Cholesky) 一次后反复重用。** 这就是为什么 Lesson 4 强调"二次型自我封闭"——它让预测代价始终是 $U$ 的二次型。
- **线性项 $F^\top x_0$ 每个采样周期随当前状态 $x_0$ 更新**——这是 QP 在线部分唯一变的东西。
- $H$ 正定（因 $R\succ0$），QP 凸，有唯一最优。**无约束时解为 $U^*=-H^{-1}F^\top x_0$，其首块 $u_0^*$ 精确等于 LQR 的 $-K_0x_0$。**

### 2.3 约束如何进入

加上盒约束 $u_{\min}\le u_k\le u_{\max}$，它们就是 $U$ 上的线性不等式，直接挂到 QP 上。还可以加状态约束（$x_{\min}\le x_k\le x_{\max}$，因 $\mathbf X=\mathcal A x_0+\mathcal B U$ 也是 $U$ 的线性不等式）和摆率约束（$|u_{k+1}-u_k|\le\Delta u_{\max}$）。**所有物理极限都能写成 $U$ 的线性约束**——这是 QP 框架的威力所在。

---

## 模块 3：滚动时域 (Receding Horizon)——MPC 的心跳

MPC 每个采样周期做四件事：

1. 测量（或用 Lesson 5 的估计器估计）当前状态 $x_0$；
2. 求解上面的 QP，得到最优控制序列 $U^*=[u_0^*,\dots,u_{N-1}^*]$；
3. **只执行第一个 $u_0^*$，其余全部丢掉**；
4. 下一周期重新测量、重新优化、重新执行。

为什么规划了 $N$ 步却只用第一步？因为下一周期有**新测量、新扰动信息**——反复重新规划 = 闭环反馈。这就是"滚动时域 / 后退时域 (receding horizon)"，它把"开环最优规划"变成了"闭环最优控制"。重新测量引入的反馈，正是对模型误差的鲁棒来源（Lesson 6 说过 $A,B$ 永远不等于现实）。

> **预瞄 (preview) 是免费的**：因为 MPC 向前仿真，它能**看到参考轨迹的未来变化，在误差出现之前就动作**。前馈是内建的，不像 PID 要外挂积分。对你的双臂轨迹跟踪，这意味着**拐弯前就提前减速**——巨大优势。

---

## 模块 4：硬约束如何进入优化（终于正面解决问题 3）

打开 [servo_qp_mpc.html](servo_qp_mpc.html)。这是 MPC 相对 LQR 的**杀手锏**，也是这个交互器的灵魂。

回顾 Lesson 2 的抗饱和 (anti-windup)：PID/LQR 撞饱和时只能"先算 $u=-Kx$、再裁剪到 $[u_{\min},u_{\max}]$"，然后打补丁。这有两个病根：

1. **积分饱和 (windup)**：积分器（LQI 里的）在饱和期间持续累积误差，退出饱和时大幅超调；
2. **控制器不知道自己被饱和了**——它算 $u$ 时假设自己有无限输出能力，根本不会为约束做规划。

MPC 不同——**约束 $u_{\min}\le u\le u_{\max}$ 直接是 QP 的约束**，求解器从一开始就"看见墙"：

> **约束最优解在结构上不同于"把 LQR 饱和掉"。** 求解器会**提前预判、主动回退**，规划一条尊重约束的不同轨迹，而不是事后猛地撞墙再裁剪。这是结构性差异，不是程度差异。

这就是 servo_qp_mpc 里**并行跑一个 LQR 做对比 (parallel LQR comparison)** 的设计意图（代码里 `x_lqr` 是一条独立的仿真状态，且故意允许它超出约束 3 倍，好让你**亲眼看到违规波形**）。当电压/电流逼近极限时：

- **饱和的 LQR（橙线）**：硬撞上限、波形被削平、超调、可能 windup；
- **QP-MPC（青线）**：曲线平滑地贴着约束边界走，提前减速，没有 windup。

**两个让一切成立的性质**：

1. **约束不激活时，QP-MPC 精确复现 LQR**（凸 QP 的内部解 = 无约束解，即 $u_0^*=-K_0x_0$）；
2. **约束激活时，自动切到约束最优、贴着限制走，约束松开后平滑回到 LQR**——全自动，无模式切换、无增益调度、无抗饱和补丁。

> 那句关键论断由此成立：**QP-MPC 不需要 anti-windup，因为它根本不会"盲目地"饱和——它从优化层面就知道极限在哪。** 这是 Lesson 2 埋下的伏笔的兑现。

---

## 模块 5：动手玩 servo_qp_mpc（具体操作）

这个交互器的布局：左栏参数、中间三张实时曲线（位置 θ、电压 V、电流 i）、右栏电机姿态可视化 + 诊断面板。

### 5.1 你能调的滑块

| 分组 | 滑块 | 范围（默认） | 作用 |
|---|---|---|---|
| **电机模型** | J, b, K_t, K_e, R, L | —（与 Lesson 6 同一台三阶电机） | 改变被控对象，状态 $x=[\theta,\omega,i]$，输入 $u=V$ |
| **MPC 设置** | **Horizon N** | **3–30（默认 10）** | 预测时域长度 |
| | T_s (ms) | 1–50（默认 1） | 采样周期，越小越接近连续 |
| | Q_pos | 1–1000（默认 100） | 位置误差权重 |
| | Q_vel | 0–100（默认 1） | 速度误差权重 |
| | R | 0.001–10（默认 0.1） | 控制代价权重（越小越敢用大电压） |
| **约束** | **V_max** | 1–48 V（默认 12） | 功放电压硬约束 ±V_max |
| | **I_max** | 0.1–10 A（默认 3） | 电流极限（图上画红色虚线参考） |
| **参考** | Step / Square / Sine | —（默认 Step，0.3s 阶跃） | 期望轨迹类型，含 Amp / Freq |

右栏**诊断面板 (QP info)** 实时显示：QP horizon、**Active bounds（多少个约束当前激活）**、QP iterations（求解器迭代数）、QP time（毫秒）、Cost J。位置图上还画出一段**青色虚线的预测时域轨迹**（MPC 当前规划的未来 $N$ 步），直观展示"它在往前看"。

### 5.2 三个建议做的实验

1. **看约束最优 vs 盲目饱和的结构差异**：把 $V_{\max}$、$I_{\max}$ 调紧（比如 V_max=4），观察 QP-MPC（青）和饱和 LQR（橙）如何分道扬镳——LQR 削平撞墙，QP-MPC 平滑贴边、提前减速。同时盯着 Active bounds 从 0 跳到正数。
2. **体会 horizon = 性能 vs 计算 的权衡**：调预测时域 $N$（3→30）。$N$ 太短（如 3）看不到未来、性能差、贴约束时甚至可能不稳；$N$ 够长（如 25）才有充分预瞄、提前规划，但 QP 维数 = $N\cdot m$ 变大，QP time 上升。**看 QP time 这个读数随 $N$ 怎么涨。**
3. **验证"约束不激活时 MPC = LQR"**：把约束放松到很宽（V_max=48, I_max=10），看青线**回归到和橙线重合**，Active bounds 恒为 0——这就是"无约束 QP-MPC 精确还原 LQR"的眼见为实。

> **求解器细节（供你将来落地参考）**：本页用**投影坐标下降 (Projected Coordinate Descent)** 解盒约束 QP，最多 30 次迭代，用 Cholesky 分解 $H$ 给无约束解做初值再裁剪。工业上你会换成 OSQP / qpOASES / DAQP（模块 7）。注意它的接口已经预留了 `x0` 热启动入口——这正是实时 MPC 的命门。

---

## 模块 6：轨迹跟踪——前馈 + 误差坐标

打开 [trajectory_tracking_lqr_mpc.html](trajectory_tracking_lqr_mpc.html)。前面 LQR/MPC 都在解**调节 (regulation)**（把状态推到零）。但你的双臂要**跟踪 (tracking)** 一条移动的期望轨迹 $\{r_k\}$。优雅的结论是：**跟踪 = 调节 + 参考翻译，反馈机制一个字都不用改。**

### 6.1 误差坐标推导（LQR 跟踪）

设参考轨迹在某标称控制 $u_k^{\text{ff}}$ 下满足同样的动力学 $r_{k+1}=Ar_k+Bu_k^{\text{ff}}$。定义误差 $e_k=x_k-r_k$、控制偏差 $\tilde u_k=u_k-u_k^{\text{ff}}$，两式相减：

$$e_{k+1} = A e_k + B\tilde u_k$$

**形式与原系统完全一致**——同样的 $A,B$！于是关于 $(x,u)$ 的跟踪问题，变成关于 $(e,\tilde u)$ 的**调节问题**，最优解 $\tilde u_k=-K_k e_k$ 用的是**完全相同的 Riccati 增益 $K_k$**。展开回原变量：

$$\underbrace{u_k}_{\text{施加}} = \underbrace{u_k^{\text{ff}}}_{\text{前馈}} - \underbrace{K_k(x_k-r_k)}_{\text{反馈修正}}$$

| 项 | 作用 | 依赖 |
|---|---|---|
| $u_k^{\text{ff}}$ | 标称控制——一切完美时它就能让系统沿参考走 | $r_k,r_{k+1},A,B$ |
| $-K_k(x_k-r_k)$ | 修正扰动、初始偏置、模型失配引起的偏差 | $Q,R$（LQR 调参） |

前馈承担主要工作（它知道轨迹要去哪），反馈只清理残差。模型完美且无扰动时反馈为零，单靠前馈即完美跟踪。

### 6.2 怎么算前馈

理想前馈满足 $r_{k+1}=Ar_k+Bu_k^{\text{ff}}$，得 $u_k^{\text{ff}}=B^+(r_{k+1}-Ar_k)$（$B^+$ 为 Moore-Penrose 伪逆）。当 $r_{k+1}-Ar_k$ 落在 $B$ 列空间内（参考"动力学上可行"）时精确。实用变通：

- **稳态前馈**：常值参考 $r$ 时 $u_{\text{ss}}=B^+(I-A)r$；
- **LQI（积分增广）**：用跟踪误差的积分增广状态，LQR 自动把前馈构建进增广增益——`lqr_explorer.html` 对电机伺服正是这样做的；
- **预瞄前馈**：整段未来参考已知时，每步用伪逆从参考动力学算 $u_k^{\text{ff}}$。

### 6.3 MPC 跟踪：只多一个向量

condensing 后的跟踪代价惩罚 $\mathbf X-\mathbf R$（$\mathbf R$ 是堆叠参考），展开后 QP 变成：

$$\min_U\ \tfrac12 U^\top H U + (F^\top x_0 + g_{\text{ref}})^\top U,\qquad g_{\text{ref}} = -2\,\mathcal B^\top\bar Q\,\mathbf R$$

**$H$ 没变，$F$ 没变，约束没变**——只是线性项多了一个 $g_{\text{ref}}$ 向量。这是关键实践洞见：**$H$ 预先分解一次，调节切到跟踪每步只是廉价的向量相加。** 而 $g_{\text{ref}}$ 把整段未来参考的影响累加进来，权重随时间距离经 $A$ 的幂衰减——这就是 MPC 内建预瞄前馈的数学体现。

> **双臂直接对应**：这正是机器人的**前馈逆动力学 + 反馈**标准架构（computed-torque 的最优控制版）。$u^{\text{ff}} = M(q)\ddot q_d + C(q,\dot q)\dot q_d + g(q)$（名义力矩，由逆动力学算出），反馈项 $-Ke$ 压住建模误差和扰动。你做双臂协调轨迹，骨架就是这个。

---

## 模块 7：计算与双臂落地——QP 求解器、IK、WBC、分层 NMPC（问题 8）

MPC 的代价是**每个采样周期解一个 QP**（LQR 是离线解一次）。能不能实时跑，取决于求解器：

- **有效集法 (active-set)**：qpOASES、DAQP——小规模、迭代少、可热启动，机电系统常用；
- **内点法 (interior-point)**：迭代数可预测，中大规模稳；
- **算子分裂 (operator splitting)**：OSQP (Stellato et al. 2020)、SCS——一阶法 (ADMM)，对大规模/稀疏/GPU 友好，机器人界现在的主流之一，可微秒级解小 QP；
- **热启动 (warm start)**：状态只走了一步，**上一周期的解几乎就是这一周期的解**，拿它初始化常省 80%+ 迭代——MPC/WBC 实时化的命门；
- **显式 MPC (explicit MPC)**：离线把所有状态的 QP 解成分区查表 (Borrelli et al.)，在线只做点定位——小问题可达 LQR 级在线开销。

### 7.1 冗余机械臂的 IK 天然是个 QP

[from_lp_to_qp_to_lqr-zh.html](from_lp_to_qp_to_lqr-zh.html) 专门有一节讲**机器人逆运动学 (IK, Inverse Kinematics) 用 QP 求解**，建议精读。$n$ 关节臂构型 $q$，正运动学 $p=f(q)$（$p\in\mathbb R^6$ 位姿）。冗余臂（$n>6$）的 IK 有无穷多解，要挑一个"最小动作/避障/避奇异"的。在 $q_0$ 处线性化 $f(q)\approx f(q_0)+J(q_0)\Delta q$（$J$ 是 $6\times n$ Jacobian），IK 写成：

$$\min_{\Delta q}\ \tfrac12\Delta q^\top W\Delta q \quad\text{s.t.}\quad J\Delta q=\Delta p,\quad q_{\min}-q_0\le\Delta q\le q_{\max}-q_0$$

$W$ 是权重（越重的关节越不爱动），盒约束强制关节限位。**这与 MPC 的 QP 结构完全相同，只是 $H$、$f$、约束编码的内容不同**（末端误差 vs 状态调节，关节限位 vs 电压限幅）。库 Mink 默认用 **DAQP**（对偶有效集），因为 IK 的 QP 小（7 自由度只有 7 变量）、约束多为盒约束、且每周期（100Hz–1kHz）热启动收益巨大。

### 7.2 人形全身控制 WBC = 每个周期解一个 QP

人形全身控制 (WBC, Whole-Body Control) 本质是一个**每个控制周期（~1kHz）求解的 QP**。一个典型的力矩级 WBC-QP 写法：

$$\min_{\ddot q,\,\tau,\,\lambda}\ \sum_i w_i\big\|J_i\ddot q + \dot J_i\dot q - \ddot x_{i,\text{des}}\big\|^2 + \text{正则项}$$

s.t.
$$
\begin{aligned}
&\text{动力学等式：}\ M(q)\ddot q + C(q,\dot q)\dot q + g(q) = S^\top\tau + J_c^\top\lambda \\
&\text{力矩限位：}\ \tau_{\min}\le\tau\le\tau_{\max} \\
&\text{摩擦锥 (friction cone)：}\ \lambda\in\mathcal K\ (\text{足/手接触力不打滑、法向非负}) \\
&\text{自碰撞/关节限位：}\ A_{\text{collision}}\ddot q \le b_{\text{collision}}
\end{aligned}
$$

- **决策变量**：关节加速度 $\ddot q$、关节力矩 $\tau$、接触力 $\lambda$；
- **目标**：多个加权任务（双臂末端跟踪、质心、姿态…）的二次误差之和——这是 QP 的 $\frac12 x^\top Hx+f^\top x$；
- **等式约束**：刚体动力学方程（牛顿-欧拉），把加速度、力矩、接触力绑在一起；
- **不等式约束**：力矩饱和、摩擦锥（线性化成多面锥即变成线性不等式）、自碰撞、关节限位。

**这就是本课 QP-MPC 的同一套数学，只是变量换成了机器人的。** 工程落地的关键就是 **OSQP / qpOASES + 热启动**：上一周期的 $(\ddot q,\tau,\lambda)$ 拿来初始化这一周期。

### 7.3 分层 NMPC + WBC

WBC 是"此刻"的瞬时优化，**没有向前预测**。给它加上"向前预测 $N$ 步"就是**全身 MPC (whole-body MPC)** / **非线性 MPC (NMPC)**——这是前沿。实践中常用**分层架构**：

- **上层 NMPC（慢、~50–200Hz）**：在简化模型（如质心动力学 SRBD、单刚体）上做几百毫秒到几秒的预测，规划步态/质心轨迹/接触时序，输出参考给下层；
- **下层 WBC-QP（快、~1kHz）**：在全阶刚体模型上跟踪上层参考，实时分配力矩与接触力，处理所有硬约束。

这恰好就是模块 6 的"前馈（上层 NMPC 给的参考/名义力矩）+ 反馈（下层 WBC 实时修正）"在双臂/人形上的展开。NMPC 比 WBC 多的那层"预测"，正是把本课的 receding horizon 思想叠加上去。

---

## QP-MPC 在九大问题上的定位

| 问题 | QP-MPC |
|---|---|
| 3 约束 | **核心优势**，硬约束进优化，无需抗饱和 ✅✅ |
| 2 惯性 | 预测时域 + 预瞄前馈，最适合大惯性 ✅ |
| 9 权衡 | 代价权重 $Q,R$ 显式编码 ✅ |
| 1 量测 | 需上游独立估计器（Kalman/MHE）⚠️ |
| 8 计算 | **代价所在**：每步解 QP，靠求解器 + 热启动 ⚠️ |
| 6 非线性 | **仍假设线性模型** ❌ → Lesson 8 NMPC |

---

## 动手任务（在 servo_qp_mpc 里）

1. 把 $V_{\max}$、$I_{\max}$ 调紧，看 QP-MPC（青）和饱和 LQR（橙）如何分道扬镳——**亲眼看约束最优 vs 盲目饱和的结构差异**，并盯住 Active bounds 读数从 0 跳起。
2. 调预测时域 $N$（3→30）：太短看不到未来、性能差且可能不稳；够长才有预瞄优势，但 QP 维数 $N\cdot m$ 变大，**看 QP time 读数随 $N$ 上升，体会 horizon = 性能 vs 计算 的权衡**。
3. 放松约束到很宽，看 QP-MPC 曲线**回归到和 LQR 重合**、Active bounds 恒为 0——验证"约束不激活时 MPC = LQR"。
4. 切换参考为 Square / Sine，观察位置图上**青色虚线的预测时域**如何在拐点之前就开始规划——这就是预瞄前馈在干活。

---

**Lesson 7 完。** MPC = 用模型预测 + condensing 成 QP（$H$ 离线、$f$ 在线）+ 滚动时域 + 硬约束进优化。它是 LQR 的"带约束、会预测"的升级版，无需抗饱和，且和你的 WBC-QP、IK-QP **完全同源**——区别只在 $H,f$ 和约束编码了什么，求解器不在乎。唯一剩下的盲区：**它假设模型线性。**

**Lesson 8** 是终点也是你双臂的主战场——**非线性 MPC / iLQR / DDP**：当 $x_{k+1}=f(x_k,u_k)$ 非线性（机器人动力学、接触）时三根支柱如何崩塌、DDP/iLQR 如何"沿轨迹反复线性化 + LQR 扫描"、SQP、实时迭代 (RTI, Real-Time Iteration)，以及它在足式/人形机器人上的真实应用。

要**继续 Lesson 8** 吗？
