# Lesson 4：LQR / LQI——从"调参"到"最优"

📂 本课页面（中文版优先）
- 🧮 [lqr_explorer-zh.html](../lqr_explorer-zh.html) —— 主交互器：调 Q/R 权重而非增益，CARE 求解器返回最优 $K$，可叠加 PID 对比
- 🧠 [bellman_to_lqr-zh.html](../bellman_to_lqr-zh.html) —— 动态规划如何导出 Riccati（含 1 维手算例子）
- ⚖️ [care_vs_dare-zh.html](../care_vs_dare-zh.html) —— 连续 vs 离散 Riccati，实战该用哪个

Lesson 3 末尾的痛点：极点配置（pole placement）让你**能**把极点放到任意位置，但"放哪儿最好"它答不了。LQR 的思想跳跃就在这里——**别再问"放哪个极点"，改问"我在意什么"，让数学算出最优的 $K$。** 这是从*调参*到*优化*的范式转变。

本课分 8 个模块讲。前 6 个是核心链条（思想 → 解的形式 → HJB 推导 → 稳定裕度 → LQI → CARE/DARE），后 2 个是交互器实操与九大问题定位。

---

## 模块 1：核心思想——声明代价，而非指定增益

LQR（线性二次型调节器 Linear Quadratic Regulator）要你做的，不是去拨 $K_p, K_d$ 或极点位置，而是写下一个**二次型代价函数（quadratic cost function）**：

$$J = \int_0^\infty \big(\underbrace{x^\top Q\, x}_{\text{状态误差代价}} + \underbrace{u^\top R\, u}_{\text{控制能耗代价}}\big)\,dt$$

然后 LQR 找出使 $J$ 最小的控制 $u(t)$。每个符号的意思：

- **$Q \succeq 0$（状态权重矩阵 state weighting matrix，半正定）**：你有多在意各个状态偏离零。$Q$ 的第 $i$ 个对角元越大 = 越不容忍状态 $x_i$ 有误差 = 控制器越使劲压它。
- **$R \succ 0$（控制权重矩阵 control weighting matrix，正定）**：你有多心疼控制能耗。$R$ 越大 = 越省着用 $u$ = 控制越温柔、越慢。
- **比值 $Q/R$ 决定激进程度**：这是 Lesson 0 问题 9（多目标权衡）**最优雅的编码**。你不设计折中，你**声明优先级**，Riccati 还你最优折中。

为什么是**二次型**而不是别的形式？两个理由叠加：一是数学上二次型可微、凸、有唯一极小，能解出闭式（模块 3 会看到值函数始终保持二次型）；二是工程上"误差平方"和"能耗平方"分别对应了"偏差越大越要命"（惩罚加速）和"功率 $\propto u^2$"的物理直觉。它把含糊的"又快又稳又省电"翻译成一组可调的权重数字。

> **这就是 [lqr_explorer-zh.html](../lqr_explorer-zh.html) 里没有增益滑块、只有 Q/R 滑块的原因**。你调的是"在意什么"，$K$ 是算出来的。

---

## 模块 2：解的形式与 Riccati 方程

惊人的结果：这个无穷维的最优控制问题，最优解居然是一个**简单的线性状态反馈（linear state feedback）**：

$$\boxed{u = -Kx,\qquad K = R^{-1}B^\top P}$$

其中 $P=P^\top\succeq 0$ 是**连续时间代数 Riccati 方程（CARE, Continuous-time Algebraic Riccati Equation）** 的解：

$$A^\top P + PA - PBR^{-1}B^\top P + Q = 0$$

意思拆解：
- **$P$ 是"代价矩阵（cost matrix）"**：从状态 $x$ 出发到未来，最小可能的总代价就是 $V(x)=x^\top P x$（下个模块严格证明）。
- **$K=R^{-1}B^\top P$**：把这个最优代价的梯度信息转成反馈增益。
- 求出 $K$ 后，闭环还是 $\dot x=(A-BK)x$ ——**和极点配置形式完全一样**，区别是这个 $K$ 是**最优**的，它隐含的闭环极点是代价最优的位置，你不用自己猜。

CARE 方程里那个二次项 $-PBR^{-1}B^\top P$ 是它"非线性"的根源（关于 $P$ 是二次的，所以叫 Riccati）。这也是为什么不能像解线性方程那样一步求出 $P$，而要迭代（见模块 7 的交互器内部实现）。

> [lqr_explorer-zh.html](../lqr_explorer-zh.html) 内部就是在线解这个 CARE。你拖 Q/R，它实时解出 $P$ 和 $K$，并把 4 个增益 $k_\theta, k_\omega, k_i, k_\int$ 显示在 "Optimal Gains K" 面板里。

---

## 模块 3：从 Bellman / HJB 导出 Riccati（完整推导，为什么是这个方程）

打开 [bellman_to_lqr-zh.html](../bellman_to_lqr-zh.html)。这一节回答"Riccati 方程到底从哪冒出来的"——这是本课最该慢读的部分。

### 3.1 Bellman 最优性原理（principle of optimality）

理查德·贝尔曼（Richard Bellman, 1957）的想法：

> **一条最优轨迹的尾段，对于从该尾段起始的子问题来说，本身就是最优的。**

这意味着你不必同时求解全部 $u_0,\dots,u_{N-1}$，可以**沿时间反向**一次解一步。定义**值函数（value function / cost-to-go）** $V(x)$ = 从状态 $x$ 出发的最小未来代价。在连续时间下它满足 **Hamilton-Jacobi-Bellman（HJB）方程**：

$$0 = \min_u \Big[ \underbrace{x^\top Q x + u^\top R u}_{\text{瞬时阶段代价}} + \underbrace{\nabla V(x)^\top (Ax+Bu)}_{\text{值函数沿轨迹的变化率}}\Big]$$

直觉：最优控制要让"现在付的代价 + 值函数下降的速度"之和最小。$\nabla V^\top(Ax+Bu)$ 就是 $\dot V = \tfrac{d}{dt}V(x(t))$。

### 3.2 关键技巧：二次型拟设（ansatz $V=x^\top Px$）

猜 $V(x)=x^\top P x$，其中 $P=P^\top\succeq 0$。则梯度 $\nabla V(x) = 2Px$。代入 HJB 中括号：

$$H(x,u) = x^\top Q x + u^\top R u + 2x^\top P (Ax+Bu)$$

### 3.3 对 $u$ 求极小（令导数为零）

$H$ 关于 $u$ 是凸二次（$R\succ 0$），令 $\partial H/\partial u = 0$：

$$\frac{\partial H}{\partial u} = 2Ru + 2B^\top P x = 0 \;\Longrightarrow\; u^* = -R^{-1}B^\top P\, x$$

这一步就**已经**给出了最优控制的线性反馈形式 $u^*=-Kx$，其中 $K=R^{-1}B^\top P$——和模块 2 的盒子完全一致。

### 3.4 回代——"二次型自我封闭"的奇迹

把 $u^*=-R^{-1}B^\top P x$ 代回 $H$。先算控制能耗项：

$$u^{*\top}R\,u^* = (R^{-1}B^\top P x)^\top R (R^{-1}B^\top P x) = x^\top PB R^{-1}B^\top P\, x$$

再算耦合项 $2x^\top P B u^* = -2x^\top P B R^{-1}B^\top P\, x$。三项相加：

$$x^\top Q x + x^\top PBR^{-1}B^\top P x + 2x^\top PA x - 2x^\top PBR^{-1}B^\top P x = 0$$

注意 $2x^\top PA x = x^\top(A^\top P + PA)x$（因为 $P$ 对称）。合并那两个 $PBR^{-1}B^\top P$ 项（$+1-2=-1$ 倍）：

$$x^\top\Big(A^\top P + PA - PBR^{-1}B^\top P + Q\Big)x = 0$$

**这对任意 $x$ 都成立**，所以括号里那个对称矩阵必须为零——这正是 CARE：

$$\boxed{A^\top P + PA - PBR^{-1}B^\top P + Q = 0}$$

奇迹在于：代入二次型拟设后，**所有项都还是 $x$ 的二次型**，没有冒出三次、四次或非多项式项。值函数的二次结构在 HJB 里"自我封闭"了。

> 这就是 LQR 漂亮的根源：**线性动态 + 二次代价 → 值函数永远保持二次型 → 最优控制永远是线性反馈。** 这个性质是后面 Lesson 7 把 MPC condensing 成 QP、Lesson 8 iLQR 的根。记住它。

### 3.5 离散时间镜像 + 一个能手算的 1 维例子

同样的逻辑在离散时间下走一遍，得到**离散时间 Riccati 递推（discrete-time Riccati recurrence）**：

$$P_k = Q + A^\top P_{k+1} A - A^\top P_{k+1} B (R + B^\top P_{k+1} B)^{-1} B^\top P_{k+1} A$$

从终端 $P_N=Q_f$ 反向推到 $P_0$，每步增益 $K_k = (R+B^\top P_{k+1}B)^{-1}B^\top P_{k+1}A$。

**1 维例子（亲手算一遍就懂了）**：取标量系统 $x_{k+1}=x_k+u_k$，代价 $J = x_N^2 + \sum_{k=0}^{N-1}(x_k^2+u_k^2)$，时域 $N=3$。反向递推（这里 $A=B=Q=R=Q_f=1$）：

- **$k=3$（终端）**：$V_3(x)=x^2$，即 $P_3=1$。
- **$k=2$**：$V_2(x)=\min_u[x^2+u^2+(x+u)^2]$。求导 $2u+2(x+u)=0\Rightarrow u=-x/2$，代回得 $V_2=\tfrac32 x^2$，即 $P_2=\tfrac32$，$K_2=\tfrac12$。
- **$k=1$**：$V_1(x)=\min_u[x^2+u^2+\tfrac32(x+u)^2]$。求导 $2u+3(x+u)=0\Rightarrow u=-\tfrac35 x$，代回得 $V_1=\tfrac85 x^2$，即 $P_1=\tfrac85$，$K_1=\tfrac35$。
- **$k=0$**：$V_0(x)=\min_u[x^2+u^2+\tfrac85(x+u)^2]$。求导 $2u+\tfrac{16}5(x+u)=0\Rightarrow u=-\tfrac{8}{13}x$，即 $K_0=\tfrac{8}{13}$。

所以每一步的最优策略都是**线性反馈** $u_k=-K_k x_k$，增益序列 $K_0=\tfrac{8}{13}\approx0.615,\ K_1=\tfrac35=0.6,\ K_2=\tfrac12=0.5$。这些就是 **Riccati 增益**——而我们只是反向手算出来的。把 $N$ 加大，你会看到 $K_k$ 从终端的 $0.5$ 收敛到一个稳态值——那个稳态值正是无穷时域 DARE 的解。$N\to\infty$ 时递推收敛成代数方程，就是模块 6 的 DARE/CARE。

---

## 模块 4：自带稳定裕度——LQR 为什么"安全"

这是 LQR 当年击败极点配置、被阿波罗采用的关键卖点，也呼应 Lesson 0 问题 7（稳定性）：

> **任何 LQR 设计（不论你怎么选 Q、R）都自动保证：每个输入通道至少 60° 相位裕度（phase margin）、∞ 幅值裕度（gain margin）——增益可放大到无穷不失稳，缩小到 0.5 倍仍稳。**

而且**最优代价 $V(x)=x^\top Px$ 本身就是一个 Lyapunov 函数**。验证：在闭环 $\dot x=(A-BK)x$ 下，

$$\dot V = x^\top\big[(A-BK)^\top P + P(A-BK)\big]x$$

把 CARE 改写（代入 $K=R^{-1}B^\top P$）可证 $(A-BK)^\top P + P(A-BK) = -(Q + K^\top R K) \preceq 0$，所以只要 $Q+K^\top RK\succ 0$（通常成立），就有 $\dot V<0$。这就是控制理论里最优雅的结果之一：**最优性自动蕴含稳定性**，你不用额外验证。

对比极点配置：你可以把极点放到任意位置，但**没有任何裕度保证**，激进的配置可能对模型误差极其脆弱。LQR 把"稳健"免费送给你。

> **注意——这个保证只对全状态反馈 $u=-Kx$ 成立。** 一旦你用观测器估计 $\hat x$ 代替 $x$（Lesson 5），著名的 **Doyle 1978 反例（"Guaranteed Margins for LQG Regulators", IEEE TAC）** 说明 LQG（LQR + Kalman 滤波器）的裕度可能**任意差**——他构造了一个例子，其相位裕度可以被推到任意接近 0。补救办法是 **LTR（Loop Transfer Recovery，回路传递恢复）**：通过故意把 Kalman 滤波器的过程噪声调大（让观测器变快、变"激进"），让 LQG 回路的频率响应重新逼近全状态 LQR 的回路，从而"找回"那些裕度。代价是放大了量测噪声敏感性。这又是分离原理（separation principle）隐患的一个化身，Lesson 5 细讲。

---

## 模块 5：LQI——加积分实现无差跟踪与抗扰

纯 LQR 是**调节器（regulator）**：把状态推到零。但你的电机要跟到指定角度、要抗住负载扰动——需要**积分作用**（回到 Lesson 0 问题 5 的内模原理 internal model principle）。

做法是**状态增广（state augmentation）**：把"输出误差的积分" $x_I=\int(r-y)\,dt$ 添加为一个新状态。设原系统 $\dot x = Ax+Bu$、输出 $y=Cx$，则增广系统的矩阵为：

$$\frac{d}{dt}\begin{bmatrix} x \\ x_I\end{bmatrix}
= \underbrace{\begin{bmatrix} A & 0 \\ -C & 0\end{bmatrix}}_{A_{\text{aug}}}\begin{bmatrix} x \\ x_I\end{bmatrix}
+ \underbrace{\begin{bmatrix} B \\ 0\end{bmatrix}}_{B_{\text{aug}}}u
+ \begin{bmatrix}0\\ I\end{bmatrix}r$$

直观读 $A_{\text{aug}}$：左下块 $-C$ 表示"新状态 $x_I$ 的导数 = $-y = -(r$ 之外的输出$)$"，即 $\dot x_I = r - y$（参考 $r$ 通过最右那项进入）。对这个增广系统跑 LQR，得到的反馈

$$u = -\begin{bmatrix} K_x & K_I\end{bmatrix}\begin{bmatrix} x\\ x_I\end{bmatrix} = -K_x x - K_I x_I$$

里就自动含一项 $-K_I x_I$——**这就是 LQI（Linear Quadratic Integral）**。它无差跟踪常值参考、抑制常值扰动，原理和 PID 的积分项一致，但 $K_I$ 是**和其他增益一起被 Riccati 最优地协调出来的**，而不是手工拧的。

> [lqr_explorer-zh.html](../lqr_explorer-zh.html) 用的就是 **3 阶电机 + 1 个积分状态 = 4 阶 LQI**。它的状态向量是 $x=[\theta,\ \omega,\ i,\ \int e]$（角度、角速度、电枢电流、误差积分），对应交互器里的具体增广矩阵：
>
> $$A_{\text{aug}}=\begin{bmatrix} 0 & 1 & 0 & 0\\ 0 & -B/J & K_t/J & 0\\ 0 & -K_t/L & -R/L & 0\\ -1 & 0 & 0 & 0\end{bmatrix},\qquad B_{\text{aug}}=\begin{bmatrix} 0\\ 0\\ 1/L\\ 0\end{bmatrix}$$
>
> 注意 $A_{\text{aug}}$ 的中间 $2\times2$ 块就是电机的电气-机械耦合（反电动势 $-K_t/L$、转矩常数 $K_t/J$），最后一行 $[-1,0,0,0]$ 就是 $\dot x_I = -\theta$（参考归一化后）。代价矩阵 $Q=\mathrm{diag}(q_\theta, q_\omega, q_i, q_\int)$，恰好对应交互器里 4 个 $q$ 滑块。

---

## 模块 6：CARE vs DARE——实战该用哪个

打开 [care_vs_dare-zh.html](../care_vs_dare-zh.html)。两者是同一个 LQR 问题的稳态解，唯一区别是时域（连续 vs 离散）。并列摆出来对比最清楚：

| | **CARE（连续）** | **DARE（离散）** |
|---|---|---|
| 代价 | $J=\int (x^\top Qx + u^\top Ru)\,dt$ | $J=\sum (x_k^\top Q x_k + u_k^\top R u_k)$ |
| 动态 | $\dot x = Ax+Bu$ | $x_{k+1}=A_d x_k + B_d u_k$ |
| Riccati | $A^\top P + PA - PBR^{-1}B^\top P + Q = 0$ | $P = A_d^\top P A_d - A_d^\top P B_d(R+B_d^\top P B_d)^{-1}B_d^\top P A_d + Q$ |
| 增益 | $K = R^{-1}B^\top P$ | $K = (R + B_d^\top P B_d)^{-1}B_d^\top P A_d$ |

**为什么形式不同？** 离散下 Bellman 要"向前看一步"，下一状态 $x_{k+1}=A_d x+B_d u$ 在碰到代价矩阵 $P$ **之前**先过了一次 $A_d$，于是冒出 $A_d^\top P A_d$ 和增益里的那个 $A_d$；控制能耗分母里的 $B_d^\top P B_d$ 也是因为"控制影响下一状态、下一状态再经 $P$ 产生代价"。连续下取 $\Delta t\to0$ 的瞬时变化率，没有"向前一步"这回事，所以这些项都不出现。

**$\Delta t\to0$ 连接**：用前向 Euler 离散 $A_d\approx I+A\Delta t$、$B_d\approx B\Delta t$ 代入 DARE，逐阶展开：

- $A_d^\top P A_d \approx P + (A^\top P + PA)\Delta t + O(\Delta t^2)$ —— $O(1)$ 的 $P$ 与左边 DARE 的 $P$ 抵消，剩 $A^\top P+PA$；
- $B_d^\top P B_d \approx \Delta t^2\, B^\top P B$ —— 相对 $R$ 是高阶小量，于是 $(R+B_d^\top PB_d)^{-1}\to R^{-1}$；
- 反馈路径 $B_d^\top P A_d$ 里的 $A_d\to I$，于是 $B^\top P A_d\to B^\top P$。

三者合起来，DARE 增益 $K_{\text{dare}}\to R^{-1}B^\top P = K_{\text{care}}$，DARE 退化成 CARE。

**实战结论（文档的核心建议）**：**用 DARE。** 因为所有真实控制器都是数字的、按固定采样率运行的——单片机、DSP、FPGA。被控对象（电机、机器人）是连续的物理系统，但控制器是"采样、计算、施加、重复"的离散算法。你把对象模型离散化（ZOH 零阶保持），在离散矩阵上解 DARE，得到的增益才和硬件实际所做之事匹配。$T_s$ 不够小时，用 CARE 算的连续增益直接丢进数字回路会**高估稳定裕度**，可能失稳。

CARE 仍在三种场景重要：(1) **学术分析**——连续时间证明更简洁（Hamilton 矩阵特征值、裕度保证、无源性论证）；(2) **仿真与教学**——把电机 + 控制器都用连续时间 ODE 一起仿真很自然（[lqr_explorer-zh.html](../lqr_explorer-zh.html) 正是如此）；(3) **先设计后离散化**——在直觉更好把握的连续时间里设计（带宽、阻尼比），再把 $K$ 离散化实现。本项目里 `servo_qp_mpc.py` 用 DARE（1ms ZOH，以 DARE 的 $P$ 作终端代价），`lqr_explorer.html` 用 CARE（教学清晰，配 RK4 一起跑）。

> **双臂映射**：你的 WBC/MPC 跑在 1kHz 左右，$T_s=1$ms。关节柔性模态频率可能上百 Hz，采样不算特别富裕，所以离散化要认真——直接用 DARE / 离散模型设计，别偷懒用连续增益。

---

## 模块 7：在 lqr_explorer 里——交互器到底在算什么

[lqr_explorer-zh.html](../lqr_explorer-zh.html) 是把上面 6 个模块全部"跑起来"的地方。逐块拆解它的界面与内部实现：

### 7.1 你能调的——Q/R 滑块（没有增益滑块）

左侧 **"LQR Cost Weights"** 面板有 5 个滑块，全部对数映射（log-mapped）：

| 滑块 | 物理含义 | 范围 |
|---|---|---|
| $q_\theta$ | 角度误差惩罚（越大越快压角度误差） | $0.1\sim1000$ |
| $q_\omega$ | 角速度惩罚（越大阻尼越足、越不愿冲） | $0.01\sim100$ |
| $q_i$ | 电枢电流惩罚（约束峰值电流） | $0\sim10$ |
| $q_\int$ | 误差积分惩罚（越大积分作用越猛、消差越快） | $0.1\sim1000$ |
| $R$ | 控制能耗（电压）惩罚（越大越温柔越慢） | $0.001\sim10$ |

它们填进 $Q=\mathrm{diag}(q_\theta,q_\omega,q_i,q_\int)$ 和标量 $R$。**你拨的是"在意什么"，不是增益。**

### 7.2 CARE 求解器——Newton-Kleinman 迭代（不是直接解二次方程）

交互器的 `solveCARE()` 没有把 CARE 当二次矩阵方程硬解，而是用 **Newton-Kleinman 迭代**（把牛顿法用在 Riccati 上），每步把一个二次方程降成一个线性的 **Lyapunov 方程（Lyapunov equation）**：

1. **猜**一个能镇定的初始 $K_0$（从一组已知好用的基准增益 $K=[10,1,0.05,-6]$ 按 $\sqrt{Q/R}$ 缩放而来，并做 Hurwitz 检验，不稳就减半阻尼）。
2. **构造**闭环 $A_{cl}=A-BK_i$。
3. **解 Lyapunov 方程** $A_{cl}^\top P_{i+1} + P_{i+1}A_{cl} = -(Q + K_i^\top R K_i)$ 求 $P_{i+1}$（交互器用特征分解法，奇异时退化到 Kronecker 积法）。
4. **更新增益** $K_{i+1}=R^{-1}B^\top P_{i+1}$。
5. 若 $K_{i+1}$ 不镇定就取部分步长（阻尼）；当 $\|K_{i+1}-K_i\|<10^{-7}$ 时停止。接近解时二次收敛。

求出的 4 个增益实时显示在 **"Optimal Gains K"** 面板：$k_\theta, k_\omega, k_i, k_\int$。交互器还贴心标注了它们与 PID 的对应直觉：$k_\theta\approx K_p$、$k_\omega\approx K_d$、$k_i\approx$ 电流内环、$k_\int\approx K_i$（注意 $k_\int<0$，因为 $\int e=\int(r-\theta)\,dt$）。CARE 万一数值失败，它会退到一组按 $Q/R$ 缩放的启发式 fallback 增益，保证界面不崩。

### 7.3 $k_\theta\cdot r$ 前馈（feedforward）——为什么响应不慢吞吞

纯调节律 $u=-Kx$ 只会把状态推向零，跟踪非零参考会有静差/迟滞。交互器在控制律里加了一项参考前馈，仿真核心写作

$$V_c = k_\theta\, r - (k_\theta\,\theta + k_\omega\,\omega + k_i\, i + k_\int \textstyle\int e)$$

那个 $k_\theta\cdot r$ 把参考直接喂进控制空间，作用类似 PID 的 $K_p\, r$，让响应不必等积分项慢慢爬升就能快速起步。电压再经 $\pm V_{\max}$ 饱和限幅（带饱和时冻结积分以做抗饱和 anti-windup）。

### 7.4 预设（presets）——6 个场景，对照感受 Q/R

底部 **"Presets"** 有 6 个按钮，全部用同一台默认电机（$R{=}4\,\Omega, L{=}0.02\,\mathrm H, K_t{=}0.06, J{=}0.002, B{=}2\!\times\!10^{-4}, V_{\max}{=}12\mathrm V$），只改 Q/R：

| 预设 | $q_\theta$ | $q_\omega$ | $q_i$ | $q_\int$ | $R$ | 想让你看到的 |
|---|---|---|---|---|---|---|
| **Balanced**（平衡） | 100 | 1 | 0.1 | 100 | 0.1 | 默认折中基准 |
| **Cheap Control**（廉价控制） | 100 | 1 | 0.1 | 10 | 0.01 | $R$ 极小 → 不心疼电压 → 又快又猛 |
| **Expensive Ctrl**（昂贵控制） | 100 | 1 | 0.1 | 10 | 5 | $R$ 大 → 省电 → 温柔变慢 |
| **Position Focus**（位置优先） | 500 | 0.1 | 0.1 | 10 | 0.1 | $q_\theta$ 大、$q_\omega$ 小 → 死磕角度、不顾阻尼 |
| **Heavy Damping**（重阻尼） | 100 | 20 | 0.1 | 10 | 0.1 | $q_\omega$ 大 → 阻尼足、几乎无超调 |
| **Fast Integrator**（快积分） | 100 | 1 | 0.1 | 100 | 0.1 | $q_\int$ 大 → 积分猛、消差快 |

**对比 Cheap vs Expensive Control 两个预设是体会 $Q/R$ 比值最直接的方式**：除了 $R$ 从 0.01 跳到 5，其它完全相同，但响应从"猛冲"变成"慢爬"。

### 7.5 PID 叠加对比（PID overlay）——"手调"对决"最优"

勾选 **"Overlay PID response"** 会展开 $K_p, K_d, K_i$ 三个滑块（默认 $10,1,6$），用同一台电机、同一个阶跃跑一条 PID 曲线（金色虚线），叠在 LQR 曲线（青绿色）上。这让你**直观看到"手工调的 PID"和"数学最优的 LQI"的差距**——通常 LQR 在超调/能耗的折中上更干净，因为它的增益是被 Riccati 协调出来的，而不是三个旋钮各调各的。

### 7.6 读数与极点-零点图

右侧上图是阶跃响应（角度 $\theta$ 青绿、电压 $V$ 橙色、饱和点粉色），下图是 s 平面：青绿 × 是闭环极点 $A-BK$ 的特征值（你没指定它们，LQR 把它们放到了代价最优的位置），灰 × 是电机开环极点（含 $s=0$ 的机械积分极点），橙 ○ 是"等效补偿器零点"（交互器把 LQI 反推成一个从误差到控制的等效 $C(s)$，看它更像 PD（实轴零点）还是 PI）。**"Performance"** 面板给出 $\zeta_{\text{eff}}, \omega_{n,\text{eff}}$、超调、调节时间、稳态误差、能耗 $\int u^2\,dt$。底部 insight 栏会根据当前工作点动态提示（超调过大→加 $q_\omega$；太慢→加 $q_\theta$ 或减 $R$；有静差→加 $q_\int$；饱和→加 $R$ 或 $V_{\max}$）。

---

## 模块 8：LQR 在九大问题上的定位 + 双臂关联

| 问题 | LQR 怎么处理 |
|---|---|
| 2 惯性 | Riccati 自动给出最优阻尼 ✅ |
| 5 扰动 | LQI 积分增广 ✅（常值扰动） |
| 7 稳定性 | 自带 60°/∞ 裕度，最优 = Lyapunov ✅ |
| 9 权衡 | Q/R 是最优雅的编码 ✅ |
| 1 量测 | **假设全状态可测** ❌ → 需 Kalman（Lesson 5） |
| 3 约束 | **完全不管** ❌ → 撞饱和就破坏最优性 → 需 MPC（Lesson 7） |
| 6 非线性 | 仅工作点附近 ❌ → 需增益调度 / NMPC |

> **双臂关联**：双臂在工作点线性化后，LQR 能**一次性、自动地协调全部 28 个状态**——这正是 PID 做不到、而你的耦合系统需要的。机器人里大量"全身控制（WBC）"的二次代价、阻抗控制（impedance control）的刚度/阻尼矩阵设计，思想都源自 LQR 的 Q/R 加权：你声明"在意末端位置 vs 在意关节力矩"的相对权重，让优化还你协调。但 LQR 的两个致命盲区——**约束**（力矩/关节限位）和**只测得到关节角**——直接指向接下来两课：Lesson 5 观测器、Lesson 7 MPC。

---

## 动手任务（在 lqr_explorer-zh 里）

1. 固定 $R$，把 $q_\theta$ 调大 → 看 $k_\theta$ 变大、响应变快、电压 $V$ 变猛。再把 $R$ 调大 → 看控制变温柔变慢。**亲手感受 $Q/R$ 比值就是激进度旋钮**。点 **Cheap Control** 和 **Expensive Ctrl** 两个预设来回切，是最快的体会方式。
2. 打开 **PID 叠加**，调一组你觉得不错的 PID（金色），再让 LQR 自动出解（青绿），对比两条曲线——体会"最优"长什么样，看 LQR 是否用更少超调/能耗达到同样速度。
3. 注意看 s 平面里的闭环极点：你没有指定极点，但 LQR 把它们放到了代价最优的位置。对比 Lesson 3 你手动配置的感觉——同一组极点，一个靠猜，一个靠声明代价算出来。
4. 选 **Heavy Damping**，把 $q_\omega$ 从 20 慢慢拉回 1，看超调如何从"几乎为零"长出来——这就是 $q_\omega$（速度惩罚）等价于"加阻尼"的可视化。
5. （进阶）用 1 维例子手算模块 3.5 的 Riccati 递推，取不同的 $N$，看 $K_k$ 如何从终端的 $0.5$ 收敛到稳态——再回交互器对照，体会"有限时域递推 → 稳态代数方程"的极限过程。

---

**Lesson 4 完。** LQR = 线性 + 二次代价 → 通过 HJB + 二次型拟设导出 CARE → 最优线性反馈 $u=-R^{-1}B^\top P\,x$ + 自带 60°/∞ 稳定裕度（全状态下，Doyle 反例提醒观测器会毁掉它，LTR 来补救），且通过状态增广（LQI）处理跟踪/抗扰。实战记住：硬件是数字的，设计用 DARE。它的两个盲区（全状态假设、无约束）是后续课程的驱动力。

**Lesson 5** 补上最大的现实裂缝：**观测器与卡尔曼滤波 + 分离原理**。你只有编码器（测 $\theta$），测不到 $\dot\theta$、电流、接触力——怎么估出全状态喂给 $u=-K\hat x$？为什么估计和控制能（在线性下）独立设计？分离原理又在哪些情况下崩掉（这对你的约束 + 非线性双臂极其关键，也是模块 4 那个 Doyle 反例的正题）？

要**继续 Lesson 5** 吗？
