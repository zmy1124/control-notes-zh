# 从贝尔曼到 LQR：动态规划与 Riccati 递推

**一个 1950 年代关于"最优剩余路径"的想法如何直接通向 LQR 的核心——以及为什么 Riccati 方程并非凭空而来。**

---

## 1. 我们要解决的问题

你有一个系统。在每个时间步 $k$，它有一个状态 $x_k$（一个向量）。你施加一个控制 $u_k$。系统按照某个已知的动力学演化：

$$x_{k+1} = f(x_k, u_k)$$

你还有一个随时间累积的代价函数。在每一步你支付 $\ell(x_k, u_k)$（"阶段代价"，stage cost），在最后一步 $N$ 你支付一个终端代价（terminal cost）$V_f(x_N)$。总代价：

$$J = V_f(x_N) + \sum_{k=0}^{N-1} \ell(x_k, u_k)$$

你的任务：挑选使 $J$ 最小化的控制序列 $u_0, u_1, \ldots, u_{N-1}$。

如果你试图用蛮力来解决这个问题——同时对全部 $N$ 个控制向量进行联合优化——问题的规模会随时域（horizon）呈组合式增长。对于连续的状态空间和控制空间，你面对的是一个高维非线性优化。这正是贝尔曼（Bellman）登场的地方。

---

## 2. 贝尔曼最优性原理

理查德·贝尔曼（Richard Bellman, 1957）陈述了一个看似简单得令人难以置信的想法：

> **"一个最优策略具有这样的性质：无论初始状态和初始决策是什么，剩余的决策对于由第一个决策所产生的状态而言，都必须构成一个最优策略。"**

用大白话说：**一条最优轨迹的尾段，对于从该尾段起始的子问题来说,本身就是最优的。**

为什么这如此强大？它意味着你不需要同时求解全部 $u_0, \ldots, u_{N-1}$。你可以**沿时间反向**求解，一次一步。

把**值函数**（value function）$V_k(x)$ 定义为从时刻 $k$、状态 $x$ 出发的最小未来代价（cost-to-go）：

$$V_k(x) = \min_{u_k, \ldots, u_{N-1}} \left[ V_f(x_N) + \sum_{i=k}^{N-1} \ell(x_i, u_i) \right]$$

贝尔曼原理（Bellman principle）给了我们一个递推关系。在时刻 $k$，$u_k$ 的最优选择必须权衡：
1. 即时代价 $\ell(x_k, u_k)$
2. 从我们落脚的任何位置出发的最优未来代价：$V_{k+1}(x_{k+1})$

这就是**贝尔曼方程**（Bellman equation）：

$$V_k(x) = \min_u \Big[ \ell(x, u) + V_{k+1}\big(f(x, u)\big) \Big]$$

边界条件为 $V_N(x) = V_f(x)$。

你从末端（$k = N$）开始，反向推进。在每一步你只需对 $u$ 求解一个**单步**优化——未来已经被 $V_{k+1}$ 所概括。这就是动态规划（dynamic programming）：把一个多步问题分解为一系列单步问题。

### 一个具体的一维例子（用来体会这个递推）

假设 $x_{k+1} = x_k + u_k$（简单积分器），代价为：

$$J = x_N^2 + \sum_{k=0}^{N-1} (x_k^2 + u_k^2)$$

时域 $N = 3$。我们反向求解。

**第 $k=3$ 步（终端）：** $V_3(x) = x^2$

**第 $k=2$ 步：**
$$V_2(x) = \min_u \big[ x^2 + u^2 + V_3(x+u) \big] = \min_u \big[ x^2 + u^2 + (x+u)^2 \big]$$

对 $u$ 求导并令其为零：$2u + 2(x+u) = 0 \Rightarrow u = -x/2$。代回：

$$V_2(x) = x^2 + (x/2)^2 + (x - x/2)^2 = x^2 + x^2/4 + x^2/4 = \tfrac{3}{2}x^2$$

**第 $k=1$ 步：**
$$V_1(x) = \min_u \big[ x^2 + u^2 + \tfrac{3}{2}(x+u)^2 \big]$$

求导：$2u + 3(x+u) = 0 \Rightarrow u = -\tfrac{3}{5}x$。于是：

$$V_1(x) = x^2 + \tfrac{9}{25}x^2 + \tfrac{3}{2}(\tfrac{2}{5}x)^2 = x^2\big(1 + \tfrac{9}{25} + \tfrac{6}{25}\big) = \tfrac{8}{5}x^2$$

**第 $k=0$ 步：**
$$V_0(x) = \min_u \big[ x^2 + u^2 + \tfrac{8}{5}(x+u)^2 \big]$$

求导：$2u + \tfrac{16}{5}(x+u) = 0 \Rightarrow u = -\tfrac{8}{13}x$。

所以每一步的最优策略都是一个**线性反馈** $u_k = -K_k x_k$，增益为 $K_0 = 8/13$，$K_1 = 3/5$，$K_2 = 1/2$。这些就是 **Riccati 增益**——而我们是通过反向动态规划手算出它们的。

---

## 3. LQR：当系统是线性且代价是二次型时

现在做具体化。假设动力学是**线性的**：

$$x_{k+1} = A x_k + B u_k$$

并且代价是**二次型的**：

$$J = x_N^T Q_f x_N + \sum_{k=0}^{N-1} \big( x_k^T Q x_k + u_k^T R u_k \big)$$

其中 $Q \succeq 0$（惩罚状态误差），$R \succ 0$（惩罚控制能量），$Q_f \succeq 0$（终端代价）。

这就是**线性二次型调节器**（Linear Quadratic Regulator, LQR）——有限时域、离散时间。

LQR 的奇妙之处在于：值函数在每一步都保持二次型。我们做一个**拟设**（ansatz，受上面一维例子的启发）：

$$V_k(x) = x^T P_k x$$

其中 $P_k$ 是一个对称半正定矩阵。让我们验证这个拟设成立，并找出 $P_k$ 的递推关系。

代入贝尔曼方程：

$$x^T P_k x = \min_u \Big[ x^T Q x + u^T R u + (Ax + Bu)^T P_{k+1} (Ax + Bu) \Big]$$

方括号内的项关于 $u$ 是二次型。展开未来代价部分：

$$(Ax + Bu)^T P_{k+1} (Ax + Bu) = x^T A^T P_{k+1} A x + 2 u^T B^T P_{k+1} A x + u^T B^T P_{k+1} B u$$

所以需要对 $u$ 最小化的整个表达式是：

$$u^T (R + B^T P_{k+1} B) u + 2 u^T B^T P_{k+1} A x + x^T (Q + A^T P_{k+1} A) x$$

这是一个关于 $u$ 的无约束凸二次型（由于 $R \succ 0$ 且 $P_{k+1} \succeq 0$，Hessian 矩阵 $R + B^T P_{k+1} B$ 是正定的）。令梯度为零：

$$2(R + B^T P_{k+1} B) u + 2 B^T P_{k+1} A x = 0$$

$$\Rightarrow u^* = -\underbrace{(R + B^T P_{k+1} B)^{-1} B^T P_{k+1} A}_{K_k} \; x$$

这是一个**线性状态反馈** $u_k = -K_k x_k$，其中增益 $K_k$ 依赖于 $P_{k+1}$。

现在把 $u^*$ 代回去求 $P_k$。经过一番代数运算（配方法/completing the square），我们得到：

$$P_k = Q + A^T P_{k+1} A - A^T P_{k+1} B (R + B^T P_{k+1} B)^{-1} B^T P_{k+1} A$$

这就是**离散时间 Riccati 递推**（discrete-time Riccati recurrence）。它从终端条件 $P_N = Q_f$ 出发，将 $P_k$ 反向传播。

### 完整算法（有限时域离散时间 LQR）

```
Given: A, B, Q, R, Qf, horizon N

P_N = Qf
for k = N-1, N-2, ..., 0:
    K_k = (R + B^T P_{k+1} B)^{-1} B^T P_{k+1} A
    P_k = Q + A^T P_{k+1} A - A^T P_{k+1} B K_k

Optimal control: u_k = -K_k x_k
Optimal cost:    J*(x_0) = x_0^T P_0 x_0
```

每次迭代做一个 $m \times m$ 的求解（其中 $m$ 是控制输入的数量）以及若干次矩阵乘法。总复杂度：对一个 $n$ 状态系统为 $O(N n^3)$。

---

## 4. 稳态：从递推到代数方程

当 $N \to \infty$ 时会发生什么？如果系统是可镇定的（stabilizable）且可检测的（detectable），那么随着我们反向推进，$P_k$ 会收敛到一个稳态矩阵 $P$。递推关系变成：

$$P = Q + A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A$$

这就是**离散时间代数 Riccati 方程**（Discrete-time Algebraic Riccati Equation, DARE）。最优反馈增益变为常数：

$$K = (R + B^T P B)^{-1} B^T P A$$

而无限时域的最优控制就简单地是 $u_k = -K x_k$。

在实践中，你迭代 Riccati 递推直到 $\|P_{k} - P_{k+1}\| < \epsilon$，然后读出稳态的 $K$。

---

## 5. 连续时间：我们如何得到 CARE

连续时间 LQR 问题最小化：

$$J = \int_0^\infty \big( x(t)^T Q x(t) + u(t)^T R u(t) \big) dt$$

约束为 $\dot{x} = A x + B u$。

你可以通过取离散递推在采样时间 $\Delta t \to 0$ 的极限来推导连续时间 Riccati 方程（这是一项需要仔细处理的工作——离散的 $A_d \approx I + A \Delta t$，$B_d \approx B \Delta t$，而 $\Delta t^2$ 阶的项会被丢弃）。结果是**连续时间代数 Riccati 方程**（Continuous-time Algebraic Riccati Equation, CARE）：

$$A^T P + P A - P B R^{-1} B^T P + Q = 0$$

这正是 `lqr_explorer.html:719` 中 `solveCARE()` 函数所求解的方程。最优控制是：

$$u(t) = -K x(t), \qquad K = R^{-1} B^T P$$

将其与离散增益 $K = (R + B^T P B)^{-1} B^T P A$ 作比较。当 $\Delta t \to 0$ 时，$B^T P B$ 项相对于 $R$ 变得可忽略，反馈通路中的 $A$ 也消失了——连续极限更为简洁。

### `solveCARE` 实际是如何工作的（Newton-Kleinman）

`lqr_explorer.html` 中的代码并不把 CARE 当作一个二次矩阵方程来直接求解。它使用 **Newton-Kleinman 迭代**，即把 Newton 法应用于 Riccati 方程：

1. **猜测**一个初始的可镇定 $K_0$（第 739–743 行——从一组已知良好的增益缩放而来）。
2. **迭代：** 给定 $K_i$，构造闭环矩阵 $A_{cl} = A - B K_i$。
3. **求解 Lyapunov 方程：** $A_{cl}^T P_{i+1} + P_{i+1} A_{cl} = -(Q + K_i^T R K_i)$（第 779 行）。
4. **更新增益：** $K_{i+1} = R^{-1} B^T P_{i+1}$（第 786–792 行）。
5. **必要时阻尼：** 如果 $K_{i+1}$ 无法镇定 $A$，则取一个部分步长（第 795–800 行）。
6. **停止**：当 $\|K_{i+1} - K_i\| < 10^{-7}$ 时停止。

一旦接近解，它会二次收敛。每次迭代中的 Lyapunov 求解使用特征值分解或 Kronecker 积方法（代码从第 480 行开始）。

---

## 6. 为什么这很美

整座 LQR 大厦建立在三个想法之上，每一个都构筑于前一个之上：

| 层次 | 想法 | 方程 |
|-------|------|------|
| **贝尔曼（1957）** | 最优尾段对于子问题也是最优的 | $V_k = \min_u [\ell + V_{k+1}]$ |
| **DP + 二次型** | 值函数保持二次型 | $V_k(x) = x^T P_k x$ |
| **DP → Riccati** | $P_k$ 的反向递推 | $P_k = Q + A^T P_{k+1} A - (\ldots)$ |
| **稳态 → CARE** | 当 $N \to \infty$ 时，$P$ 满足一个代数方程 | $A^T P + P A - P B R^{-1} B^T P + Q = 0$ |

注意这里**没有**什么：
- 没有对某个偏微分方程（PDE）的离散化（Hamilton-Jacobi-Bellman 方程，即 HJB 方程，之所以保持可处理，是因为二次拟设让整个回路闭合了）。
- 没有非线性优化——贝尔曼方程之所以归结为令一个梯度为零，是因为代价是二次型而动力学是线性的。
- 没有维数灾难（curse of dimensionality）——值函数由一个 $n \times n$ 的矩阵 $P$ 表示，而不是状态空间上的一张网格。

代价是：LQR 只对线性动力学和二次型代价有效。这就是其中的权衡。但在那个范畴之内，它是精确的、全局的，并且可在 $O(n^3)$ 内计算。

---

## 7. 从 LQR 到本项目的其余部分

LQR 探索器（`lqr_explorer.html`）针对一个 4 阶增广电机模型求解 CARE（3 个电机状态 + 1 个用于实现零稳态误差的积分器——这就是"LQI"扩展）。QP-MPC 仿真器（`servo_qp_mpc.html`）求解一个有限时域的带约束版本：在每个时间步，它在长度为 $N$ 步的时域上最小化同样的 LQR 代价，约束为电压限制 $u_{\min} \leq u_k \leq u_{\max}$，使用坐标下降（coordinate-descent）QP 求解器。在没有约束的情况下，QP-MPC 在第一步的解与 LQR 解是**完全相同的**——因为带二次型代价的贝尔曼原理会产生同样的线性反馈，无论你是把 Riccati 方程解一次，还是在线优化一个有限时域。

贯穿全部三个控制器（PID、LQR、QP-MPC）的统一主线是：**你始终在求解一个优化问题。** PID 通过增益整定隐式地做这件事。LQR 显式但无约束地做，通过一次 Riccati 求解。QP-MPC 显式且带约束地做，通过在线二次规划。贝尔曼原理正是让后两者变得可处理的关键。

---

## 8. 延伸阅读

- **Bellman, R. (1957).** *Dynamic Programming.* Princeton University Press. —— 原典。仅第 1 章就值得一读，能领略贝尔曼的直觉。
- **Bertsekas, D.P. (2012).** *Dynamic Programming and Optimal Control, Vol. I.* Athena Scientific. —— 严谨的论述；第 1 章和第 4 章深入讲解了 DP 和 LQR。
- **Anderson, B.D.O. & Moore, J.B. (1990).** *Optimal Control: Linear Quadratic Methods.* Prentice-Hall. —— LQR 的权威参考。
- **Boyd, S.** *EE363: Linear Dynamical Systems*（斯坦福课程讲义）。—— 把 DP、LQR 和 Riccati 联系起来的优秀讲义。
- 用不同的 $N$ 亲手算一遍第 2 节的一维例子——看着 $K_k$ 收敛到稳态增益，所建立起的直觉是任何阅读量都无法替代的。
