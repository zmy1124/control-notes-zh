# CARE 与 DARE 的区别

**两个代数 Riccati 方程，同一个思想——为什么方程的形式不同、何时使用哪一个，以及它们之间如何关联。**

---

## 1. 它们是什么

两者都是线性二次型调节器（Linear Quadratic Regulator, LQR）问题的稳态解。唯一的区别在于时域。

| | 离散时间 | 连续时间 |
|---|---|---|
| **方程** | **DARE** | **CARE** |
| **代价** | $J = \sum x_k^T Q x_k + u_k^T R u_k$ | $J = \int (x^T Q x + u^T R u)\, dt$ |
| **动力学** | $x_{k+1} = A x_k + B u_k$ | $\dot{x} = A x + B u$ |

当你假设值函数为二次型 $V(x) = x^T P x$，并把 Bellman 最优性原理（principle of optimality）反向运行到稳态时，得到的就是 Riccati 方程。时域决定了它的代数形式。

---

## 2. 并列对比

**DARE**（离散时间代数 Riccati 方程，Discrete-time Algebraic Riccati Equation）：

$$P = A^T P A - A^T P B (R + B^T P B)^{-1} B^T P A + Q$$

$$K = (R + B^T P B)^{-1} B^T P A$$

**CARE**（连续时间代数 Riccati 方程，Continuous-time Algebraic Riccati Equation）：

$$A^T P + P A - P B R^{-1} B^T P + Q = 0$$

$$K = R^{-1} B^T P$$

---

## 3. 为什么形式不同

这个差异可以直接追溯到两个时域中“下一状态”是如何工作的。

### 离散：向前预测一步

离散时间下的 Bellman 方程为：

$$V_k(x) = \min_u \Big[ x^T Q x + u^T R u + V_{k+1}(Ax + Bu) \Big]$$

下一状态 $x_{k+1} = Ax + Bu$ 被包裹进 $V_{k+1}$，从而产生了 $A^T P A$——状态在碰到代价矩阵 $P$ **之前**先经过 $A$ 完成转移。控制代价的分母里出现 $B^T P B$ 项，是因为控制影响下一状态，而下一状态又通过 $P$ 产生代价。

### 连续：瞬时变化率

在连续时间下，你取极限 $\Delta t \to 0$。值函数满足一个微分方程：

$$-\dot{P} = A^T P + P A - P B R^{-1} B^T P + Q$$

当 $t \to \infty$ 时，$\dot{P} \to 0$，于是剩下 $A^T P + P A$。其中 $P A$ 项来自对 $x^T P x$ 求导——它是瞬时变化率，而不是向前一步的预测。这里不存在 $A^T P A$，因为在连续时间里没有“向前一步”这回事——动力学 $\dot{x} = Ax + Bu$ 是瞬时的。

---

## 4. 控制增益（gain）道出了缘由

| | 增益公式 | 原因 |
|---|---|---|
| **DARE** | $K = (R + B^T P B)^{-1} B^T P A$ | 控制通过 $A$ 影响下一状态，因此 $A$ 显式出现 |
| **CARE** | $K = R^{-1} B^T P$ | 控制瞬时影响 $\dot{x}$，不需要 $A$ |

DARE 增益问的是：“现在施加什么控制，能最小化当前代价*加上*我下一步将落到的那个状态的代价？”——所以 $A$ 出现了，因为 $x_{k+1} = Ax_k + Bu_k$。

CARE 增益问的是：“什么控制能瞬时抵消状态的漂移？”——不需要状态转移矩阵。

---

## 5. 它们如何关联：$\Delta t \to 0$ 极限

你可以通过令采样时间趋于零，从 DARE 推导出 CARE。

设 $A_d \approx I + A \Delta t$、$B_d \approx B \Delta t$（前向 Euler 离散化，forward Euler discretization）。代入 DARE：

- $A_d^T P A_d \approx P + (A^T P + P A) \Delta t + O(\Delta t^2)$
- $A_d^T P B_d \approx P B \Delta t + O(\Delta t^2)$
- $B_d^T P B_d \approx B^T P B \Delta t^2$

当 $\Delta t \to 0$ 时：
- $A^T P A$ 退化为 $P + (A^T P + P A)\Delta t$——其中 $O(1)$ 项相互抵消，剩下 $A^T P + P A$
- $B^T P B$ 相对于 $R$ 收缩为零，因此 $(R + B^T P B)^{-1} \to R^{-1}$
- 反馈路径 $B^T P A$ 中的 $A$ 变为 $B^T P$

DARE 增益收敛到 CARE 增益：$K_{\text{dare}} \to R^{-1} B^T P = K_{\text{care}}$。

---

## 6. 你应该用哪一个？

**在实践中，用 DARE。** 如今每一个真实的控制系统都运行在数字硬件上——微控制器、DSP、FPGA。即便被控对象是一个连续的物理系统（电机、机器人、无人机、化工过程），控制器也是一个以固定采样率执行的离散时间算法。你把被控对象模型离散化，然后在离散矩阵上求解 DARE。

CARE 在以下三种场景中仍然重要：

| 场景 | 为什么用 CARE？ |
|---|---|
| **学术分析** | 连续时间的证明往往更简洁——Hamilton 矩阵的特征值、稳定裕度保证、无源性（passivity）论证 |
| **仿真与教学** | 把电机 + 控制器都用连续时间来表述，并用一个 ODE 求解器一起仿真，是很自然的做法（`lqr_explorer.html` 就是这么做的） |
| **先设计，后离散化** | 在直觉更容易把握的连续时间中设计 LQR（极点位置、带宽、阻尼比），然后把得到的 $K$ 离散化以便实现 |

但如果你是在为一个真实产品编写固件——电机驱动、无人机飞控、卫星姿态控制——你将在离散化后的被控对象上求解 DARE。那才是与微控制器实际所做之事相匹配的方程：采样、计算、施加、重复。

在本项目中：

- **`servo_qp_mpc.py`** 使用 DARE——电机以 1 ms 进行 ZOH（零阶保持）离散化，MPC 求解一个以 DARE 的 $P$ 作为终端代价的离散 QP。这就是真实实现的样子。
- **`lqr_explorer.html`** 使用 CARE（通过 Newton-Kleinman 迭代求解）——为了教学清晰，设计与仿真都用连续时间表述，并与 RK4 积分一起求解。

---

## 7. 延伸阅读

- **Bellman 到 LQR**（`bellman_to_lqr.md`）——逐步讲解了产生这两个方程的 DP（动态规划）递推；第 4 节和第 5 节涵盖了 DARE 到 CARE 的过渡。
- **Anderson, B.D.O. & Moore, J.B. (1990).** *Optimal Control: Linear Quadratic Methods.* —— 第 2–3 章深入讲解了连续和离散 Riccati 方程。
- **Bertsekas, D.P. (2012).** *Dynamic Programming and Optimal Control, Vol. I.* —— 第 4 章严格地处理了离散时间 LQR；附录 A 涵盖了连续时间极限。
