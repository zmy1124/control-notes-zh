# 超越线性：非线性模型预测控制（Nonlinear MPC）

**到目前为止的一切都假设 $x_{k+1} = A x_k + B u_k$。这个假设给我们带来了很多好处——闭式的 Riccati 解、凸的 QP、保证的全局最优性。但现实是非线性的。本文将带你巡览：当系统变为非线性时，什么会改变、什么会失效，以及这个领域是如何应对的。**

---

## 1. 为什么说线性是一根拐杖

LQR 与线性 MPC 的整座大厦都建立在一个性质之上：动力学是仿射的，代价是二次的。两者结合给了你：

1. **凝聚（condensing）之后代价仍然是二次的。** 在 Bellman 递推的每一步，值函数都保持二次形式。正是这一点让 Riccati 方程得以成立。

2. **QP 是凸的。** $H \succeq 0$ 是有保证的。任何局部极小都是全局极小。求解器不会卡住。

3. **$H$ 与状态无关。** 你只需分解它一次，便可永久复用。在线计算只是每个时间步做一次矩阵-向量乘法，再加上一次 Hessian 固定的 QP 求解。

当 $x_{k+1} = f(x_k, u_k)$ 且 $f$ 为非线性时，这三点全部坍塌。

---

## 2. 什么失效了

### 2.1 代价不再是关于 $U$ 的二次型

在线性动力学下，凝聚会得到 $J = \frac{1}{2} U^T H U + (F^T x_0)^T U + \text{const}$。而对于非线性动力学 $x_{k+1} = f(x_k, u_k)$，状态轨迹变成了 $U$ 的非线性函数：

$$x_k = \underbrace{f(f(\ldots f(x_0, u_0), u_1), \ldots, u_{k-1})}_{\text{nonlinear in } u_0, \ldots, u_{k-1}}$$

当你把它代入二次型的阶段代价 $\ell(x_k, u_k) = x_k^T Q x_k + u_k^T R u_k$ 时，结果是一个关于 $U$ 的一般非凸函数。没有任何凝聚技巧能让它变回二次型。没有任何 Riccati 递推能把它分解开。

### 2.2 优化问题是非凸的

$J(U)$ 的 Hessian 不再是常数。它通过 $f$ 的线性化依赖于 $U$。一个假定 Hessian 固定且正定的 QP 求解器，无法直接适用。

你仍然可以*近似*这个 Hessian。这正是 SQP（序贯二次规划，Sequential Quadratic Programming）所做的（第 4 节）。但近似会引入误差，收敛也不再是一蹴而就的。

### 2.3 $H$ 依赖于轨迹

在线性 MPC 中，$H = 2(\mathcal{B}^T \bar{Q} \mathcal{B} + \bar{R})$ 由 $A$ 和 $B$ 一次性算出。在非线性 MPC 中，与 $A$、$B$ 对应的量——雅可比 $\frac{\partial f}{\partial x}$ 和 $\frac{\partial f}{\partial u}$——是在当前对状态轨迹和控制轨迹的猜测处求值的。随着求解器迭代，线性化点不断移动，等效的 $H$ 也随之改变。预分解不再是一次性成本——它要么在每次 SQP 迭代时付出，要么在你采用单次打靶（single-shooting）实时迭代（RTI）时最多每个 MPC 时间步付出一次。

### 2.4 最优性原理依然成立，但是……

Bellman 原理是普适的——它对任意动力学和任意代价都成立。动态规划方程：

$$V_k(x) = \min_u \big[ \ell(x, u) + V_{k+1}(f(x, u)) \big]$$

对非线性的 $f$ 同样有效。问题在于 $V_k(x)$ 不再是二次的。它是 $\mathbb{R}^n$ 上的一般非线性函数，要精确表示它需要无穷多的信息。这正是**维数灾难（curse of dimensionality）**——Bellman 本人正是为此造出了这个词。

所以是的，原理成立。但对于非线性系统，以闭式形式计算 $V_k(x)$ 是不可能的。你要么近似它（DDP、iLQR），要么干脆不去计算它，而是直接求解完整的非线性规划（多重打靶，multiple shooting）。

---

## 3. 各类方法的层级

在处理非线性时，大致有四个雄心层级，它们在在线计算量与精度之间做权衡。

### 3.1 第 1 级：每步一次线性化（LTV-MPC）

**有时管用的最简单办法。**

在每个时间步，把 $f(x, u)$ 围绕当前状态 $x_k$ 和移位后的上一控制序列线性化一次：

$$x_{i+1} \approx f(\bar{x}_i, \bar{u}_i) + \underbrace{\frac{\partial f}{\partial x}\bigg|_{\bar{x}_i, \bar{u}_i}}_{A_i} (x_i - \bar{x}_i) + \underbrace{\frac{\partial f}{\partial u}\bigg|_{\bar{x}_i, \bar{u}_i}}_{B_i} (u_i - \bar{u}_i) + \underbrace{f(\bar{x}_i, \bar{u}_i) - A_i \bar{x}_i - B_i \bar{u}_i}_{d_i,\ \text{affine offset}}$$

这是一个 LTV（线性时变，linear time-varying）系统：$x_{i+1} = A_i x_i + B_i u_i + d_i$。仿射偏移项 $d_i$ 捕捉了在线性化点处那些无法由线性项解释的非线性部分。

随后你把这个 LTV 系统凝聚成一个 QP——结构与线性情形相同，只是 $A$ 和 $B$ 在每个时间步都会变化。Hessian $H$ 必须在每个时间步重新组装（不只是重新分解），因为预测矩阵 $\mathcal{A}$ 和 $\mathcal{B}$ 依赖于时变的 $A_i, B_i$。

```
Each MPC step (single-linearization):
  1. Shift previous solution: (u_0,...,u_{N-1}) → (u_1,...,u_{N-1}, u_{N-1})
  2. Simulate the shifted sequence through f to get (x̄_0,...,x̄_N)
  3. Linearize f around (x̄_i, ū_i) → A_i, B_i, d_i
  4. Condense the LTV system → H, F, g
  5. Solve QP → U*
  6. Apply u*_0
```

**何时管用：** 平滑的非线性、缓慢的动力学、相对于系统带宽较高的控制频率。MPC 在每一步的重新规划补偿了线性化误差。

**何时失败：** 强非线性，使得线性化模型即便预测一步也很糟糕。一架悬停的四旋翼线性化得很好；一架正在做翻滚的四旋翼则不然。

### 3.2 第 2 级：序贯二次规划（SQP）

**在同一个时间步内反复迭代线性化。**

与其只线性化一次，你转而求解一连串 QP，每一个都用上一个 QP 的解作为新的线性化点：

```
Within one MPC time step:
  Initialize (X̄, Ū) from previous step's solution, shifted
  Repeat:
    Simulate: X̄ ← f(x_k, Ū)
    Linearize f around (X̄, Ū) → A_i, B_i, d_i
    Build QP for ΔU:  min ½ΔU^T H ΔU + g^T ΔU   s.t. constraints
    Solve for ΔU
    Update: Ū ← Ū + α·ΔU       (α from line search or trust region)
    Compute continuity gap: ||X̄_next - f(X̄, Ū)||
  Until gap < ε and ||ΔU|| < ε
  Apply Ū[0]
```

每个 QP 子问题都与线性 MPC 具有相同的结构——$H$ 是分块结构的，约束是线性的。但 $A_i, B_i$ 在每次迭代时都会变，因此 $H$ 也会变。这是一般非线性优化的主力工具（SQP 是 SNOPT、acados 以及大多数生产级 NLP 求解器的底层基础）。

当使用精确 Hessian 时，SQP 在解附近以二次速率收敛；使用良好的近似（BFGS 更新）时则以超线性速率收敛。

**实时迭代（Real-Time Iteration，RTI）** 是务实的折中方案：每个 MPC 时间步只做*一次* SQP 迭代。这个想法源自 Diehl 等人（2002），其核心是：优化器在相继的时间步之间“追踪”真实最优解，而不是在每一步内部完全收敛。当 $x_k$ 在相邻步之间只发生很小的变化时，上一步的最优轨迹就是一个极好的热启动，一次 SQP 迭代就能让你保持在最优解附近。正是这一点使得非线性 MPC 能够在嵌入式硬件上以 50–200 Hz 运行，用于自动驾驶和无人机。

### 3.3 第 3 级：直接多重打靶（Direct Multiple Shooting）

**把状态轨迹显式地作为决策变量。**

与凝聚（消去状态、只对 $U$ 优化）不同，多重打靶（multiple shooting）把状态 $x_1, \ldots, x_N$ 和控制 $u_0, \ldots, u_{N-1}$ 都保留为决策变量，并把动力学作为等式约束来强制满足：

$$\begin{aligned}
\min_{x_1,\ldots,x_N, u_0,\ldots,u_{N-1}} \quad & \sum_{k=0}^{N-1} \ell(x_k, u_k) + V_f(x_N) \\
\text{s.t.} \quad & x_{k+1} = \Phi(x_k, u_k) \quad k = 0, \ldots, N-1 \quad \text{(continuity)} \\
& x_0 = \hat{x} \quad \text{(initial state)} \\
& g(x_k, u_k) \leq 0 \quad \text{(path constraints)} \\
& h(x_N) \leq 0 \quad \text{(terminal constraints)}
\end{aligned}$$

其中 $\Phi$ 是一个数值积分器（比如 RK4），它把连续时间动力学 $\dot{x} = f_c(x, u)$ 在一个采样区间上向前传播。

连续性约束（continuity constraints）确保优化器找到一条动力学一致的轨迹。在收敛时，积分得到的动力学与作为决策变量的状态相吻合。在优化过程中，这一间隙非零——这就是优化器要驱使其趋于零的“打靶”间隙。

**对于非线性系统，为什么这比凝聚更好：**

1. **该 NLP 具有可利用的稀疏性。** 每个连续性约束 $x_{k+1} - \Phi(x_k, u_k) = 0$ 只耦合 $(x_k, u_k, x_{k+1})$。KKT 矩阵是带状的。专门的求解器（acados、Forces Pro）利用这一点，将复杂度对预测时域长度做到 $O(N)$，相比之下凝聚是 $O(N^3)$。

2. **更好的数值条件。** 决策变量 $(x_k, u_k)$ 具有物理意义。Hessian 不会像凝聚后的 Hessian 那样在长预测时域下爆炸。

3. **初始化更灵活。** 你可以用之前的仿真或粗略规划来初始化状态轨迹，从而给求解器一个比凭空猜测 $U$ 好得多的起点。

4. **状态上的路径约束很自然。** 它们直接变成对决策变量 $x_k$ 的简单界约束或不等式约束。

代价是一个更大但更稀疏的问题。该 NLP 由 SQP 或内点法求解，并在线性代数运算中利用其稀疏模式。

### 3.4 第 4 级：微分动态规划（Differential Dynamic Programming，DDP）/ iLQR

**直接对非线性问题应用 Bellman，配合局部二次近似。**

DDP 微分动态规划（Jacobson & Mayne，1970）及其简化变体 iLQR（Tassa 等人，2014）是轨迹优化方法，它们在围绕当前轨迹线性化的非线性动力学上做类 Riccati 的反向递推：

**重复直到收敛：**

1. **仿真**——把当前控制序列通过 $f$ 推演，得到名义轨迹 $(\bar{x}_0, \ldots, \bar{x}_N)$、$(\bar{u}_0, \ldots, \bar{u}_{N-1})$。

2. **线性化**动力学并对代价做**二次化**，围绕每个 $(\bar{x}_i, \bar{u}_i)$。定义偏差 $\delta x_i = x_i - \bar{x}_i$ 和 $\delta u_i = u_i - \bar{u}_i$。动力学 $x_{i+1} = f(x_i, u_i)$ 展开为：

$$x_{i+1} \approx \bar{x}_{i+1} + A_i \,\delta x_i + B_i \,\delta u_i
  \quad\Longleftrightarrow\quad
  \delta x_{i+1} \approx A_i \,\delta x_i + B_i \,\delta u_i$$

其中 $\bar{x}_{i+1} = f(\bar{x}_i, \bar{u}_i)$ 是第 1 步得到的名义下一状态。阶段代价 $\ell(x_i, u_i)$ 展开为：

$$\begin{aligned}
\ell(x_i, u_i) &\approx \ell_i + q_i^T \delta x_i + r_i^T \delta u_i
                  + \tfrac{1}{2}\delta x_i^T Q_i \,\delta x_i
                  + \delta x_i^T S_i \,\delta u_i
                  + \tfrac{1}{2}\delta u_i^T R_i \,\delta u_i
\end{aligned}$$

$A_i = \frac{\partial f}{\partial x}$、$B_i = \frac{\partial f}{\partial u}$ 在 $(\bar{x}_i, \bar{u}_i)$ 处求值，而 $Q_i, S_i, R_i, q_i, r_i$ 是代价的泰勒系数。

3. **反向 Riccati 递推**——按 $i = N-1, \ldots, 0$ 推进：

$$\boxed{\begin{aligned}
K_i &= (R_i + B_i^T V_{i+1} B_i)^{-1} (B_i^T V_{i+1} A_i + S_i^T) \\[4pt]
k_i &= (R_i + B_i^T V_{i+1} B_i)^{-1} (B_i^T v_{i+1} + r_i) \\[4pt]
V_i &= Q_i + A_i^T V_{i+1} A_i - K_i^T (R_i + B_i^T V_{i+1} B_i) K_i \\[4pt]
v_i &= q_i + A_i^T v_{i+1} - K_i^T (R_i + B_i^T V_{i+1} B_i) k_i
\end{aligned}}$$

终端条件为 $V_N = Q_f$、$v_N = q_f$，来自终端代价。

4. **前向遍历（forwards pass）**——按 $i = 0, \ldots, N-1$ 推进，带一个线搜索参数 $\alpha \in (0, 1]$。完整的 DDP 通过**非线性推演（nonlinear rollout）**——用扰动后的控制仿真真实动力学——来施加这些增益，而 iLQR 则使用如下所示的线性推演：

$$\delta u_i = -K_i \,\delta x_i - \alpha\,k_i, \qquad \delta x_{i+1} = A_i \,\delta x_i + B_i \,\delta u_i$$

用绝对变量等价地表示：$u_i = \bar{u}_i + \delta u_i$，再对非线性推演取 $x_{i+1} = f(x_i, u_i)$。反馈增益 $K_i$ 修正相对名义轨迹的偏差。前馈 $k_i$ 把整条轨迹朝最优方向移动。对 $\alpha$ 的线搜索（Armijo 回溯）确保代价单调下降。

这是 *Riccati 递推的非线性推广*。在每次迭代中，DDP 围绕当前名义轨迹计算一个局部最优的反馈策略 $\delta u = -K \delta x - k$，其中 $k_i$ 是前馈改进量，$K_i$ 是反馈增益。前向遍历中的线搜索确保代价单调下降。

**关键性质：**
- **关于预测时域是线性复杂度。** 反向遍历是 $O(N)$——远比求解一个 $N m \times N m$ 的凝聚 QP 便宜。
- **不需要显式的 QP 求解器。** Riccati 递推取而代之。
- **约束处理很差。** DDP/iLQR 本质上是无约束的（与 LQR 一样）。控制上的界约束（box constraints）可以通过在前向遍历中钳位来处理，但这会破坏 Riccati 的最优性保证。一般的不等式约束需要增广拉格朗日或障碍函数扩展。
- **局部收敛。** 与牛顿法一样，DDP 在最优解附近以二次速率收敛，但从糟糕的初始化出发可能发散。

DDP 及其变体（iLQR、SLQ、FDDP）在机器人学中被广泛用于轨迹优化——行走机器人、操作（manipulation）、自动驾驶。它们的强项是速度，以及它们天然产生的反馈策略。它们的弱点是约束处理，这正是带约束变体（box-DDP、control-limited DDP）成为活跃研究领域的原因。

#### Crocoddyl：实践中的 DDP

[Crocoddyl](https://github.com/loco-3d/crocoddyl)（Control-RObot-COntrol via Differential DYnamic Library）是一个开源的 C++ 库，带 Python 绑定，由 LAAS-CNRS 和 Inria 的机器人学团队开发。它实现了 DDP、FDDP（可行性驱动 DDP，Feasibility-driven DDP）以及多重打靶 DDP——全部构建在刚体动力学库 [Pinocchio](https://github.com/stack-of-tasks/pinocchio) 之上。

这个名字是在玩“crocodile（鳄鱼）”的双关（DDP → crocodile → crocoddyl），因为 DDP 之于轨迹优化，就像鳄鱼之于沼泽：古老、高效，并且历经 50 年仍是顶级掠食者。

**一个具体场景——四足机器人小跑（trotting）：**

一台 12 自由度的四足机器人（例如 Solo、ANYmal）需要以 1 m/s 小跑。你要指定：

- 一个接触（contact）时序表：哪些脚在哪些时刻着地（例如 4 相爬行或 2 相小跑）。
- 接触约束：当脚 $i$ 处于接触时，其速度为零且保持在摩擦锥内。
- 一个代价：跟踪期望的质心（CoM）速度、保持躯干竖直、最小化关节力矩和接触力。

Crocoddyl 把这建模为一连串带约束的最优控制问题——每个步态相一个——每个都由 DDP 求解，并把接触力作为控制向量的一部分。一个典型的设置如下：

```python
import crocoddyl
import pinocchio

# Build the robot model from URDF
model = pinocchio.buildModelFromUrdf("solo.urdf")
state = crocoddyl.StateMultibody(model)
actuation = crocoddyl.ActuationModelFull(state)

# Running cost: track desired velocity + regularize torques
running_model = crocoddyl.IntegratedActionModelEuler(
    crocoddyl.DifferentialActionModelFreeFwdDynamics(
        state, actuation,
        crocoddyl.CostModelSum(state, actuation)))
running_model.differential.costs.add(
    "velTrack", crocoddyl.CostModelResidual(
        state, crocoddyl.ResidualModelFrameVelocity(...)), weight=10)
running_model.differential.costs.add(
    "torqueReg", crocoddyl.CostModelResidual(
        state, crocoddyl.ResidualModelControl(state)), weight=0.01)

# Stack N shooting nodes → the OCP
problem = crocoddyl.ShootingProblem(x0, [running_model]*N, running_model)

# FDDP solver: feasibility-driven DDP (handles infeasible warm-starts)
solver = crocoddyl.SolverFDDP(problem)
solver.solve([x0]*N, [np.zeros(12)]*N)  # warm-start from standing
```

每次 FDDP 迭代做一次反向 Riccati 遍历（第 3.4 节中的 $O(N)$ 递推），随后是一次确保动力学得到满足的前向线搜索——“可行性驱动”这部分意味着，即便在早期迭代中，它也不会产生一条违反接触约束的轨迹。对一个 50 节点的预测时域，一次典型求解需要 5–20 次迭代，在现代笔记本电脑 CPU 上以 50–100 Hz 的重新规划速率运行。

输出是一条力矩前馈轨迹，外加每个节点的一个时变反馈增益 $K_k$——正是轨迹跟踪中那种 $u_k = u^{\text{ff}}_k - K_k (x_k - \bar{x}_k)$ 的结构。机器人执行第一条力矩指令，重新测量自身状态，移位轨迹，再重新求解。这就是以 DDP 引擎而非 QP 引擎运行的 MPC。

**为什么腿足机器人用 DDP 而不是多重打靶？** 腿足机器人是欠驱动的，会建立和断开接触，并有需要快速求解的短暂腾空相。DDP 的反向遍历是 $O(N)$，无需对规模为 $N$ 的矩阵做分解——当你有 12 个状态、50 节点预测时域、100 Hz 时，这一点至关重要。在同一个问题上，使用通用 NLP 求解器的多重打靶每次迭代会慢 10–100 倍。

这个库是生产级的：它已被用于实时实验中控制 Solo 四足机器人、Talos 人形机器人和 Tiago 移动操作机器人。如果你想看到基于 DDP 的非线性 MPC 运行在真实硬件上，Crocoddyl 是参考实现。

#### 转向：为什么强化学习（RL）正在人形运动控制中取代 DDP/MPC

尽管基于 DDP 的 MPC 在数学上很优雅，但如果你看看 2025–2026 年驱动当前这一代人形机器人的是什么——Unitree H1、Tesla Optimus、Figure 02、Boston Dynamics Atlas（电动版）——控制栈并不是 DDP。它是来自神经网络的一个学习策略，通常在仿真中用强化学习（reinforcement learning，RL）训练，并通过域随机化（domain randomization）零样本（zero-shot）部署到硬件上。

这是一次真正的范式更替，值得弄清楚它为什么会发生。

**1. DDP 需要显式的接触时序表；RL 自行发现接触时机。**

DDP 需要你指定每只脚*何时*接触。对于小跑的四足机器人，这很简单——四个相、固定时序。但对于在不平地形上行走、推车或从被推中恢复的人形机器人，接触序列是解的一部分，而不是输入的一部分。DDP 可以通过互补约束（complementarity constraints）或混合整数表述来处理可变的接触时机，但这些会把平滑的最优控制问题变成组合问题。RL 则毫不在意——策略在仿真中通过试错隐式地学习接触，无需显式的模式枚举。

**2. 模型差距是真实存在的，而 RL 通过在差距上训练来“作弊”。**

DDP 的动力学模型——通常是带简化接触的刚体动力学——在某些要紧的方面是错的。齿轮箱回差、线缆拉伸、足部变形、执行器带宽限制、传感器延迟。DDP 给你的是针对错误模型的最优规划，而反馈项 $-K_k(x_k - \bar{x}_k)$ 能修正的程度有限。RL 则在一个由你*选择*要包含哪些物理的仿真器中训练——你可以在训练期间加入随机的电机滞后、足部打滑、质量变化和传感器噪声。由此得到的策略此前见过这种差距，并学会了去补偿。它在经典意义上并不“最优”，但它鲁棒。

**3. 感知集成在 RL 中很自然，在 MPC 中却是硬拼上去的。**

一台穿过门口或踏上箱子的人形机器人，需要把视觉、本体感觉和足部接触融合成单一的控制决策。在 MPC 流水线中，这通常意味着：运行一个感知模块提取高度图或代价图，把它喂给落足点规划器，把落足点喂给轨迹优化器，再把轨迹喂给全身控制器——一条由显式优化问题串成的链条，每一环都有自己的假设和失效模式。在 RL 流水线中，观测向量可以包含一个高度图编码、关节状态、基座速度和先前的动作——而策略端到端地学习从像素到力矩的映射。中间表示（落足点、质心轨迹）消失了。这降低了工程复杂度，并消除了串联优化器的复合误差。

**4. 部署：一次前向传播 vs. 一个优化循环。**

在运行时，一个 RL 策略是单次神经网络前向传播——在 GPU 或机载加速器上通常为 0.1–0.5 ms，延迟是确定性的。DDP 即便经过 FDDP 优化，也是 CPU 上 2–20 ms 的优化，而且求解时间会随热启动离最优解多远而变化。对于一台以 500+ Hz 进行关节控制的 50 自由度人形机器人，这个延迟预算很紧张。而且你还要和状态估计、感知与通信共享它。

**5. 训练之苦是被摊销的。**

支持 MPC 的反驳是：它不需要训练——你写下动力学和代价，它就能工作。RL 需要数周的仿真 GPU 训练、细致的奖励塑形、域随机化调参，以及仿真到现实（sim-to-real）的验证。这是一笔巨大的前期成本。但对于一款产品（Optimus、Atlas、H1），当你要把同一个策略出货到成千上万台设备时，这笔前期成本就被摊销了。MPC 原型化更快；RL 在规模化部署上更便宜。

**DDP/MPC 仍然胜出之处（就目前而言）：**

这并不是说基于 DDP 的控制已经过时。它在以下场景中仍占主导：

- 接触模式已知且简单（四足机器人、固定步态运动）。
- 任务要求精确的约束满足（公差很紧的工业操作）。
- 环境结构化且模型良好（工厂车间、实验台）。
- 你需要可解释的失效模式——MPC 违反约束有明确的优化含义；而一个 RL 策略输出一个危险的大力矩，调试起来就是个黑箱。

而且边界正在模糊。一些最好的结果将两者结合：一个 RL 策略提出参考轨迹，一个 DDP/MPC 层带着约束保证去跟踪它。这大致就是 Boston Dynamics 为他们的 Spot 控制器所描述的方案。RL 处理“做什么”（接触策略、步态选择），MPC 处理“怎么做”（在关节限制下计算力矩）。

**结论：** 控制的历史一直是从手工调参（PID）到基于模型的最优控制（LQR），再到带约束的在线优化（MPC）的稳步推进。第四幕，如今正在人形机器人身上上演，就是用一个从观测到动作的学习映射来替换整个栈——模型、优化器、约束。它在哲学上更接近 PID 而非 LQR：运行时没有显式模型，没有在线优化，只是当前状态的一个函数。区别在于，PID 的函数是三个增益，而 RL 的函数是数百万个参数。

---

## 4. 全景图

| 方法 | 每步 QP / NLP 数 | 动力学满足程度 | 约束处理 | 典型用途 |
|----------|---------------------|-----------------------|---------------------|-------------|
| **LTV-MPC**（单次线性化） | 1 个 QP | 无保证，误差随预测时域增长 | 对 $U$ 的线性约束 | 慢过程、温和非线性 |
| **SQP**（完全收敛） | 2–10 个 QP | 在容差范围内 | 每个 QP 中的线性约束 | 中速、中等非线性的系统 |
| **RTI**（每步 1 次 SQP 迭代） | 1 个 QP | 随时间改善，单步内不保证 | 与 SQP 相同 | 自动驾驶、无人机、快速嵌入式 NMPC |
| **多重打靶** | 1 个 NLP（SQP 或 IP） | 收敛时精确满足 | 完整——路径约束、终端约束 | 化工过程、火箭着陆、腿足运动 |
| **DDP / iLQR** | 0 个 QP（Riccati 遍历） | 收敛时精确满足 | 原生很差；约束用增广拉格朗日 | 轨迹优化、机器人运动规划 |

---

## 5. 这个领域当下的位置

非线性 MPC 的前沿在于让它更快，并处理更难的问题：

**学习动力学。** 与其从第一性原理推导 $f(x, u)$，不如用数据拟合一个神经网络。该网络的雅可比矩阵被馈入 SQP 或多重打靶求解器。这在基于模型的 RL 中是标准做法，并越来越多地用于第一性原理建模代价高昂的工业 MPC。

**基于采样的 MPC（MPPI）。** 对于太过非线性或非光滑、不适合基于梯度优化的系统（接触、混合动力学），模型预测路径积分（Model Predictive Path Integral，MPPI）控制会采样成千上万条随机控制序列，在 GPU 上并行仿真它们，并按代价对它们加权。没有梯度。没有 QP。只有蛮力仿真 + 指数加权。被用于激进的自动驾驶和一些腿足机器人控制器。

**嵌入式优化。** 像 acados、Forces Pro 和 HPIPM 这样的求解器，能够在嵌入式 ARM 处理器上、对具有 5–10 个状态和 10–50 步预测时域的系统，在一毫秒以内求解多重打靶表述下的 NLP。正是这一点让非线性 MPC 在无人机和小型机器人上变得实用。

**非凸约束处理。** 最难的问题——避障（非凸可行集）、接触动力学（互补约束）、混合系统（模式切换）——仍部分悬而未决。凸松弛、混合整数表述和基于采样的方法各自覆盖了一部分空间，但没有一个普适的解决方案。

---

## 6. 应当带走什么

如果你跟随本仓库中的进程——PID → LQR → 线性 MPC → 非线性 MPC——这里是这条主线：

1. **PID** 在系统简单、你能凭手感调参时管用。
2. **LQR** 在你拥有良好的线性模型且约束不紧时管用。它给你可证明的最优性和有保证的稳定裕度。
3. **线性 MPC**（凝聚后的 QP）在约束要紧时管用。它把动态问题约化为一个在线求解的 QP。
4. **非线性 MPC** 在线性模型不够好时管用。它用迭代换取了一蹴而就的 QP：SQP 循环、多重打靶，或在非线性动力学上做类 Riccati 的反向遍历。

这条进程的每一步都增加了真实感——也增加了计算量。PID 的计算量可忽略不计。LQR 是一次矩阵求解。线性 MPC 是每步一个 QP。非线性 MPC 是每步多个 QP 或一个完整的 NLP。

在这架梯子上停在何处的选择，取决于三件事：你的被控对象实际有多非线性、你的控制回路必须跑多快，以及略微次优（对非线性被控对象做线性化）的代价是否高于额外计算的代价。

---

## 7. 参考文献

1. **Diehl, M., Bock, H.G., Schlöder, J.P., Findeisen, R., Nagy, Z., & Allgöwer, F. (2002).** "Real-time optimization and nonlinear model predictive control of processes governed by differential-algebraic equations." *Journal of Process Control.* — RTI 方案：每个时间步一次 SQP 迭代。

2. **Gros, S., Zanon, M., Quirynen, R., Bemporad, A., & Diehl, M. (2020).** "From linear to nonlinear MPC: bridging the gap via the real-time iteration." *International Journal of Control.* — 关于从线性到非线性 MPC 过渡策略的综述。

3. **Jacobson, D.H. & Mayne, D.Q. (1970).** *Differential Dynamic Programming.* Elsevier. — 最初的 DDP：在非线性动力学上做反向 Riccati 遍历。

4. **Tassa, Y., Mansard, N., & Todorov, E. (2014).** "Control-limited differential dynamic programming." *IEEE ICRA.* — 带控制界约束的 iLQR；在机器人学中被广泛实现。

5. **Rawlings, J.B., Mayne, D.Q., & Diehl, M. (2017).** *Model Predictive Control: Theory, Computation, and Design.* Nob Hill. — 第 8–9 章全面涵盖了非线性 MPC。

6. **Biegler, L.T. (2010).** *Nonlinear Programming: Concepts, Algorithms, and Applications to Chemical Processes.* SIAM. — 关于 SQP 与内点法用于动态优化的权威参考。

7. **Verschueren, R., Frison, G., Kouzoupis, D., Frey, J., van Duijkeren, N., Zanelli, A., Novoselnik, B., Albin, T., Quirynen, R., & Diehl, M. (2022).** "acados — a modular open-source framework for fast embedded optimal control." *Mathematical Programming Computation.* — 现代嵌入式 NMPC 背后大量采用的求解器框架。

8. **Williams, G., Aldrich, A., & Theodorou, E.A. (2017).** "Model Predictive Path Integral Control: From Theory to Parallel Computation." *Journal of Guidance, Control, and Dynamics.* — MPPI：基于采样、GPU 加速的非线性 MPC。

9. **Kouzoupis, D., Frison, G., Zanelli, A., & Diehl, M. (2018).** "Recent advances in quadratic programming algorithms for nonlinear model predictive control." *Vietnam Journal of Mathematics.* — QP 求解器如何为 NMPC 中的 SQP 子问题进行适配。

---

*本文档完成了 `Controllers-from-PID-to-QP_MPC` 仓库中控制器演化的主线。请从 `pid_explorer.html`（经典控制）开始，依次经过 `lqr_explorer.html`（最优控制）、`servo_qp_mpc.html`（带约束的线性 MPC），最后通过本文档抵达非线性前沿。关于 LP → QP → LQR 的优化层级，参见 `from_lp_to_qp_to_lqr.md`。关于使用 LQR 和 MPC 的轨迹跟踪，参见 `trajectory_tracking_lqr_mpc.md`。*
