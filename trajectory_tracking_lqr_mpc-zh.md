# 用 LQR 与 MPC 实现轨迹跟踪

**调节（regulation）问的是"把状态推到零"，跟踪（tracking）问的是"跟住这个移动的目标"。反馈增益完全不变——你只需添加一个前馈（feedforward）项，把参考翻译到控制空间里去。**

---

## 1. 调节与跟踪的区别

标准 LQR 求解的是**调节问题（regulation problem）**：在惩罚控制代价的同时，把状态驱动到零。最优控制为 $u_k = -K_k x_k$——纯粹是来自当前状态的负反馈。

但几乎没有哪个真实系统是要调节到零的。电机伺服要跟踪一个位置指令，无人机要沿航点路径飞行，机械臂要描出一条期望的末端执行器轨迹。这些都是**跟踪问题（tracking problems）**：给定一条参考轨迹（reference trajectory）$\{r_0, r_1, \ldots, r_N\}$，找出能使所有 $k$ 都满足 $x_k \approx r_k$ 的控制量。

好消息是：相比调节，跟踪所需添加的机制少得惊人。反馈增益 $K_k$ 完全相同，你只需要一个前馈项。

---

## 2. LQR 跟踪

### 2.1 借助误差坐标的推导

给定一个线性系统：

$$x_{k+1} = A x_k + B u_k$$

以及一条参考轨迹（reference trajectory）$\{r_0, r_1, \ldots, r_N\}$，它在某个标称控制 $u_k^{\text{ff}}$ 下满足同样的动力学：

$$r_{k+1} = A r_k + B u_k^{\text{ff}}$$

定义跟踪误差 $e_k = x_k - r_k$ 与控制偏差 $\tilde{u}_k = u_k - u_k^{\text{ff}}$。把参考动力学从系统动力学中相减：

$$e_{k+1} = A e_k + B \tilde{u}_k$$

它在形式上与原始动力学完全一致。以 $\tilde{u}_k$ 为输入的误差系统，拥有相同的 $A$ 与 $B$。于是关于 $(x, u)$ 的跟踪问题就变成了**关于 $(e, \tilde{u})$ 的调节问题（regulation problem）：**

$$\min_{\tilde{u}_0, \ldots, \tilde{u}_{N-1}} \quad e_N^T P e_N + \sum_{k=0}^{N-1} \big( e_k^T Q e_k + \tilde{u}_k^T R \tilde{u}_k \big)$$

最优解为：

$$\tilde{u}_k = -K_k e_k$$

其中 $K_k$ 来自与调节问题**完全相同的 Riccati 递推**。展开回原始变量：

$$u_k = u_k^{\text{ff}} - K_k (x_k - r_k)$$

### 2.2 两项结构

$$\underbrace{u_k}_{\text{施加的控制}} = \underbrace{u_k^{\text{ff}}}_{\text{前馈}} - \underbrace{K_k (x_k - r_k)}_{\text{反馈修正}}$$

| 项 | 作用 | 依赖于 |
|------|------|------------|
| $u_k^{\text{ff}}$ | 标称控制——如果一切都完美，它就能让系统保持在参考轨迹上 | $r_k, r_{k+1}, A, B$ |
| $-K_k (x_k - r_k)$ | 修正由扰动、初始偏置或模型失配引起的偏差 | $Q, R$（LQR 调参） |

前馈承担了主要工作——它知道轨迹要往哪里去。反馈只负责清理残差。如果模型完美且没有扰动，反馈项就会为零，单凭前馈即可完美跟踪。

### 2.3 计算前馈

理想前馈要求 $r_{k+1} = A r_k + B u_k^{\text{ff}}$，于是：

$$u_k^{\text{ff}} = B^+ (r_{k+1} - A r_k)$$

其中 $B^+$ 是 Moore-Penrose 伪逆。当 $r_{k+1} - A r_k$ 落在 $B$ 的列空间内（即参考"动力学上可行"）时，这一式子是精确的。

对许多实用的参考——例如位置的阶跃变化——$r_{k+1} - A r_k$ 并不精确地落在 $B$ 的列空间里。常见的变通做法有：

- **稳态前馈（Steady-state feedforward）：** 由直流增益计算 $u_{\text{ss}}$。对于常值参考 $r$，稳态条件为 $r = A r + B u_{\text{ss}}$，于是 $u_{\text{ss}} = B^+ (I - A) r$。
- **LQI（积分增广）：** 用跟踪误差的积分来增广状态。这样 LQR 就会自动把前馈构建进增广增益里。`lqr_explorer.html` 对电机伺服正是这样实现的。
- **预览前馈（Preview feedforward）：** 如果整段未来参考已知，就在每一步用伪逆从参考动力学计算 $u_k^{\text{ff}}$。当参考遵循该动力学时，这是精确的。

### 2.4 无限时域稳态情形

对于常值参考 $r$ 与无限时域 LQR（当 $k \to \infty$ 时 $K_k \to K$）：

$$u_k = u_{\text{ss}} - K (x_k - r)$$

其中 $u_{\text{ss}} = B^+ (I - A) r$。闭环系统为：

$$x_{k+1} = A x_k + B [u_{\text{ss}} - K (x_k - r)] = (A - BK) x_k + B(K r + u_{\text{ss}})$$

在稳态下 $x_\infty = r$（当 $u_{\text{ss}}$ 精确时，从 $r$ 到 $x_\infty$ 的闭环直流增益为单位阵；在 LQI 增广下则接近单位阵）。

---

## 3. MPC 跟踪

### 3.1 调节 QP（回顾）

由 `from_lp_to_qp_to_lqr.md` 中的浓缩（condensing）推导，调节 MPC 求解：

$$\min_U \quad \frac{1}{2} U^T H U + (F^T x_0)^T U \quad \text{s.t. constr.}$$

其中 $H = 2(\mathcal{B}^T \bar{Q} \mathcal{B} + \bar{R})$，$F = 2 \mathcal{B}^T \bar{Q} \mathcal{A}$。$H$ 是固定的，只有线性项随 $x_0$ 改变。

### 3.2 引入参考

定义堆叠参考 $\mathbf{R} = [r_1^T, r_2^T, \ldots, r_N^T]^T \in \mathbb{R}^{N n}$。跟踪代价惩罚的是 $\mathbf{X} - \mathbf{R}$，而非仅仅 $\mathbf{X}$：

$$\begin{aligned}
J &= (\mathbf{X} - \mathbf{R})^T \bar{Q} (\mathbf{X} - \mathbf{R}) + U^T \bar{R} U \\
&= \mathbf{X}^T \bar{Q} \mathbf{X} - 2 \mathbf{R}^T \bar{Q} \mathbf{X} + \mathbf{R}^T \bar{Q} \mathbf{R} + U^T \bar{R} U
\end{aligned}$$

代入 $\mathbf{X} = \mathcal{A} x_0 + \mathcal{B} U$：

$$\begin{aligned}
J &= (\mathcal{A} x_0 + \mathcal{B} U)^T \bar{Q} (\mathcal{A} x_0 + \mathcal{B} U) - 2 \mathbf{R}^T \bar{Q} (\mathcal{A} x_0 + \mathcal{B} U) + \text{const} + U^T \bar{R} U \\
&= U^T (\mathcal{B}^T \bar{Q} \mathcal{B} + \bar{R}) U + 2 x_0^T \mathcal{A}^T \bar{Q} \mathcal{B} U - 2 \mathbf{R}^T \bar{Q} \mathcal{B} U + \text{(与 }U\text{ 无关的项)}
\end{aligned}$$

收集关于 $U$ 的线性项：

$$J = \frac{1}{2} U^T H U + \big( F^T x_0 - 2 \mathcal{B}^T \bar{Q} \mathbf{R} \big)^T U + \text{const}$$

于是 QP 变为：

$$\boxed{\min_U \quad \frac{1}{2} U^T H U + \big( F^T x_0 + g_{\text{ref}} \big)^T U \quad \text{s.t. constraints}}$$

其中：

$$g_{\text{ref}} = -2 \,\mathcal{B}^T \bar{Q} \,\mathbf{R}$$

### 3.3 哪些变了、哪些不变

| 组成部分 | 调节 | 跟踪 | 变了吗？ |
|-----------|-----------|----------|------------|
| $H$ | $2(\mathcal{B}^T \bar{Q} \mathcal{B} + \bar{R})$ | 相同 | **没变** |
| $F$ | $2 \mathcal{B}^T \bar{Q} \mathcal{A}$ | 相同 | **没变** |
| 线性代价 | $F^T x_0$ | $F^T x_0 + g_{\text{ref}}$ | **变了**——多出一个向量 |
| 约束 | $u_{\min} \leq U \leq u_{\max}$ | 相同（或扩展） | **通常没变** |

$H$ 是最重的部分——它是 $N m \times N m$ 的矩阵，对它做分解主导了求解时间。从调节切换到跟踪时 $H$ 不变，这正是关键的实践洞见：**你只需把 $H$ 预先分解一次，跟踪每个时间步只是给线性项再加上一次廉价的向量相加。**

### 3.4 $g_{\text{ref}}$ 究竟在做什么

$g_{\text{ref}} = -2 \mathcal{B}^T \bar{Q} \mathbf{R}$ 编码了整段未来参考轨迹对最优控制序列的全部影响。展开来看：

$$\mathcal{B}^T \bar{Q} \mathbf{R} = \begin{bmatrix}
B^T Q r_1 + B^T A^T Q r_2 + B^T (A^2)^T Q r_3 + \cdots \\
B^T Q r_2 + B^T A^T Q r_3 + \cdots \\
\vdots \\
B^T Q r_N
\end{bmatrix}$$

$g_{\text{ref}}$ 的每个分量都把某个给定控制 $u_k$ 通过动力学所能影响到的所有未来参考点的效应累加起来。参考点 $r_j$ 只有在 $j > k$ 时才会影响 $u_k$（因果性：$u_k$ 只能影响未来的状态，而代价比较的是这些未来状态与它们各自的参考）。权重随距离 $j - k$ 经由 $A$ 的幂次而衰减。

在无约束情形下，最优跟踪控制为 $U^* = -H^{-1}(F^T x_0 + g_{\text{ref}})$。第一个控制 $u_0^*$ 为：

$$u_0^* = -\underbrace{[H^{-1} F^T]_{0} x_0}_{\text{调节反馈}} \;-\; \underbrace{[H^{-1}]_{0}\, g_{\text{ref}}}_{\text{来自未来参考的前馈}}$$

其中 $[H^{-1}]_0$ 表示 $H^{-1}$ 的前 $m$ 行。这明确表明 $u_0^*$ 是状态反馈与参考前馈之和——正是 LQR 情形里的那种两项结构，只不过现在前馈是放眼整段时域往前看的。

### 3.5 代码梗概

相比调节 MPC，唯一的改动就是每个时间步多出一行：

```python
# —— 预计算（一次） ——
H = 2 * (B_aug.T @ Qbar @ B_aug + Rbar)
F = 2 * B_aug.T @ Qbar @ A_aug       # same as regulation

# —— 每个时间步 ——
ref_stack = build_reference_stack(k)  # [r_{k+1}, ..., r_{k+N}]
g_ref = -2 * B_aug.T @ Qbar @ ref_stack

prob = QP(H, F.T @ x0 + g_ref, u_min, u_max)   # <— g_ref is the only addition
U_opt = prob.solve()
u = U_opt[0]
```

就这么多。同一个 QP 求解器，同一个 Hessian，多出一个向量。

---

## 4. 对跟踪误差施加状态约束

在调节 MPC 中，状态约束形如 $x_{\min} \leq x_k \leq x_{\max}$。在跟踪中，你往往希望让跟踪误差保持在界内：$|x_k - r_k| \leq e_{\max}$，等价地即 $r_k - e_{\max} \leq x_k \leq r_k + e_{\max}$。

由于 $\mathbf{X} = \mathcal{A} x_0 + \mathcal{B} U$，状态约束就变成了关于 $U$ 的时变线性不等式：

$$\begin{bmatrix} \mathcal{B} \\ -\mathcal{B} \end{bmatrix} U \leq \begin{bmatrix} \mathbf{R} + \mathbf{e}_{\max} - \mathcal{A} x_0 \\ -\mathbf{R} + \mathbf{e}_{\max} + \mathcal{A} x_0 \end{bmatrix}$$

约束矩阵（$\mathcal{B}$ 与 $-\mathcal{B}$ 堆叠而成）仍然是固定的，只有右端项随 $\mathbf{R}$ 与 $x_0$ 改变。

---

## 5. 小结

| | LQR 调节 | LQR 跟踪 | MPC 调节 | MPC 跟踪 |
|---|---|---|---|---|
| **增益 / Hessian** | 由 Riccati 得到的 $K_k$ | 相同的 $K_k$ | 由浓缩得到的 $H, F$ | 相同的 $H$、相同的 $F$ |
| **添加了什么** | — | $u_k^{\text{ff}}$ | — | 线性代价中的 $g_{\text{ref}}$ |
| **结构** | $u_k = -K_k x_k$ | $u_k = u_k^{\text{ff}} - K_k (x_k - r_k)$ | $\min \frac{1}{2}U^T H U + (F^T x_0)^T U$ | $\min \frac{1}{2}U^T H U + (F^T x_0 + g_{\text{ref}})^T U$ |
| **在线代价** | 无（离线） | 无（离线） | 每步求解一个 QP | 同样的 QP 代价 + 一次向量相加 |

这个模式是普适的：**跟踪 = 调节 + 参考翻译。** 反馈机制（Riccati 增益、QP Hessian）既不知道也不关心参考——它只懂得如何稳定偏差。参考是单独进入的，通过一条把期望轨迹映射到控制空间的前馈通路。这种分离是线性二次最优控制最干净利落的结构性质之一。

---

## 6. 参考文献

1. **Anderson, B.D.O. & Moore, J.B. (1990).** *Optimal Control: Linear Quadratic Methods.* Prentice-Hall. — 第 3–4 章详细讲解了 LQR 的跟踪扩展。

2. **Borrelli, F., Bemporad, A., & Morari, M. (2017).** *Predictive Control for Linear and Hybrid Systems.* Cambridge University Press. — 第 9 章讲解 MPC 中的参考跟踪，包括浓缩后的 QP 形式。

3. **Maciejowski, J.M. (2002).** *Predictive Control with Constraints.* Prentice Hall. — 第 2–3 章推导了跟踪 MPC 的形式，并讨论了前馈设计。

4. **Rawlings, J.B., Mayne, D.Q., & Diehl, M. (2017).** *Model Predictive Control: Theory, Computation, and Design.* Nob Hill. — 第 1 章讲解从调节到跟踪的过渡；第 5 章讲解对跟踪误差的状态约束。

---

*本文档是 `Controllers-from-PID-to-QP_MPC` 仓库的一部分。LQR 的推导见 `bellman_to_lqr.md`。产生 $H$ 与 $F$ 的浓缩推导见 `from_lp_to_qp_to_lqr.md`（第 6 节）。交互式跟踪器 `lqr_explorer.html` 实现了 LQI——带积分增广、用于稳态参考跟随的 LQR 跟踪。*
