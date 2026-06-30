# 极点、零点与微分方程

**你已经在 PID 探索器里拨动过滑块，看到极点移动、阶跃响应改变形状。但要真正理解*为什么*位于 −2 + j5 的极点意味着在 5 rad/s 上振荡、并带有 e^(−2t) 的衰减包络，你必须回到微分方程。本文就沿着这条路走一遍。**

---

## 1. 每个传递函数都是一个伪装成传递函数的微分方程

传递函数 (transfer function) 并不是一个独立的东西。它只是常系数线性常微分方程 (ODE) 的简写。

取一个被控对象 (plant)：

$$G(s) = \frac{Y(s)}{U(s)} = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$

交叉相乘：

$$(s^2 + 2\zeta\omega_n s + \omega_n^2) Y(s) = \omega_n^2 U(s)$$

算子 $s$ 是微分算子 $d/dt$ 在拉普拉斯域 (Laplace domain) 中的别名。因此 $sY(s)$ ↔ $\dot{y}(t)$，$s^2Y(s)$ ↔ $\ddot{y}(t)$。把拉普拉斯变换反过来，你就得到这个 ODE：

$$\boxed{\ddot{y}(t) + 2\zeta\omega_n\,\dot{y}(t) + \omega_n^2\,y(t) = \omega_n^2\,u(t)}$$

这就是**控制方程 (governing equation)**。PID 探索器向你展示的一切——每一条阶跃响应、每一次超调、每一次振荡——都是这个 ODE（或其闭环扩展）的解。

**$G(s)$ 的分母就是 ODE 的左端项。分子就是右端施加到输入上的微分算子。**

---

## 2. 极点 = 齐次解

### 2.1 特征方程

把输入置零（$u(t) = 0$）。剩下的就是**齐次方程 (homogeneous equation)**：

$$\ddot{y}(t) + 2\zeta\omega_n\,\dot{y}(t) + \omega_n^2\,y(t) = 0$$

假设解的形式为 $y(t) = e^{\lambda t}$。代入：

$$\lambda^2 e^{\lambda t} + 2\zeta\omega_n\,\lambda e^{\lambda t} + \omega_n^2 e^{\lambda t} = 0$$

提出 $e^{\lambda t}$（它永远不为零）：

$$\boxed{\lambda^2 + 2\zeta\omega_n\lambda + \omega_n^2 = 0}$$

这就是**特征方程 (characteristic equation)**。它的根就是 $G(s)$ 的**极点 (pole)**。它们正是使分母为零的那些 $s$ 值。

### 2.2 每个极点意味着什么

这些根为：

$$\lambda_{1,2} = -\zeta\omega_n \pm \omega_n\sqrt{\zeta^2 - 1}$$

根据 $\zeta$ 的不同，出现三种情形：

| $\zeta$ | 极点 (Poles) | 齐次解 (homogeneous solution) $y_h(t)$ | 行为 |
|---|---|---|---|
| $\zeta > 1$ | 两个实根：$-\sigma_1, -\sigma_2$ | $A e^{-\sigma_1 t} + B e^{-\sigma_2 t}$ | 两个衰减指数之和——无振荡 |
| $\zeta = 1$ | 重根：$-\sigma$ | $(A + Bt)e^{-\sigma t}$ | 最快的非振荡回归平衡 |
| $\zeta < 1$ | 复根：$-\sigma \pm j\omega_d$ | $e^{-\sigma t}\big(A\cos\omega_d t + B\sin\omega_d t\big)$ | 阻尼振荡 |

其中 $\sigma = \zeta\omega_n$，$\omega_d = \omega_n\sqrt{1-\zeta^2}$。

**这就是关键的洞见**：实部 $\sigma$ 控制衰减*包络 (envelope)*。虚部 $\omega_d$ 控制振荡*频率*。复平面上的每个极点都对应 $y_h(t)$ 中的一个特定项：

- **位于 $−\sigma$ 的极点**：贡献 $e^{-\sigma t}$
- **位于 $−\sigma \pm j\omega_d$ 的极点**：贡献 $e^{-\sigma t}\sin(\omega_d t + \phi)$
- **位于 $+ \sigma$ 的极点**（右半平面 RHP）：贡献 $e^{+\sigma t}$——无界增长——**不稳定**
- **位于 $0 \pm j\omega$ 的极点**：贡献 $\sin(\omega t)$——无阻尼振荡——**临界稳定**

当你拖动 $K_p$ 滑块、看到闭环极点垂直地移动（降低 $\zeta_{\text{eff}}$）时，你*并没有*改变衰减率 $\sigma$。实部 $-\zeta\omega_n$ 是固定的——$K_p$ 只进入平方根下的判别式（见第 5 节）。改变的是虚部 $\omega_d$，它随 $K_p$ 增大。这使得 $\zeta_{\text{eff}} = \sigma / \sqrt{\sigma^2 + \omega_d^2}$ 下降、振荡更加明显，但指数衰减包络 $e^{-\sigma t}$ 保持完全不变。

### 2.3 完整的齐次解

对于一个具有极点 $\lambda_1, \ldots, \lambda_n$（假设互异）的 $n$ 阶系统：

$$y_h(t) = C_1 e^{\lambda_1 t} + C_2 e^{\lambda_2 t} + \cdots + C_n e^{\lambda_n t}$$

每个极点贡献一个**模态 (mode)**。系数 $C_i$ 由初始条件确定。你在阶跃响应图上看到的响应，是这些模态之和再加上受迫响应。

---

## 3. 零点 = 输入如何耦合到各个模态

### 3.1 零点对系数做了什么

极点决定*存在哪些模态*。零点 (zero) 决定*每个模态被输入激励得有多强*。

考虑一个在 $s = -z$ 处有一个零点的系统：

$$G(s) = \frac{s + z}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$

对应的 ODE 是：

$$\ddot{y} + 2\zeta\omega_n\dot{y} + \omega_n^2 y = \dot{u} + z\,u$$

右端现在涉及输入的**导数**。对于阶跃输入（$u(t)=1$，当 $t > 0$ 时 $\dot{u}(t)=0$），受迫项简化为 $z \cdot 1 = z$。ODE 变为：

$$\ddot{y} + 2\zeta\omega_n\dot{y} + \omega_n^2 y = z$$

为求**特解 (particular solution)**（受迫的稳态响应），假设一个常数 $y_p$：则 $\dot{y}_p = 0$ 且 $\ddot{y}_p = 0$。代入：

$$0 + 0 + \omega_n^2 y_p = z \quad\Longrightarrow\quad y_p = \frac{z}{\omega_n^2}$$

等价地，从传递函数出发：$G(0) = \frac{0 + z}{0^2 + 2\zeta\omega_n\cdot 0 + \omega_n^2} = \frac{z}{\omega_n^2}$，这就是从 $u$ 到 $y$ 的**直流增益 (DC gain)**。特解就是直流增益乘以阶跃幅值。

但关键之处在于零点如何影响**留数 (residue)**——即每个模态前面的系数。当你对 $Y(s) = G(s)/s$ 做部分分式展开 (partial fraction expansion) 时：

$$\frac{s+z}{s(s^2 + 2\zeta\omega_n s + \omega_n^2)} = \frac{A}{s} + \frac{B}{s - \lambda_1} + \frac{C}{s - \lambda_2}$$

位于 $−z$ 的零点出现在 $B$ 和 $C$ 的分子中。它可以：
- **减小**邻近极点的留数（当 $z \to \lambda_i$ 时的零极点对消）
- **翻转**留数的符号（造成反向响应——对于 RHP 零点，输出最初朝*错误*方向移动）
- **放大**远处极点的留数

### 3.2 物理直觉

把 ODE 看作 $\mathcal{L}[y] = \mathcal{R}[u]$，其中 $\mathcal{L}$ 是来自分母（极点）的微分算子，$\mathcal{R}$ 是来自分子（零点）的微分算子。

- $\mathcal{L}$ 描述了**系统如何储存与耗散能量**——惯性、摩擦、弹簧。它定义了固有模态。
- $\mathcal{R}$ 描述了**输入及其导数的哪些组合真正推动系统**。位于 $−z$ 的零点意味着系统对输入中的模态 $e^{-zt}$ 是"盲"的。

**这一基本关系**：

$$\text{阶跃响应} = \underbrace{\sum_i C_i e^{\lambda_i t}}_{\text{来自极点的模态}} + \underbrace{y_{ss}}_{\text{直流增益}}$$

极点 $\lambda_i$ 决定*指数*。零点决定*系数 $C_i$*。两者共同决定*你在图上看到什么*。

### 3.3 为什么微分作用能加快响应

在 PID 探索器中，加入 $K_d$ 会引入控制器零点。闭环传递函数变为：

$$T(s) = \frac{(K_d s^2 + K_p s + K_i)\,\omega_n^2}{s^3 + (2\zeta\omega_n + K_d\omega_n^2)s^2 + \omega_n^2(1+K_p)s + K_i\omega_n^2}$$

看分子：$K_d s^2 + K_p s + K_i$ 这些项意味着 ODE 的右端为：

$$K_d\,\ddot{u} + K_p\,\dot{u} + K_i\,u$$

对于参考输入 $r(t)$ 的阶跃，导数项 $\dot{r}$ 和 $\ddot{r}$ 在 $t=0$ 处产生冲激。这些冲激在初始时刻狠狠地*踢*了系统一下，然后消失。结果是：系统更快地到达目标（极点没怎么变，但模态上的系数把能量转移到了衰减更快的分量上）。

---

## 4. 闭环 ODE——PID 实际上做了什么

开环被控对象的 ODE 是：

$$\ddot{y} + 2\zeta\omega_n\dot{y} + \omega_n^2 y = \omega_n^2 u$$

PID 控制器为（D 项采用对输出微分）：

$$u = K_p(r - y) - K_d\,\dot{y} + K_i\!\int_0^t \!(r - y)\,d\tau$$

把 $u$ 代入被控对象 ODE。令 $e = r - y$，并定义 $e_I = \int e\,dt$：

$$\ddot{y} + 2\zeta\omega_n\dot{y} + \omega_n^2 y = \omega_n^2\big[K_p e - K_d\dot{y} + K_i e_I\big]$$

由于 $y = r - e$，我们有 $\dot{y} = \dot{r} - \dot{e}$ 以及 $\ddot{y} = \ddot{r} - \ddot{e}$。对于阶跃参考，当 $t > 0$ 时 $\dot{r} = \ddot{r} = 0$，因此 $\dot{y} = -\dot{e}$ 且 $\ddot{y} = -\ddot{e}$。还要注意 $\dot{e}_I = e$。用误差表示的闭环 ODE 为：

$$\boxed{\ddot{y} + \big(2\zeta\omega_n + K_d\omega_n^2\big)\dot{y} + \omega_n^2(1+K_p)y = \omega_n^2\big[K_p r + K_i e_I\big]}$$

这是一个**三阶** ODE（对积分项微分之后）。闭环系统中的每个极点都是特征方程的一个根：

$$\lambda^3 + (2\zeta\omega_n + K_d\omega_n^2)\lambda^2 + \omega_n^2(1+K_p)\lambda + K_i\omega_n^2 = 0$$

与二阶被控对象 ODE 不同——在二阶情形下每个系数都直接映射到一个物理效应（$\dot{y}$ 项的系数设定衰减率，$y$ 项的系数设定回复力）——这个三次方程有**三个**根，而不是两个。三阶系统没有单一的"阻尼比 (damping ratio)"或"自然频率"。这些概念只适用于诸根中的一对共轭复根。

建立直觉最清晰的方法是先化简到二阶，然后再把第三个根加回来。

**PD 控制（$K_i = 0$）：回到二阶**

常数项消失，因此 $\lambda = 0$ 是一个根。把它提出来：

$$\lambda\big[\lambda^2 + (2\zeta\omega_n + K_d\omega_n^2)\lambda + \omega_n^2(1+K_p)\big] = 0$$

$\lambda=0$ 这个根意味着误差动态可以维持一个常值偏差（被控对象本身没有积分器）。方括号内是一个干净的二阶系统。它的有效参数为：

$$\omega_{\text{eff}} = \omega_n\sqrt{1+K_p}, \qquad \zeta_{\text{eff}} = \frac{2\zeta\omega_n + K_d\omega_n^2}{2\omega_n\sqrt{1+K_p}}$$

现在从增益到物理行为的映射就一目了然了：
- **$K_p$** 增大 $\omega_{\text{eff}}$——它使系统变"硬"，缩短上升时间。但由于 $K_p$ 也出现在 $\zeta_{\text{eff}}$ 的*分母*中，提高 $K_p$ 会降低有效阻尼比，除非同时增大 $K_d$。这就是为什么高增益 P 控制会振荡。
- **$K_d$** 只出现在 $\zeta_{\text{eff}}$ 的分子中——它在不影响自然频率的情况下增加纯阻尼。这就是为什么微分作用能在不减慢响应的前提下消除超调。

**完整 PID（$K_i > 0$）：加入第三个根**

当 $K_i > 0$ 时，常数项非零，系统是真正的三次系统。三个根通常是**一个实极点 + 一对共轭复根**。没有单一的 $\zeta_{\text{eff}}$ 公式能刻画整个系统，但定性效应依然成立：

- **$K_p$** 仍然主要控制这对复根的振荡频率（通过 $\lambda^1$ 项的系数）。
- **$K_d$** 仍然主要增加阻尼，把这对复根和实极点都向左拉（通过 $\lambda^2$ 项的系数）。
- **$K_i$** 控制实极点。小 $K_i$ 让它留在原点附近（稳态误差复位缓慢）。适中的 $K_i$ 把它往左推（复位更快）。过大的 $K_i$ 又把它拉回右边，并可能使系统失稳——这就是经典的积分饱和 (integrator-windup) 失稳。

**主导极点图景**

在大多数整定良好的 PID 回路中，实极点相当快（其衰减如 $e^{-10t}$ 或更快），而那对复根主导着可见的阶跃响应——振荡频率、超调、上升时间。这就是为什么 PD 情形下的二阶直觉通常可以延续到完整 PID：你看的就是那对复根。实极点主要影响误差趋向于零时的长尾收敛 (settling tail)。

---

## 5. 通过 ODE 视角解读根轨迹

**根轨迹 (root locus)** 回答的问题是：当某个参数（通常是 $K_p$）从 0 变到 ∞ 时，闭环特征方程的根如何移动？

从数学上讲，这无非是追踪以下方程的解：

$$\lambda^n + a_{n-1}\lambda^{n-1} + \cdots + a_1\lambda + a_0 = 0$$

随着某个 $a_i$ 随增益变化而变化的轨迹。

当你在 PID 探索器中拖动 $K_p$（且 $K_i = 0$）时，你看到的是以下方程的根：

$$\lambda^3 + (2\zeta\omega_n + K_d\omega_n^2)\lambda^2 + \omega_n^2(1+K_p)\lambda = 0$$

提出 $\lambda$（当 $K_i = 0$ 时积分器极点被控制器零点对消）：

$$\lambda^2 + (2\zeta\omega_n + K_d\omega_n^2)\lambda + \omega_n^2(1+K_p) = 0$$

这是一个**二次方程**。它的根为：

$$\lambda_{1,2} = -\frac{\zeta\omega_n + \tfrac{1}{2}K_d\omega_n^2}{1} \pm \sqrt{\big(\zeta\omega_n + \tfrac{1}{2}K_d\omega_n^2\big)^2 - \omega_n^2(1+K_p)}$$

- 实部：$-\sigma = -(\zeta\omega_n + \frac{1}{2}K_d\omega_n^2)$——在这个 PD 情形下**与 $K_p$ 无关**。阻尼由 $K_d$ 和自然阻尼设定。
- 判别式：$D = \sigma^2 - \omega_n^2(1+K_p)$。随着 $K_p$ 增大，$D$ 变得更负 → 根变成复数 → 出现振荡。

**这就是你在仿真器中所见现象的数学原因**：在没有 $K_d$ 的情况下增大 $K_p$，会沿着一条实部恒定的直线（在仅 PD 的情形下）把极点拉向虚轴，降低 $\zeta_{\text{eff}}$，直到系统振荡。

---

## 6. 零极点对消

### 6.1 为什么要对消一个极点？

开环传递函数中的每个极点都贡献**相位滞后 (phase lag)**。位于 $s = -p$ 的极点使相位移动：

$$\angle G(j\omega) = -\arctan\left(\frac{\omega}{p}\right)$$

在极点频率处（$\omega = p$）这是 −45°。随着频率增加，它趋向 −90°。多个极点叠加——两个极点意味着高频处 −180° 的相位滞后。一旦回路总相位滞后在增益穿越频率处达到 −180°，相位裕度 (phase margin) 就消失了，系统就会振荡。

**慢极点**（小 $p$）尤其有害：它从低频处就开始贡献相位滞后，而那正是你需要控制带宽的地方。为了维持稳定，你被迫保持低增益——这就限制了速度和扰动抑制能力。

在 $s = -z$ 处放置一个控制器零点会注入相位**超前 (lead)**：

$$\angle (j\omega + z) = +\arctan\left(\frac{\omega}{z}\right)$$

如果 $z = p$，零点的正相位会在每个频率上对消极点的负相位。波特图 (Bode plot) 看起来就好像那个极点从未存在过——极点曾消耗的相位裕度被收回，回路增益便可以提高。

这就是零极点对消的目的：不是表面上的化简，而是**收回相位裕度**，从而让控制器在不失稳的前提下能更激进。

### 6.2 对消在机理上如何运作

当控制器零点恰好与被控对象极点重合时，该极点在闭环传递函数部分分式展开中的留数消失。模态 $e^{-pt}$ 在数学上依然存在，但输入无法激励它——它的系数为零。

在 ODE 中，该模态在齐次解和受迫解中以大小相等、符号相反的系数同时出现。它们相互抵消。系统的响应就好像那个极点不存在。

这就是为什么 PID 整定经常把控制器零点放在慢的被控对象极点附近：去"抹掉"那些吃掉相位裕度、限制性能的迟缓模态。

### 6.3 隐患

精确对消要求精确知道极点位置。在实际中，参数不确定性意味着零点永远无法完美地落在极点上。结果是一个**偶极子 (dipole)**——一个极点和一个零点彼此靠近但不重合。偶极子会留下一个小的残余模态：阶跃响应中一条长而缓慢的尾巴。

对消也只对**稳定极点**（位于左半平面 LHP）才安全。RHP 极点无法被 RHP 零点对消——任何失配都会留下一个无界增长的不稳定模态。

在实际中，部分对消通常就足够了。把零点放在慢极点稍偏左的位置，可以把它的留数减小到迟缓模态在阶跃响应中不再可见的程度，而不需要精确匹配。

---

## 7. 小结：ODE 才是基本真理

| 概念 | 传递函数视角 | ODE 视角 |
|---|---|---|
| 位于 $-\sigma$ 的极点 | $1/(s+\sigma)$ | $y_h(t)$ 中的一个模态 $e^{-\sigma t}$ |
| 位于 $-\sigma \pm j\omega$ 的极点 | $1/(s^2 + 2\sigma s + \sigma^2+\omega^2)$ | $y_h(t)$ 中的一个模态 $e^{-\sigma t}\sin(\omega t + \phi)$ |
| 位于 RHP 的极点（$\sigma > 0$） | 实部为正的分母根 | 一个无界增长的模态 $e^{+\sigma t}$ |
| 位于 $-z$ 的零点 | 分子中的 $s+z$ | 右端的 $\dot{u} + zu$——改变输入如何激励每个模态 |
| RHP 零点 | $s - z$ 且 $z>0$ | 造成反向响应——留数符号翻转，输出最初朝错误方向移动 |
| $K_p$ 增大 | 提高复极点的振荡频率（更高的 $\omega_d$） | 增大 $\lambda^1$ 项的系数——提高 $\omega_{\text{eff}}$ 但降低 $\zeta_{\text{eff}}$（除非 $K_d$ 补偿） |
| $K_d$ 增大 | 把极点向左移 | 增大 ODE 中 $\dot{y}$ 项的系数——纯能量耗散 |
| $K_i > 0$ | 在原点添加一个极点，添加控制器零点 | 添加 $\int e\,dt$ 项——保证 $e \to 0$，使系统阶数加 1 |

每当你在 PID 探索器中移动一个滑块，你都是在修改一个微分方程的系数。图上的极点和零点只是把该方程的解可视化的一种紧凑方式。阶跃响应是同一方程的数值解。**ODE 才是系统真正遵循的东西。**
