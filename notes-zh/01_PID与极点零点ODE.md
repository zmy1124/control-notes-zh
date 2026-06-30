# Lesson 1：PID，以及"你拖的其实是一个微分方程的根"

三个中文页面已就位。现在正式开讲 **Lesson 1**。先把本课要打开的中文页面给你——建议左边浏览器开着、右边看我讲：

📂 本课页面（直接点开）
- 🎛️ [PID Explorer 中文版](pid_explorer-zh.html) —— 主交互器，拖滑块看零极点和阶跃响应
- 📈 [Zero-Effect Explorer 中文版](zero_effect_explorer-zh.html) —— 专门玩"零点"
- 📐 [《极点、零点与微分方程》中文版](poles_zeros_ode-zh.html) —— 深度推导文章

> 本课的所有公式、读数、预设名字，都能在上面三个页面里一一对上号。读到推导卡住时，回去拖一下对应的滑块，看图上的 × 和 ∘ 怎么动，比盯着公式更快开窍。

---

## 1.1 先建立对应关系：打开 PID Explorer

先点开 [PID Explorer 中文版](pid_explorer-zh.html)。你会看到三块东西：

- **左侧滑块**：对象参数（$\omega_n$、$\zeta$）和三个增益 $K_p, K_i, K_d$；
- **右上阶跃响应图 (Step Response)**：蓝线闭环 (closed-loop)、灰色虚线开环 (open-loop) 基线；右上角实时显示 OS（超调 overshoot）、SS err（稳态误差 steady-state error）、$t_r$（上升时间 rise time）、$t_s$（调节时间 settling time）。
- **右下 s 平面图 / 极点-零点图 (Pole–Zero Map)**：极点（× 叉号）和零点（∘ 圆圈）的位置——红色 × 是闭环极点 (CL poles)，灰色 × 是对象开环极点 (OL poles)，蓝色 ∘ 是左半平面零点、品红 ∘ 是右半平面零点。

左侧中间还有一组**有效闭环参数 (Effective Closed-Loop Parameters)** 读数：$\zeta_{\text{eff}}$、$\omega_{n,\text{eff}}$、Overshoot、SS Error。这四个数字是本课的"仪表盘"，后面每一步动手任务都要盯着它们看。

这个对象本身是一个**标准二阶系统 (second-order plant)**（页面顶栏写着 $G(s)=\omega_n^2/(s^2+2\zeta\omega_n s+\omega_n^2)$）：

$$G(s) = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}$$

为什么从二阶开始？因为**几乎所有真实机电系统在工作点附近都近似二阶**——一个储能元件（惯量/电感）+ 一个耗能元件（阻尼/电阻）。你的机械臂单关节，去掉非线性耦合后，就是一个二阶系统：$J\ddot\theta + B\dot\theta = \tau$。所以二阶不是玩具，是**一切的原型**。

### 旁注：滑块到底能拖到哪里（Explorer 的实际量程）

调参之前先知道边界，免得拖到极端值看到怪现象还以为是 bug。Explorer 里的实际范围是：

| 滑块 | 范围 | 默认值 | 含义 |
|---|---|---|---|
| $\zeta$ | 0.05 – 2 | 0.50 | 对象自身阻尼比 |
| $\omega_n$ | 0.3 – 8 rad/s | 2.0 | 对象自然频率 |
| $K_p$ | 0 – 20 | 3.00 | 比例增益 |
| $K_d$ | 0 – 5 | 0.80 | 微分增益 |
| $K_i$ | 0 – 10 | 0.40 | 积分增益 |

默认开机就停在 **PID Tuned** 预设（$\zeta=0.5,\ \omega_n=2,\ K_p=3,\ K_d=0.8,\ K_i=0.4$）。

### 旁注：侧栏里那个 "What is ζ?" 折叠块讲了什么

Explorer 侧栏有个可展开的 **"ζ 是什么 (What is ζ?)"** 小卡片，它把阻尼比讲成了一个**质量-弹簧-阻尼 (mass-spring-damper)** 的故事，值得抄在这里，因为它正是后面所有推导的物理底座：

$$m\ddot x + c\dot x + kx = 0$$

- $c$ = 阻尼系数 (damping coefficient)——**反抗速度**的力。质量动得越快，阻尼往回拽得越狠，方向永远跟运动相反。
- $k$ = 弹簧刚度 (spring stiffness)，$m$ = 质量。
- 阻尼比定义为 **"实际阻尼 / 临界阻尼"**：

$$\zeta = \frac{c}{2\sqrt{km}}$$

卡片里给的三态表（直接照搬）：

| $\zeta$ | 状态 | 行为 |
|---|---|---|
| $\zeta<1$ | 欠阻尼 (underdamped) | 振荡 |
| $\zeta=1$ | 临界阻尼 (critically damped) | 最快、无超调 |
| $\zeta>1$ | 过阻尼 (overdamped) | 慢、无振荡 |

把 $m\ddot x + c\dot x + kx = 0$ 两边除以 $m$，对比标准式 $\ddot x + 2\zeta\omega_n\dot x + \omega_n^2 x = 0$，立刻得到 $\omega_n=\sqrt{k/m}$、$2\zeta\omega_n = c/m$，于是 $\zeta = c/(2\sqrt{km})$ —— 这就是卡片那个公式的来历。记住这个对应关系，后面"加 $K_d$ 等于加阻尼系数 $c$""加 $K_p$ 等于加弹簧刚度 $k$"就全是直觉了。

---

## 1.2 三个项各自在干什么（边拖边看）

PID 控制律 (control law)（Explorer 顶栏写作 $C(s)=K_p + K_d\cdot s + K_i/s$）：

$$u(t) = \underbrace{K_p\, e(t)}_{\text{比例 P}} + \underbrace{K_i\!\int e\,dt}_{\text{积分 I}} + \underbrace{K_d\,\dot e(t)}_{\text{微分 D}},\qquad e = r - y$$

在 Explorer 里逐个试（建议每次只动一个，观察 s 平面的 × 怎么移动）：

| 项 | 直觉 | 在 s 平面上的效果 | 副作用 |
|---|---|---|---|
| **$K_p$ 比例** | "误差越大，推得越猛" | 把极点往**虚轴上方/下方**推 → 变快、但更振荡 | 太大→欠阻尼振荡；单独用有**稳态误差** |
| **$K_i$ 积分** | "只要还有误差，就持续加码" | 在原点附近加一个极点 → **消除稳态误差** | 增加滞后→更易振荡、超调；会 **windup** |
| **$K_d$ 微分** | "误差在快速变小？那我先松油门" | 增大极点实部的负值 → **加阻尼、压振荡** | **放大高频噪声**（关键工程痛点） |

这张表你本科应该见过。但 Explorer 想让你看到的，是**它们在 s 平面上到底把极点搬到哪去了**。这就引出本课真正的核心。

### 预设速查：七个按钮各演示什么

Explorer 侧栏底部有七个预设按钮 (presets)，每一个都是一个精心挑的教学场景。拿默认对象 $\zeta=0.5,\ \omega_n=2$ 来说：

| 按钮 | $K_p$ | $K_d$ | $K_i$ | 演示什么 / 你该看什么 |
|---|---|---|---|---|
| **No Control（无控制）** | 0 | 0 | 0 | 闭环 = 开环。蓝线和灰虚线重合，响应完全由对象那对极点 ($\zeta=0.5$) 决定。这是"基线"。 |
| **P Only（纯比例）** | 5 | 0 | 0 | 加大 $K_p$ 后极点上虚轴、振荡明显，而且末端**停在 1.0 下方**——亲眼看稳态误差。 |
| **PD** | 3 | 1 | 0 | 加了 $K_d$，振荡被压下去；但仍无积分，末端**还是有稳态误差**。这是体会"$K_d$ 调阻尼"的最干净场景。 |
| **PI** | 3 | 0 | 0.6 | 没有 $K_d$，靠 $K_i$ 把末端拉到 1.0；代价是相位滞后→超调变大。看"I 消稳态误差"。 |
| **PID Tuned（整定好的 PID）** | 3 | 0.8 | 0.4 | 默认预设。三项配平：快、超调小、无稳态误差。这是"好控制器长什么样"的参照。 |
| **Aggressive（激进）** | 10 | 0.3 | 2 | 增益拉满。$K_p=10$、$K_i=2$ 而 $K_d$ 只有 0.3——看高增益+弱阻尼+强积分如何把系统逼到大超调、长振荡，甚至触发顶栏的 **UNSTABLE** 红标。 |
| **Heavy D（重微分）** | 2 | 3 | 0 | $K_d=3$ 极大。响应被阻尼压成**过阻尼 (overdamped)**、慢吞吞、几乎不超调，$\zeta_{\text{eff}}\ge1$。看"阻尼过头反而拖慢"。 |

> **建议顺序**：No Control → P Only → PD → PI → PID Tuned，正好走一遍"对象本身 → 加 P 看到误差 → 加 D 压振荡 → 加 I 消误差 → 三项配平"的完整故事线。Aggressive 和 Heavy D 是两个极端反例。

---

## 1.3 核心洞见：你拖的不是 $K_p$，是特征方程的判别式

这是本课最重要的一句话，也是从"调参直觉"升级到"会设计"的分水岭。请打开 [《极点、零点与微分方程》中文版](poles_zeros_ode-zh.html) 对照——下面的推导就是把那篇文章的第 1、2、4、5 节按需要展开。

### 1.3.1 传递函数就是伪装的 ODE

**每一个传递函数都是一个伪装的微分方程。** $s$ 就是 $d/dt$ 在拉普拉斯域 (Laplace domain) 的替身：$sY(s)\leftrightarrow\dot y(t)$，$s^2Y(s)\leftrightarrow\ddot y(t)$。把对象 $G(s)=Y/U$ 交叉相乘：

$$(s^2 + 2\zeta\omega_n s + \omega_n^2)\,Y(s) = \omega_n^2\,U(s)$$

逆变换回时域，得到**控制方程 (governing equation)**：

$$\boxed{\ddot y + 2\zeta\omega_n\dot y + \omega_n^2 y = \omega_n^2 u}$$

**分母 ↔ ODE 左端（系统固有动态），分子 ↔ 右端施加到输入上的算子。** Explorer 给你看的每一条阶跃响应、每一次超调，都是这个 ODE（或其闭环扩展）的解。

### 1.3.2 极点 = 齐次解的模态（为什么 $-2+j5$ 意味着 5 rad/s 振荡 + $e^{-2t}$ 衰减）

把输入置零 $u=0$，剩下**齐次方程 (homogeneous equation)** $\ddot y + 2\zeta\omega_n\dot y + \omega_n^2 y = 0$。试解 $y=e^{\lambda t}$，提出永不为零的 $e^{\lambda t}$，得到**特征方程 (characteristic equation)**：

$$\boxed{\lambda^2 + 2\zeta\omega_n\lambda + \omega_n^2 = 0}\quad\Longrightarrow\quad \lambda_{1,2} = -\zeta\omega_n \pm \omega_n\sqrt{\zeta^2-1}$$

它的根就是 $G(s)$ 的**极点 (pole)**。按 $\zeta$ 分三种情形，每种对应一种**齐次解 (homogeneous solution)** $y_h(t)$：

| $\zeta$ | 极点 | $y_h(t)$ | 行为 |
|---|---|---|---|
| $\zeta>1$ | 两实根 $-\sigma_1,-\sigma_2$ | $Ae^{-\sigma_1 t}+Be^{-\sigma_2 t}$ | 双指数衰减，无振荡（过阻尼） |
| $\zeta=1$ | 重根 $-\sigma$ | $(A+Bt)e^{-\sigma t}$ | 最快的非振荡回归（临界阻尼） |
| $\zeta<1$ | 复根 $-\sigma\pm j\omega_d$ | $e^{-\sigma t}(A\cos\omega_d t+B\sin\omega_d t)$ | 阻尼振荡（欠阻尼） |

其中 $\sigma=\zeta\omega_n$（衰减率）、$\omega_d=\omega_n\sqrt{1-\zeta^2}$（阻尼振荡频率 damped frequency）。**这就是关键洞见**：

- **实部 $\sigma$ 控制衰减包络 (envelope) $e^{-\sigma t}$；虚部 $\omega_d$ 控制振荡频率。**
- 位于 $-\sigma\pm j\omega_d$ 的极点 → 贡献 $e^{-\sigma t}\sin(\omega_d t+\phi)$。
- 所以一个位于 $\boldsymbol{-2+j5}$ 的极点，就意味着以 **5 rad/s** 振荡、被 $\boldsymbol{e^{-2t}}$ 的包络压住衰减——这正是开篇那句话的全部数学内容。
- 位于 $+\sigma$（右半平面 RHP）的极点 → $e^{+\sigma t}$ 无界增长 → **不稳定**（这就是 Explorer 顶栏 UNSTABLE 红标亮起时图上发生的事）。
- 位于 $0\pm j\omega$ 的极点 → $\sin\omega t$ 无阻尼振荡 → **临界稳定**。

$n$ 阶系统（极点互异）的完整齐次解是各模态之和 $y_h=\sum_i C_i e^{\lambda_i t}$，每个极点贡献一个**模态 (mode)**，系数 $C_i$ 由初值定。**你在阶跃响应图上看到的，就是这些模态之和再加上受迫的稳态项。**

> **一个常被误解的点**：当你拖 $K_p$ 看到极点"竖直地"上下移动、$\zeta_{\text{eff}}$ 掉下去时，在纯 PD 情形里你**并没有改变衰减率 $\sigma$**——实部是固定的，$K_p$ 只钻进根号里的判别式（见 1.3.4）。变的是虚部 $\omega_d$，它随 $K_p$ 增大，于是 $\zeta_{\text{eff}}=\sigma/\sqrt{\sigma^2+\omega_d^2}$ 下降、振荡更明显，但指数包络 $e^{-\sigma t}$ 纹丝不动。

### 1.3.3 把 PID 代进对象：闭环 ODE

现在把控制器代进去。Explorer 用的是**对输出微分 (derivative on output)** 的实现：

$$u = K_p(r-y) - K_d\dot y + K_i\!\int_0^t(r-y)\,d\tau$$

代入对象 ODE（令 $e=r-y$，$e_I=\int e\,dt$），对阶跃参考 $t>0$ 时 $\dot r=\ddot r=0$，整理出**用误差表示的闭环 ODE**：

$$\boxed{\ddot y + (2\zeta\omega_n + K_d\omega_n^2)\dot y + \omega_n^2(1+K_p)y = \omega_n^2[K_p r + K_i e_I]}$$

对积分项再微分一次，得到三阶**闭环特征方程**：

$$\lambda^3 + (2\zeta\omega_n + K_d\omega_n^2)\lambda^2 + \omega_n^2(1+K_p)\lambda + K_i\omega_n^2 = 0$$

> 这正是 Explorer 源码里 `computePolesAndZeros` 解的那个三次多项式 $s^3+(2\zeta\omega_n+K_d\omega_n^2)s^2+\omega_n^2(1+K_p)s+K_i\omega_n^2=0$。s 平面上那些红色 × 就是它用 Cardano 公式解出来的三个根。

三阶系统有**三个根**，没有单一的"阻尼比"或"自然频率"——那两个概念只对其中**一对共轭复根**才有意义。所以最清楚的办法是：**先化简到二阶（PD），再把第三个根加回来（完整 PID）**。

### 1.3.4 PD 情形（$K_i=0$）：回到干净的二阶

当 $K_i=0$ 时常数项消失，$\lambda=0$ 是一个根，提出来：

$$\lambda\big[\lambda^2 + (2\zeta\omega_n + K_d\omega_n^2)\lambda + \omega_n^2(1+K_p)\big] = 0$$

方括号是一个干净的二阶系统。用二次求根公式，闭环极点是：

$$\lambda_{1,2} = -\underbrace{\Big(\zeta\omega_n + \tfrac{1}{2}K_d\omega_n^2\Big)}_{\text{实部：衰减率}\ \sigma} \pm \sqrt{\Big(\zeta\omega_n + \tfrac{1}{2}K_d\omega_n^2\Big)^2 - \omega_n^2(1+K_p)}$$

盯住这个式子，三件事一下子全通了：

1. **增大 $K_p$** → 根号里 $-\omega_n^2(1+K_p)$ 这项变得更负 → 判别式 $D=\sigma^2-\omega_n^2(1+K_p)$ 由正变负 → 根从两个实数变成一对**共轭复数** → **振荡出现**。你在 Explorer 里看到 $\zeta_{\text{eff}}$ 掉到 1 以下、阶跃响应开始抖，就是 $D$ 穿过 0 的这一刻。注意：**在纯 PD 下实部 $\sigma$ 与 $K_p$ 无关**，所以增大 $K_p$ 是把极点沿一条"实部恒定的竖直线"往虚轴方向推。
2. **增大 $K_d$** → 实部 $-\sigma=-(\zeta\omega_n + \tfrac12 K_d\omega_n^2)$ 变得更负 → 极点**整体左移** → 衰减更快、振荡被压住。$K_d$ 只进实部、不进 $\omega_{n,\text{eff}}$，所以它是"纯加阻尼"。
3. 于是可以直接读出**有效阻尼比与有效自然频率**：

$$\boxed{\omega_{n,\text{eff}} = \omega_n\sqrt{1+K_p},\qquad \zeta_{\text{eff}} = \frac{\zeta\omega_n + \tfrac12 K_d\omega_n^2}{\omega_{n,\text{eff}}}}$$

> **这就是 Explorer 里那两个读数 $\zeta_{\text{eff}}$、$\omega_{n,\text{eff}}$ 的来历。** 它不是魔法，是代数。一旦你能在脑子里写出这个式子，"加大 Kd 压振荡"就从"老师说的经验"变成了"我看得见的极点左移"。
>
> 补一句源码层面的真相：Explorer 算这两个读数时（函数 `analyzeDominantPoles`）并不死套上面公式，而是**先解出闭环极点，挑出离虚轴最近的那对共轭复根**（主导极点 dominant poles），再用 $\sigma=-\mathrm{Re}(p)$、$\omega_{n,\text{eff}}=|p|$、$\zeta_{\text{eff}}=\sigma/|p|$ 反算。两种算法在 PD 情形下结果一致；这种"取主导极点"的做法对完整 PID（1.3.5）也成立，这正是为什么二阶直觉能延续过去。

**$K_p$ 在动 $\omega_n$（快慢），$K_d$ 在动 $\zeta$（阻尼）。** 这是 PID 调参的物理图像。也正因为这种解耦，**PD 让你能独立整定 $\zeta_{\text{eff}}$ 和 $\omega_{n,\text{eff}}$**（Explorer 的 insight 原话：*"PD control lets you tune ζ_eff and ωₙ_eff independently: Kp sets speed, Kd sets damping"*）。

### 1.3.5 完整 PID（$K_i>0$）：把第三个根加回来

$K_i>0$ 时常数项非零，系统是真正的三次系统，三个根通常是**一个实极点 + 一对共轭复根**。没有单一 $\zeta_{\text{eff}}$ 公式能刻画整体，但定性结论照旧：

- **$K_p$** 主要控制那对复根的振荡频率（经 $\lambda^1$ 项系数）。
- **$K_d$** 主要加阻尼，把复根和实极点都往左拉（经 $\lambda^2$ 项系数）。
- **$K_i$** 控制那个实极点：太小→它赖在原点附近（稳态误差复位慢）；适中→往左推（复位快）；**太大→又把它拉回右边甚至越过虚轴失稳**——这就是经典的积分饱和 (integrator-windup) 失稳，正是 Aggressive 预设 ($K_i=2$) 想让你看到的危险区。

**主导极点图景**：整定良好的 PID 里，那个实极点往往很快（衰减如 $e^{-10t}$ 或更快），可见的阶跃响应——振荡、超调、上升时间——由那对复根主导。所以 1.3.4 的二阶直觉通常能延续到完整 PID：**你看的就是那对复根**；实极点只影响误差趋零时的长尾收敛 (settling tail)。

---

## 1.4 通过 ODE 看根轨迹：拖增益时极点为什么这样动

**根轨迹 (root locus)** 问的是：当某参数（通常 $K_p$）从 0 扫到 ∞，闭环特征方程的根怎么移动？本质就是追踪 $\lambda^n+a_{n-1}\lambda^{n-1}+\cdots+a_0=0$ 的根随某个系数 $a_i$ 变化的轨迹。

在 Explorer 里拖 $K_p$（且 $K_i=0$）时，你追的是

$$\lambda^2 + (2\zeta\omega_n + K_d\omega_n^2)\lambda + \omega_n^2(1+K_p) = 0$$

的根（积分器极点在 $K_i=0$ 时被控制器零点对消，已提出 $\lambda$）。回到 1.3.4 的求根式：

- **实部** $-\sigma=-(\zeta\omega_n+\tfrac12K_d\omega_n^2)$：在这个 PD 情形下**与 $K_p$ 无关**，阻尼由 $K_d$ 和对象自身阻尼定。
- **判别式** $D=\sigma^2-\omega_n^2(1+K_p)$：$K_p$ 越大 $D$ 越负 → 根变复数 → 振荡。

**这就是你在仿真器里所见现象的数学原因**：没有 $K_d$ 时单纯加大 $K_p$，会沿一条实部恒定的竖直线把极点推向虚轴，降低 $\zeta_{\text{eff}}$，直到系统振荡。把这一招系统化、再配上频域工具，就是 Lesson 2 的内容。

---

## 1.5 零点：为什么微分会"加速"，以及右半平面零点的硬限制

极点决定**系统有哪些自然模态**（衰减多快、振荡多少），但**零点决定每个模态被激发得有多强**。现在打开 [Zero-Effect Explorer 中文版](zero_effect_explorer-zh.html)。

### 1.5.1 零点在 ODE 里到底是什么——以及它如何动留数

在 $s=-z$ 处有一个零点的系统 $G(s)=\dfrac{s+z}{s^2+2\zeta\omega_n s+\omega_n^2}$，对应 ODE 右端出现**输入的导数**：

$$\ddot y + 2\zeta\omega_n\dot y + \omega_n^2 y = \dot u + z\,u$$

对阶跃输入（$t>0$ 时 $\dot u=0$），受迫项化为 $z$，**特解 (particular solution)** $y_p=z/\omega_n^2$——这正是直流增益 (DC gain) $G(0)$。但零点真正的作用是改**留数 (residue)**：对 $Y(s)=G(s)/s$ 做部分分式展开 (partial fraction expansion)，

$$\frac{s+z}{s(s^2+2\zeta\omega_n s+\omega_n^2)} = \frac{A}{s} + \frac{B}{s-\lambda_1} + \frac{C}{s-\lambda_2}$$

那个 $-z$ 出现在 $B,C$ 的分子里，于是它能：**减小**邻近极点的留数（$z\to\lambda_i$ 时零极点对消）、**翻转**留数符号（反向响应——RHP 零点）、或**放大**远处极点的留数。

一句话物理直觉：把 ODE 写成 $\mathcal L[y]=\mathcal R[u]$，左边算子 $\mathcal L$（来自分母/极点）描述系统**如何储存与耗散能量**、定义固有模态；右边算子 $\mathcal R$（来自分子/零点）描述**输入及其导数的哪种组合真正推动系统**。位于 $-z$ 的零点意味着系统对输入里的模态 $e^{-zt}$ "盲视"。

### 1.5.2 微分作用 = 加一个左半平面零点 = 把响应往前拉

在 PID 里，$K_d$ 引入控制器零点。回看 1.3.3 的闭环传递函数，分子是 $K_d s^2+K_p s+K_i$，对应 ODE 右端 $K_d\ddot u+K_p\dot u+K_i u$。对阶跃参考，$\dot r,\ddot r$ 在 $t=0$ 处产生冲激，**狠狠踢系统一脚**然后消失——能量被转移到衰减更快的成分上，**响应被往前拉、上升更快**。

> Explorer 源码里，PD（$K_i=0$）时控制器零点在 $s=-(K_p/K_d)$ 附近（更精确：解 $K_d s^2+K_p s+K_i=0$）。这是一个**左半平面零点 (LHP zero)**。

在 Zero-Effect Explorer 里把零点放左半平面、由远拉近，会看到响应越来越"急"、超调增大。它的 insight 用 $\text{rel}=|z|/\omega_n$ 把效果分三档（直接照搬阈值）：

- $\text{rel}>5$（远）：*"Zero is far — negligible effect"*，零点太远，几乎没影响（留数变化很小）。
- $1.5<\text{rel}\le5$（中）：*"LHP zero adds moderate derivative kick — more overshoot, faster rise"*，中等微分踢打，超调增、上升快。
- $\text{rel}\le1.5$（近）：*"LHP zero is close to origin! Strong derivative kick — aggressive speed/overshoot trade-off"*，强微分踢打，激进的"快 vs 超调"权衡。

### 1.5.3 右半平面零点 = 非最小相位 = 硬限制（反向冲的数学）

把零点拖到**右半平面 (RHP)**，会看到标志性现象：阶跃响应**一开始朝反方向走**（先下冲 undershoot），然后才回正。这不是噪声，是数学必然。

**为什么必然反向冲？** 看 RHP 零点系统 $G(s)=\dfrac{-(s-z)}{(s+p_1)(s+p_2)}$（$z>0$，已归一化使直流增益为正）。它的阶跃响应可拆成

$$y(t) = \underbrace{y_\infty}_{\text{终值}>0} \;-\; \underbrace{z\cdot(\text{某个正的瞬态项})}_{\text{初期为正、把 }y\text{ 往下拽}}$$

更直接的判据：对阶跃，输出初始斜率与终值**符号相反**。RHP 零点让分子在 $t=0^+$ 主导出一个反号的快速项，于是 $y$ 先往错误方向走，等那个反号项衰减后，慢的极点模态才把 $y$ 拉到正确终值——**先退一步，才能进两步**。

> **RHP 零点为什么是"硬限制"？** 因为它给系统**带宽设了天花板**，而且**无论你怎么调控制器都消不掉**（你不能用极点去对消一个 RHP 零点——那会制造一个不稳定的隐藏模态）。Zero-Effect Explorer 的 insight 把这一点量化了：近 RHP 零点时它直接报 *"severe undershoot! Hard bandwidth limit ≈ |z|/2"*——**可用带宽大约被卡在 $|z|/2$**。物理直觉的经典例子：倒车入库方向先反打、飞机抬升瞬间高度先掉、锅炉汽包水位的"虚假水位"现象（Explorer insight 原话：*"boiler drum level — adding cold feedwater drops the level before it rises"*，加冷给水时水位先降后升）。

### 1.5.4 Zero-Effect Explorer 的滑块与七个预设

这个页面和 PID Explorer 长得像，但侧栏换成了**三张零点卡片 (zero cards)**，每张有一个开关 (toggle) 和一个位置滑块，范围 **−15 到 +15**（左边标 LHP◀、右边标 ▶RHP，**负=左半平面，正=右半平面**）。三张卡片默认位置分别是 z1=−4（开启）、z2=−1.5、z3=+2.5；颜色分别是青、绿、品红，对应阶跃图上的曲线颜色。图上灰虚线永远是 **baseline（无零点）** 基线，叠加 ≥2 个零点时还会画一条白色虚线表示"组合效果 (combined)"。

七个预设（对象固定 $\zeta=0.5,\ \omega_n=2$）：

| 按钮 | 零点位置 | 演示什么 / 该看什么 |
|---|---|---|
| **Baseline（基线）** | 无 | 纯二阶系统，响应只由两个极点决定。所有对比的起点。 |
| **LHP: far (z=−10)** | $-10$ | 远 LHP 零点（rel=5）。曲线几乎贴着 baseline——**远零点可忽略**。 |
| **LHP: near (z=−0.8)** | $-0.8$ | 近 LHP 零点（rel=0.4）。强微分踢打，**超调明显增大、上升变急**。这就是 $K_d$ 放太大时发生的事。 |
| **RHP: far (z=+6)** | $+6$ | 远 RHP 零点（rel=3）。轻微反向冲——*"minor effect"*，但已能看见非最小相位的苗头。 |
| **RHP: near (z=+0.7)** | $+0.7$ | 近 RHP 零点（rel=0.35）。**剧烈下冲**，带宽天花板 ≈ 0.35。这是你这辈子都要记住的"非最小相位长相"。 |
| **Two LHP zeros（两个左零点）** | $-3,\ -1.5$ | 两个 LHP 零点叠加，看白色组合曲线——*"each adds its own derivative kick"*，每个零点各踢一脚、效果叠加。 |
| **LHP + RHP mix（左右混合）** | $-4,\ +2$ | 一左一右。LHP 想加速、RHP 想反向冲，看两种效应在同一条曲线上打架。 |

右上角的 metrics 实时显示 baseline 和每条零点曲线的 **OS（超调）** 与 **US（下冲 undershoot，负值）**，组合曲线另给一条白色 metric。

**这一点对你的双臂研究极其重要**：柔性关节、谐波减速器的弹性、长悬臂的结构柔性，都会引入 RHP 零点或近似非最小相位行为。它意味着**你的位置环带宽有一个物理上限，再好的控制器也突破不了**——这正是 Lesson 2 的"水床效应/Bode 积分"要从频域再讲一遍的同一件事。遇到带宽上不去，别一味加增益，先怀疑是不是撞上了非最小相位/柔性模态的墙。

---

## 1.6 积分项与它的麻烦：稳态误差 vs windup

把 $K_i$ 拉起来（或直接点 **PI / PID Tuned** 预设），看 Explorer 里阶跃响应的**末端**：纯 PD 时蓝线常常停在目标线**下方一点**（稳态误差，Explorer 读数 **SS Error** 会显示百分比），加了 I 之后慢慢爬到 1.0，SS Error 归零。

- **为什么 I 能消除稳态误差？** 这是**内模原理 (internal model principle)** 的最简单实例：要无差地跟踪一个常值参考、抑制一个常值扰动，控制器里必须含有该信号的模型——常值信号的模型就是积分器 $1/s$。只要还有残差，积分器就一直累加，直到残差为零才停。从 1.3.3 的闭环 ODE 也能看出：$K_i\!\int e\,dt$ 这一项使系统阶数 +1，并保证 $e\to0$。
- **代价**：积分器是一个**极点在原点**的环节，纯滞后 −90° 相位，会**吃掉相位裕度 (phase margin)**→ 更易超调、振荡（PI 预设里你能直接看到超调比 PD 大）。
- **windup（积分饱和）**：真实执行器会饱和。一旦输出被限幅，积分器还在傻傻累加，等误差反号时它憋了一肚子的量要吐出来 → 巨大超调。（注意：PID Explorer 本身不带饱和限幅，所以这里看不到 windup；它是 Lesson 2 抗饱和 (anti-windup) 的主题，也是九大问题里的**问题 3「约束」**第一次正面撞上 PID。要直观看 windup，留到 `servo_motor_pid.html`。）

---

## 1.7 零极点对消：一个进阶但实用的技巧

PID 整定里常把控制器零点放在**慢的对象极点**附近，去"抹掉"它。原理（见 poles_zeros_ode-zh 第 6 节）：

- 开环每个极点都贡献**相位滞后 (phase lag)**，慢极点（小 $p$）从低频就开始吃相位裕度，逼你压低增益、限制带宽。
- 在 $s=-z$ 放一个控制器零点注入**相位超前 (lead)**；若 $z=p$，零点的正相位在每个频率上对消极点的负相位，波特图 (Bode plot) 看起来就像那个极点从没存在过——**收回的相位裕度让你能把增益开得更激进**。这才是对消的真正目的，不是表面化简。
- **机理**：零点恰好压在极点上时，该极点在闭环留数为零，模态 $e^{-pt}$ 数学上还在、但输入激不动它。
- **隐患**：精确对消要精确知道极点位置，现实中总有失配，留下一个**偶极子 (dipole)**——阶跃响应里一条又长又慢的尾巴。而且对消只对**稳定（LHP）极点**安全，**RHP 极点绝不能用 RHP 零点去对消**，任何失配都会留下无界增长的不稳定模态。实务上"部分对消"（把零点放在慢极点稍偏左）通常就够了。

---

## 1.8 回到九大问题：给 PID 定位

用 Lesson 0 那张判断表给 PID 打个分：

- ✅ 问题 2（惯性）：D 项提供阻尼，I+P 处理一阶滞后；
- ✅ 问题 5（扰动）：I 项抑制常值扰动；
- ⚠️ 问题 1（量测）：D 项放大噪声——所以工业界常只用 PI，或用**带滤波的微分**；
- ❌ 问题 3（约束）：只能靠抗饱和**打补丁**；
- ❌ MIMO / 协调：天生 SISO，**这是它在你双臂上的根本短板**。

---

## 1.9 结合你的方向：PID 在双臂上的真实地位

别误会——PID 在机器人里**没有过时**，它在最底层活得好好的：

1. **独立关节 PD + 重力补偿**：$\tau = K_p(q_d - q) + K_d(\dot q_d - \dot q) + g(q)$。这是机械臂最经典的控制律，而且有**Lyapunov 稳定性证明**（重力补偿 PD 对调节问题全局渐近稳定）。这里的 $g(q)$ 就是 1.5 节说的**前馈**，PD 只管修正残差。
2. **它的天花板**：双臂的**动力学耦合**（$M(q)$ 非对角、科氏力 $C(q,\dot q)$）会让"每个关节独立 PD"在高速、重载、双臂协同时性能崩坏——一条臂动会给另一条当扰动。独立 PID 没有"协调多个执行器"的能力（缺 MIMO）。
3. 这正是后面 **computed-torque（计算力矩法，本质是反馈线性化 feedback linearization）→ LQR → WBC-QP → NMPC** 一路要补的东西。

所以 Lesson 1 的定位是：**PID 是你必须吃透的底座和直觉来源，但它在双臂上只能做最内层；理解它的极限，就理解了后面每一代为什么要出现。**

---

## 1.10 动手任务（在 Explorer 里做，建立肌肉记忆）

带着 1.3 的公式去拖滑块，**每一步都盯住左侧的 $\zeta_{\text{eff}}$、$\omega_{n,\text{eff}}$ 读数和右下 s 平面的 × ∘**：

1. **找临界阻尼**：从 No Control 出发，只动 $K_p$ 从小到大，找到 $\zeta_{\text{eff}}\approx1$（响应最快又不超调）那一刻——此时判别式 $D=0$，s 平面上两个红 × **在实轴上重合**。记下这个 $K_p$，对照 $\omega_{n,\text{eff}}=\omega_n\sqrt{1+K_p}$ 验算。
2. **体会"$K_d$ 调 $\zeta$"**：在上一步基础上加 $K_d$，观察极点如何**沿实轴左移 / 沿圆弧下压**，$\zeta_{\text{eff}}$ 读数随之上升，而 $\omega_{n,\text{eff}}$ 基本不变。这就是"$K_d$ 只进实部"。
3. **看 I 爬升 + 吃相位**：点 PI 预设或加 $K_i$，观察阶跃响应末端如何爬到 1.0（**SS Error → ~0%**），同时注意超调（**OS** 读数）是否变大——相位裕度被吃掉了。
4. **逼出不稳定**：点 **Aggressive** 预设（$K_p=10,K_i=2,K_d=0.3$），看顶栏 **UNSTABLE** 红标亮起、s 平面出现跨过虚轴进入 RHP 的红 ×，阶跃响应发散。体会"高增益 + 弱阻尼 + 强积分"的危险组合。
5. **过阻尼反例**：点 **Heavy D**（$K_d=3$），看响应被压成慢吞吞的过阻尼、$\zeta_{\text{eff}}\ge1$、几乎不超调但上升很慢。体会"阻尼过头反而拖后腿"。
6. **看反向冲诞生**：去 Zero-Effect Explorer，从 **LHP: near (z=−0.8)** 一路点到 **RHP: near (z=+0.7)**，把零点从左半平面拉过原点到右半平面，**亲眼看下冲 (undershoot) 出现的那一刻**，并读右上角 metrics 里的 **US** 数值。再点 **LHP + RHP mix** 看两种效应打架。

---

**Lesson 1 到这里。** 你现在应该能做到：看着一条阶跃响应曲线，反推出极点大致在 s 平面哪里、$\zeta$ 和 $\omega_n$ 大概多少、有没有非最小相位；并且知道每个读数（$\zeta_{\text{eff}}$、$\omega_{n,\text{eff}}$、OS、SS Error、US）背后对应 ODE 里的哪个系数。

下一步 **Lesson 2** 是"经典控制工具箱"：根轨迹（把 1.3/1.4 的"拖增益看极点动"系统化）、超前/滞后校正（≈ PD/PI 的频域版）、**Bode 积分与水床效应**（从频域再证一遍 RHP 零点的硬限制）、抗饱和、串级控制（电机三环：电流→速度→位置，和你的关节驱动器架构完全对应）。

你可以：
- 先去玩这三个页面，玩完跟我说感受 / 卡住的地方；
- 或者直接说"继续 Lesson 2"，我就把下一批中文页面生成好接着讲。

你定节奏。要我**现在就继续 Lesson 2** 吗？
