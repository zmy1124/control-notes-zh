# 控制工程中的特征值与特征向量

**它们折磨着每一个学控制工程的学生，而且事出有因。现代控制理论本质上只在问一个问题：在一个多维系统内部，当动力学作用于哪些方向时，它们仍然保持指向不变？而沿着这些方向，系统是衰减、增长、振荡，还是保持稳定？答案就是特征值（eigenvalue）与特征向量（eigenvector）。**

---

## 1. 核心直觉：矩阵不是一张数字表——它是一种变换

取一个矩阵 $A$ 作用在向量 $x$ 上：

$$Ax$$

不要把它读作乘法。要把它读作：

> 矩阵 $A$ 把空间中的一个向量 $x$ 拿过来，把它变成另一个向量 $Ax$。

在二维平面上，一个矩阵可以：

- 拉伸某些方向
- 压缩另一些方向
- 旋转整个平面
- 错切（shear）空间
- 翻转某些方向
- 把不同坐标混合在一起

一般来说，当一个矩阵作用在向量上时，方向会改变：

$$x \quad \longrightarrow \quad Ax$$

但有一些非常特殊的向量，被 $A$ 作用之后，**方向不变——只有长度发生变化**。

这些就是特征向量。

---

## 2. 特征向量与特征值的定义

如果存在一个非零向量 $v$，使得：

$$Av = \lambda v$$

那么：

- $v$ 是 $A$ 的**特征向量（eigenvector）**
- $\lambda$ 是对应的**特征值（eigenvalue）**

用文字来说：

> 当矩阵 $A$ 沿着方向 $v$ 作用时，结果仍然停留在 $v$ 方向上——只是被缩放了一个因子 $\lambda$。

$v$ 不能是零向量，因为零向量没有方向。

---

## 3. 一个具体的例子

取：

$$A = \begin{bmatrix} 2 & 0 \\ 0 & 3 \end{bmatrix}$$

它作用在一个一般向量上的方式为：

$$\begin{bmatrix} x \\ y \end{bmatrix} \longrightarrow \begin{bmatrix} 2x \\ 3y \end{bmatrix}$$

$x$ 方向被拉伸 2 倍，$y$ 方向被拉伸 3 倍。

对于向量：

$$v_1 = \begin{bmatrix} 1 \\ 0 \end{bmatrix}$$

我们有：

$$Av_1 = \begin{bmatrix} 2 \\ 0 \end{bmatrix} = 2\begin{bmatrix} 1 \\ 0 \end{bmatrix}$$

所以 $\lambda_1 = 2$，对应的特征向量沿着 $x$ 轴。

对于：

$$v_2 = \begin{bmatrix} 0 \\ 1 \end{bmatrix}$$

我们有：

$$Av_2 = \begin{bmatrix} 0 \\ 3 \end{bmatrix} = 3\begin{bmatrix} 0 \\ 1 \end{bmatrix}$$

所以 $\lambda_2 = 3$，对应的特征向量沿着 $y$ 轴。

这个矩阵容易理解，因为它不把 $x$ 和 $y$ 混在一起。

但控制系统的矩阵通常长这样：

$$A = \begin{bmatrix} 0 & 1 \\ -2 & -3 \end{bmatrix}$$

它把状态变量彼此混合在一起。寻找特征向量其实是在问：

> 即使坐标被混合了，是否还存在某些*固有方向*不会被混合？

通常是存在的。这些方向就是系统的**模态方向（modal directions）**。

---

## 4. 如何计算特征值

从定义出发：

$$Av = \lambda v$$

移项：

$$Av - \lambda v = 0$$

由于 $\lambda v = \lambda I v$：

$$(A - \lambda I)v = 0$$

要让这个方程有非零解 $v$，矩阵 $(A - \lambda I)$ 必须是奇异的——它的行列式必须为零：

$$\det(A - \lambda I) = 0$$

这就是**特征方程（characteristic equation）**。解出 $\lambda$，你就得到了特征值。

---

## 5. 一个来自控制系统的算例

考虑：

$$A = \begin{bmatrix} 0 & 1 \\ -2 & -3 \end{bmatrix}$$

它来自二阶常微分方程：

$$\ddot{x} + 3\dot{x} + 2x = 0$$

写成状态空间形式，令 $x_1 = x$，$x_2 = \dot{x}$：

$$\dot{x}_1 = x_2$$
$$\dot{x}_2 = -2x_1 - 3x_2$$

于是：

$$\dot{x} = \begin{bmatrix} 0 & 1 \\ -2 & -3 \end{bmatrix} x$$

现在求特征值：

$$A - \lambda I = \begin{bmatrix} -\lambda & 1 \\ -2 & -3-\lambda \end{bmatrix}$$

行列式：

$$\det(A-\lambda I) = (-\lambda)(-3-\lambda) - (1)(-2) = \lambda(3+\lambda) + 2 = \lambda^2 + 3\lambda + 2$$

令其为零：

$$\lambda^2 + 3\lambda + 2 = 0$$

因式分解：

$$(\lambda+1)(\lambda+2)=0$$

因此：

$$\lambda_1 = -1,\qquad \lambda_2 = -2$$

这两个特征值告诉我们：

> 这个系统有两个自然模态（mode）。一个以 $e^{-t}$ 衰减，另一个以 $e^{-2t}$ 衰减。

这已经具有很深的控制理论意味了。

---

## 6. 如何计算特征向量

从 $\lambda_1 = -1$ 开始。代入 $(A-\lambda I)v = 0$：

$$A - (-1)I = A + I = \begin{bmatrix} 1 & 1 \\ -2 & -2 \end{bmatrix}$$

令 $v = \begin{bmatrix} v_1 \\ v_2 \end{bmatrix}$。则：

$$\begin{bmatrix} 1 & 1 \\ -2 & -2 \end{bmatrix} \begin{bmatrix} v_1 \\ v_2 \end{bmatrix} = 0$$

第一行给出 $v_1 + v_2 = 0$，所以 $v_2 = -v_1$。取 $v_1 = 1$：

$$v^{(1)} = \begin{bmatrix} 1 \\ -1 \end{bmatrix}$$

所以 $\lambda_1 = -1$，对应 $v^{(1)} = \begin{bmatrix} 1 \\ -1 \end{bmatrix}$。

现在看 $\lambda_2 = -2$：

$$A - (-2)I = A + 2I = \begin{bmatrix} 2 & 1 \\ -2 & -1 \end{bmatrix}$$

方程：$2v_1 + v_2 = 0$，所以 $v_2 = -2v_1$。取 $v_1 = 1$：

$$v^{(2)} = \begin{bmatrix} 1 \\ -2 \end{bmatrix}$$

所以 $\lambda_2 = -2$，对应 $v^{(2)} = \begin{bmatrix} 1 \\ -2 \end{bmatrix}$。

---

## 7. 这些特征向量在控制系统中意味着什么

系统为：

$$\dot{x} = Ax$$

如果初始状态恰好沿着第一个特征向量：

$$x(0) = c\begin{bmatrix} 1 \\ -1 \end{bmatrix}$$

那么运动将永远保持在那个方向上，只有它的幅值以 $e^{-t}$ 衰减：

$$x(t) = c e^{-t}\begin{bmatrix} 1 \\ -1 \end{bmatrix}$$

如果初始状态沿着第二个特征向量：

$$x(0) = c\begin{bmatrix} 1 \\ -2 \end{bmatrix}$$

那么：

$$x(t) = c e^{-2t}\begin{bmatrix} 1 \\ -2 \end{bmatrix}$$

所以：

- **特征向量**是系统的**自然运动方向**。
- **特征值**是沿着这些方向的**自然运动速率**。

---

## 8. 这就是"模态"的含义

控制理论里不断提到：

- 模态（modes）
- 模态分解（modal decomposition）
- 模态坐标（modal coordinates）
- 主导极点（dominant pole）
- 快模态 / 慢模态（fast mode / slow mode）
- 不稳定模态（unstable mode）
- 振荡模态（oscillatory mode）

所有这些都是关于特征值与特征向量的。

| 特征值 | 模态行为 |
|---|---|
| $\lambda = -1$ | 以 $e^{-t}$ 衰减 |
| $\lambda = -10$ | 以 $e^{-10t}$ 快速衰减 |
| $\lambda = 2$ | 以 $e^{2t}$ 发散——不稳定 |
| $\lambda = -1 \pm j5$ | 以约 5 rad/s 振荡，包络为 $e^{-t}$ |

一对共轭复特征值 $\lambda = -1 \pm j5$ 给出两个实数解分量：

$$e^{-t}\cos(5t),\qquad e^{-t}\sin(5t)$$

系统大致以 $5\text{ rad/s}$ 振荡，同时包络以 $e^{-t}$ 衰减。

---

## 9. 连续时间：特征值与稳定性

对于连续时间系统：

$$\dot{x} = Ax$$

稳定性由 $A$ 的特征值决定。

- 如果**所有**特征值都有负实部：$\operatorname{Re}(\lambda_i) < 0$ → **渐近稳定**。
- 如果**任一**特征值有正实部：$\operatorname{Re}(\lambda_i) > 0$ → **不稳定**。
- 如果特征值落在虚轴上，例如 $\lambda = \pm j\omega$：需要进一步分析（重根、Jordan 结构）。在简单情形下：等幅振荡；在退化情形下：可能不稳定。

**连续时间稳定区域：开左半平面。**

---

## 10. 离散时间：特征值与稳定性

对于离散时间系统：

$$x_{k+1} = A x_k$$

每一个时间步乘以一次 $A$。

- 如果某个特征值是 $\lambda = 0.8$：每一步把该模态收缩到 80% → 衰减。
- 如果 $\lambda = 1.2$：每一步把它增长到 120% → 发散。

**离散时间稳定性条件：** 对所有 $i$，$|\lambda_i| < 1$。

所有特征值都必须落在单位圆内部。

连续域与离散域之间的映射为：

$$z = e^{sT}$$

连续左半平面映射到单位圆内部。

---

## 11. 为什么特征值就是极点

这一点至关重要。

对于一个状态空间系统：

$$\dot{x} = Ax + Bu$$
$$y = Cx + Du$$

传递函数为：

$$G(s) = C(sI - A)^{-1}B + D$$

$(sI - A)^{-1}$ 这一项恰恰在以下条件成立时发散：

$$\det(sI - A) = 0$$

而 $\det(sI - A) = 0$ 正是 $A$ 的特征方程，只是把 $\lambda$ 换成了 $s$。

因此：

> 状态矩阵 $A$ 的特征值就是系统动力学的**内部极点（internal poles）**。

更精确地说：

- $A$ 的特征值是系统的**内部极点**。
- 如果某些模态不可控（uncontrollable）或不可观（unobservable），它们可能被隐藏在输入-输出传递函数之外——但它们仍然存在于状态内部。
- 这正是状态空间控制比经典传递函数"更深"的原因：它能看见隐藏的内部模态。

---

## 12. 特征向量真正的威力：坐标变换

### 12.1 我们目前所处的位置

我们有处于**物理坐标**中的原始系统：

$$\dot{x} = Ax$$

这里 $x$ 是物理状态（位置、速度、电压——无论这个系统由什么组成），而 $A$ 是一个把这些状态彼此**耦合（couples）**在一起的矩阵。一般来说，每一个 $\dot{x}_i$ 都依赖于多个 $x_j$——系统是纠缠在一起的。

我们想要的是：

> 找到一组**更聪明的坐标**，使系统变得简单。

我们想要换变量。不是因为 $x$ 错了——而是因为 $x$ 不方便。

### 12.2 关键思想：用特征向量作为新的坐标轴

假设 $A$ 有 $n$ 个线性无关的特征向量 $v_1, v_2, \dots, v_n$。把它们作为列堆叠成一个矩阵：

$$V = \begin{bmatrix} | & | & & | \\ v_1 & v_2 & \cdots & v_n \\ | & | & & | \end{bmatrix}$$

$V$ 不是随便一个矩阵。**$V$ 的每一列都是一根新的坐标轴。** 这些轴就是系统"喜欢"的方向——它的特征向量。它们共同张成一个新的坐标系。

由于每一列都是特征向量（$A v_i = \lambda_i v_i$），把它们堆叠起来就给出了紧凑的关系式：

$$AV = V\Lambda$$

其中：

$$\Lambda = \begin{bmatrix} \lambda_1 & 0 & \cdots & 0 \\ 0 & \lambda_2 & \cdots & 0 \\ \vdots & \vdots & \ddots & \vdots \\ 0 & 0 & \cdots & \lambda_n \end{bmatrix}$$

于是：

$$A = V\Lambda V^{-1}$$

这就是**对角化（diagonalization）**。

### 12.3 那么 $z$ 究竟是什么？（这正是教科书让人迷失的地方）

下面这一步是许多教科书略过的。我们通过下式**定义一个新变量 $z$**：

$$\boxed{x = Vz}$$

或等价地：

$$\boxed{z = V^{-1}x}$$

这不是凭空造出一个 $z$。它是一次**坐标变换**：

- $x$——在**原坐标系**（物理轴）中描述状态
- $z$——在**特征向量坐标系**（模态轴）中描述**同一个状态**

> $z$ 是 $x$ 在特征向量基上的投影。每个 $z_i$ 是"当前状态中含有多少第 $i$ 个模态"。

**类比。** 这恰好就像几何中切换坐标系：

| 变换 | 原坐标 | 新坐标 |
|---|---|---|
| 笛卡尔 → 极坐标 | $(x, y)$ | $(r, \theta)$ |
| 世界系 → 机器人关节 | 世界系位置 | 关节角 |
| 物理 → 模态 | $x$（耦合状态） | $z$（解耦模态） |

唯一的区别是：这里我们旋转到的"轴"是特征向量——系统自然沿之运动的方向。

### 12.4 推导：$z$ 如何从代数中浮现出来

我们事先并不知道 $z$ 会奏效。我们*尝试*变换 $x = Vz$，看看会发生什么。

**第 1 步——对变换求导。** 由 $x = Vz$，对时间求导（$V$ 是常量，因此可以提出来）：

$$\dot{x} = V\dot{z}$$

**第 2 步——代入原系统。** 原系统是 $\dot{x} = Ax$。把 $x = Vz$ 代入右边，把 $\dot{x} = V\dot{z}$ 代入左边：

$$V\dot{z} = A(Vz)$$

**第 3 步——左乘 $V^{-1}$。** 这把 $\dot{z}$ 单独分离出来：

$$\dot{z} = V^{-1}AV\,z$$

**第 4 步——特征向量的魔法发生了。** 由于 $AV = V\Lambda$，左乘 $V^{-1}$ 得到：

$$V^{-1}AV = V^{-1}V\Lambda = \Lambda$$

**第 5 步——结果。** $z$ 坐标下的系统为：

$$\dot{z} = \Lambda z$$

逐行写出来：

$$\dot{z}_1 = \lambda_1 z_1$$
$$\dot{z}_2 = \lambda_2 z_2$$
$$\cdots$$
$$\dot{z}_n = \lambda_n z_n$$

每个 $z_i$ 都独立于所有其他变量演化。耦合的系统已经变成了 $n$ 个相互分离的一阶系统。

### 12.5 为什么会发生这种解耦

在原始的 $x$ 空间中，$A$ 把所有状态混合在一起。$\dot{x}_1$ 依赖于 $x_2$、$x_3$，等等。

在 $z$ 空间中，$\Lambda$ 是**对角的**。对角矩阵意味着：

> 每一行只引用它自己的变量。

$\dot{z}_1$ 只依赖 $z_1$。$\dot{z}_2$ 只依赖 $z_2$。交叉耦合消失了。

在 $x$ 坐标系中，坐标轴是任意的（位置、速度等），动力学在它们之间耦合。在 $z$ 坐标系中，坐标轴是系统自身的自然运动方向——沿着每根轴，动力学都是自洽的。

### 12.6 $z$ 在物理上代表什么

现在我们可以精确地说出 $z_i$ 是什么：

> $z_i$ = 系统状态沿第 $i$ 个特征向量方向的分量。

这些被称为**模态坐标（modal coordinates）**。在控制工程中，$z_i$ 就是你听到的每一个术语背后的量：

- **慢模态**——特征值靠近虚轴的那个 $z_i$
- **快模态**——特征值深入左半平面的那个 $z_i$
- **不稳定模态**——特征值落在右半平面的那个 $z_i$
- **振荡模态**——对应一对共轭复特征值的一对 $z_i$

当你做模态分析、振动解耦或系统分解时，你就是在 $z$ 空间中工作——无论教科书是否这样称呼它。

### 12.7 一句话总结

$$\boxed{z = V^{-1}x}$$

$z$ 不是凭空冒出来的变量。它是这样一个提问的自然结果：*如果我们用系统自己偏好的方向、而不是我们任意选取的物理坐标来描述系统，会怎么样？* 答案是：系统变成对角的，每个模态变得相互独立。

---

## 13. 为什么控制工程师把一切都表述为"选择特征值"

因为闭环响应由闭环矩阵的特征值支配。

开环系统：

$$\dot{x} = Ax + Bu$$

施加状态反馈：

$$u = -Kx$$

代入：

$$\dot{x} = Ax + B(-Kx) = (A - BK)x$$

矩阵：

$$A_{cl} = A - BK$$

就是**闭环系统矩阵**。

稳定性、快慢、振荡——全都由 $A - BK$ 的特征值决定。

所以控制器设计的核心问题之一是：

> 选择 $K$，使 $A - BK$ 的特征值落在期望的位置。

这就是**极点配置（pole placement）**。

---

## 14. 极点配置设计

给定：

$$\dot{x} = Ax + Bu$$

设计：

$$u = -Kx$$

目标：使 $A - BK$ 的特征值等于指定的闭环极点。

例如，如果我们想把闭环极点放在 $-4, -5$，我们需要：

$$\det(sI - (A - BK)) = (s+4)(s+5) = s^2 + 9s + 20$$

选择 $K$，使闭环特征方程与此匹配。

---

## 15. 一个完整的极点配置算例

同样的二阶系统：

$$A = \begin{bmatrix} 0 & 1 \\ -2 & -3 \end{bmatrix},\qquad B = \begin{bmatrix} 0 \\ 1 \end{bmatrix}$$

令 $u = -Kx$，其中 $K = \begin{bmatrix} k_1 & k_2 \end{bmatrix}$。

则：

$$BK = \begin{bmatrix} 0 \\ 1 \end{bmatrix}\begin{bmatrix} k_1 & k_2 \end{bmatrix} = \begin{bmatrix} 0 & 0 \\ k_1 & k_2 \end{bmatrix}$$

$$A - BK = \begin{bmatrix} 0 & 1 \\ -2 & -3 \end{bmatrix} - \begin{bmatrix} 0 & 0 \\ k_1 & k_2 \end{bmatrix} = \begin{bmatrix} 0 & 1 \\ -2-k_1 & -3-k_2 \end{bmatrix}$$

它的特征方程：

$$\det(sI - (A-BK)) = \det\begin{bmatrix} s & -1 \\ 2+k_1 & s+3+k_2 \end{bmatrix} = s(s+3+k_2) + (2+k_1)$$

$$= s^2 + (3+k_2)s + (2+k_1)$$

目标：极点在 $-4, -5$。期望的特征方程：

$$(s+4)(s+5) = s^2 + 9s + 20$$

匹配系数：

$$3 + k_2 = 9 \quad\Rightarrow\quad k_2 = 6$$
$$2 + k_1 = 20 \quad\Rightarrow\quad k_1 = 18$$

因此：

$$K = \begin{bmatrix} 18 & 6 \end{bmatrix}$$

闭环矩阵：

$$A - BK = \begin{bmatrix} 0 & 1 \\ -20 & -9 \end{bmatrix}$$

它的特征值恰好是 $-4, -5$。这就是极点配置。

---

## 16. 你能把极点放在任意位置吗？不能。

关键条件：系统必须是**可控的（controllable）**。

可控性矩阵：

$$\mathcal{C} = \begin{bmatrix} B & AB & A^2B & \cdots & A^{n-1}B \end{bmatrix}$$

如果 $\operatorname{rank}(\mathcal{C}) = n$，则系统完全可控。

这意味着：

> 输入 $u$ 能够影响**所有**内部模态。

如果某个特征模态不可控，你就无法用反馈移动它。

> 控制器并不直接控制状态变量——它通过输入来影响系统模态。如果某个模态无法被输入触及，那么它的特征值就无法被移动。

---

## 17. 特征向量与可控性：PBH 判据

可控性不只关乎特征值——特征向量同样重要。

**PBH（Popov-Belevitch-Hautus）判据**：系统 $(A, B)$ 可控，当且仅当对 $A$ 的每一个特征值 $\lambda$：

$$\operatorname{rank}\begin{bmatrix} \lambda I - A & B \end{bmatrix} = n$$

直觉：

> 对于每一个自然模态，输入矩阵 $B$ 必须能够"伸进"它里面。

还有一种左特征向量的解释。如果 $w^T A = \lambda w^T$（即 $w$ 是一个左特征向量）且：

$$w^T B = 0$$

那么该模态就完全无法被输入触及——不可控。

这比单凭可控性矩阵给出更好的物理直觉：

> 如果执行器的力方向与某个特定的内部振动方向完全正交，你就无法控制那个振动。

---

## 18. 观测器设计

在真实系统中，我们很少能测量完整的状态 $x$。

系统：

$$\dot{x} = Ax + Bu$$
$$y = Cx$$

观测器的目标是构造一个估计状态 $\hat{x}$。

经典的 **Luenberger 观测器**：

$$\dot{\hat{x}} = A\hat{x} + Bu + L(y - C\hat{x})$$

其中：

- $\hat{x}$ 是估计状态
- $y - C\hat{x}$ 是测量误差（即**新息（innovation）**）
- $L$ 是观测器增益矩阵

定义估计误差 $e = x - \hat{x}$。误差动力学：

$$\dot{e} = \dot{x} - \dot{\hat{x}} = (Ax + Bu) - \big(A\hat{x} + Bu + LC(x - \hat{x})\big)$$
$$\dot{e} = A(x - \hat{x}) - LC(x - \hat{x}) = (A - LC)e$$

所以观测器误差是否收敛，取决于以下矩阵的特征值：

$$A - LC$$

如果 $A - LC$ 的所有特征值都在左半平面（并且足够靠左），估计误差就会快速衰减。

观测器设计也是极点配置：

> 选择 $L$，使 $A - LC$ 的特征值落在期望的位置。

---

## 19. 控制器与观测器是对偶的

| | 控制器 | 观测器 |
|---|---|---|
| 闭环矩阵 | $A - BK$ | $A - LC$ |
| 输入/输出矩阵 | $B$（输入如何进入） | $C$（状态如何被测量） |
| 设计条件 | $(A, B)$ 可控 | $(A, C)$ 可观 |

可观性矩阵：

$$\mathcal{O} = \begin{bmatrix} C \\ CA \\ CA^2 \\ \vdots \\ CA^{n-1} \end{bmatrix}$$

如果 $\operatorname{rank}(\mathcal{O}) = n$，则系统完全可观。

含义：

> 所有内部模态都会在输出 $y$ 中留下痕迹。

如果某个模态对输出不可见，观测器就无法估计它。

---

## 20. 特征向量与可观性：PBH 判据

系统 $(A, C)$ 可观，当且仅当对 $A$ 的每一个特征值 $\lambda$：

$$\operatorname{rank}\begin{bmatrix} \lambda I - A \\ C \end{bmatrix} = n$$

直觉：

> 每一个自然模态都必须对传感器可见。

如果某个右特征向量 $v$ 满足 $Av = \lambda v$ 但：

$$Cv = 0$$

那么该模态虽然存在于系统内部，却产生零输出。它是**不可观的（unobservable）**。

例子：一个机械结构有一个内部振动模态，但你的传感器恰好安装在该模态的节点处——它就看不见那个振动。

---

## 21. 基于观测器的控制器：分离原理

当你无法直接测量 $x$ 时，用估计值 $\hat{x}$ 来做反馈：

$$u = -K\hat{x}$$

组合系统——控制器 + 观测器：

$$u = -K\hat{x}$$
$$\dot{\hat{x}} = A\hat{x} + Bu + L(y - C\hat{x})$$

整体闭环特征值有一个优美的性质：

$$\text{eig(total)} = \text{eig}(A - BK) \;\cup\; \text{eig}(A - LC)$$

这就是**分离原理（separation principle）**。

> 你可以先设计 $K$ 使控制回路稳定，然后再设计 $L$ 使估计误差快速收敛。在线性系统中，这两项设计是相互独立的。

这是现代控制理论中最重要的结果之一。

---

## 22. LQR 中的特征值

LQR 并不直接指定特征值。它最小化一个代价函数：

$$J = \int_0^\infty (x^T Q x + u^T R u)\,dt$$

求解代数 Riccati 方程得到 $P$，最优增益为：

$$K = R^{-1} B^T P$$

闭环矩阵仍然是 $A - BK$，而 LQR 产生一组闭环特征值。

与极点配置的区别：

- **极点配置**：你说"把极点放在这里"。
- **LQR**：你说"我在乎状态误差和控制代价——请自动找到最佳折中"，然后 LQR 替你挑选特征值。

结果仍然归结于 $\operatorname{eig}(A - BK)$：

- 特征值太靠左 → 响应快，可能控制代价大
- 特征值靠近虚轴 → 响应慢，更省能量

---

## 23. Kalman 滤波器中的特征值

Kalman 滤波器是在噪声假设下统计最优的观测器。它的结构与 Luenberger 观测器如出一辙：

$$\dot{\hat{x}} = A\hat{x} + Bu + K_f(y - C\hat{x})$$

其中 $K_f$ 是 Kalman 增益。

误差动力学：

$$\dot{e} = (A - K_f C)e + \text{noise terms}$$

滤波器的收敛速度与估计误差动力学由 $A - K_f C$ 的特征值支配。

- 更信任测量 → 更大的 Kalman 增益 → 更快的观测器极点 → 更多噪声进入估计
- 更信任模型 → 更小的增益 → 更平滑的估计 → 更慢的响应

对偶性：

| | LQR | Kalman 滤波器 |
|---|---|---|
| 折中 | 状态误差 vs. 控制能量 | 模型预测 vs. 测量噪声 |
| 增益来自 | Riccati 方程 | Riccati 方程 |
| 闭环 | $A - BK$ | $A - K_f C$ |

二者结合，构成 **LQG**（线性二次高斯，Linear Quadratic Gaussian）控制。

---

## 24. 复特征值：控制层面的解释

许多控制系统是二阶振荡系统。如果闭环极点为：

$$\lambda = -\sigma \pm j\omega_d$$

响应看起来像：

$$e^{-\sigma t}\cos(\omega_d t)$$

其中：

- $\sigma$——衰减速率（越负 = 衰减越快）
- $\omega_d$——振荡频率（越大 = 振荡越快）

在二阶标准形中：

$$s^2 + 2\zeta\omega_n s + \omega_n^2$$

极点：

$$s = -\zeta\omega_n \pm j\omega_n\sqrt{1 - \zeta^2}$$

其中 $\zeta$ 是阻尼比，$\omega_n$ 是自然频率。

一眼读懂特征值：

| 特征值 | 解释 |
|---|---|
| $-2 \pm j10$ | 振荡频率高，衰减适中 |
| $-10 \pm j2$ | 衰减快，振荡轻微 |
| $-1 \pm j1$ | 平衡——衰减与振荡速率相近 |
| $0.1 \pm j5$ | 衰减极慢，持续的高频振荡 |

---

## 25. 常见误区：特征值 ≠ 特征向量

许多学生把这两者混淆。

**特征值是一个数。**

$$\lambda = -3$$

它告诉你该模态的时间行为：$e^{-3t}$。

**特征向量是一个方向。**

$$v = \begin{bmatrix} 1 \\ -3 \end{bmatrix}$$

它告诉你该模态在状态空间中的形状。

在一个机械系统中：

- 特征值 ≈ "这个模态的频率与阻尼"
- 特征向量 ≈ "这个模态的形状长什么样"

对于一个多自由度的弹簧-质量系统：

- 一个模态：两个质量同相运动
- 另一个模态：质量反相运动

这些"同相 / 反相形状"就是特征向量的物理含义。

---

## 26. 又一个误区：特征向量不是唯一的

如果 $v$ 是特征向量，那么以下也都是：

$$2v,\quad 10v,\quad -v$$

它们都指向同一个方向——只是长度不同。

特征向量本质上代表一个**方向**，而不是一个固定长度的向量。

$$\begin{bmatrix} 1 \\ -2 \end{bmatrix} \quad\text{和}\quad \begin{bmatrix} 10 \\ -20 \end{bmatrix}$$

代表同一个特征方向。

---

## 27. 还有一个：并非所有矩阵都可对角化

如果 $A$ 有 $n$ 个线性无关的特征向量，它就可以被对角化：

$$A = V\Lambda V^{-1}$$

但有些矩阵没有足够的特征向量。例如：

$$A = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix}$$

它只有一个独立的特征向量，无法按常规方式对角化。这需要 **Jordan 标准形（Jordan canonical form）**。

在控制中，Jordan 块更麻烦，但其直觉是：

> 系统响应不再只是纯粹的 $e^{\lambda t}$——你可能会得到诸如 $t e^{\lambda t}$、$t^2 e^{\lambda t}$ 等项。

这就是重根与不可对角化矩阵会产生更复杂动力学的原因。

---

## 28. 与极点和齐次解的联系

对于无外力系统（齐次系统）：

$$\dot{x} = Ax$$

其解为：

$$x(t) = e^{At}x(0)$$

如果 $A$ 可对角化（$A = V\Lambda V^{-1}$）：

$$e^{At} = V e^{\Lambda t} V^{-1}$$

其中：

$$e^{\Lambda t} = \begin{bmatrix} e^{\lambda_1 t} & 0 & \cdots \\ 0 & e^{\lambda_2 t} & \cdots \\ \vdots & \vdots & \ddots \end{bmatrix}$$

所以自然解是各模态贡献之和：

$$\boxed{x(t) = \sum_i c_i\, e^{\lambda_i t}\, v_i}$$

其中：

- $c_i$——这个模态被激发了多少（取决于初始条件）
- $\lambda_i$——这个模态如何随时间演化（指数速率 / 频率）
- $v_i$——这个模态在状态空间中的形状

这是最优美的总结：

$$\boxed{\text{系统响应} = \sum \text{(模态幅值)} \times e^{\lambda_i t} \times \text{(模态形状)}}$$

---

## 29. 控制工程师实际上如何使用特征值与特征向量

### 类别 1：评估自然稳定性

计算 $\operatorname{eig}(A)$。全部在左半平面 → 开环稳定。任一在右半平面 → 开环不稳定。

### 类别 2：评估响应速度与振荡

读取特征值位置：

- 实部越负 → 衰减越快
- 实部接近零 → 响应慢
- 虚部越大 → 振荡频率越高
- 右半平面 → 发散
- 靠近原点 → 慢模态
- **主导极点**（最靠近虚轴的极点）决定整体响应的形状

### 类别 3：设计状态反馈

选择 $K$ 来塑造 $A - BK$ 的特征值。这是极点配置与 LQR 的核心。

### 类别 4：设计观测器

选择 $L$ 来塑造 $A - LC$ 的特征值。使估计误差快速衰减。

### 类别 5：检查可控性与可观性

用特征向量（通过 PBH 判据）来确定：

- 输入能触及哪些模态 → 可控
- 输出能看见哪些模态 → 可观

不可控的模态无法被 $K$ 移动。不可观的模态无法被 $L$ 估计。

### 类别 6：模态分析

在机械、结构、机器人与航空航天系统中，特征向量揭示模态形状：

- 柔性机器人关节的哪一部分在振动
- 飞机的短周期模态与长周期（phugoid）模态
- 电力系统的低频振荡模态
- 机械臂在某个特定位姿下的耦合振动
- 多质量-弹簧系统的模态形状

---

## 30. 每个控制工程师都应养成的直觉

当你看到：

$$\dot{x} = Ax$$

要想：

> 系统的自然动力学隐藏在 $A$ 的特征值与特征向量之中。

当你看到：

$$\dot{x} = Ax + Bu$$

要想：

> 输入 $B$ 能否触及那些特征模态？如果能，我就可以用反馈移动它们。

当你看到：

$$y = Cx$$

要想：

> 输出 $C$ 能否看见那些特征模态？如果能，我就可以设计观测器来估计它们。

当你看到：

$$u = -Kx$$

要想：

$$A \rightarrow A - BK$$

控制器改变了系统的特征值。

当你看到：

$$\dot{\hat{x}} = A\hat{x} + Bu + L(y - C\hat{x})$$

要想：

$$A \rightarrow A - LC$$

观测器改变了估计误差的特征值。

---

## 31. 一句话总结

**特征向量是系统自然喜欢沿之运动的方向。**

**特征值是沿着每一个这些方向的增长速率、衰减速率或振荡频率。**

在现代控制中：

| 矩阵 | 含义 |
|---|---|
| $A$ | 决定开环模态 |
| $A - BK$ | 决定闭环（控制器）模态 |
| $A - LC$ | 决定观测器误差模态 |

现代控制理论建立在特征值与特征向量之上，因为控制的本质是：

> 找到系统自身的模态。判断它们是否稳定。用输入把坏模态移到好位置。用传感器估计隐藏的模态。

---

## 参考文献

### 奠基性论文

1. **R. E. Kalman**, "A New Approach to Linear Filtering and Prediction Problems," *Transactions of the ASME — Journal of Basic Engineering*, vol. 82, no. 1, pp. 35–45, 1960. DOI: [10.1115/1.3662552](https://doi.org/10.1115/1.3662552).  
   引入 Kalman 滤波器的论文——统计最优的状态估计器。本文第 23 节讨论了它的特征值结构。

2. **D. G. Luenberger**, "Observing the State of a Linear System," *IEEE Transactions on Military Electronics*, vol. 8, no. 2, pp. 74–80, April 1964. DOI: [10.1109/TME.1964.4323124](https://doi.org/10.1109/TME.1964.4323124).  
   引入 Luenberger 观测器的论文。第 18 节推导的误差动力学 $\dot{e} = (A-LC)e$ 正是这篇论文首次提出的。

3. **W. M. Wonham**, "On Pole Assignment in Multi-Input Controllable Linear Systems," *IEEE Transactions on Automatic Control*, vol. 12, no. 6, pp. 660–665, December 1967. DOI: [10.1109/TAC.1967.1098739](https://doi.org/10.1109/TAC.1967.1098739).  
   证明了可控性等价于可通过状态反馈任意配置极点——这正是支撑本文第 13–15 节的定理。

4. **M. L. J. Hautus**, "Controllability and Observability Conditions of Linear Autonomous Systems," *Nederlandse Akademie van Wetenschappen, Proceedings, Series A*, vol. 72, no. 5, pp. 443–448, 1969. Zbl: [0188.46801](https://zbmath.org/?q=an%3A0188.46801).  
   PBH（Popov–Belevitch–Hautus）判据。第 17 和 20 节使用这一基于特征向量的判据来确定哪些模态可控或可观。

5. **J. Ackermann**, "Der Entwurf linearer Regelungssysteme im Zustandsraum," *Regelungstechnik*, vol. 20, no. 1–12, pp. 297–300, 1972. DOI: [10.1524/auto.1972.20.112.297](https://doi.org/10.1524/auto.1972.20.112.297).  
   Ackermann 单输入极点配置公式——是第 15 节所用系数匹配方法的一种替代方案。

### 教科书

6. **T. Kailath**, *Linear Systems*, Prentice-Hall, 1980. ISBN: 0-13-536961-4.  
   关于状态空间方法、可控性/可观性、状态反馈与观测器的经典研究生教材。第 12 节的对角化与模态分解遵循 Kailath 的处理方式。

7. **H. Kwakernaak and R. Sivan**, *Linear Optimal Control Systems*, Wiley Interscience, 1972. ISBN: 0-471-51110-2.  
   关于 LQR 与 Kalman 滤波的权威教材。第 23 节的对偶性表（LQR ↔ Kalman 滤波器）取自本书的统一处理。

8. **K. Ogata**, *Modern Control Engineering*, 5th ed., Prentice-Hall, 2010. ISBN: 978-0-13-615673-4.  
   关于状态空间控制、极点配置与观测器设计的标准本科入门教材。第 15 节的极点配置算例遵循 Ogata 论述的教学风格。

9. **G. Strang**, *Introduction to Linear Algebra*, 5th ed., Wellesley-Cambridge Press, 2016. ISBN: 978-0-9802327-7-6.  
   第 1–3 节中的几何直觉——把矩阵视为变换、把特征向量视为不变方向——正是 Strang 的标志性方法。

10. **B. Friedland**, *Control System Design: An Introduction to State-Space Methods*, McGraw-Hill, 1986 (Dover reprint, 2005). ISBN: 0-486-44278-0.  
    一座衔接经典控制与现代控制的易读桥梁，对极点配置、观测器和分离原理（第 21 节）有清晰的论述。
