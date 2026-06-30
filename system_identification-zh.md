# 系统辨识：模型从何而来

**每个控制器都需要一个模型。LQR 需要 A、B、C、D。PID 需要一个被控对象来调参。MPC 需要一个预测模型。这些都不是从第一性原理凭空得来的——它们来自数据。系统辨识（system identification）是控制理论缺失的第一章。**

---

## 1. 你不知道自己面临的那个问题

打开 `servo_motor_pid.html`。看看里面的参数：电枢电阻 $R = 2.0\ \Omega$、转矩常数 $K_t = 0.12$ N·m/A、转子惯量 $J = 0.0001$ kg·m²。这些数字是从哪里来的？

不是从麦克斯韦方程组来的。不是从电磁学的第一性原理来的。是某个人测出来的——或者猜的、或者从数据手册上读到的、或者从一台类似电机上抄过来的。如果这些数字是错的，那么仿真出来的 PID、LQR 和 MPC 都是在为一台不存在的电机做优化。

现在设想你不是在做仿真。你的工作台上有一台真实的电机。一块微控制器。一级功率级。一个编码器。你想搭建一个控制器。**第零步不是调增益，第零步是得到模型。**

系统辨识回答的就是一个问题：给定一堆输入-输出数据 $\{u[k], y[k]\}_{k=1}^N$，是什么样的系统产生了它们？

---

## 2. 数据长什么样

接上你的电机。施加一个电压序列 $u[k]$（输入）。测量由此产生的位置 $y[k]$（输出）。你会得到两列数字：

| $k$ | $u[k]$ (volts) | $y[k]$ (encoder counts) |
|-----|----------------|-------------------------|
| 1 | 0.0 | 0 |
| 2 | 3.0 | 12 |
| 3 | 3.0 | 47 |
| 4 | 3.0 | 108 |
| 5 | 3.0 | 197 |
| 6 | 3.0 | 312 |
| ... | ... | ... |

这就是你手上的全部。没有物理。没有微分方程。只有数字。问题是：仅凭这些数字，你能不能恢复出连接 $u$ 与 $y$ 的那个微分方程？

答案是能——在某些我们将要弄清楚的条件下——而这个过程就是系统辨识。

**核心假设：** 存在某种关系，无论多么近似，形如：

$$y[k] + a_1 y[k-1] + \cdots + a_{n_a} y[k-n_a] = b_1 u[k-1] + \cdots + b_{n_b} u[k-n_b] + e[k]$$

其中 $e[k]$ 是“一切我们无法解释的东西”——噪声、未建模的动态、非线性。任务就是找到一组 $a_i$ 和 $b_i$（以及结构——$n_a$、$n_b$，还有如何处理 $e[k]$），使这个方程对我们手上的数据尽可能地成立。

这被称为**线性差分方程（linear difference equation）**模型。系数 $a_i, b_i$ 编码了系统的动态。由它们出发，你可以重建出极点、零点、自然频率、阻尼比和直流增益。这正是控制器所需的一切。

---

## 3. 模型结构：ARX、ARMAX、OE

噪声项 $e[k]$ 正是三大主要模型族分道扬镳之处。它们的区别在于对噪声如何进入系统所作的假设——而这个选择的重要性远超大多数人的认知。

### 3.1 ARX：主力军

**ARX** = 带外生输入的自回归模型（AutoRegressive with eXogenous input）。噪声在被控对象动态*之前*进入：

$$A(q^{-1}) y[k] = B(q^{-1}) u[k] + e[k]$$

其中 $q^{-1}$ 是后移算子（backward shift operator，$q^{-1} y[k] = y[k-1]$），并且：

$$A(q^{-1}) = 1 + a_1 q^{-1} + \cdots + a_{n_a} q^{-n_a}$$
$$B(q^{-1}) = b_1 q^{-1} + \cdots + b_{n_b} q^{-n_b}$$

改写为：

$$y[k] = \frac{B(q^{-1})}{A(q^{-1})} u[k] + \frac{1}{A(q^{-1})} e[k]$$

噪声滤波器与被控对象共享同一个分母 $A(q^{-1})$。这意味着噪声被与被控对象相同的动态所“染色”。

**ARX 的最大优势：** 预测器 $\hat{y}[k \mid \theta]$ 是**关于参数线性的**：

$$\hat{y}[k] = -a_1 y[k-1] - \cdots - a_{n_a} y[k-n_a] + b_1 u[k-1] + \cdots + b_{n_b} u[k-n_b]$$

这是一个线性回归。把 $N$ 个数据点堆叠起来，参数就从一次最小二乘（least squares）求解中掉出来。无需迭代。没有局部极小。一次性得到全局最优。

**代价：** 当噪声并非真的通过 $1/A(q^{-1})$ 进入时，ARX 是有偏的。这个偏差可能很大——即使数据无限多，估计值也会收敛到错误的值。

**何时使用 ARX：** 当你想要快速结果、且噪声没有强烈的染色时。任何数据的第一遍尝试。对许多控制应用来说已经够好。如果模型阶数足够高，ARX 可以任意精确地逼近任何线性系统（偏差随 $n_a, n_b$ 增大而缩小）。

### 3.2 ARMAX：噪声有自己的动态

**ARMAX** = 带滑动平均噪声的 ARX：

$$A(q^{-1}) y[k] = B(q^{-1}) u[k] + C(q^{-1}) e[k]$$

其中 $C(q^{-1}) = 1 + c_1 q^{-1} + \cdots + c_{n_c} q^{-n_c}$。

噪声获得了它*自己的*滤波器 $C(q^{-1})$，独立于 $A(q^{-1})$。这更符合现实：测量噪声往往具有与被控对象动态不同的频谱特性。

预测器变为：

$$\hat{y}[k] = \frac{B(q^{-1})}{C(q^{-1})} u[k] + \frac{C(q^{-1}) - A(q^{-1})}{C(q^{-1})} y[k]$$

这是**关于参数非线性的**（$c_i$ 出现在分母里）。你需要迭代优化——通常是预测误差最小化（prediction error minimization, PEM）——这意味着局部极小、对初始化敏感、以及更多的计算量。

**何时使用 ARMAX：** 当噪声频谱明显不同于被控对象频谱，且你需要精确的参数估计（而不只是良好的预测）时。常见于计量经济学，在控制领域则不太常见，因为那里更偏好 OE。

### 3.3 OE：输出误差——控制工程师真正想要的

**OE** = 输出误差（Output Error）。噪声在被控对象动态*之后*进入：

$$y[k] = \frac{B(q^{-1})}{F(q^{-1})} u[k] + e[k]$$

其中 $F(q^{-1}) = 1 + f_1 q^{-1} + \cdots + f_{n_f} q^{-n_f}$。注意：这里用 $F(q^{-1})$ 而不是 $A(q^{-1})$，是为了强调它是被控对象的分母，而不是噪声的分母。

噪声在**输出端是白的**——不相关的、诚实的测量噪声。这对大多数控制应用来说是物理上最自然的假设。

预测器是*仿真*输出，而不是一步超前预测：

$$\hat{y}[k] = \frac{B(q^{-1})}{F(q^{-1})} u[k]$$

**这同样是关于参数非线性的。** 预测器涉及过去的*仿真*输出，而非过去的实测输出。你需要迭代 PEM。

**何时使用 OE：** 当你关心模型的*仿真*性质时（对控制设计而言，你正是关心这个）。OE 直接最小化仿真误差。ARX 最小化的是一步超前预测误差——这可能产生一步预测良好、但在一段时域上仿真很差的模型。对 MPC 来说，你需要一个仿真良好的模型。用 OE。

### 3.4 模型结构中的偏差-方差权衡

| Structure | Parameter count | Bias risk | Variance | Solver |
|-----------|----------------|-----------|----------|--------|
| ARX | $n_a + n_b$ | High (wrong noise model) | Low | Linear least-squares |
| ARMAX | $n_a + n_b + n_c$ | Medium | Medium | Iterative PEM |
| OE | $n_f + n_b$ | Low (correct noise structure) | Higher | Iterative PEM |
| High-order ARX | Large $n_a + n_b$ | Low (approximates OE) | High | Linear least-squares |

实践中的真相是：对控制而言，先用高阶 ARX（它一次成型，而且渐近无偏），然后做验证。如果残差检验不通过，就改用 OE。在控制应用中，ARMAX 很少是正确的选择——额外的噪声建模灵活性并不能帮你造出更好的控制器。

---

## 4. 最小二乘估计：底下的发动机

ARX 估计就是普通最小二乘。我们来具体走一遍。

### 4.1 设定

我们有 ARX 预测器（阶数 $n_a = 2, n_b = 2$）：

$$\hat{y}[k] = \underbrace{\begin{bmatrix} -y[k-1] & -y[k-2] & u[k-1] & u[k-2] \end{bmatrix}}_{\varphi^T[k]} \underbrace{\begin{bmatrix} a_1 \\ a_2 \\ b_1 \\ b_2 \end{bmatrix}}_{\theta}$$

对 $N$ 个数据点，把它们堆叠起来：

$$\underbrace{\begin{bmatrix} \hat{y}[3] \\ \hat{y}[4] \\ \vdots \\ \hat{y}[N] \end{bmatrix}}_{\hat{Y}} = \underbrace{\begin{bmatrix} -y[2] & -y[1] & u[2] & u[1] \\ -y[3] & -y[2] & u[3] & u[2] \\ \vdots & \vdots & \vdots & \vdots \\ -y[N-1] & -y[N-2] & u[N-1] & u[N-2] \end{bmatrix}}_{\Phi} \underbrace{\begin{bmatrix} a_1 \\ a_2 \\ b_1 \\ b_2 \end{bmatrix}}_{\theta}$$

$$\hat{Y} = \Phi \theta$$

### 4.2 正规方程

我们想要使一步超前预测误差平方和最小的 $\theta$：

$$J(\theta) = \sum_{k=n+1}^{N} (y[k] - \hat{y}[k])^2 = \|Y - \Phi\theta\|^2$$

这是关于 $\theta$ 的二次型。令梯度为零：

$$\frac{\partial J}{\partial \theta} = -2\Phi^T(Y - \Phi\theta) = 0$$

$$\Phi^T \Phi \theta = \Phi^T Y$$

$$\boxed{\hat{\theta} = (\Phi^T \Phi)^{-1} \Phi^T Y}$$

这就是**正规方程（normal equations）**。矩阵 $\Phi^T \Phi$（在相差一个缩放因子的意义下）是回归量的样本协方差。它必须可逆——这要求*持续激励（persistent excitation）*（输入必须足够丰富，以探测所有的动态）。

### 4.3 一个具体的二阶例子

假设真实系统是一个质量-弹簧-阻尼系统，以 $T_s = 0.01$ s 采样：

$$G(s) = \frac{100}{s^2 + 2s + 100} \quad \longrightarrow \quad G(z) = \frac{0.0049 z^{-1} + 0.0048 z^{-2}}{1 - 1.97 z^{-1} + 0.98 z^{-2}}$$

真实参数为 $a_1 = -1.97$、$a_2 = 0.98$、$b_1 = 0.0049$、$b_2 = 0.0048$。

现在做一个实验：施加一个随机输入（均匀白噪声，±1 V），用小的测量噪声（$\sigma = 0.001$）测量输出，1000 个采样点。

前几行的回归量矩阵为：

$$\Phi_{1:5} = \begin{bmatrix} -y[2] & -y[1] & u[2] & u[1] \\ -y[3] & -y[2] & u[3] & u[2] \\ -y[4] & -y[3] & u[4] & u[3] \\ -y[5] & -y[4] & u[5] & u[4] \\ -y[6] & -y[5] & u[6] & u[5] \end{bmatrix}$$

求解 $(\Phi^T \Phi)^{-1} \Phi^T Y$ 得到：

$$\hat{\theta} = \begin{bmatrix} -1.968 \\ 0.979 \\ 0.00491 \\ 0.00482 \end{bmatrix}$$

与真值比较：$a_1$ 偏差 0.1%，$a_2$ 偏差 0.1%，$b_1$ 偏差 0.2%，$b_2$ 偏差 0.4%。从 1000 个带噪数据点中，我们以半个百分点的精度恢复了精确的系统。

这就是最小二乘的威力：当模型结构正确、激励充分时，相合性（consistency）是有保证的。

### 4.4 帽子矩阵与残差

预测输出为：

$$\hat{Y} = \Phi \hat{\theta} = \Phi(\Phi^T\Phi)^{-1}\Phi^T Y = H Y$$

$H = \Phi(\Phi^T\Phi)^{-1}\Phi^T$ 是**帽子矩阵（hat matrix）**。它把 $Y$ 投影到 $\Phi$ 的列空间上。对角元 $h_{ii}$ 衡量数据点 $i$ 的*杠杆值（leverage）*——它对自己的预测有多大影响。

残差：

$$\varepsilon = Y - \hat{Y} = (I - H)Y$$

如果模型正确，残差应当是白的（不相关的）。$\varepsilon[k]$ 的样本自相关是首要的诊断指标。

**估计参数协方差。** 在方差为 $\sigma^2$ 的白高斯噪声下：

$$\text{Cov}(\hat{\theta}) = \sigma^2 (\Phi^T \Phi)^{-1}$$

$$\hat{\sigma}^2 = \frac{\|Y - \Phi\hat{\theta}\|^2}{N - \dim(\theta)}$$

这给出每个参数的标准误。如果某个参数的估计值小于它的标准误，那么它在统计上与零无法区分——你的模型阶数很可能取得太高了。

---

## 5. PRBS 设计：如何激励系统

你无法从输入从不变化的数据中辨识一个系统。你需要**持续激励（persistent excitation）**。输入频谱必须在被控对象具有动态的所有频率上都有功率。

### 5.1 为什么用伪随机二进制

**PRBS**（Pseudo-Random Binary Sequence，伪随机二进制序列）在两个电平（$+A, -A$）之间切换，其模式看起来随机，实则确定且可复现。它由一个带反馈的移位寄存器生成：

```
bit 0 → bit 1 → bit 2 → ... → bit n → [XOR feedback] → bit 0
```

一个 $m$ 阶的最大长度 PRBS 周期为 $2^m - 1$。

**为什么用二进制？** 因为真实的执行器是幅值受限的。一个在 $\pm A$ 处的二进制信号，在给定幅值约束下具有最大可能的功率。这使信噪比最大化。如果你只能用 $\pm 12$ V，那就把它用满。

**为什么用伪随机？** 因为真正的随机序列每次实验都不同——你无法对多次运行取平均、无法比较模型、也无法复现结果。PRBS 是确定的：同一个种子给出同一个序列。

### 5.2 多长、多快

两条经验法则：

**法则 1 —— 周期 > 调节时间。** PRBS 的周期必须超过被控对象的调节时间。否则，被控对象在两次切换之间永远到不了稳态，你就无法辨识出直流增益。对一台调节时间 $T_{\text{settle}} \approx 0.1$ s 的电机，你需要：

$$T_{\text{period}} = (2^m - 1) \cdot T_{\text{bit}} > T_{\text{settle}}$$

**法则 2 —— 比特率 > 5× 带宽。** 时钟周期 $T_{\text{bit}}$ 必须足够快，才能激励被控对象的动态。PRBS 大致在 $1/T_{\text{period}}$ 到 $1/(3 T_{\text{bit}})$ 范围内有功率。为覆盖被控对象带宽 $\omega_B$：

$$\frac{1}{T_{\text{bit}}} > 5 \cdot \omega_B$$

对该电机：$\omega_B \approx 100$ rad/s。所以 $T_{\text{bit}} < 1/500 = 2$ ms。一个 PRBS-7（$m=7$，周期 127）以 2 ms 运行，给出 $T_{\text{period}} = 0.254$ s，足以轻松覆盖 0.1 s 的调节时间。

**法则 3 —— 幅值。** 在系统能安全承受的范围内尽量大。幅值越高 → 信噪比越高 → 估计越好。但别把任何东西弄坏。对该伺服电机，±12 V 是供电轨——把它用满。

### 5.3 实验

让 PRBS 运行 5–10 个周期。丢弃第一个周期（来自初始条件的瞬态）。其余数据构成你的辨识集。留出一个周期用于验证（绝不用于拟合）。

总数据量：$(2^m - 1) \times N_{\text{periods}}$ 个点。对 $m=7$、8 个周期、丢弃 1 个、用 6 个辨识、1 个验证：762 个辨识点、127 个验证点。对一个二阶模型来说绰绰有余。

---

## 6. 模型阶数选择：一门艺术

你事先并不知道 $n_a, n_b$。你必须去选它们。

### 6.1 信息准则

拟合阶数递增的 ARX 模型。对每一个，计算：

**AIC**（赤池信息准则，Akaike Information Criterion）：

$$\text{AIC} = N \ln(\hat{\sigma}^2) + 2p$$

**BIC**（贝叶斯信息准则，Bayesian Information Criterion，也称 MDL——最小描述长度，Minimum Description Length）：

$$\text{BIC} = N \ln(\hat{\sigma}^2) + p \ln(N)$$

其中 $p = n_a + n_b$ 是参数个数，$\hat{\sigma}^2$ 是残差方差。

AIC 和 BIC 对复杂度的惩罚方式不同：BIC 惩罚得更狠（通过 $\ln N$），对大 $N$ 偏好更简单的模型。两者都在拟合质量与参数个数之间权衡。

画出 AIC 随模型阶数的变化。最小值就是你的候选。但不要只挑最小值——要寻找那个“拐点”，即继续增加参数不再带来实质性帮助的地方。

### 6.2 过拟合的危险

这里有一个所有人都掉进去过的陷阱。对 1000 个数据点拟合一个 20 阶 ARX 模型：

$$\hat{\sigma}^2_{\text{train}} = 0.0003 \quad \text{(looks excellent!)}$$

现在计算验证集上的仿真误差：

$$\text{RMSE}_{\text{val}} = 0.47 \quad \text{(terrible)}$$

发生了什么？20 阶模型有 40 个参数。对 1000 个数据点而言，每个参数只摊到 25 个点。模型拟合的是噪声，而不是信号。它背下了训练数据，却对系统一无所学。

这就是**偏差-方差权衡（bias-variance trade-off）**：低阶模型有高偏差（灵活性不足造成的系统误差）但低方差（在不同数据集上都稳定）。高阶模型有低偏差但高方差——它们随不同的数据实现而剧烈变化。

**过拟合的普遍标志：** 一步超前预测极佳，多步仿真极差。模型能从真实的 $y[k]$ 完美预测 $y[k+1]$——因为它背下了噪声的模式。但当你做仿真时（把预测输出回灌作为输入），误差累积并爆炸。这正是为什么 OE 验证是不可或缺的：要对模型做仿真，而不只是预测一步。

---

## 7. 验证：你的模型到底好不好？

一个拟合了训练数据的模型未必是一个好模型。一个通过了验证检验的模型才是。

### 7.1 残差白性检验

计算一步超前残差：

$$\varepsilon[k] = y[k] - \hat{y}[k \mid k-1]$$

如果模型捕捉了全部动态，$\varepsilon[k]$ 应当是白的——在任何滞后处都与自身不相关。计算归一化自相关：

$$\hat{\rho}_\varepsilon(\tau) = \frac{\sum_{k=\tau+1}^{N} \varepsilon[k] \varepsilon[k-\tau]}{\sum_{k=1}^{N} \varepsilon^2[k]}$$

对于白噪声，$\hat{\rho}_\varepsilon(\tau) \approx 0$（$\tau \geq 1$），其中 95% 的值落在 $\pm 1.96 / \sqrt{N}$ 之内。

如果你在小滞后处看到显著的自相关——你的模型遗漏了动态。提高阶数。如果你在某个特定滞后处看到相关——存在一个未建模的谐振。加一个陷波（notch）。

### 7.2 互相关检验

残差还应当与*过去的*输入不相关（系统无法预知未来，所以与未来输入相关在物理上不可能；但与过去输入相关意味着模型把信息留在了桌上没用上）：

$$\hat{\rho}_{\varepsilon u}(\tau) = \frac{\sum_{k} \varepsilon[k] u[k-\tau]}{\sqrt{\sum \varepsilon^2[k] \sum u^2[k]}}$$

对 $\tau \geq 0$。如果在任何 $\tau \geq 0$ 处显著，则模型遗漏了输入-输出动态。这是比白性检验更强的检验——它专门检查未建模的传递函数动态。

### 7.3 交叉验证：金标准

划分你的数据：70% 用于辨识，30% 用于验证。在辨识集上拟合。然后在验证集上用**仿真**（而非一步超前预测）来评估：

$$\text{Fit} = 100 \times \left(1 - \frac{\|y_{\text{val}} - \hat{y}_{\text{sim}}\|}{\|y_{\text{val}} - \bar{y}_{\text{val}}\|}\right)$$

100% 的拟合度意味着完美仿真。90% 以上是优秀。70% 以下值得怀疑。50% 以下——扔掉它。

绝不要在你用来训练的同一份数据上做验证。这是系统辨识的首要铁律。训练拟合度总是随模型阶数提升。验证拟合度会先达到峰值，然后随过拟合的出现而退化。那个峰值就是你的模型阶数。

---

## 8. 从离散到连续：d2c 问题

你的 ARX 模型是离散时间的：

$$y[k] + a_1 y[k-1] + a_2 y[k-2] = b_1 u[k-1] + b_2 u[k-2]$$

但 LQR 和大多数控制设计工具想要的是连续时间状态空间模型：

$$\dot{x} = A_c x + B_c u$$

你如何从一个转换到另一个？

### 8.1 零阶保持器的逆

如果数据是用零阶保持器（ZOH，采样间隔内输入恒定，这正是每个 DAC 所做的）采集的，那么离散时间系统为：

$$A_d = e^{A_c T_s}, \qquad B_d = \int_0^{T_s} e^{A_c \tau} B_c \, d\tau$$

求逆：由 $A_d$，计算 $A_c = \frac{1}{T_s} \ln(A_d)$——即矩阵对数。由 $B_d$，求解 $B_c = (A_d - I)^{-1} A_c B_d$。这要求 $T_s$ 足够小，使对数有良好定义（快极点没有发生混叠）。

### 8.2 传递函数方法

把 ARX 多项式转换为离散传递函数：

$$G(z) = \frac{b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}} = \frac{b_1 z + b_2}{z^2 + a_1 z + a_2}$$

然后应用 Tustin（双线性）变换：$z = \frac{1 + s T_s/2}{1 - s T_s/2}$，或 ZOH 等价方法：由 $G(z) = \mathcal{Z}\{ \text{ZOH} \cdot G(s) \}$ 反解出 $G(s)$。

### 8.3 实务上的答案

对本项目所用的电机模型，连续时间参数是被选成物理上合理的，而非从硬件辨识得到的。但如果你有一台真实的电机，工作流程会是：

1. 施加 PRBS 电压信号，记录位置
2. 通过最小二乘拟合 ARX(2,2) → $\hat{a}_1, \hat{a}_2, \hat{b}_1, \hat{b}_2$
3. 验证：残差白性、交叉验证仿真拟合度
4. 转换到连续时间：由 ZOH 逆得到 $A_c, B_c$
5. 在 LQR 设计中使用 $A_c, B_c$；为 MPC 再次离散化

模型只需要好到足以进行控制即可。$J$（惯量）上 5% 的误差意味着 LQR 增益次优了几个百分点——并不是灾难性的。系统辨识是稳健的：你不需要完美，你需要的是足够。

---

## 9. 为什么辨识重要：GIGO

**垃圾进，垃圾出（Garbage In, Garbage Out）。** 这不是一句口号——它是一条定理。如果你的模型是错的，你的控制器就在为错误的被控对象做优化。这种失配会产生：

- **迟钝的响应：** 控制器以为被控对象比实际更重，于是过于谨慎
- **振荡：** 控制器以为被控对象响应得比实际更快，于是过度驱动
- **稳态误差：** 错误的直流增益意味着前馈项是错的
- **不稳定：** 最坏情况——控制器在某个频率上施加作用，而真实被控对象在该频率上有 180° 的相位滞后，模型却没有捕捉到

本项目中的每一个控制器——`servo_motor_pid.html` 中的 PID、`lqr_explorer.html` 中的 LQR、`servo_qp_mpc.html` 中的 MPC——都是为一个具有以下参数的被控对象设计的：$R = 2.0\ \Omega$、$L = 0.005$ H、$K_t = 0.12$ N·m/A、$J = 0.0001$ kg·m²、$B = 0.0005$ N·m·s/rad。

如果真实电机的 $J = 0.0002$（惯量翻倍），那么 LQR 增益大约会激进了 $\sqrt{2}$ 倍。响应会超调。如果 $R = 4.0\ \Omega$（电阻翻倍），电流环带宽减半——高频性能退化。这些都是真实存在的效应，系统辨识能在你为一台不存在的电机白白浪费时间调参之前就把它们捕捉到。

**建模投入的层级：**

| Approach | Effort | Model quality | When to use |
|----------|--------|--------------|-------------|
| Datasheet values | Zero | Approximate | Prototyping, education |
| Physics + hand tuning | Low | Okay | When physics is simple and parameters are few |
| System identification | Medium | Good | When you have hardware and need a trustworthy model |
| Physics + identification (grey-box) | High | Best | When you know the structure but not the parameters |

本项目中的仿真器使用类似数据手册的参数——这是教学上的甜点区：数字在物理上有意义，但并非逐个测量得到。真实的部署则会运行辨识。

---

## 10. 与本项目的关联

| Document / Simulator | How system identification connects |
|----------------------|-----------------------------------|
| `servo_motor_pid.html` | Motor parameters ($R, L, K_t, J, B$) are the ground truth. In a real build, these would come from identification — PRBS voltage → position data → ARX → transfer function → physics mapping |
| `servo_qp_mpc.html` | The discrete-time prediction model ($A_d, B_d$) is derived from continuous-time physics. With real hardware, you'd identify $A_d, B_d$ directly from data, bypassing the physics entirely (black-box approach) |
| `lqr_explorer.html` | LQR design needs $A, B$. The explorer uses the physics model. On hardware, you'd identify $A, B$ first, then design LQR — the identification step is logically prior to the control step |
| `core_problems_controller_design.md` | Problem #4 (Model Uncertainty) is why identification matters. Every model has uncertainty; identification quantifies it (parameter covariance, residual spectrum) |
| `bellman_to_lqr.md` | LQR solves Bellman on a *given* model. Where does the model come from? Identification. The missing chapter before the Riccati equation |
| `care_vs_dare.md` | Discrete-time LQR (DARE) operates on $A_d, B_d$ — which are exactly what discrete-time identification produces. The continuous-time CARE operates on $A_c, B_c$ from the d2c step |
| `youla_parameterization.md` | The nominal model $G(s)$ in Youla comes from identification. The uncertainty set (how much $G$ can deviate) is also estimated from identification residuals |
| `from_lp_to_qp_to_lqr.md` | The QP in MPC condenses a prediction model. The prediction model's accuracy determines MPC performance. Identification → model → condensing → QP → control |

---

## 11. 延伸阅读

**从这里开始——通俗且实用：**
- Ljung, L. (1999). *System Identification: Theory for the User*, 2nd ed. Prentice Hall. —— 圣经。第 4 章（ARX/ARMAX/OE）和第 7 章（模型结构选择）是必读的核心章节。Ljung 的文笔清晰，而 MATLAB 系统辨识工具箱（System Identification Toolbox）正是严格遵循这本书的。

**应用参考书：**
- Ljung, L. & Glad, T. (1994). *Modeling of Dynamic Systems.* Prentice Hall. —— 比 Ljung (1999) 更短，更聚焦于“怎么做”而非“为什么”。对需要把一个辨识实验跑起来的工程师极为出色。

**PRBS 与实验设计：**
- Godfrey, K.R. (1993). *Perturbation Signals for System Identification.* Prentice Hall. —— 关于 PRBS、多正弦、扫频（chirp）和阶跃信号的一切。第 3 章详细讲解 PRBS 设计规则。

**理论基础：**
- Söderström, T. & Stoica, P. (1989). *System Identification.* Prentice Hall. —— 完整的统计学处理。相合性、渐近正态性、Cramér-Rao 界。适用于你需要证明、而不只是配方的时候。

**灰箱辨识（物理 + 数据）：**
- Bohlin, T. (2006). *Practical Grey-box Process Identification.* Springer. —— 当你知道微分方程的结构（来自物理）但不知道参数时使用。当结构正确时，它比黑箱 ARX 高效得多。

**在线辨识与自适应控制：**
- Åström, K.J. & Wittenmark, B. (1995). *Adaptive Control*, 2nd ed. Addison-Wesley. —— 第 2–4 章涵盖递推最小二乘和在线辨识。这是从离线辨识通往能实时更新自身模型的控制器的桥梁。

**Ljung 的原始经典：**
- Ljung, L. (1978). "Convergence analysis of parametric identification methods." *IEEE Trans. Automatic Control*, 23(5), 770–783. —— 证明 PEM 在弱条件下收敛的那篇论文。MATLAB 的 `ssest()` 和 `pem()` 中一切的数学基础。

**专门针对本项目：**
- 电机仿真器（`servo_motor_pid.html`、`lqr_explorer.html`、`servo_qp_mpc.html`）使用一个三阶电机模型（$RLC$ + 机械）。一个真实的辨识实验会把它恢复为一个三阶 ARX 或 OE 模型。d2c 转换会恢复出一个三阶状态空间模型，随后可以与基于物理的参数相比较。辨识参数与基于物理的参数之间的一致（或不一致），本身就是对两种方法的一次验证。
