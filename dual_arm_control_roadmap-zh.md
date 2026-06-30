# 人形双臂控制：学习地图与关键文献

> 本文是 "Controllers from PID to QP-MPC" 项目学习的总复习，面向**人形机器人双臂控制**方向，把全部主题组织成可落地的分层控制栈，并附关键论文/教材清单。
> 标记：⭐ 必读 · 🆓 有免费在线版 · 🇨🇳 有中译本。

---

## 一、分层控制架构全景

```
┌─────────────────────────────────────────────────────────────┐
│ L5  规划 / 高层      双臂协调、IK(QP)、接触序列、RL/学习       │  ~1-10 Hz
├─────────────────────────────────────────────────────────────┤
│ L4  轨迹优化 / MPC   全身MPC、NMPC(iLQR/DDP)、质心动力学MPC    │  ~10-100 Hz  ★主战场
├─────────────────────────────────────────────────────────────┤
│ L3  全身控制 WBC     逆动力学QP、任务优先级、摩擦锥/自碰撞约束  │  ~1 kHz
├─────────────────────────────────────────────────────────────┤
│ L2  关节/任务空间    PD+重力补偿、阻抗/导纳、DOB/ADRC、动量观测器│  ~1 kHz
├─────────────────────────────────────────────────────────────┤
│ L1  力矩/电流环      FOC、PI电流环 → "力矩源"                  │  ~10 kHz
├─────────────────────────────────────────────────────────────┤
│ L0  模型 & 估计      刚体动力学辨识、状态估计(EKF/MHE)          │  离线 + 实时
└─────────────────────────────────────────────────────────────┘
        每一层都假设"它下面那层已经做好了"
```

**读图方法**：上层输出"期望"给下层，下层负责实现并吸收复杂性。L4 的 MPC 输出期望力矩/加速度，假设 L3/L1 能实现；L3 的 WBC 假设 L1 是理想力矩源。理解分层 = 理解每一层可以假设什么。

---

## 二、逐层详解

### L0 — 模型与估计（一切的地基）

| 要素 | 对应主题 | 双臂里的具体形态 |
|---|---|---|
| 刚体动力学 `M(q)q̈ + C q̇ + g = τ + JᵀF` | 状态空间 | 双臂 14+ 关节，浮动基 +6；`M(q)` 非对角块 = 两臂耦合 |
| 动力学参数辨识 | 系统辨识 | 激励轨迹 + 最小二乘（动力学对参数线性）；辨惯量、质心、摩擦 |
| 状态估计 | 观测器 / MHE | 编码器→速度估计；IMU+编码器估浮动基；**动量观测器估接触力（免力矩传感器）** |

**库**：Pinocchio、RBDL、Drake。估计：EKF / MHE。

### L1 — 力矩/电流环（最内、最快，是"力矩源"）

- 串级最内环（电流 ∝ 力矩）让关节成为**理想力矩源**——上面所有层的前提。
- FOC + PI 电流控制（PMSM/BLDC）；几 kHz~几十 kHz；Tustin/DARE 离散化。
- **关键**：你所有"力控/阻抗/MPC"都建立在"能直接命令力矩"上，这由 L1 高带宽电流环兑现。

### L2 — 关节/任务空间控制（~1kHz）

| 方法 | 何时用 / 双臂关联 |
|---|---|
| 独立关节 PD + 重力补偿 `τ=Kp e + Kd ė + g(q)` | 最基础，有 Lyapunov 稳定证明 |
| Computed-torque（计算力矩法）| 逆动力学前馈抵消非线性，再 PD |
| **阻抗/导纳控制** `Md ë + Dd ė + Kd e = F_ext` | **双臂柔顺操作核心** |
| DOB / ADRC | 把臂间耦合、摩擦当"总扰动"估出来抵消，免精确建耦合 |
| 动量观测器 | 碰撞检测、人机协作安全，免外部力矩传感器 |

### L3 — 全身控制 WBC（瞬时最优力矩分配，~1kHz）

每个控制周期解一个 QP：

```
min_{q̈,τ,F}  ‖J q̈ + J̇ q̇ − ẍ_des‖² + w‖τ‖²
s.t.  M q̈ + C q̇ + g = τ + Jcᵀ F      (动力学, 等式)
      τ_min ≤ τ ≤ τ_max               (力矩限位)
      F ∈ 摩擦锥                        (接触)
      自碰撞 / 关节限位                  (CBF 安全约束)
```

- 任务优先级：分层 QP / 零空间投影。
- **库**：TSID（基于 Pinocchio）；QP 求解器 qpOASES / OSQP / ProxQP（热启动是命门）。
- **双臂要点**：冗余→零空间做次要任务；闭链（双臂抓同一物体）→ 相对运动作等式约束；**内力分配（grasp matrix）→ 控制挤压力**。

### L4 — 轨迹优化 / MPC（有预瞄，~10-100Hz）★主战场

| 方法 | 何时用 |
|---|---|
| 线性 MPC / LQR 跟踪 | 工作点附近、要约束+预瞄；跟踪 = 前馈 + 误差反馈 |
| **NMPC / iLQR / DDP** | 大范围运动、接触、非线性不可忽略 |
| 质心动力学 MPC | 人形平衡/步态：质心+角动量降维模型高频 MPC |
| 接触隐式轨迹优化 | 双臂抓取/装配多接触规划（前沿）|

- **库**：Crocoddyl、OCS2、acados（NMPC+RTI）、ALTRO。
- iLQR = LQR Riccati 的循环版（线性化 Aₖ,Bₖ + 后向扫描 + 前向 rollout）。
- 实时性靠 RTI + 热启动；常分层：L4 NMPC 低频给参考，L3 WBC 高频跟踪。

### L5 — 规划 / 高层（~1-10Hz）

- IK 用 QP（冗余双臂在多解里选最优）；双臂协调任务空间（绝对+相对运动解耦）。
- 学习动力学 / RL（接触/柔性难建模时）；负载在线辨识。

---

## 三、九大核心问题 × 在哪一层解决（诊断表）

| 核心问题 | 主要层 | 工具 |
|---|---|---|
| 1 量测 | L0/L2 | 观测器、动量观测器、EKF/MHE |
| 2 惯性/延迟 | L2/L4 | 重力/逆动力学前馈、MPC 预瞄 |
| 3 约束 | **L3/L4** | WBC-QP、MPC、CBF |
| 4 模型不确定 | L0/L2 | 在线辨识、自适应、ADRC、H∞ |
| 5 扰动（臂间耦合）| L2 | DOB、ADRC、积分项 |
| 6 非线性 | **L4** | NMPC、iLQR/DDP、反馈线性化 |
| 7 稳定性/安全 | 全层 | Lyapunov、无源性(阻抗)、CBF |
| 8 计算 | L3/L4 | OSQP/qpOASES、热启动、RTI、分层 |
| 9 权衡 | L3/L4 | QP/MPC 代价权重 |

---

## 四、落地路线（上手一个双臂项目的顺序）

1. **建模+辨识**（L0）：Pinocchio 搭双臂动力学，激励轨迹辨识参数。
2. **关节 PD + 重力补偿**（L2）：先稳稳举着不掉。
3. **任务空间阻抗控制**（L2）：末端柔顺接触。
4. **WBC-QP**（L3）：上 TSID，加力矩/自碰撞约束，多任务优先级。
5. **跟踪 MPC / NMPC**（L4）：Crocoddyl 或 acados，带预瞄轨迹跟踪/接触规划。
6. **双臂协调 + 内力 + 闭链**（L3/L5）：内力分配、相对运动约束。

---

## 五、关键文献清单

### 只读 5 样（直击双臂）
1. ⭐🆓 Lynch & Park, *Modern Robotics: Mechanics, Planning, and Control* (Cambridge, 2017)
2. ⭐ Smith, Karayiannidis, et al., "Dual Arm Manipulation — A Survey," *Robotics and Autonomous Systems* (2012)
3. ⭐🆓 Rawlings, Mayne & Diehl, *Model Predictive Control: Theory, Computation, and Design* (2nd ed., 2017)
4. ⭐ Mastalli et al., "Crocoddyl: An Efficient and Versatile Framework for Multi-Contact Optimal Control," ICRA (2020)
5. ⭐ Hogan, "Impedance Control: An Approach to Manipulation," *ASME J. Dyn. Sys.* (1985)

### 机器人学与动力学（L0/L3）
- ⭐🆓 Lynch & Park, *Modern Robotics* (2017)
- ⭐🇨🇳 Siciliano, Sciavicco, Villani, Oriolo, *Robotics: Modelling, Planning and Control* (Springer, 2009)
- 🇨🇳 Craig, *Introduction to Robotics: Mechanics and Control*（《机器人学导论》）
- ⭐ Featherstone, *Rigid Body Dynamics Algorithms* (2008) — Pinocchio 的算法基础
- Murray, Li, Sastry, *A Mathematical Introduction to Robotic Manipulation* (1994)
- Khalil & Dombre, *Modeling, Identification and Control of Robots* — 机器人辨识

### 控制理论（对应本课）
- ⭐🆓 Åström & Murray, *Feedback Systems* (2nd ed., 2021)
- ⭐🇨🇳 Khalil, *Nonlinear Systems* (3rd ed.)
- ⭐ Slotine & Li, *Applied Nonlinear Control* (1991) — 面向机器人的非线性/自适应/滑模
- Spong, Hutchinson, Vidyasagar, *Robot Modeling and Control* — PD+重力补偿稳定性证明
- 🆓 Boyd & Vandenberghe, *Convex Optimization* (2004)
- Nocedal & Wright, *Numerical Optimization* — SQP、内点法
- Anderson & Moore, *Optimal Control: Linear Quadratic Methods*
- Simon, *Optimal State Estimation* (2006)
- 🇨🇳 刘豹、唐万生, *现代控制理论*

经典原始论文：
- Kalman (1960) "Contributions to the theory of optimal control"
- Mayne, Rawlings, Rao, Scokaert (2000) "Constrained model predictive control: Stability and optimality," *Automatica*
- Han (2009) "From PID to Active Disturbance Rejection Control," *IEEE TIE*
- Ames et al. (2019) "Control Barrier Functions: Theory and Applications," ECC

### 全身控制 WBC（L3）
- ⭐ Khatib (1987) "A unified approach for motion and force control: The operational space formulation," *IEEE J. Robotics & Automation*
- Sentis & Khatib (2005-2007) 全身操作空间控制 / Sentis PhD thesis
- ⭐ Escande, Mansard, Wieber (2014) "Hierarchical quadratic programming," *IJRR*
- Del Prete, Mansard, et al. — TSID 方法
- ⭐ Kuindersma, Tedrake, et al. (2016) "Optimization-based locomotion planning, estimation, and control design for the Atlas humanoid robot," *Auton. Robots*
- Herzog, Righetti, et al. — 基于动量的全身控制
- Righetti et al. — 浮动基+接触逆动力学控制

### MPC 与轨迹优化（L4）
- ⭐ Tassa, Erez, Todorov (2012) "Synthesis and stabilization of complex behaviors through online trajectory optimization," IROS
- ⭐ Mastalli et al. (2020) "Crocoddyl," ICRA
- Di Carlo, Wensing, Katz, Bledt, Kim (2018) "Dynamic locomotion in the MIT Cheetah 3 via convex MPC," IROS
- Neunert et al. (2018) "Whole-body NMPC through contacts for quadrupeds," *RA-L*
- Grandia, Farshidian et al. — OCS2 / "Perceptive locomotion through NMPC"
- ⭐ Posa, Cantu, Tedrake (2014) "A direct method for trajectory optimization of rigid bodies through contact," *IJRR*
- Diehl, Bock, Schlöder — Real-Time Iteration 系列
- Verschueren et al. (2022) "acados," *Math. Prog. Comp.*

### 双臂 / 协同操作（核心）
- ⭐ Smith, Karayiannidis, Ögren, et al. (2012) "Dual arm manipulation — A survey," *RAS*
- Uchiyama & Dauchez (1988) "A symmetric hybrid position/force control scheme for the coordination of two robots," ICRA
- Caccavale & Uchiyama, "Cooperative Manipulators," *Springer Handbook of Robotics* 章节
- ⭐ Caccavale, Chiacchio, Marino, Villani — "Six-DOF impedance control of dual-arm cooperative manipulators," *IEEE/ASME T. Mechatronics*
- Williams & Khatib (1993) "The virtual linkage: a model for internal forces in multi-grasp manipulation," ICRA
- Erhart & Hirche — 协同操作内力/物体动力学
- Bicchi — grasp matrix / 内力

### 力/阻抗控制 & 估计 & 安全（L2/L0）
- ⭐ Hogan (1985) "Impedance Control" (三部分), ASME JDSMC
- Albu-Schäffer, Ott, Hirzinger — DLR 轻型臂柔顺/无源阻抗控制
- ⭐ De Luca, Albu-Schäffer, Haddadin, Hirzinger (2006) "Collision detection and safe reaction with the DLR-III lightweight arm," IROS — 动量观测器
- Haddadin et al. — 人机协作安全/碰撞反应
- Bloesch et al. — 足式机器人状态估计

---

## 六、软件库 + 免费课程

**库**：Pinocchio（动力学）· Crocoddyl / OCS2 / acados / ALTRO（轨迹优化/NMPC）· TSID（WBC）· Drake（一体化）· OSQP / qpOASES / ProxQP（QP）· MuJoCo / Isaac Lab（RL 仿真）。

**免费课程/讲义**：
- ⭐🆓 Russ Tedrake, *Underactuated Robotics* (MIT 6.832) — 在线讲义+视频，LQR→DDP→轨迹优化→接触
- 🆓 Lynch & Park, *Modern Robotics* 配套 Coursera + 代码
- 🆓 Steve Brunton (YouTube) Control Bootcamp — 状态空间/LQR/Kalman 直观视频
- 🆓 Pinocchio / Crocoddyl 官方 tutorials

---

## 七、建议阅读顺序

```
第1步  地基:  Modern Robotics + Brunton 视频复习状态空间/LQR
第2步  控制:  Slotine&Li(机器人非线性) + Spong(PD+重力补偿证明)
第3步  优化:  Boyd 前几章 → Rawlings MPC 前半 → Tedrake Underactuated(LQR→DDP)
第4步  WBC :  Khatib1987 → Escande2014(分层QP) → TSID 实践
第5步  MPC :  Crocoddyl → MIT Cheetah 凸MPC → acados/RTI → Posa 接触隐式
第6步  双臂:  Smith2012综述 → Uchiyama1988 → Caccavale 协同阻抗 → Williams 虚拟连杆
            (并行) Hogan 阻抗 + DeLuca 动量观测器
```

每一步"读一篇 + 跑一段对应库代码"，比纯读快得多。

---

## 八、一句话总纲

> PID/PD 给直觉和底层，状态空间+LQR 给 MIMO 协调和最优性，观测器补上"测不到"的另一半，QP-MPC 让约束成为一等公民，非线性 MPC 直面机器人真实的非线性与接触；辨识是地基，ADRC/H∞/CBF 是模型不准、要鲁棒、要安全时的专家工具。

> 创新点大概率落在 **L3↔L4 交界**（WBC 与全身 MPC 的分层/统一）或 **L4-L5 双臂协调接触规划**——当前人形领域最活跃处。
