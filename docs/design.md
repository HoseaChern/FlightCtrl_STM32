# 设计文档

本文件回答三个问题: 系统按什么模型运行, 关键公式如何推导, 控制与估计为何这样设计. 板卡引脚与电气约束见 [硬件与引脚定义](hardware.md), 通信接口见 [通信协议](protocol.md), 任务与资源见 [软件架构](architecture.md). 实测数值不写在这里, 统一记录在 [实验文档](experiments.md).

## 1. 目标与系统边界

本仓库是飞控本体, 仿真环境由 `FlightCtrl_Gazebo` 仓库提供.

飞控: STM32F407VET6, 168 MHz, Cortex-M4F, FreeRTOS. 负责读取 MPU6050 原始六轴数据, 估计姿态, 运行串级 PID, 通过混控矩阵分配四路推力, 输出 200 Hz PWM, 处理看门狗与通信超时.

仿真环境: Gazebo Harmonic 物理引擎 [1]. 负责刚体动力学积分, 生成传感器原始数据, 接收 PWM 并换算为旋翼推力与反扭矩.

系统边界:

1. 飞控拥有全部控制权: 模式解释, 速度/高度外环, 姿态与角速度环, 混控, PWM 与失效保护.
2. 仿真环境不实现控制律, 只提供物理, 传感器真值, 位姿与 PWM 施加点.
3. 仿真与实飞共用同一份飞控代码与同一个 `0x03` 指令接口.
4. 仿真环境代码不在本仓库内, 本文件只定义其接口与物理契约.

HIL 隔离:

| 数据 | 仿真模式 | 实物模式 |
| --- | --- | --- |
| 姿态 | `0x06` 真值 | MPU6050 + 互补滤波 |
| 位置/速度 | `0x05` 真值 | 无, 外环不运行 |
| 指令 | `0x03` | `0x03` |
| 执行器 | `0x02` PWM | TIM4 PWM |

`0x03` 是唯一控制抽象: 上位机只能给方向, 速度幅值与模式, 不能给姿态角, 油门或 PWM. 拔掉串口后固件退回实物模式, 控制链与失效保护不变.

引脚定义, 电平与接插件以 [硬件与引脚定义](hardware.md) 为准.

文中引用编号对应 [参考来源](references.md).

## 2. 假设与验证

| 假设 | 依据 | 验证方式 | 若证伪的影响 |
| --- | --- | --- | --- |
| 刚体六自由度模型足以描述近悬停运动 | 小型四旋翼原型, 低速, 小角速度 | Gazebo 与实测姿态响应对比 | 需加入气动阻尼与桨叶挥舞模型 |
| 旋翼推力与转速平方成正比 | 动量叶素理论在悬停附近成立 | 推力台架测量 $T$ 与 $u$ | 混控线性化失效, 需查表 |
| 反扭矩与推力同源, 比例 $c/k_T$ 为常数 | 同一桨叶, 同一转速 | 台架测量反扭矩 | 偏航通道增益需单独标定 |
| MPU6050 零偏在单次飞行内近似常值 | 短时温漂可忽略 | 静止采样 Allan 方差 | 需在线零偏估计 |
| 通信延迟远小于控制周期 | 921600 bps, 20 B 帧 | 时间戳测量 | 需延迟补偿或降低带宽 |
| 无磁力计, 偏航不可观测 | MPU6050 为六轴 | 静态偏航漂移测试 | 需增加磁力计或视觉航向 |

## 3. 坐标系与状态变量

世界系 $W$ 取 NED: $x$ 向北, $y$ 向东, $z$ 向下. 机体系 $B$ 取 FRD: $x$ 向前, $y$ 向右, $z$ 向下. 该选择使欧拉角与航空惯例一致: 滚转 $\phi$ 右翼下沉为正, 俯仰 $\theta$ 抬头为正, 偏航 $\psi$ 从上方看顺时针为正. Gazebo 默认使用 ENU, 仿真环境按下式转换:

$$
\begin{bmatrix}v_N\\v_E\\v_D\end{bmatrix}_{NED}
=
\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}
\begin{bmatrix}v_E\\v_N\\v_U\end{bmatrix}_{ENU}
$$

其中右侧为 Gazebo ENU 分量. 姿态的四元数与欧拉角同样在转换后使用.

状态向量:

$$
\mathbf{p} = [x,y,z]^T,\quad \mathbf{v} = [v_x,v_y,v_z]^T,\quad
\Theta = [\phi,\theta,\psi]^T,\quad
\omega = [p,q,r]^T
$$

其中 $\mathbf{p},\mathbf{v}$ 定义在 $W$, $\Theta,\omega$ 定义在 $B$.

世界系到机体系的旋转矩阵按 ZYX 顺序构造:

$$
R = R_z(\psi) R_y(\theta) R_x(\phi)
$$

$R$ 把机体系向量映射到世界系, $R^T$ 把世界系向量映射到机体系.

欧拉角运动学:

$$
\dot\phi = p + q\sin\phi\tan\theta + r\cos\phi\tan\theta
$$

$$
\dot\theta = q\cos\phi - r\sin\phi
$$

$$
\dot\psi = \frac{q\sin\phi + r\cos\phi}{\cos\theta}
$$

由上式可知 $\theta = \pm 90^\circ$ 时 $\dot\psi$ 奇异. 控制与估计均把 $\theta$ 限制在 $[-80^\circ,80^\circ]$.

## 4. 刚体动力学

平动方程:

$$
m\dot{\mathbf{v}} = R\begin{bmatrix}0\\0\\-T\end{bmatrix} + \begin{bmatrix}0\\0\\mg_0\end{bmatrix} + \mathbf{d}_v
$$

其中 $T = \sum_{i=1}^{4} T_i$ 为总推力, $g_0 = 9.80665\ \text{m/s}^2$, $\mathbf{d}_v$ 为仿真环境可选加入的扰动.

转动方程:

$$
J\dot\omega = -\omega \times J\omega + \tau + \mathbf{d}_\omega
$$

$$
J = \mathrm{diag}(J_x,J_y,J_z)
$$

控制器忽略陀螺耦合项 $-\omega\times J\omega$, 仿真环境保留该项. 在 $|p|,|q|,|r| < 3.5\ \text{rad/s}$ 时, 耦合力矩量级不超过 $J_z|\omega|^2 \approx 0.49\ \text{N}\cdot\text{m}$, 与滚转权限同量级, 因此大角速度机动时内环需要更强的反馈抑制, 性能会下降.

机械参数:

| 参数 | 符号 | 数值 | 单位 |
| --- | --- | --- | --- |
| 质量 | $m$ | 1.5 | kg |
| 滚转/俯仰惯量 | $J_x = J_y$ | 0.02 | kg·m² |
| 偏航惯量 | $J_z$ | 0.04 | kg·m² |
| 轴距, 对角电机间距 | $d_{diag}$ | 0.450 | m |
| 臂长, 中心到电机 | $d$ | 0.225 | m |
| X 型布局投影臂长 | $a = d/\sqrt2$ | 0.1591 | m |

## 5. 推力与反扭矩模型

PWM 指令 $u_i$ 以微秒计, 有效区间 $[1000,2000]\ \mu s$. 单个旋翼推力:

$$
T_i = k_T (u_i - 1000)^2,\quad k_T = 1.0\times10^{-5}\ \text{N}/\mu s^2
$$

反扭矩:

$$
Q_i = c (u_i - 1000)^2,\quad c = 1.0\times10^{-7}\ \text{N}\cdot\text{m}/\mu s^2
$$

量纲核对: $(u_i-1000)$ 的单位为 $\mu s$, 故 $k_T$ 的单位为 $\text{N}/\mu s^2$. 若改用归一化转速 $n_i = (u_i-1000)/1000 \in [0,1]$, 则 $T_i = k_T' n_i^2$, $k_T' = 10\ \text{N}$. 固件与混控使用微秒形式, 归一化转速仅用于系数换算.

Gazebo 电机模型以角速度计推力 $T_i = k_\omega\omega_i^2$, 其中 $k_\omega = 8.30\times10^{-6}\ \text{N/(rad/s)}^2$, $\omega_i = 1100(u_i-1000)/1000$. 由 $(1100/1000)^2 = 1.21$ 得固件推力系数

$$
k_T = 1.21 k_\omega = 1.0\times10^{-5}\ \text{N}/\mu s^2
$$

反扭矩臂 $\ell = c/k_T = 0.01\ \text{m}$, HIL 反扭矩系数 $q_\omega = \ell k_\omega = 8.30\times10^{-8}\ \text{N}\cdot\text{m}/(\text{rad/s})^2$.

悬停条件 $4k_T(u_h-1000)^2 = mg_0$:

$$
u_h = 1000 + \sqrt{\frac{mg_0}{4k_T}} = 1606.4\ \mu s
$$

满油门总推力 $4\times10 = 40\ \text{N}$, 推重比:

$$
\frac{T_{max}}{mg_0} = \frac{40}{1.5\times9.80665} = 2.72
$$

总推力由归一化油门 $u_c$ 给出:

$$
T_d = 4k_T(u_c-1000)^2
$$

反扭矩臂 $\ell = c/k_T = 0.01\ \text{m}$, 比臂长小一个量级, 偏航权限约为滚转权限的 $1/16$, 保证偏航通道可控但不与滚转争夺饱和余量.

## 6. X 型混控

电机编号与位置定义在机体系 $B$:

| 电机 | 位置 $(x_i,y_i)$ | 转向, 从上方看 | 反扭矩符号 $\sigma_i$ |
| --- | --- | --- | --- |
| M1 | $(a,a)$ 前右 | 逆时针 | $+1$ |
| M2 | $(-a,a)$ 后右 | 顺时针 | $-1$ |
| M3 | $(-a,-a)$ 后左 | 逆时针 | $+1$ |
| M4 | $(a,-a)$ 前左 | 顺时针 | $-1$ |

推力沿 $-z$ 方向: $\mathbf{F}_i = [0,0,-T_i]^T$. 反扭矩由 $Q_i=(c/k_T)T_i=\ell T_i$ 给出, 其中单位推力反扭矩臂 $\ell=c/k_T=0.01\ \text{m}$. 力矩 $\tau_i = \mathbf{r}_i \times \mathbf{F}_i$:

$$
\tau_{x,i} = -y_i T_i,\quad \tau_{y,i} = x_i T_i,\quad \tau_{z,i} = \sigma_i \ell T_i
$$

对四个电机求和:

$$
\begin{bmatrix}T\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}
=
\begin{bmatrix}
1 & 1 & 1 & 1\\
-a & -a & a & a\\
a & -a & -a & a\\
\ell & -\ell & \ell & -\ell
\end{bmatrix}
\begin{bmatrix}T_1\\T_2\\T_3\\T_4\end{bmatrix}
$$

记系数矩阵为 $M$. 其行列式 $\det M = -16a^2\ell \neq 0$, 故可逆. 逆矩阵给出分配律:

$$
\begin{bmatrix}T_1\\T_2\\T_3\\T_4\end{bmatrix}
=
\begin{bmatrix}
\frac14 & -\frac{1}{4a} & \frac{1}{4a} & \frac{1}{4\ell}\\
\frac14 & -\frac{1}{4a} & -\frac{1}{4a} & -\frac{1}{4\ell}\\
\frac14 & \frac{1}{4a} & -\frac{1}{4a} & \frac{1}{4\ell}\\
\frac14 & \frac{1}{4a} & \frac{1}{4a} & -\frac{1}{4\ell}
\end{bmatrix}
\begin{bmatrix}T_d\\\tau_{x,d}\\\tau_{y,d}\\\tau_{z,d}\end{bmatrix}
$$

代码实现直接按上式展开, 不调用矩阵求逆. 代码中局部变量 `q` 对应公式中的反扭矩臂 $\ell$:

```c
float t1 = 0.25f * T_d - tau_x / (4.0f * a) + tau_y / (4.0f * a) + tau_z / (4.0f * q);
```

分配后的饱和处理: 先按上式求 $T_i$, 再钳位到 $[0, k_T(2000-1000)^2] = [0,10]\ \text{N}$:

$$
T_i^{sat} = \mathrm{clamp}(T_i, 0, 10)
$$

钳位后用 $M$ 正算实际总推力与力矩并置饱和标志. 当前版本尚未把实际力矩反馈到积分抗饱和, 大机动时积分可能饱和; 该项列为 M4 台架调参内容. 该处理是投影而非最优分配, 大机动时姿态权限会下降. 备选方案见风险表.

PWM 寄存器映射: TIM4 计数时钟 $500\ \text{kHz}$, 每计数 $2\ \mu s$, 故

$$
\mathrm{CCR}_i = \mathrm{round}\left(\frac{u_i}{2}\right),\quad u_i \in [1000,2000]\ \mu s \Rightarrow \mathrm{CCR}_i \in [500,1000]
$$

## 7. 姿态估计

MPU6050 输出机体系比力 $\mathbf{f}_b$ 与角速度 $\omega$. 比力定义:

$$
\mathbf{f}_b = R^T(\mathbf{a}_W - \mathbf{g}_W),\quad \mathbf{g}_W = [0,0,g_0]^T
$$

静止时 $\mathbf{a}_W = 0$, 故 $\mathbf{f}_b = -R^T\mathbf{g}_W$. 展开得:

$$
f_x = g_0\sin\theta,\quad f_y = -g_0\sin\phi\cos\theta,\quad f_z = -g_0\cos\phi\cos\theta
$$

由上式反解加速度计姿态:

$$
\phi_{acc} = \operatorname{atan2}(-f_y,-f_z),\quad
\theta_{acc} = \operatorname{atan2}\left(f_x,\sqrt{f_y^2+f_z^2}\right)
$$

注意机体系 $z$ 向下, 静止时 $f_z \approx -g_0$, 对应原始值约为 $-8192$ LSB. 该符号约定同时用于实物与仿真. 实物安装时 MPU6050 的 $x/y/z$ 轴必须与机体系 FRD 对齐; 模块反向安装会翻转滚转或俯仰符号.

互补滤波:

$$
\hat\phi_k = \alpha\left(\hat\phi_{k-1} + \dot\phi_k T_s\right) + (1-\alpha)\phi_{acc,k}
$$

$$
\hat\theta_k = \alpha\left(\hat\theta_{k-1} + \dot\theta_k T_s\right) + (1-\alpha)\theta_{acc,k}
$$

$$
\hat\psi_k = \hat\psi_{k-1} + \dot\psi_k T_s
$$

其中 $\dot\phi_k,\dot\theta_k,\dot\psi_k$ 由第 3 节欧拉角运动学代入实测 $p,q,r$ 得到. 时间常数 $\tau = 0.5\ \text{s}$, 采样周期 $T_s = 5\ \text{ms}$:

$$
\alpha = \frac{\tau}{\tau + T_s} = 0.9901
$$

偏航角没有绝对参考, 只由 $r$ 积分. 这是六轴 IMU 的固有局限, 由 [已知限制](#10-已知限制) 说明.

## 8. 串级 PID

控制结构按 PX4 的多旋翼级联划分 [14]: 位置/速度环为外环, 姿态环与角速度环为内环. 姿态内环采用几何控制的思想 [15], 以误差角与角速度构造力矩; 速度环为 PI, 角速度环为 PID 结构且当前微分增益为零, 与 PX4 调参指南的结构一致 [16].

HIL 模式下, `0x05` 提供 NED 世界系位置与速度, 飞控换算为向上为正的高度 $h=-z$ 与垂直速度 $v_{up}=-v_z$, 水平速度 $v_n,v_e$ 保持北向与东向. 外环计算期望水平加速度:

$$
a_{n,d}=K_v(v_{n,d}-v_n)+I_{v,n},\qquad
a_{e,d}=K_v(v_{e,d}-v_e)+I_{v,e}
$$

$$
I_{v,n}=\frac{K_{iv}}{s}(v_{n,d}-v_n),\qquad
I_{v,e}=\frac{K_{iv}}{s}(v_{e,d}-v_e)
$$

小角度下由期望水平加速度解算期望姿态, 并限幅到 $\theta_{max}=0.1745\ \text{rad}$:

$$
\theta_d=\mathrm{clamp}\left(-\frac{a_{n,d}}{g},-\theta_{max},\theta_{max}\right),\qquad
\phi_d=\mathrm{clamp}\left(\frac{a_{e,d}}{g},-\theta_{max},\theta_{max}\right)
$$

垂直通道以高度参考 $z_{ref}$、高度与垂直速度构成 PI 外环:

$$
a_{up}=K_z(z_{ref}-h)-K_{vz}v_{up}+I_z,\qquad
I_z=\mathrm{clamp}\left(I_z+K_{iz}(z_{ref}-h)T_s,-2,2\right)
$$

推力由悬停油门线性化得到:

$$
u=u_h+K_u a_{up},\qquad K_u=\frac{u_h-1000}{2g}
$$

$u_h=1606.4\ \mu s$ 时 $K_u\approx31\ \mu s/(\text{m}\cdot\text{s}^{-2})$, 与固件实现一致. 降落取向上速度目标 $-0.35\ \text{m/s}$, 用同一 PI 跟踪; 高度低于 $0.05\ \text{m}$ 时断推力.

| 参数 | 值 | 作用 |
| --- | --- | --- |
| $K_v$ | 0.8 | 水平速度比例 |
| $K_{i,v}$ | 0.5 | 水平速度积分, 消除阻力造成的稳态偏差 |
| $K_z$ | 2.0 | 高度误差到加速度 |
| $K_{vz}$ | 3.0 | 垂直速度阻尼 |
| $K_{i,z}$ | 1.0 | 垂直积分, 消除配平误差 |

HIL 使用 `0x06` 的真实姿态作为姿态环反馈, 避免加速度计在线加速度下的姿态偏差; 实物模式仍使用互补滤波.

方向与速度在接口层分离: `0x03` 给出 `dir_north`, `dir_east`, `dir_up`, `speed_cms` 与 `speed_v_cms`, 下位机在 MANUAL 状态按方向单位向量归一化:

$$
v_{n,d}=\frac{\mathrm{dir}_{north}}{\sqrt{\mathrm{dir}_{north}^2+\mathrm{dir}_{east}^2}}\cdot\mathrm{speed}_{cms},\qquad
v_{e,d}=\frac{\mathrm{dir}_{east}}{\sqrt{\mathrm{dir}_{north}^2+\mathrm{dir}_{east}^2}}\cdot\mathrm{speed}_{cms}
$$

斜向按键的合速度仍等于 `speed_cms`. 垂直方向同样分离:

$$
v_{up,d}=\mathrm{dir}_{up}\cdot\mathrm{speed}_{v,cms}
$$

### 8.1 姿态环

外环为角度环, 输入期望角度 $\Theta_d$, 输出期望角速度 $\omega_d$:

$$
\omega_d = \mathrm{clamp}\left(K_{p,\Theta}(\Theta_d-\Theta), -\omega_{max}, \omega_{max}\right)
$$

偏航误差先回绕到 $(-\pi,\pi]$:

$$
e_\psi = \operatorname{wrap}(\psi_d-\psi)
$$

内环为角速度环. 微分项作用在测量值上, 避免设定值阶跃导致微分冲击:

$$
e_k = \omega_{d,k} - \omega_k
$$

$$
I_k = \mathrm{clamp}\left(I_{k-1} + K_{i,\omega} e_k T_s, -I_{max}, I_{max}\right)
$$

$$
D_k = -K_{d,\omega}\frac{\omega_k - \omega_{k-1}}{T_s}
$$

$$
\tau_k = \mathrm{clamp}\left(K_{p,\omega} e_k + I_k + D_k, -\tau_{max}, \tau_{max}\right)
$$

初值按期望带宽选取, 属于理论初值, 需台架修正:

| 参数 | 滚转/俯仰 | 偏航 | 依据 |
| --- | --- | --- | --- |
| $K_{p,\omega}$ | 0.4 | 0.8 | $K_p = J\omega_c$, $\omega_c = 20\ \text{rad/s}$ |
| $K_{i,\omega}$ | 2.0 | 4.0 | $T_i = 0.2\ \text{s}$, $K_i = K_p/T_i$ |
| $K_{d,\omega}$ | 0 | 0 | 陀螺噪声限制, 仅在超调时启用 |
| $K_{p,\Theta}$ | 4.0 | 4.0 | 外环时间常数 $0.25\ \text{s}$ |
| $\omega_{max}$ | 3.5 | 3.5 | 约 $200^\circ/\text{s}$ |
| $\tau_{max}$ | 1.5 | 0.2 | 小于可用权限, 留饱和余量 |
| $I_{max}$ | 0.2 | 0.03 | 积分限幅, 取 $0.5\tau_{max}$ 量级 |

带宽选择依据: 内环采样 $200\ \text{Hz}$, 闭环带宽 $20\ \text{rad/s}$ 约为采样频率的 $1/63$, 满足离散控制稳定裕度. 电机与桨叶动态未建模, 实际可用带宽以阶跃实验为准.

### 8.2 飞行状态机

控制周期默认 5 ms, 即 200 Hz, 在 `app_config.h` 中可配置为 5 ms 或 10 ms; 5 ms 对应 200 Hz 姿态控制, 10 ms 用于降低负载或兼容较低带宽的执行器.

状态机采用与 `2_led_fsm` 相同的两层查表结构:

```c
static const FlightState state_transition_table[FLIGHT_STATE_COUNT][FLIGHT_EVENT_COUNT];
static void (*const state_handler_table[FLIGHT_STATE_COUNT])(FlightFsm*, const FlightFsmInput*);
```

`FlightFsm_Update` 先把 `0x03` 的 `cmd` 映射为事件, 查转移表得到下一状态, 再通过函数指针表调用当前状态处理函数. 状态处理函数只写 `FlightOutput` 的期望姿态与油门, PID 与混控不进入状态机.

状态与迁移:

| 状态 | 油门 | 姿态 | 迁移条件 |
| --- | --- | --- | --- |
| DISARMED | 1000 | 水平 | `mode=1` -> TAKEOFF; `mode=0` -> MANUAL; 无有效帧保持 |
| TAKEOFF | 位姿有效时高度闭环爬升; 无位姿时 2 s 线性升油门 | 水平 | 2 s 后 -> HOVER; `mode=3` -> LAND |
| HOVER | 高度保持 | 水平, 偏航跟随测量值 | `mode=0` -> MANUAL; `mode=3` -> LAND; `mode=6--9` -> 方向状态; `mode=2/4` 保持 |
| FORWARD | 固定 -10° 俯仰, 悬停油门 | 水平, 偏航跟随测量值 | `mode=6` 进入; `mode=2` -> HOVER; `mode=0` -> MANUAL; `mode=3` -> LAND |
| BACKWARD | 固定 +10° 俯仰, 悬停油门 | 水平, 偏航跟随测量值 | `mode=7` 进入; 其余同上 |
| TURN_LEFT_FORWARD | 固定 -10° 俯仰并 -30°/s 偏航 | 相对偏航 | `mode=8` 进入; 其余同上 |
| TURN_RIGHT_FORWARD | 固定 -10° 俯仰并 +30°/s 偏航 | 相对偏航 | `mode=9` 进入; 其余同上 |
| LAND | 位姿有效时 -0.35 m/s 闭环下降; 无位姿时由 $u_h$ 线性降至 1000 | 水平 | 触地或静止 0.3 s -> DISARMED; `mode=1/2/0/6--9` 可转回 TAKEOFF/HOVER/MANUAL/方向状态 |
| FAILSAFE | 1000 | 水平 | `mode=4` 且故障清除 -> DISARMED |
| MANUAL | 速度/高度外环 | 由速度指令解算姿态 | `mode=2` -> HOVER; `mode=3` -> LAND; `mode=6--9` -> 方向状态 |

非 DISARMED 状态设定帧超时 100 ms 时进入 FAILSAFE; DISARMED 下无有效设定帧保持解除. 触地判定为高度低于 0.05 m, 或垂直速度绝对值小于 0.08 m/s 持续 0.3 s; 后者用于高台着陆.

起飞与降落为时间斜坡, 悬停油门取第 5 节的理论值 $u_h=1606.4\ \mu s$:

$$
u_{take}(t) = 1000 + (u_h-1000)\frac{t}{T_{take}},\qquad T_{take}=2\ \text{s}
$$

$$
u_{land}(t) = u_h - (u_h-1000)\frac{t}{T_{land}},\qquad T_{land}=2\ \text{s}
$$

平移与转向不使用位置环. FORWARD 与 BACKWARD 使用固定俯仰角（$\mp10^\circ$）与悬停油门基准, 无位姿外环时直接使用状态机目标; HIL 位姿有效时垂直通道按垂直速度阻尼修正油门, 水平速度环不覆盖固定俯仰. TURN_LEFT_FORWARD 与 TURN_RIGHT_FORWARD 在进入状态时取当前偏航角, 按 $\pm30^\circ/\text{s}$ 累积期望偏航角, 位姿有效时保留该期望偏航角. 六轴 IMU 的偏航角由陀螺积分得到, 存在漂移, 因此转向是相对转向, 绝对精度低于滚转与俯仰.

非转向状态与 MANUAL 令 $\psi_d$ 跟随当前测量偏航角, 不主动保持航向, 避免控制器为追逐漂移的偏航估计而产生持续偏航力矩; 转向状态在进入时取测量偏航角并按 $\pm30^\circ/\text{s}$ 累积相对偏航.

实物模式无高度传感器, 起飞与降落退化为此前的时间斜坡; HIL 位姿帧有效时使用高度/速度外环闭环. 非 DISARMED 状态设定帧超时 100 ms 或实物模式 I2C 连续失败超过 20 ms 时进入 FAILSAFE. 当前 GUI 与终端守护进程只发送 mode 0--4, 方向状态由直接注入 mode 6--9 或台架协议检查使用; HIL 位姿外环有效时方向状态跳过水平速度环覆盖, 保留固定姿态与转向目标. 状态迁移通过 USART1 输出, 状态值随 `0x04` 上报.

通信协议见 [通信协议](protocol.md), 任务调度, 计数器与故障处理见 [软件架构](architecture.md).

## 9. 风险与备选

| 风险 | 触发条件 | 备选方案 |
| --- | --- | --- |
| 仿真与实物模式抖动 | 100 ms 内 `0x01` 丢失超过 2 帧 | 提高进入阈值到 5 帧, 退出超时延长到 500 ms |
| USART6 溢出 | ORE 标志置位或丢包率 > 1% | 增大 DMA 环形缓冲, 降低帧率到 100 Hz, 启用硬件流控 |
| I2C 总线锁死 | SDA 持续低电平 > 1 ms | 关闭 I2C, 手动输出 9 个 SCL 脉冲, 重新初始化 |
| 控制任务超时 | 执行时间 > 4 ms 或抖动 > 0.5 ms | 降低估计频率, 将 I2C 改为 DMA, 优化浮点运算 |
| 姿态估计受线加速度污染 | 机动时加速度 > 0.3 g | 降低互补滤波增益, 改用 Mahony 或扩展卡尔曼滤波 |
| 偏航漂移 | 静态漂移 > 5°/min | 增加磁力计或视觉航向, 或声明仅姿态稳定不保航向 |
| 混控饱和 | 力矩需求超过 `tau_max` 的时间占比 > 10% | 改为按比例缩放力矩, 或提高推重比 |
| 任务失活 | `Task_Comm` 超过 20 ms 或 `Task_Status` 超过 200 ms 未更新 | 进入 FAILSAFE, LED 2 Hz, 置任务失活标志 |
| 标定失效 | 非易失区版本或校验不符 | 重新标定, 启动横幅记录, 置标定无效标志 |
| 发送队列溢出 | 单帧提交失败或队列计数增加 | 丢弃新帧并计数, 5 s 汇总告警 |
| Gazebo 执行器延迟 | 端到端延迟 > 10 ms | 提高物理步进频率, 时间戳对齐, 仿真环境独立线程 |
| 硬浮点未生效 | `readelf` 显示软浮点调用 | 检查 `add_fpu_link_flags.py` 与 `-mfloat-abi=hard` |

## 10. 已知限制

1. 无磁力计, 偏航角由陀螺积分, 必然漂移. 本系统只保证姿态稳定, 不保证绝对航向.
2. 互补滤波在持续线加速度下会把加速度方向误判为重力方向. 机动幅度受限.
3. 欧拉角在 $\theta = \pm90^\circ$ 奇异, 控制范围限制在 $\pm80^\circ$.
4. 混控饱和采用逐电机钳位, 不是最优分配. 大姿态指令下实际力矩小于期望.
5. 旋翼模型忽略桨叶挥舞, 诱导速度与机身阻力. Gazebo 与实物响应会有偏差.
6. 无遥控接收机. 设定值由 USART6 输入, 实物飞行需要外部地面站持续发送 `0x03`.
7. 无电池电压与电流监测. 低压保护不在本版本范围.
8. 时钟安全系统 (CSS) 未启用; HSE 运行中失效时只能依靠启动自检与复位, 不能在运行中切换时钟源.
9. I2C 总线锁死时未实现 9 个 SCL 脉冲的软件恢复; 当前处理为断电重启.
