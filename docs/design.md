# 设计文档

本文件回答三个问题: 系统按什么模型运行, 关键公式如何推导, 软硬件接口为何这样划分. 实测数值不写在这里, 统一记录在 [实验文档](experiments.md).

## 1. 目标与系统边界

系统由下位机与上位机两部分组成.

下位机: STM32F407VET6, 168 MHz, Cortex-M4F, FreeRTOS. 负责读取 MPU6050 原始六轴数据, 估计姿态, 运行串级 PID, 通过混控矩阵分配四路推力, 输出 200 Hz PWM, 处理看门狗与通信超时.

上位机: Gazebo Harmonic 物理引擎 [1]. 负责刚体动力学积分, 生成传感器原始数据, 接收 PWM 并换算为旋翼推力与反扭矩.

系统边界:

1. 下位机不读取位置, 不实现位置环.
2. 上位机不实现控制律, 只实现物理与传感器模型.
3. 仿真与实物共用同一份下位机控制代码.
4. 上位机代码不在本仓库内, 本文件只定义其接口与物理契约.

文中引用编号对应 [参考来源](references.md).

## 2. 假设与验证

| 假设 | 依据 | 验证方式 | 若证伪的影响 |
| --- | --- | --- | --- |
| 刚体六自由度模型足以描述近悬停运动 | 课程原型, 低速, 小角速度 | Gazebo 与实测姿态响应对比 | 需加入气动阻尼与桨叶挥舞模型 |
| 旋翼推力与转速平方成正比 | 动量叶素理论在悬停附近成立 | 推力台架测量 $T$ 与 $u$ | 混控线性化失效, 需查表 |
| 反扭矩与推力同源, 比例 $c/k_T$ 为常数 | 同一桨叶, 同一转速 | 台架测量反扭矩 | 偏航通道增益需单独标定 |
| MPU6050 零偏在单次飞行内近似常值 | 短时温漂可忽略 | 静止采样 Allan 方差 | 需在线零偏估计 |
| 通信延迟远小于控制周期 | 921600 bps, 20 B 帧 | 时间戳测量 | 需延迟补偿或降低带宽 |
| 无磁力计, 偏航不可观测 | MPU6050 为六轴 | 静态偏航漂移测试 | 需增加磁力计或视觉航向 |

## 3. 坐标系与状态变量

世界系 $W$ 取 NED: $x$ 向北, $y$ 向东, $z$ 向下. 机体系 $B$ 取 FRD: $x$ 向前, $y$ 向右, $z$ 向下. 该选择使欧拉角与航空惯例一致: 滚转 $\phi$ 右翼下沉为正, 俯仰 $\theta$ 抬头为正, 偏航 $\psi$ 从上方看顺时针为正. Gazebo 默认使用 ENU, 上位机按下式转换:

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

其中 $T = \sum_{i=1}^{4} T_i$ 为总推力, $g_0 = 9.80665\ \text{m/s}^2$, $\mathbf{d}_v$ 为上位机可选加入的扰动.

转动方程:

$$
J\dot\omega = -\omega \times J\omega + \tau + \mathbf{d}_\omega
$$

$$
J = \mathrm{diag}(J_x,J_y,J_z)
$$

控制器忽略陀螺耦合项 $-\omega\times J\omega$, 上位机保留该项. 在 $|p|,|q|,|r| < 3.5\ \text{rad/s}$ 时, 耦合力矩量级不超过 $J_z|\omega|^2 \approx 0.49\ \text{N}\cdot\text{m}$, 与滚转权限同量级, 因此大角速度机动时内环需要更强的反馈抑制, 性能会下降.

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

量纲核对: $(u_i-1000)$ 的单位为 $\mu s$, 故 $k_T$ 的单位为 $\text{N}/\mu s^2$. 若改用归一化转速 $\delta_i = (u_i-1000)/1000 \in [0,1]$, 则 $T_i = k_T' \delta_i^2$, $k_T' = 10\ \text{N}$. 全文只使用微秒形式, 避免两套符号混用.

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

反扭矩系数比 $c/k_T = 0.01\ \text{m}$, 比臂长小一个量级, 偏航权限约为滚转权限的 $1/5$, 保证偏航通道可控但不与滚转争夺饱和余量.

## 6. X 型混控

电机编号与位置定义在机体系 $B$:

| 电机 | 位置 $(x_i,y_i)$ | 转向, 从上方看 | 反扭矩符号 $\sigma_i$ |
| --- | --- | --- | --- |
| M1 | $(a,-a)$ 前右 | 逆时针 | $+1$ |
| M2 | $(-a,-a)$ 后右 | 顺时针 | $-1$ |
| M3 | $(-a,a)$ 后左 | 逆时针 | $+1$ |
| M4 | $(a,a)$ 前左 | 顺时针 | $-1$ |

推力沿 $-z$ 方向: $\mathbf{F}_i = [0,0,-T_i]^T$. 力矩 $\tau_i = \mathbf{r}_i \times \mathbf{F}_i$:

$$
\tau_{x,i} = -y_i T_i,\quad \tau_{y,i} = x_i T_i,\quad \tau_{z,i} = \sigma_i c T_i
$$

对四个电机求和:

$$
\begin{bmatrix}T\\\tau_x\\\tau_y\\\tau_z\end{bmatrix}
=
\begin{bmatrix}
1 & 1 & 1 & 1\\
-a & -a & a & a\\
a & -a & -a & a\\
c & -c & c & -c
\end{bmatrix}
\begin{bmatrix}T_1\\T_2\\T_3\\T_4\end{bmatrix}
$$

记系数矩阵为 $M$. 其行列式 $\det M = -16a^2c \neq 0$, 故可逆. 逆矩阵给出分配律:

$$
\begin{bmatrix}T_1\\T_2\\T_3\\T_4\end{bmatrix}
=
\begin{bmatrix}
\frac14 & -\frac{1}{4a} & \frac{1}{4a} & \frac{1}{4c}\\
\frac14 & -\frac{1}{4a} & -\frac{1}{4a} & -\frac{1}{4c}\\
\frac14 & \frac{1}{4a} & -\frac{1}{4a} & \frac{1}{4c}\\
\frac14 & \frac{1}{4a} & \frac{1}{4a} & -\frac{1}{4c}
\end{bmatrix}
\begin{bmatrix}T_d\\\tau_{x,d}\\\tau_{y,d}\\\tau_{z,d}\end{bmatrix}
$$

代码实现直接按上式展开, 不调用矩阵求逆. 变量命名与公式对应:

```c
float t1 = 0.25f * T_d - tau_x / (4.0f * a) + tau_y / (4.0f * a) + tau_z / (4.0f * c);
```

分配后的饱和处理: 先按上式求 $T_i$, 再钳位到 $[0, k_T(2000-1000)^2] = [0,10]\ \text{N}$:

$$
T_i^{sat} = \mathrm{clamp}(T_i, 0, 10)
$$

钳位后用 $M$ 正算实际总推力与力矩, 反馈给积分抗饱和. 该处理是投影而非最优分配, 大机动时姿态权限会下降. 备选方案见风险表.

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

注意机体系 $z$ 向下, 静止时 $f_z \approx -g_0$, 对应原始值约为 $-8192$ LSB. 该符号约定同时用于实物与仿真.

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

偏航角没有绝对参考, 只由 $r$ 积分. 这是六轴 IMU 的固有局限, 由 [已知限制](#15-已知限制) 说明.

## 8. 串级 PID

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

## 9. 通信协议

### 9.1 帧格式

三类报文统一为 20 字节定长帧, 小端字节序.

| 字节 | 名称 | 说明 |
| --- | --- | --- |
| 0 | HEAD1 | 固定 `0xAA` |
| 1 | HEAD2 | 固定 `0x55` |
| 2 | LEN | 整帧字节数, 固定 20 |
| 3 | ID | 报文类型 |
| 4 | CNT | 发送计数, 模 256 |
| 5-18 | PAYLOAD | 14 字节 |
| 19 | CHECKSUM | 字节 0-18 的逐字节异或 |

校验:

$$
\mathrm{CHECKSUM} = \bigoplus_{i=0}^{18} \mathrm{Byte}_i
$$

接收方对整帧 20 字节求异或, 结果为 0 则通过.

### 9.2 报文类型

| ID | 方向 | 用途 | 频率 |
| --- | --- | --- | --- |
| `0x01` | 上位机 -> 下位机 | 仿真传感器原始数据 | 200 Hz, 仅仿真模式 |
| `0x02` | 下位机 -> 上位机 | PWM 与状态遥测 | 200 Hz |
| `0x03` | 上位机/地面站 -> 下位机 | 姿态与油门设定 | 200 Hz, 仿真与实物均需 |

`0x01` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | ax | int16 | 8192 LSB/g |
| 2 | 2 | ay | int16 | 8192 LSB/g |
| 4 | 2 | az | int16 | 8192 LSB/g |
| 6 | 2 | gx | int16 | 16.4 LSB/(°/s) |
| 8 | 2 | gy | int16 | 16.4 LSB/(°/s) |
| 10 | 2 | gz | int16 | 16.4 LSB/(°/s) |
| 12 | 2 | reserved | uint16 | 置 0 |

`0x02` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 2 | pwm1 | uint16 | 微秒 |
| 2 | 2 | pwm2 | uint16 | 微秒 |
| 4 | 2 | pwm3 | uint16 | 微秒 |
| 6 | 2 | pwm4 | uint16 | 微秒 |
| 8 | 1 | mode | uint8 | 0 实物, 1 仿真 |
| 9 | 1 | flags | uint8 | bit0 传感器超时, bit1 设定超时, bit2 饱和 |
| 10 | 2 | rx_cnt | uint16 | 最近有效帧序号 |
| 12 | 2 | ctrl_time | uint16 | 控制任务耗时, 0.1 ms 单位 |

`0x03` 载荷:

| 偏移 | 长度 | 字段 | 类型 | 缩放 |
| --- | --- | --- | --- | --- |
| 0 | 2 | roll_d | int16 | $\times100$, 度 |
| 2 | 2 | pitch_d | int16 | $\times100$, 度 |
| 4 | 2 | yaw_d | int16 | $\times100$, 度 |
| 6 | 2 | throttle | uint16 | 微秒, 1000-2000 |
| 8 | 6 | reserved | uint8[6] | 置 0 |

### 9.3 接收状态机与丢包判定

USART6 采用 DMA 循环接收加 IDLE 中断 [3]. DMA 半满与全满中断把数据块写入环形缓冲区, 解析任务从缓冲区取字节.

状态机:

1. `HEAD1`: 寻找 `0xAA`.
2. `HEAD2`: 寻找 `0x55`, 失败退回 `HEAD1`.
3. `LEN`: 校验等于 20, 失败退回 `HEAD1`.
4. `FRAME`: 接收 ID, CNT 与 14 字节载荷.
5. `CHECKSUM`: 校验整帧异或为 0.
6. 按 ID 分发. 未知 ID 计入错误计数后丢弃.

丢包判定: 同一 ID 的 `CNT` 应为上一帧 `CNT + 1` (模 256). 不连续时丢包计数加一, 当前帧仍然有效. 该判据只检测缺口, 不重传.

### 9.4 模式切换与失效保护

1. 连续 3 帧有效 `0x01` 后进入仿真模式, 传感器数据取 `0x01` 最新帧.
2. 100 ms 内没有有效 `0x01` 时退回实物模式, 传感器数据取 I2C.
3. 100 ms 内没有有效 `0x03` 时进入失效保护: 期望姿态置水平, 油门置 1000, flags bit1 置位.
4. 实物模式下 MPU6050 读取失败时, 保持上一次有效姿态最多 20 ms, 超过后进入失效保护.

模式切换采用计数滞回, 避免单帧丢失造成抖动.

### 9.5 仿真传感器的生成契约

上位机由 Gazebo 真值计算比力与角速度 [2], 再按 MPU6050 量程量化 \[4\]\[5\]:

$$
a_{raw} = \mathrm{round}\left(\frac{f_b}{g_0}\times8192\right),\quad
\omega_{raw} = \mathrm{round}\left(\omega\frac{180}{\pi}\times16.4\right)
$$

噪声与零偏在量化前叠加. 静止时 $a_{z,raw} \approx -8192$. 下位机不区分数据来源, 只按同一量程换算.

MPU6050 寄存器配置 \[4\]\[5\]:

| 寄存器 | 地址 | 值 | 含义 |
| --- | --- | --- | --- |
| `PWR_MGMT_1` | `0x6B` | `0x01` | 解除休眠, 时钟取陀螺 PLL |
| `SMPLRT_DIV` | `0x19` | `4` | 采样率 $1000/(1+4) = 200\ \text{Hz}$ |
| `CONFIG` | `0x1A` | `0x03` | DLPF 44 Hz (加速度) / 42 Hz (陀螺) |
| `GYRO_CONFIG` | `0x1B` | `0x18` | $\pm2000^\circ/\text{s}$, 16.4 LSB/(°/s) |
| `ACCEL_CONFIG` | `0x1C` | `0x08` | $\pm4g$, 8192 LSB/g |
| `WHO_AM_I` | `0x75` | 读回 `0x68` | 器件识别 |

## 10. 软件架构与实时预算

### 10.1 任务划分

| 任务 | 优先级 | 周期 | 职责 |
| --- | --- | --- | --- |
| `Task_Control` | 6 | 5 ms | 读传感器, 姿态估计, 串级 PID, 混控, 写 PWM, 发遥测, 喂狗 |
| `Task_Comm` | 5 | 1 ms | 排空 DMA 环形缓冲, 运行协议状态机, 更新传感器与设定快照 |
| `Task_Status` | 3 | 100 ms | LED, 通信状态, 丢包计数 |
| `Task_Log` | 2 | 1 s | USART1 文本日志 |

优先级数值对应 CMSIS-RTOS v1 的 `osPriority` 语义, 数值越大优先级越高. `configMAX_PRIORITIES = 7`, 故应用任务最高取 6 \[6\]\[7\].

### 10.2 数据流

```text
Gazebo 物理步进 1 ms
    -> 0x01 传感器帧 200 Hz -> USART6 DMA -> Task_Comm -> 传感器快照
    -> 0x03 设定帧   200 Hz -> USART6 DMA -> Task_Comm -> 设定快照
Task_Control 200 Hz
    -> 读取快照或 I2C -> 姿态估计 -> PID -> 混控 -> TIM4 CCR
    -> 0x02 遥测 200 Hz -> USART6 DMA -> Gazebo 执行器
```

传感器与设定快照采用双缓冲加序号: 写方在临界区内更新序号与数据, 读方读取序号前后各一次, 两次一致才采用. 临界区长度小于 5 微秒.

### 10.3 时间预算

| 环节 | 预测耗时 | 依据 |
| --- | --- | --- |
| I2C 读取 14 字节 @400 kHz | 0.45 ms | 约 180 bit / 400 kHz |
| 姿态估计 | 0.05 ms | 浮点运算约 8000 周期 @168 MHz |
| PID 与混控 | 0.05 ms | 浮点运算约 8000 周期 @168 MHz |
| UART 解析每帧 | 0.02 ms | 20 字节状态机 |
| 控制任务合计 | < 1 ms | 占 5 ms 周期 20% |

表中为预测值, 实测方法见 [实验文档](experiments.md).

### 10.4 内存预算

| 项目 | 预算 |
| --- | --- |
| FreeRTOS 堆 `configTOTAL_HEAP_SIZE` | 15360 B [8] |
| `Task_Control` 栈 | 1024 B |
| `Task_Comm` 栈 | 768 B |
| `Task_Status` 栈 | 512 B |
| `Task_Log` 栈 | 768 B |
| TCB, 队列, 环形缓冲 | < 2048 B |
| 合计 | < 8 KB |

剩余堆用于后续日志缓冲与协议统计. 当前基线链接结果记录在 [实验文档](experiments.md).

## 11. 故障处理

### 11.1 独立看门狗

IWDG 由 LSI 驱动, 预分频 32, 重装值 999:

$$
t_{out} = \frac{(999+1)\times 32}{32000\ \text{Hz}} = 1.0\ \text{s}
$$

`Task_Control` 在每个周期末尾喂狗. SW2 (PE11) 下降沿触发 EXTI, 中断服务函数只置 `wdg_pause` 标志. 控制任务检测到该标志后停止喂狗, 用于验证复位链路.

IWDG 在 `MX_IWDG_Init()` 中即启动, 位于调度器启动之前. 启动到首个控制周期必须小于 1 s, 由启动时间预算保证.

### 11.2 重启计数

使用 RTC 备份寄存器 `RTC->BKP0R`. 启动时:

1. 使能 PWR 时钟与备份域写访问.
2. 读取 `BKP0R`, 加一后写回.
3. 关闭备份域写访问.
4. 通过 USART1 打印计数值.

备份域由 VBAT 维持. 无 VBAT 时, 计数在断电后丢失, 但可在复位与看门狗复位之间保持.

### 11.3 状态显示

LED1 正常以 1 Hz 翻转. 以下任一条件成立时切换为 2 Hz:

1. 设定帧超时.
2. 仿真模式下传感器帧超时.
3. 实物模式下 I2C 连续读取失败超过 20 ms.

## 12. CubeMX 配置原则

本节只给因果依据与关键数值, 操作步骤见 [复现文档](reproduction.md).

1. 时钟: HSE 8 MHz, PLLM=4, PLLN=168, PLLP=2, PLLQ=4 [9]. 验算: $8/4=2\ \text{MHz}$, $2\times168=336\ \text{MHz}$, $336/2=168\ \text{MHz}$. VCO 输入 2 MHz 处于推荐区间.
2. 总线: AHB /1, APB1 /4 (42 MHz, 定时器 84 MHz), APB2 /2 (84 MHz, 定时器 168 MHz).
3. TIM4: PSC=167, ARR=2499, 计数时钟 $84\ \text{MHz}/168=500\ \text{kHz}$, PWM 频率 $500\ \text{kHz}/2500=200\ \text{Hz}$.
4. HAL 时基: 必须从 SysTick 改为 TIM6. FreeRTOS 独占 SysTick, 若 HAL 继续使用 SysTick, 调度器启动后 `HAL_Delay()` 与 HAL 超时不再递增.
5. TIM6 中断优先级: 取 15, 即最低可屏蔽优先级. 理由: HAL 时基只需单调递增, 允许被临界区短暂屏蔽; 若取 0, 该中断不可被 FreeRTOS 临界区屏蔽, 会抢占控制相关中断并增加抖动. HAL 超时误差上限为一次临界区长度, 远小于毫秒级超时.
6. USART6: 921600 bps, 使能 DMA 循环接收与 IDLE 中断. 921600 bps 下逐字节中断约 $9.2\times10^4$ 次/s, 占用 CPU 并易触发溢出, 故不采用逐字节中断.
7. USART6 DMA 映射: 接收 DMA2 Stream1 Channel5, 发送 DMA2 Stream6 Channel5. 该映射来自 RM0090 DMA 请求映射表 [3].
8. NVIC: 优先级分组 4 bit 抢占. USART6 与 DMA 中断优先级 5, 等于 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`, 允许调用 FreeRTOS `FromISR` API [6]. EXTI 优先级 6, 不调用 FreeRTOS API.
9. I2C1: 400 kHz 快速模式, PB6/PB7. 总线上必须有外部上拉, 典型 4.7 kΩ.
10. RTC: LSE 32.768 kHz, 异步预分频 127, 同步预分频 255, 得到 1 Hz 日历.
11. IWDG: 预分频 32, 重装 999, 超时 1.0 s. IWDG 不进入 NVIC.
12. FreeRTOS: CMSIS_V1, `TICK_RATE_HZ=1000`, `heap_4`, `configMAX_PRIORITIES=7`, 堆 15360 B.

## 13. 构建与依赖边界

当前 PlatformIO 构建路径与 CubeMX 导出文件存在明确边界, 修改前必须确认:

1. `platformio.ini` 使用 `framework = stm32cube` 与 `src_dir = Core/Src`. HAL 与启动文件来自 PlatformIO 的 `framework-stm32cubef4` 包 [10], 当前版本 1.28.3 [11].
2. 仓库根目录的 `Drivers/`, `startup_stm32f407xx.s`, `STM32F407xx_FLASH.ld` 不参与 PlatformIO 构建, 只服务于 CubeMX 导出的 `Makefile`.
3. `Makefile` 当前不是构建入口. 若改用 `make`, 需另行验证链接脚本与硬浮点参数.
4. 修改 `Drivers/` 不会改变 PlatformIO 产物. 需要修改 HAL 时, 先确认框架包版本, 再决定是否切换构建路径.
5. `add_fpu_link_flags.py` 为 PlatformIO 注入硬浮点链接参数, 缺失时构建在 SConscript 阶段失败.

## 14. 风险与备选

| 风险 | 触发条件 | 备选方案 |
| --- | --- | --- |
| 仿真与实物模式抖动 | 100 ms 内 `0x01` 丢失超过 2 帧 | 提高进入阈值到 5 帧, 退出超时延长到 500 ms |
| USART6 溢出 | ORE 标志置位或丢包率 > 1% | 增大 DMA 环形缓冲, 降低帧率到 100 Hz, 启用硬件流控 |
| I2C 总线锁死 | SDA 持续低电平 > 1 ms | 关闭 I2C, 手动输出 9 个 SCL 脉冲, 重新初始化 |
| 控制任务超时 | 执行时间 > 4 ms 或抖动 > 0.5 ms | 降低估计频率, 将 I2C 改为 DMA, 优化浮点运算 |
| 姿态估计受线加速度污染 | 机动时加速度 > 0.3 g | 降低互补滤波增益, 改用 Mahony 或扩展卡尔曼滤波 |
| 偏航漂移 | 静态漂移 > 5°/min | 增加磁力计或视觉航向, 或声明仅姿态稳定不保航向 |
| 混控饱和 | 力矩需求超过 `tau_max` 的时间占比 > 10% | 改为按比例缩放力矩, 或提高推重比 |
| Gazebo 执行器延迟 | 端到端延迟 > 10 ms | 提高物理步进频率, 时间戳对齐, 上位机独立线程 |
| 硬浮点未生效 | `readelf` 显示软浮点调用 | 检查 `add_fpu_link_flags.py` 与 `-mfloat-abi=hard` |

## 15. 已知限制

1. 无磁力计, 偏航角由陀螺积分, 必然漂移. 本系统只保证姿态稳定, 不保证绝对航向.
2. 互补滤波在持续线加速度下会把加速度方向误判为重力方向. 机动幅度受限.
3. 欧拉角在 $\theta = \pm90^\circ$ 奇异, 控制范围限制在 $\pm80^\circ$.
4. 混控饱和采用逐电机钳位, 不是最优分配. 大姿态指令下实际力矩小于期望.
5. 旋翼模型忽略桨叶挥舞, 诱导速度与机身阻力. Gazebo 与实物响应会有偏差.
6. 无遥控接收机. 设定值由 USART6 输入, 实物飞行需要外部地面站持续发送 `0x03`.
7. 无电池电压与电流监测. 低压保护不在本版本范围.
