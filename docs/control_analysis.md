# 控制系统分析

本文件说明 `tools/control_analysis.py`: 把固件中的串级控制律与刚体动力学写成连续时间传递函数, 在复平面上计算极点, 零点, 根轨迹, 阶跃响应与频率裕度, 并按公式给出性能指标.

该工具只做分析, 不参与控制. 控制律与增益以固件源码为唯一实现, 工具中的缺省参数与 `Core/Src/app/app_tasks.c` 一致, 仅用于离线评估与调参预演.

## 1. 模型与假设

### 1.1 符号约定

| 符号 | 名称 | 单位 |
| --- | --- | --- |
| $s$ | 拉普拉斯变量 | $\mathrm{s^{-1}}$ |
| $L(s)$ | 开环传递函数 | 无量纲 |
| $N(s), D(s)$ | 开环分子与分母多项式 | 无量纲 |
| $C_\omega(s)$ | 角速度环控制器 | $\mathrm{N\,m\,s/rad}$ |
| $P_\omega(s)$ | 单轴转动对象 | $\mathrm{rad/(N\,m\,s)}$ |
| $G_\omega(s)$ | 角速度闭环 | 无量纲 |
| $G_\Theta(s)$ | 姿态角闭环 | 无量纲 |
| $T(s)$ | 闭环传递函数 | 无量纲 |
| $K$ | 根轨迹环路增益 | 无量纲 |
| $J, J_z$ | 滚转/俯仰与偏航惯量 | $\mathrm{kg\,m^2}$ |
| $\Theta$ | 姿态角向量 $[\phi,\theta,\psi]^T$ | $\mathrm{rad}$ |
| $\omega$ | 机体角速度 $[p,q,r]^T$ | $\mathrm{rad/s}$ |
| $K_{p,\omega},K_{i,\omega},K_{d,\omega}$ | 角速度环 PID 增益 | 见第 2 节 |
| $K_{p,\Theta}$ | 角度环比例增益 | $\mathrm{s^{-1}}$ |
| $h, v_{up}, a_{up}$ | 向上为正的实测高度, 垂直速度, 垂直加速度 | $\mathrm{m}$, $\mathrm{m/s}$, $\mathrm{m/s^2}$ |
| $z_{ref}$ | 高度给定 | $\mathrm{m}$ |
| $K_z, K_{vz}, K_{iz}$ | 高度环增益 | 见第 2 节 |
| $K_u, u_h$ | 油门线性化斜率与悬停油门 | $\mathrm{\mu s/(m/s^2)}$, $\mathrm{\mu s}$ |
| $v, a$ | 水平速度与加速度 | $\mathrm{m/s}$, $\mathrm{m/s^2}$ |
| $K_v, K_{iv}$ | 水平速度环增益 | 见第 2 节 |
| $\omega_c$ | 截止频率 | $\mathrm{rad/s}$ |
| $\omega_g$ | 相位穿越频率 | $\mathrm{rad/s}$ |
| $\gamma$ | 相角裕度 | $\mathrm{deg}$ |
| $GM$ | 幅值裕度 (线性) | 无量纲 |
| $R'$ | 幅值稳定裕度 | 无量纲 |
| $R$ | 增益裕度 (dB, 胡寿松定义) | $\mathrm{dB}$ |

### 1.2 整体控制框图

外环由速度环或高度环给出姿态与油门指令, 姿态角环给出角速度指令, 角速度环给出力矩, 混控把总推力与三轴力矩分配到四个电机. IMU 与位姿同时反馈到三个环. 本分析模型覆盖 MANUAL/HOVER/TAKEOFF/LAND 的速度, 高度与姿态串级回路; 仅用于调试验证的四个固定方向状态不纳入连续时间模型.

```mermaid
flowchart LR
    CMD["指令 0x03<br/>速度字段, mode"] --> OUTER["外环<br/>速度环 / 高度环"]
    OUTER --> ATT["姿态角环<br/>K_theta"]
    ATT --> RATE["角速度环<br/>PI"]
    RATE --> MIX["X 型混控"]
    MIX --> PWM["四路 PWM"]
    PWM --> PLANT["刚体动力学"]
    PLANT --> SENS["IMU / 位姿"]
    SENS --> RATE
    SENS --> ATT
    SENS --> OUTER
```

### 1.3 角速度环

转动方程忽略陀螺耦合项 $-\omega\times J\omega$, 单轴为:

$$
J\dot\omega = \tau
$$

零初值下拉普拉斯变换:

$$
J s\Omega(s) = \tau(s)\quad\Longrightarrow\quad P_\omega(s)=\frac{\Omega(s)}{\tau(s)}=\frac{1}{Js}
$$

控制器取 PID 形式:

$$
C_\omega(s)=K_{p,\omega}+\frac{K_{i,\omega}}{s}+K_{d,\omega}s
$$

固件的微分项作用在测量值上, 用于避免设定值阶跃冲击; 稳定性分析中按理想 $K_{d,\omega}s$ 处理.

开环传递函数:

$$
L_\omega(s)=C_\omega(s)P_\omega(s)
=\frac{K_{d,\omega}s^2+K_{p,\omega}s+K_{i,\omega}}{Js^2}
$$

闭环:

$$
G_\omega(s)=\frac{L_\omega(s)}{1+L_\omega(s)}
$$

```mermaid
flowchart LR
    WREF["角速度指令 omega_d"] --> SUM(("+"))
    SUM --> C["K_p + K_i/s + K_d s"]
    C --> TORQUE["力矩 tau"]
    TORQUE --> PLANT["1 / (J s)"]
    PLANT --> W["角速度 omega"]
    W --> SUM
```

### 1.4 姿态角环

角度是角速度的积分:

$$
\dot\Theta=\omega\quad\Longrightarrow\quad \frac{\Theta(s)}{\Omega(s)}=\frac{1}{s}
$$

角度环为比例控制, 输出角速度指令:

$$
\omega_d=K_{p,\Theta}(\Theta_d-\Theta)
$$

以角速度闭环 $G_\omega(s)$ 为内环, 角度环开环为:

$$
L_\Theta(s)=\frac{K_{p,\Theta}}{s}G_\omega(s)
$$

闭环:

$$
T_\Theta(s)=\frac{L_\Theta(s)}{1+L_\Theta(s)}
$$

```mermaid
flowchart LR
    THREF["姿态角指令 Theta_d"] --> SUM(("+"))
    SUM --> C["K_theta"]
    C --> WREF["角速度闭环 G_w(s)"]
    WREF --> INT["1 / s"]
    INT --> TH["姿态角 Theta"]
    TH --> SUM
```

### 1.5 高度环

单旋翼推力与油门的关系:

$$
T_i=k_T(u_i-1000)^2
$$

悬停时总推力等于重力:

$$
4k_T(u_h-1000)^2=mg
$$

在悬停点对总推力线性化, $u=u_h+\Delta u$:

$$
\Delta T=\left.\frac{\mathrm{d}T}{\mathrm{d}u}\right|_{u_h}\Delta u
=8k_T(u_h-1000)\Delta u
$$

由悬停条件可得:

$$
\frac{8k_T(u_h-1000)}{m}=\frac{2g}{u_h-1000}
$$

因此垂直加速度与油门增量近似成正比:

$$
a_{up}=\frac{\Delta T}{m}=\frac{2g}{u_h-1000}\Delta u
\quad\Longrightarrow\quad
\Delta u=K_u a_{up},\qquad K_u=\frac{u_h-1000}{2g}
$$

高度环以高度误差, 垂直速度测量与积分给出向上为正的垂直加速度指令:

$$
a_{up}=K_z(z_{ref}-h)-K_{vz}v_{up}+I_z,\qquad
I_z=\frac{K_{iz}}{s}(z_{ref}-h)
$$

垂直方向近似为双积分:

$$
\frac{H(s)}{A_{up}(s)}=\frac{1}{s^2}
$$

开环:

$$
L_z(s)=\left(K_z+K_{vz}s+\frac{K_{iz}}{s}\right)\frac{1}{s^2}
$$

```mermaid
flowchart LR
    ZREF["高度给定 z_ref"] --> SUM(("+"))
    SUM --> C["K_z - K_vz s + K_iz / s"]
    C --> ACC["垂直加速度指令 a_up"]
    ACC --> PLANT["1 / s^2"]
    PLANT --> H["高度 h"]
    H --> SUM
```

### 1.6 水平速度环

小角度下, 总推力近似沿机体 $-z$ 方向, 水平加速度由倾角产生. 取北向为例, 机体前倾对应负俯仰角:

$$
a_n=-g\theta\quad\Longrightarrow\quad \theta_d=-\frac{a_{n,d}}{g}
$$

速度环为 PI:

$$
a_{n,d}=K_v(v_{n,d}-v_n)+I_v,\qquad
I_v=\frac{K_{iv}}{s}(v_{n,d}-v_n)
$$

北向加速度经过姿态闭环 $G_\Theta(s)$ 与积分得到速度:

$$
V_n(s)=\frac{1}{s}A_n(s)
=\frac{1}{s}G_\Theta(s)A_{n,d}(s)
$$

代入 $\theta_d=-a_{n,d}/g$ 与 $a_n=-g\theta$, 增益 $g$ 相消, 故:

$$
L_v(s)=\left(K_v+\frac{K_{iv}}{s}\right)\frac{G_\Theta(s)}{s}
$$

```mermaid
flowchart LR
    VREF["速度指令 v_d"] --> SUM(("+"))
    SUM --> C["K_v + K_iv / s"]
    C --> ACC["加速度指令 a_d"]
    ACC --> TILT["姿态指令 theta_d = -a_n / g"]
    TILT --> ATT["姿态闭环 G_theta(s)"]
    ATT --> INT["1 / s"]
    INT --> V["速度 v"]
    V --> SUM
```

### 1.7 假设与适用范围

| 假设 | 依据 | 失效影响 |
| --- | --- | --- |
| 小角度, 小角速度 | 悬停与低速平移 | 大机动时耦合项与三角函数非线性不可忽略 |
| 推力在悬停点线性化 | $\Delta u \ll u_h$ | 大油门变化时增益随油门漂移 |
| 忽略电机与桨叶动态 | 电调响应远快于姿态环 | 实际相位滞后大于模型, 带宽需下调 |
| 忽略 5 ms 采样与计算延迟 | 闭环带宽约 20 rad/s, 为采样频率的 1/63 | 高带宽设计会低估相位损失 |
| 微分项按理想 $K_d s$ | 固件微分作用于测量值 | 高频噪声放大未建模 |

因此工具给出的裕度与超调是连续时间近似值, 用于比较参数趋势与筛选初值, 最终以台架与 HIL 阶跃实验为准.

## 2. 控制器参数

控制器增益来自固件初始化, 推导见 [设计文档](design.md) 第 8 节. 本表给出调参入口, 缺省值与作用; 工具中 `--set` 的参数名与第二列一致, `--show-params` 可打印当前值.

| 参数 | `--set` 名称 | 缺省 | 固件位置 | 作用 |
| --- | --- | --- | --- | --- |
| $K_{p,\omega}$ 滚转/俯仰 | `kp` | 0.4 | `Pid_Init(&pid_roll/pitch)` | 角速度比例, 决定内环带宽 |
| $K_{i,\omega}$ 滚转/俯仰 | `ki` | 2.0 | 同上 | 角速度积分, 消除稳态力矩偏差 |
| $K_{d,\omega}$ 滚转/俯仰 | `kd` | 0 | 同上 | 角速度微分, 抑制超调, 受陀螺噪声限制 |
| $K_{p,\omega}$ 偏航 | `kp` | 0.8 | `Pid_Init(&pid_yaw)` | 偏航角速度比例 |
| $K_{i,\omega}$ 偏航 | `ki` | 4.0 | 同上 | 偏航角速度积分 |
| $K_{p,\Theta}$ | `k_theta` | 4.0 | `angle_rate_setpoint` | 角度误差到角速度指令 |
| $\omega_{max}$ | 常量 | 3.5 | `angle_rate_setpoint` | 角速度指令限幅 |
| $K_z$ | `kz` | 2.0 | `App_TaskControl` 高度分支 | 高度误差到垂直加速度 |
| $K_{vz}$ | `kvz` | 3.0 | 同上 | 垂直速度阻尼 |
| $K_{iz}$ | `kiz` | 1.0 | 同上 | 垂直积分, 消除配平偏差 |
| $K_v$ | `kv` | 0.8 | `App_TaskControl` 速度分支 | 水平速度比例 |
| $K_{iv}$ | `kiv` | 0.5 | 同上 | 水平速度积分, 消除阻力偏差 |
| $K_u$ | 常量 | 31 | `throttle_us = 1606.4 + 31 * a_up` | 垂直加速度到油门 |
| $u_h$ | 常量 | 1606.4 | 同上 | 悬停油门 |
| 倾角限幅 | 常量 | $10^\circ$ | `control_clamp(..., 0.1745)` | 速度环输出的姿态限幅 |

积分限幅与输出限幅: 角速度环 $I_{max}=0.2$, 输出 $\tau_{max}=1.5$ (偏航 0.03 与 0.2); 高度环 $I_{max}=2.0$; 速度环 $I_{max}=0.8$.

修改固件初始化值后应同步工具缺省值, 否则分析结果与固件不一致.

## 3. 复平面判据

### 3.1 闭环极点判据

闭环传递函数:

$$
T(s)=\frac{L(s)}{1+L(s)}
$$

闭环极点由特征方程给出:

$$
1+L(s)=0\quad\Longleftrightarrow\quad D(s)+N(s)=0
$$

其中 $L(s)=N(s)/D(s)$. 全部闭环极点实部小于零时系统稳定. 工具输出开环极点, 开环零点与闭环极点, 该判据是最终判据.

### 3.2 Routh 与 Nyquist 判据

Routh 判据对特征多项式 $D(s)+N(s)$ 列 Routh 表, 第一列符号变化次数等于右半平面闭环极点数, 无符号变化即稳定. 本工具不列表, 直接求根, 与 Routh 判据等价.

Nyquist 判据用开环频率特性绕临界点 $-1$ 的圈数判断闭环稳定性:

$$
Z=N+P
$$

其中 $P$ 为开环右半平面极点数, $N$ 为 $L(j\omega)$ 包围 $-1$ 的圈数, $Z$ 为闭环右半平面极点数. 本工具未绘制 Nyquist 图; 对最小相位系统, Bode 图给出与 Nyquist 等价的裕度信息.

### 3.3 Bode 频域判据

设开环为最小相位系统. 若开环稳定, 则闭环稳定的充要条件是相角裕度与幅值裕度同时为正, 即:

$$
\gamma>0,\qquad GM>1
$$

等价于在 Bode 图上, $\omega_c$ 处相角高于 $-180^\circ$, 且 $\omega_g$ 处幅值低于 $0\ \mathrm{dB}$.

本工具分析的回路含积分环节, 开环不是渐近稳定, 严格判稳应使用 Nyquist 判据或对积分环节取极限处理; 工具以闭环极点作为最终判据, 频域裕度用于衡量相对稳定程度.

记 $L=GH$; 单位反馈时 $H=1$. 定义按胡寿松《自动控制原理》:

1. 截止频率 $\omega_c$: $|L(j\omega_c)|=1$.
2. 相位穿越频率 $\omega_g$: $\angle L(j\omega_g)=-180^\circ$.
3. 相角裕度 $\gamma=180^\circ+\angle L(j\omega_c)$.
4. 幅值裕度 $GM=1/|L(j\omega_g)|$.
5. 幅值稳定裕度 $R'=1-|L(j\omega_g)|=1-1/GM$.
6. 增益裕度 $R=20\lg GM\ \mathrm{dB}$.

稳定时 $GM>1$, $R'>0$, $R>0$. 不存在相位穿越时 $\omega_g\to\infty$, $GM\to\infty$, $R'\to1$, $R\to+\infty$. 含两个以上积分环节时相角不单调, 首个 $-180^\circ$ 穿越给出的裕度只作参考, 判稳仍以闭环极点为准.

### 3.4 根轨迹

根轨迹按标准定义取环路增益 $K$ 从 $0$ 增至 $\infty$:

$$
1+KL(s)=0\quad\Longleftrightarrow\quad D(s)+KN(s)=0
$$

$K=0$ 时根为开环极点, $K\to\infty$ 时根终止于开环零点; 零点不足的支路趋向无穷远. 工具在 $K\in[0,K_{max}]$ 上按对数分布求根, 保证小增益段与渐近段都有足够采样. 当前参数对应 $K=1$, 其闭环极点用橙色叉标出. `--rl-max` 设定 $K_{max}$, 缺省 100.

这里扫描的是整体环路增益, 不是单个控制器系数. 单个系数变化会移动开环零点, 不满足标准根轨迹的终点条件, 因此不作为根轨迹扫描量; 控制器参数修改使用 `--set`.

### 3.5 静态误差

系统型别取开环传递函数在原点处的极点重数. 误差系数:

$$
K_p=\lim_{s\to0}L(s),\qquad
K_v=\lim_{s\to0}sL(s),\qquad
K_a=\lim_{s\to0}s^2L(s)
$$

单位阶跃, 单位斜坡与单位抛物线输入下的稳态误差按下表计算:

| 型别 | 单位阶跃 $1/s$ | 单位斜坡 $1/s^2$ | 单位抛物线 $1/s^3$ |
| --- | --- | --- | --- |
| 0 | $1/(1+K_p)$ | $\infty$ | $\infty$ |
| 1 | 0 | $1/K_v$ | $\infty$ |
| 2 | 0 | 0 | $1/K_a$ |
| $\ge 3$ | 0 | 0 | 0 |

工具按上表输出三种输入下的稳态误差.

## 4. 性能指标

| 指标 | 定义 | 工具输出 |
| --- | --- | --- |
| 上升时间 $t_r$ | 响应从 10 % 到 90 % 稳态值的时间 | 首次穿越 |
| 峰值时间 $t_p$ | 首次达到最大值的时间 | 存在超调时输出 |
| 超调 $\sigma\%$ | $(y_{max}-y_\infty)/y_\infty$ | 百分比, 与 $M_p$ 同义 |
| 调节时间 $t_s$ | 最后一次离开 $\pm2\%$ 带的时间 | 秒 |
| 稳态误差 $e_{ss}$ | $1-y_\infty$ | 单位阶跃 |
| 阻尼比 $\zeta$ | $-\sigma/\omega_n$ | 主导极点 |
| 自然频率 $\omega_n$ | $\sqrt{\sigma^2+\omega_d^2}$ | 主导极点 |
| 阻尼振荡频率 $\omega_d$ | $\omega_n\sqrt{1-\zeta^2}$ | $0<\zeta<1$ |

主导极点取实部最大且小于零的闭环极点 $s=\sigma\pm j\omega_d$. 二阶近似下:

$$
\sigma\%=\exp\left(-\frac{\pi\zeta}{\sqrt{1-\zeta^2}}\right)\times100\%,\qquad
t_s\approx\frac{4}{\zeta\omega_n}
$$

当闭环存在零点或主导极点位于实轴时, 二阶公式只作初值, 超调与调节时间以数值阶跃响应为准, 工具会给出该提示.

阶跃响应由闭环传递函数的可控标准型状态空间实现, 用四阶 Runge-Kutta 积分, 步长由 `--dt` 给定, 缺省 $5\times10^{-4}\ \mathrm{s}$. 稳态值取闭环传递函数的直流增益 $T(0)$.

## 5. 用法

工具只依赖 `numpy` 与 `matplotlib`, 安装了 `seaborn` 时自动使用其主题接口, 否则使用 matplotlib 内置的同名 seaborn 样式; 不依赖交叉编译工具链或板卡, 可直接运行:

```bash
python3 tools/control_analysis.py --loop attitude
```

缺省保存图像到 `experiments/run/control_<回路>.png` (该目录由 `.gitignore` 忽略), 终端打印极点, 零点, 稳定性, 主导极点, 阶跃指标, 频率裕度, 型别与公式.

### 5.1 回路选择

| `--loop` | 回路 | 根轨迹扫描 |
| --- | --- | --- |
| `rate` | 滚转/俯仰角速度环 | 环路增益 $K$ |
| `attitude` | 姿态角环 (含角速度内环) | 环路增益 $K$ |
| `yaw` | 偏航角速度/角度环 | 环路增益 $K$ |
| `altitude` | 高度环 | 环路增益 $K$ |
| `velocity` | 水平速度环 (含姿态内环) | 环路增益 $K$ |

### 5.2 修改参数

`--set KEY=VALUE` 覆盖任意参数, 可重复. 参数名与固件符号对应:

| 参数 | 符号 | 所在环 |
| --- | --- | --- |
| `kp`, `ki`, `kd` | $K_{p,\omega}, K_{i,\omega}, K_{d,\omega}$ | 角速度环 |
| `j` | $J$ 或 $J_z$ | 角速度环 |
| `k_theta` | $K_{p,\Theta}$ | 姿态角环 |
| `kz`, `kvz`, `kiz` | $K_z, K_{vz}, K_{iz}$ | 高度环 |
| `kv`, `kiv` | $K_v, K_{iv}$ | 水平速度环 |

示例:

```bash
python3 tools/control_analysis.py --loop altitude --set kz=3.0 --set kvz=4.0
python3 tools/control_analysis.py --loop attitude --set k_theta=5 --rl-max 20
python3 tools/control_analysis.py --loop velocity --set kiv=1.0 --save /tmp/vel.png
```

### 5.3 交互调参

```bash
python3 tools/control_analysis.py --loop attitude --gui
```

窗口下方滑块对应回路可调增益, 拖动时同步更新零极点图, 根轨迹, 阶跃响应与 Bode 图. 滑块范围见工具中的 `limits`, 只覆盖控制器增益与惯量, 不改变模型结构. `--show` 在非交互模式下显示静态图.

### 5.4 图像内容

| 面板 | 内容 |
| --- | --- |
| 零极点图 | 蓝色叉为开环极点, 蓝色空心圈为开环零点, 橙色叉为闭环极点; 灰色虚线为等阻尼比线 |
| 根轨迹 | 灰色点列为 $K: 0\to\infty$ 的根轨迹, 蓝色叉为 $K=0$ 的开环极点, 橙色叉为 $K=1$ 的闭环极点 |
| 阶跃响应 | 闭环单位阶跃, 稳态值与 $\pm2\%$ 带, 标注 $t_r, t_p, \sigma\%, t_s, e_{ss}, \zeta, \omega_n, \omega_d$ |
| Bode 图 | 开环幅频与相频, 标出 $\omega_c$, $\omega_g$, $\gamma$, $GM$, $R'$ 与 $R$ |

图例约定在零极点图与根轨迹中保持一致: 极点用叉, 零点用空心圈, 开环用蓝色, 闭环用橙色. 中文字体按 Noto Sans CJK, 思源黑体, 文泉驿, 黑体, 微软雅黑, 苹方等常见系统字体顺序回退, 不依赖用户自定义字体目录.

## 6. 限制

1. 模型是连续时间线性化模型, 不含采样, 计算延迟, 电机一阶滞后与执行器饱和. 若需要评估这些因素, 应在仿真中加入相应环节后重新辨识, 而不是直接修改分析结论.
2. 高度与速度通道共用姿态内环, 工具已把姿态闭环代入外环; 修改姿态增益会同时改变速度环结果, 这是串级结构的真实耦合.
3. 根轨迹只扫描整体环路增益 $K$, 控制器参数保持当前值. 单个控制器系数的变化会移动开环零点, 不属于标准根轨迹; 需要比较参数时应使用 `--set` 逐个计算闭环指标.
4. 幅值裕度对多积分环节系统不具唯一含义, 见 3.3 节.
5. 工具不替代台架与 HIL 实验. 实测值与偏差记录在 [实验记录](experiments.md).

## 7. 缺省参数分析

以下为 2026-12-13 用本工具对固件缺省参数的连续时间模型计算结果. 预测值与 HIL 实测的对照见 [实验记录](experiments.md), 本节不重复实测.

| 回路 | 相角裕度 / deg | $\omega_c$ / (rad/s) | $\zeta$ | $\sigma\%$ | $t_s$ / s | $t_r$ / s |
| --- | --- | --- | --- | --- | --- | --- |
| 角速度环 | 76.3 | 20.6 | 实极点 | 13.5 | 0.54 | 0.07 |
| 姿态角环 | 83.6 | 4.5 | 实极点 | 0 | 1.06 | 0.46 |
| 偏航环 | 83.6 | 4.5 | 实极点 | 0 | 1.06 | 0.46 |
| 高度环 | 76.8 | 3.0 | 0.515 | 18.4 | 8.04 | 0.49 |
| 水平速度环 | 43.2 | 0.94 | 0.509 | 36.1 | 9.73 | 1.11 |

判读:

1. 角速度环 $\omega_c=20.6\ \mathrm{rad/s}$, 为 200 Hz 采样频率的 1/61, 与设计带宽一致; 相角裕度 76°. 阶跃超调 13.5 % 来自 PI 零点而非极点阻尼, 主导极点为实轴重根. 把 $K_{p,\omega}$ 提高到 0.8 时 $\omega_c$ 升到 40 rad/s, 连续模型仍稳定, 但电机与桨叶滞后未建模, 不建议在台架阶跃验证前提高.
2. 姿态角环 $t_r=0.46\ \mathrm{s}$, 不满足 M4 的上升时间判据 0.2 s. 模型建议 $K_{p,\Theta}=8$ 时 $t_r=0.159\ \mathrm{s}$, $\sigma\%=1.5\ \%$, 相角裕度 66.6°. 但 M4 实测滚转阶跃超调 46.1 %, 远大于模型预测, 说明采样, 计算延迟或执行器动态不可忽略; 提高 $K_{p,\Theta}$ 前必须用 HIL 阶跃重测. 若实测超调随增益增大, 优先在角速度环加入 $K_{d,\omega}$ 而不是继续提高角度增益.
3. 高度环 $t_s=8.0\ \mathrm{s}$, 是五个回路中最慢的一环, 来自 $K_z=2.0$ 与 $K_{iz}$ 造成的低阻尼. 候选 $K_z=3, K_{vz}=4, K_{iz}=1$ 给出 $t_s=3.47\ \mathrm{s}$, $\sigma\%=13.9\ \%$, 相角裕度 79.2°; $K_z=4, K_{vz}=4, K_{iz}=0.5$ 给出 $t_s=2.86\ \mathrm{s}$, $\sigma\%=14.7\ \%$. 高度真值来自 `0x05`, 噪声小, 但起飞段推力饱和未建模, 改参后需重测起飞与触地判定.
4. 水平速度环相角裕度仅 43.2°, 为五个回路中最低; 积分零点靠近原点造成相位滞后, 模型预测超调 36.1 %. 提高 $K_v$ 把零点左移: $K_v=1.2, K_{iv}=0.5$ 时相角裕度 54.4°, $\sigma\%=24.0\ \%$, $t_s=6.47\ \mathrm{s}$. HIL 实测 0.3 m/s 跟踪无振荡, 与模型预测不一致, 原因是模型未含倾角限幅 $\pm10^\circ$ 与角速度限幅 3.5 rad/s, 饱和会截断超调. 因此速度环改参应以 HIL 速度阶跃为准, 不能只依据本表.
5. 五个回路的开环型别均不低于 1, 单位阶跃稳态误差为零; 高度环为 3 型, 速度环为 2 型, 积分项只需抑制配平偏差, 不承担阶跃误差消除.

以上是模型预测, 不构成固件参数变更. 任何增益改动都应在 `experiments/` 建立独立实验记录, 按控制变量原则逐项修改并用 HIL 阶跃验证.
