# 符号与约定

本页约定全站使用的数学记号，并给出它们在代码中的名称。

## 路径与参数 { #path }

$n$ 维机器人系统的几何路径记为

$$
\boldsymbol{q}=\boldsymbol{q}(s)\in\mathbb{R}^n,\qquad s\in[s_0,s_\text{f}],
$$

其中 $s$ 是路径参数。用路径点构造的路径默认取 $s\in[0,1]$。

## 导数记号 { #derivatives }

- 撇号表示对路径参数 $s$ 求导：$\boldsymbol{q}'=\dfrac{\mathrm{d}\boldsymbol{q}}{\mathrm{d}s}$，$\boldsymbol{q}''$，$\boldsymbol{q}'''$。
- 点号表示对时间 $t$ 求导：$\dot{\boldsymbol{q}}=\dfrac{\mathrm{d}\boldsymbol{q}}{\mathrm{d}t}$，$\ddot{\boldsymbol{q}}$，$\dddot{\boldsymbol{q}}$；同样有 $\dot{s}$、$\ddot{s}$、$\dddot{s}$。

!!! warning "代码中的 `dq`、`ddq`、`dddq`"
    路径对象返回的 `dq`、`ddq`、`dddq` 是对 $s$ 的导数 $\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$，不是速度、加速度、加加速度。时间导数要用下面的链式法则换算。

## 状态量 { #state }

COPP 不直接求 $s(t)$，而是在路径域上求解下面几个量：

$$
a(s)=\dot{s}^2,\qquad b(s)=\ddot{s}=\frac{1}{2}a'(s),\qquad c(s)=\frac{\dddot{s}}{\dot{s}}=b'(s).
$$

二阶问题中，状态量是 $a$，控制量是 $b$；三阶问题中，状态量是 $(a,b)$，控制量是 $c$。当 $s$ 无量纲时，$a$、$b$、$c$ 的单位都是 $\text{s}^{-2}$。

## 链式法则 { #chain-rule }

关节空间的速度、加速度、加加速度与路径导数的关系是

$$
\begin{aligned}
\dot{\boldsymbol{q}}&=\boldsymbol{q}'\sqrt{a},\\
\ddot{\boldsymbol{q}}&=\boldsymbol{q}''a+\boldsymbol{q}'b,\\
\dddot{\boldsymbol{q}}&=\sqrt{a}\,\bigl(\boldsymbol{q}'''a+3\boldsymbol{q}''b+\boldsymbol{q}'c\bigr).
\end{aligned}
$$

在给定路径上，速度约束只与 $a$ 有关，加速度约束关于 $(a,b)$ 是线性的，加加速度约束中含有 $\sqrt{a}$ 与其他量的乘积。这决定了二阶问题和三阶问题的求解方式不同，见[路径参数化问题](problem.md)。

## 离散化 { #discretization }

- 离散点：$s_0<s_1<\dots<s_N$，共 $N+1$ 个，区间长度 $\Delta s_k=s_{k+1}-s_k$。代码中的 `s` 是离散点数组。
- 离散点上的值：$a_k=a(s_k)$。
- $b$、$c$ 的离散方式与阶次有关，见[离散化](discretization.md)：
    - 二阶问题中，$b$ 在每个区间 $[s_k,s_{k+1}]$ 内是常数，记为 $b_k$，共 $N$ 个。
    - 三阶问题中，$b_k=b(s_k)$ 是离散点上的值，共 $N+1$ 个；$c$ 在每个区间 $[s_k,s_{k+1}]$ 内是常数，记为 $c_k$，共 $N$ 个。
- 静止区间数：三阶问题从静止出发（$a=b=0$）时，开头的 $N_\text{s}$ 个区间按静止边界的方式处理；停到静止时，末尾的 $N_\text{f}$ 个区间同样处理。见[静止边界](discretization.md#stationary)。
- 终端时间：$t_\text{f}$。
- 插补时刻：$t_i=t_0+iT_\text{s}$，$i=0,1,\dots,M$，其中 $T_\text{s}$ 是插补周期，一般为 1 ms。

## 约束的写法 { #constraint-form }

各阶约束统一写成下面的形式，约束系数由路径、机器人模型和物理限值算出：

| 阶次 | 一般形式 | 例子 |
| ---- | -------- | ---- |
| 一阶 | $a\le a_\text{max}$ | 速度约束 |
| 二阶 | $f_a a+f_b b\le f_\text{max}$ | 加速度约束、力矩约束 |
| 三阶 | $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$ | 加加速度约束、力矩变化率约束 |

其中的系数是 $s$ 的函数；二阶、三阶约束可以有多行，此时系数是向量，不等号逐行成立。各类物理约束的系数见[约束](constraints.md)。

## 力矩 { #torque }

第 $j$ 轴的力矩记为 $\tau_j$，由机器人模型的逆动力学算出。沿给定路径，力矩可以写成

$$
\boldsymbol{\tau}=\boldsymbol{\tau}_a(s)\,a+\boldsymbol{\tau}_b(s)\,b+\boldsymbol{\tau}_0(s),
$$

其中 $\boldsymbol{\tau}_0$ 是静止时的力矩（例如重力项）。推导见[约束：力矩](constraints.md#torque)。

## 目标的写法 { #objective-form }

COPP 的目标是若干项的非负加权和 $J=\sum w\,J_\text{项}$，$w\ge0$ 是各项的权重。热能耗散和力矩全变分中，第 $j$ 轴力矩乘以归一化系数 $\nu_j$，用来平衡各轴的量级。线性目标的系数记为 $\alpha$、$\beta$。见[目标函数](objectives.md)。

## 三阶约束的参考曲线 { #linearization }

三阶约束要在一条参考曲线附近线性化后再求解，参考曲线在各离散点上的值记为 $a_{\text{lin},k}$；自适应线性化还要用到参考曲线的 $b_{\text{lin},k}$。见[三阶约束的线性化](solver-guarantees.md#linearization)。

## 记号与代码名称对照 { #symbols }

| 记号 | 含义 | 代码中的名称 |
| ---- | ---- | ------------ |
| $s_k$ | 第 $k$ 个离散点 | `s` |
| $N+1$ | 离散点个数 | `n` |
| $a_k$ | $\dot{s}^2$ 在离散点上的值 | `a`、`a_ra`、`profile.a` |
| $b_k$ | 三阶问题中 $\ddot{s}$ 在离散点上的值 | `profile.b` |
| $N_\text{s}$、$N_\text{f}$ | 起点、终点的静止区间数 | `profile.num_stationary`；上限为 `num_stationary_max` |
| $\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$ | 路径对 $s$ 的导数 | `dq`、`ddq`、`dddq` |
| $a_\text{max}$ | 一阶约束上界 | `amax` |
| $f_a$、$f_b$、$f_\text{max}$ | 二阶约束系数 | `acc_a`、`acc_b`、`acc_max` |
| $g_a$、$g_b$、$g_c$、$g_d$、$g_\text{max}$ | 三阶约束系数 | `jerk_a`、`jerk_b`、`jerk_c`、`jerk_d`、`jerk_max` |
| $a_{\text{lin},k}$、$b_{\text{lin},k}$ | 三阶约束线性化的参考曲线 | `a_linearization`、`b_linearization` |
| $w$ | 目标中一项的权重 | `weight` |
| $\nu_j$ | 第 $j$ 轴力矩的归一化系数 | `normalize` |
| $\alpha_k$、$\beta_k$ | 线性目标的系数 | `alpha`、`beta` |
| $t(s_k)$ | 到达离散点的时刻 | `t_s` |
| $t_\text{f}$ | 终端时间 | `t_final` |
| $s(t_i)$ | 插补时刻对应的路径参数 | `s_t` |
| $T_\text{s}$ | 插补周期 | `dt` |
