# 路径参数化问题

COPP 求解的是：给定几何路径（path），求时间参数化的轨迹（trajectory），使其满足用户给定的约束，并使给定的目标最优。COPP 规划的轨迹一般是二阶光滑（加速度有界）或三阶光滑（加加速度有界）的。本页使用的记号见[符号与约定](notation.md)。

## 路径参数化 { #path-parameterization }

给定一个 $n$ 维机器人系统和一条足够光滑的几何路径

$$
\boldsymbol{q}=\boldsymbol{q}(s)\in\mathbb{R}^n,\qquad s\in[s_0,s_\text{f}],
$$

其中 $s$ 是路径参数，$s_0$、$s_\text{f}$ 已知。二阶问题（$m=2$）要求路径 $\boldsymbol{q}(s)$ 在 $s$ 上 $\mathcal{C}^2$ 连续；三阶问题（$m=3$）要求 $\mathcal{C}^3$ 连续，或者至少 $\mathcal{C}^2$ 连续、且 $\boldsymbol{q}'''$ 只在离散点处跳变（见[离散化](discretization.md#grid)）。$m$ 阶路径参数化的目标是构造一个严格递增的时间参数化

$$
s=s(t),\qquad t\in[0,t_\text{f}],
$$

使 $\dfrac{\mathrm{d}^m s}{\mathrm{d}t^m}(t)$ 除有限个时刻外存在且有界，其中终端时间 $t_\text{f}$ 待求。由此得到严格沿给定几何路径运动的机器人轨迹

$$
\boldsymbol{q}=\boldsymbol{q}(s(t))\in\mathbb{R}^n,\qquad t\in[0,t_\text{f}].
$$

这条轨迹经过插补后，作为参考指令发送给底层伺服系统。设插补周期为 $T_\text{s}$（例如 $T_\text{s}=1\ \text{ms}$），发送的信息一般包括插补轨迹

$$
\{\boldsymbol{q}(s(t_i))\}_{i=0}^{M},\qquad t_i=iT_\text{s},
$$

以及前馈所需的信息，例如参考速度 $\{\dot{\boldsymbol{q}}(t_i)\}$、参考加速度 $\{\ddot{\boldsymbol{q}}(t_i)\}$ 和力矩 $\{\boldsymbol{\tau}(t_i)\}$ 等。

用 $a=\dot{s}^2$、$b=\ddot{s}$、$c=\dddot{s}/\dot{s}$ 描述沿路径的运动：二阶问题中，状态量为 $a(s)$，控制量为 $b(s)$；三阶问题中，状态量为 $(a(s),b(s))$，控制量为 $c(s)$。它们之间满足

$$
a'(s)=2b(s),\qquad b'(s)=c(s).
$$

起点和终点的运动状态由边界条件给出：二阶问题给定 $a(s_0)$、$a(s_\text{f})$；三阶问题还要给定 $b(s_0)$、$b(s_\text{f})$。从静止出发、停到静止时都取 0。

## 最优路径参数化 { #optimal-path-parameterization }

在一般的路径参数化之上，最优路径参数化进一步引入约束（constraint）和目标（objective）。

### 约束 { #constraints }

约束用于提高轨迹的光滑性，并确保参考轨迹在驱动能力范围内，实际效果上有助于减少振动、提高跟踪精度。

**一阶约束**可以表达合成速度约束 $\|\boldsymbol{J}(s)\dot{\boldsymbol{q}}\|\le V(s)$、各轴速度约束 $\dot{\boldsymbol{q}}_\text{min}(s)\le\dot{\boldsymbol{q}}\le\dot{\boldsymbol{q}}_\text{max}(s)$ 等，一般形式为

$$
a(s)\le a_\text{max}(s).
$$

**二阶约束**可以表达各轴加速度约束 $\ddot{\boldsymbol{q}}_\text{min}(s)\le\ddot{\boldsymbol{q}}\le\ddot{\boldsymbol{q}}_\text{max}(s)$、各轴力矩约束 $\boldsymbol{\tau}_\text{min}(s)\le\boldsymbol{\tau}\le\boldsymbol{\tau}_\text{max}(s)$ 等，一般形式为

$$
\boldsymbol{f}_a(s)\,a(s)+\boldsymbol{f}_b(s)\,b(s)\le\boldsymbol{f}_\text{max}(s).
$$

**三阶约束**可以表达各轴加加速度约束 $\dddot{\boldsymbol{q}}_\text{min}(s)\le\dddot{\boldsymbol{q}}\le\dddot{\boldsymbol{q}}_\text{max}(s)$、各轴力矩变化率约束 $\dot{\boldsymbol{\tau}}_\text{min}(s)\le\dot{\boldsymbol{\tau}}\le\dot{\boldsymbol{\tau}}_\text{max}(s)$ 等，一般形式为

$$
\sqrt{a(s)}\,\bigl(\boldsymbol{g}_a(s)\,a(s)+\boldsymbol{g}_b(s)\,b(s)+\boldsymbol{g}_c(s)\,c(s)+\boldsymbol{g}_d(s)\bigr)\le\boldsymbol{g}_\text{max}(s).
$$

上式中除 $a(s)$、$b(s)$、$c(s)$ 是决策变量外，其余都是由路径、机器人模型和物理限值算出的已知量，不等号对向量逐行成立。这些约束支持分段约束、随路径参数变化的约束和非对称约束。各类物理约束怎样写成上面的形式，见[约束](constraints.md)。

使用这些约束有一个前提：**静止状态要严格满足每一条约束**，即在每个离散点上 $a_\text{max}>0$、$\boldsymbol{f}_\text{max}>\boldsymbol{0}$、$\boldsymbol{g}_\text{max}>\boldsymbol{0}$。对速度、加速度、加加速度约束，这就是要求上限为正、下限为负；对力矩约束，这要求机器人在路径上每一点都能静止停住。

### 目标 { #objectives }

常见的优化目标包括终端时间

$$
t_\text{f}=\int_0^{t_\text{f}}\mathrm{d}t=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a(s)}},
$$

热能耗散

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_{j}\bigl(\nu_j\tau_j(t)\bigr)^2\,\mathrm{d}t,
$$

力矩全变分

$$
J_\text{tv}=\int_0^{t_\text{f}}\sum_{j}\nu_j\,\bigl|\dot{\tau}_j(t)\bigr|\,\mathrm{d}t,
$$

其中 $\nu_j$ 是第 $j$ 轴力矩的归一化系数，例如取额定力矩的倒数，以及线性目标

$$
J_\text{lin}=\int_{s_0}^{s_\text{f}}\bigl(\alpha(s)\,a(s)+\beta(s)\,b(s)\bigr)\,\mathrm{d}s.
$$

最常用的目标是终端时间 $t_\text{f}$，即时间最优路径参数化（Time-Optimal Path Parameterization，TOPP）。更一般地，可以取上述目标的非负加权和，即凸目标路径参数化（Convex-Objective Path Parameterization，COPP）。各目标的含义和用法见[目标函数](objectives.md)。[实验表明](https://arxiv.org/abs/2605.19089)，与纯 TOPP 相比，终端时间与热能耗散的混合目标 $J=t_\text{f}+\lambda J_\text{th}$ 只需付出很小的终端时间代价，就能显著提升轨迹的光滑性。

### 完整的问题 { #full-problem }

把上面的内容合在一起，三阶问题是路径域上的一个最优控制问题：

$$
\begin{aligned}
\min_{a,\,b,\,c}\quad & J\\
\text{s.t.}\quad & a'(s)=2b(s),\quad b'(s)=c(s),\quad a(s)\ge0,\\
& a(s)\le a_\text{max}(s),\\
& \boldsymbol{f}_a(s)\,a(s)+\boldsymbol{f}_b(s)\,b(s)\le\boldsymbol{f}_\text{max}(s),\\
& \sqrt{a(s)}\,\bigl(\boldsymbol{g}_a(s)\,a(s)+\boldsymbol{g}_b(s)\,b(s)+\boldsymbol{g}_c(s)\,c(s)+\boldsymbol{g}_d(s)\bigr)\le\boldsymbol{g}_\text{max}(s),\qquad s\in[s_0,s_\text{f}],\\
& a(s_0),\ b(s_0),\ a(s_\text{f}),\ b(s_\text{f})\ \text{给定}.
\end{aligned}
$$

二阶问题去掉 $c$、三阶约束和 $b$ 的边界条件，决策变量只有 $a$、$b$。路径参数 $s$ 的范围是固定的，终端时间 $t_\text{f}$ 不是决策变量，而是由 $a(s)$ 算出，见[输出与时间重建](time-reconstruction.md)。

## 问题分类 { #problem-classes }

COPP 能求解的问题分为以下四类：

| 问题类别   | 二阶：速度、加速度、力矩约束 | 三阶：另外还有加加速度、力矩变化率约束 |
| ---------- | ---------------------------- | -------------------------------------- |
| 时间目标   | TOPP2                        | TOPP3                                  |
| 一般凸目标 | COPP2                        | COPP3                                  |

二阶问题中，约束关于 $(a,b)$ 是线性的；三阶问题中，加加速度一类的约束含有 $\sqrt{a}$ 与其他变量的乘积，是非凸的，需要线性化后迭代求解，见[三阶约束的线性化](solver-guarantees.md#linearization)和[快速上手：三阶轨迹](../get-started/quickstart.md#third-order)。各问题在离散网格上的形式见[离散化](discretization.md)，各求解器实际求解的问题及其保证见[求解器的问题形式与保证](solver-guarantees.md)。
