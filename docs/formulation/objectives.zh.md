# 目标函数

本页说明 COPP 支持的目标、它们的含义和用法。只有 COPP2-SOCP 和 COPP3-SOCP 接受一般目标；TOPP2-RA、TOPP3-LP、TOPP3-SOCP 的目标固定为时间，不需要也不能指定目标。用法见[一般凸目标](../guide/convex-objective.md)，记号见[符号与约定](notation.md)。

## 可用的目标 { #terms }

| 目标       | 代码中的名称           | 参数                      | 连续形式                                                                    |
| ---------- | ---------------------- | ------------------------- | --------------------------------------------------------------------------- |
| 时间       | `Time`                 | `weight`                  | $\displaystyle\int_0^{t_\text{f}}\mathrm{d}t=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a}}$ |
| 热能耗散   | `ThermalEnergy`        | `weight`、`normalize`     | $\displaystyle\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j\bigr)^2\mathrm{d}t$ |
| 力矩全变分 | `TotalVariationTorque` | `weight`、`normalize`     | $\displaystyle\int_0^{t_\text{f}}\sum_j\nu_j\bigl\lvert\dot{\tau}_j\bigr\rvert\,\mathrm{d}t$ |
| 线性       | `Linear`               | `weight`、`alpha`、`beta` | $\displaystyle\int_{s_0}^{s_\text{f}}\bigl(\alpha\,a+\beta\,b\bigr)\,\mathrm{d}s$ |

总目标是各项的加权和：

$$
J=\sum w\,J_\text{项},\qquad w\ge 0 .
$$

每一项在 $a$、$b$ 上都是凸的，所以非负加权和仍然是凸的。这是 COPP 只接受这几类目标、并要求权重非负的原因：二阶问题因此是凸优化问题，能求出全局最优解；三阶问题在每次线性化后也是凸优化问题，见[求解器的问题形式与保证](solver-guarantees.md)。

## 时间 { #time }

$$
t_\text{f}=\int_{s_0}^{s_\text{f}}\frac{\mathrm{d}s}{\sqrt{a(s)}} .
$$

$a=\dot{s}^2$ 越大，走完路径用时越短。时间是最常用的目标，也是其他目标通常要搭配的一项。

## 热能耗散 { #thermal-energy }

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j(t)\bigr)^2\,\mathrm{d}t
=\int_{s_0}^{s_\text{f}}\sum_j\bigl(\nu_j\tau_j(s)\bigr)^2\frac{\mathrm{d}s}{\sqrt{a(s)}} .
$$

电机绕组的发热与电流的平方成正比，而力矩近似与电流成正比，所以 $J_\text{th}$ 衡量运动过程中电机的发热。

- $\nu_j$（`normalize`）用来平衡各轴力矩的量级，一般取第 $j$ 轴额定力矩的倒数。
- 力矩 $\tau_j$ 由逆动力学算出，见[约束：力矩](constraints.md#torque)。没有提供逆动力学时，COPP 按质点模型 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算，这时 $J_\text{th}$ 是加速度平方的积分，同样可以用来让轨迹更平缓。

## 力矩全变分 { #total-variation-torque }

$$
J_\text{tv}=\int_0^{t_\text{f}}\sum_j\nu_j\bigl|\dot{\tau}_j(t)\bigr|\,\mathrm{d}t
=\sum_j\nu_j\int_{s_0}^{s_\text{f}}\left|\frac{\mathrm{d}\tau_j}{\mathrm{d}s}\right|\mathrm{d}s .
$$

$J_\text{tv}$ 是各轴力矩曲线上下起伏的总量，力矩来回变化越多，它越大。用它可以抑制力矩振荡。$\nu_j$ 的含义与热能耗散相同。

## 线性目标 { #linear }

$$
J_\text{lin}=\int_{s_0}^{s_\text{f}}\bigl(\alpha(s)\,a(s)+\beta(s)\,b(s)\bigr)\,\mathrm{d}s .
$$

$\alpha$、$\beta$ 由用户给出：`alpha` 在每个离散点上一个值；`beta` 在二阶问题中每个区间一个值（共 $N$ 个），在三阶问题中每个离散点一个值（共 $N+1$ 个）。目标是求最小值，所以 $\alpha<0$ 的地方鼓励 $a$ 变大、走得更快，$\alpha>0$ 的地方鼓励走得更慢。

## 怎样组合 { #combination }

热能耗散和力矩全变分都不直接惩罚用时。单独使用时，走得越慢它们往往越小，得到的轨迹可能非常慢。实际中一般与时间组合使用，例如

$$
J=t_\text{f}+\lambda J_\text{th},
$$

其中 $\lambda$ 越大，轨迹越平缓、用时越长。[实验表明](https://arxiv.org/abs/2605.19089)，只需付出很小的终端时间代价，就能明显提升轨迹的光滑性。$\lambda$ 的合适取值与 $\nu_j$ 的取法、路径长度都有关，一般先用小的值试算，再根据终端时间的增加量调整。
