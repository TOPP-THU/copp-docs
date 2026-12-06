# 约束

本页说明常见的物理约束怎样写成 COPP 的三类一般形式。各轴速度、加速度、加加速度和力矩约束有现成的标准接口，只需给出上下限；其他约束先按本页算出系数，再用底层的一阶、二阶、三阶约束接口加入。各接口的用法见[设置约束](../guide/constraints.md)，本页使用的记号见[符号与约定](notation.md)。

## 三类一般形式 { #general-form }

由[链式法则](notation.md#chain-rule)，关节速度、加速度、加加速度都可以用 $a=\dot{s}^2$、$b=\ddot{s}$、$c=\dddot{s}/\dot{s}$ 表示，因此各种约束最终都归为下面三类：

| 阶次 | 一般形式                                            | 每个离散点上要给出的量                                                     |
| ---- | --------------------------------------------------- | -------------------------------------------------------------------------- |
| 一阶 | $a\le a_\text{max}$                                 | 一个上界 $a_\text{max}$                                                    |
| 二阶 | $f_a a+f_b b\le f_\text{max}$                       | 每行约束的 $f_a$、$f_b$、$f_\text{max}$                                    |
| 三阶 | $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$ | 每行约束的 $g_a$、$g_b$、$g_c$、$g_d$、$g_\text{max}$                      |

写约束时注意以下几点：

- **系数在每个离散点上给出。** 系数都是 $s$ 的函数，使用时只需给出它们在各离散点上的数值。随路径变化的约束、分段约束、非对称约束都不需要特殊处理，只是不同离散点上的数值不同。
- **只有“≤”一种形式。** 下界约束乘以 $-1$ 后写成上界，例如 $x\ge x_\text{min}$ 写成 $-x\le -x_\text{min}$。所以一个双边约束对应两行。
- **多条约束会合并。** 一阶约束在每个离散点上只保留一个上界，加入新的一阶约束时取较小值；二阶、三阶约束可以有任意多行，新的约束追加为新的行。
- **静止状态要严格满足每一条约束。** 即在每个离散点上 $a_\text{max}>0$、$f_\text{max}>0$、$g_\text{max}>0$。对上下限形式的约束，这要求上限为正、下限为负，标准接口会检查这一点。

## 一阶约束 { #first-order }

只与 $\dot{s}$ 有关的约束都是一阶约束，写成对 $a$ 的上界。

### 各轴速度 { #axial-velocity }

第 $j$ 轴的速度是 $\dot{q}_j=q_j'\sqrt{a}$。由于 $\dot{s}\ge0$，$\dot{q}_j$ 的符号与 $q_j'$ 相同，所以在每一点上只有上限、下限中的一个起作用。给定 $\dot{q}_{j,\text{min}}<0<\dot{q}_{j,\text{max}}$，约束 $\dot{q}_{j,\text{min}}\le\dot{q}_j\le\dot{q}_{j,\text{max}}$ 等价于

$$
a\le
\begin{cases}
\left(\dot{q}_{j,\text{max}}/q_j'\right)^2, & q_j'>0,\\
\left(\dot{q}_{j,\text{min}}/q_j'\right)^2, & q_j'<0,\\
+\infty, & q_j'=0.
\end{cases}
$$

$a_\text{max}$ 取所有轴的最小值。标准接口按这个公式计算。

### 合成速度 { #feed-velocity }

合成速度 $\lVert\dot{\boldsymbol{q}}\rVert=\lVert\boldsymbol{q}'\rVert\sqrt{a}$，所以约束 $\lVert\dot{\boldsymbol{q}}\rVert\le V(s)$ 等价于

$$
a\le\frac{V(s)^2}{\lVert\boldsymbol{q}'(s)\rVert^2}.
$$

只限制部分轴（例如机床的 X、Y、Z 平动轴）的合成速度时，范数只对这些轴计算。数控加工中的进给速度约束、限速区都属于这一类，例子见[平面轮廓：进给速度与限速区](../examples/planar-contour.md#feed-limit)。

### 法向加速度 { #normal-acceleration }

加速度 $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$ 中，$\boldsymbol{q}'b$ 沿切线方向，所以垂直于切线的分量只含 $a$：

$$
\ddot{\boldsymbol{q}}_\perp=\boldsymbol{q}''_\perp\,a,\qquad
\boldsymbol{q}''_\perp=\boldsymbol{q}''-\frac{\boldsymbol{q}''\cdot\boldsymbol{q}'}{\lVert\boldsymbol{q}'\rVert^2}\,\boldsymbol{q}'.
$$

因此法向（向心）加速度约束 $\lVert\ddot{\boldsymbol{q}}_\perp\rVert\le A_\text{n}(s)$ 也是一阶约束：

$$
a\le\frac{A_\text{n}(s)}{\lVert\boldsymbol{q}''_\perp(s)\rVert}.
$$

## 二阶约束 { #second-order }

含 $\ddot{s}$、不含 $\dddot{s}$ 的约束写成 $a$、$b$ 的线性不等式。

### 各轴加速度 { #axial-acceleration }

第 $j$ 轴的加速度是 $\ddot{q}_j=q_j''a+q_j'b$。约束 $\ddot{q}_{j,\text{min}}\le\ddot{q}_j\le\ddot{q}_{j,\text{max}}$ 对应两行：

| 行   | $f_a$     | $f_b$    | $f_\text{max}$            |
| ---- | --------- | -------- | ------------------------- |
| 上限 | $q_j''$   | $q_j'$   | $\ddot{q}_{j,\text{max}}$ |
| 下限 | $-q_j''$  | $-q_j'$  | $-\ddot{q}_{j,\text{min}}$ |

### 力矩 { #torque }

机器人的逆动力学是

$$
\boldsymbol{\tau}=\boldsymbol{M}(\boldsymbol{q})\,\ddot{\boldsymbol{q}}+\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}+\boldsymbol{G}(\boldsymbol{q})+\boldsymbol{F}(\boldsymbol{q},\operatorname{sgn}\dot{\boldsymbol{q}}),
$$

其中 $\boldsymbol{G}$ 是重力项，$\boldsymbol{F}$ 是只取决于速度方向的摩擦项（如库仑摩擦）。沿路径前进时 $\operatorname{sgn}\dot{\boldsymbol{q}}=\operatorname{sgn}\boldsymbol{q}'$。代入 $\dot{\boldsymbol{q}}=\boldsymbol{q}'\sqrt{a}$、$\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$，并利用 $\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})$ 关于 $\dot{\boldsymbol{q}}$ 是线性的，得到

$$
\boldsymbol{\tau}=\boldsymbol{\tau}_a(s)\,a+\boldsymbol{\tau}_b(s)\,b+\boldsymbol{\tau}_0(s),\qquad
\begin{aligned}
\boldsymbol{\tau}_a&=\boldsymbol{M}\boldsymbol{q}''+\boldsymbol{C}(\boldsymbol{q},\boldsymbol{q}')\,\boldsymbol{q}',\\
\boldsymbol{\tau}_b&=\boldsymbol{M}\boldsymbol{q}',\\
\boldsymbol{\tau}_0&=\boldsymbol{G}(\boldsymbol{q})+\boldsymbol{F}(\boldsymbol{q},\operatorname{sgn}\boldsymbol{q}').
\end{aligned}
$$

三个系数不需要分别推导。把逆动力学记为函数 $\boldsymbol{\tau}(\boldsymbol{q},\dot{\boldsymbol{q}},\ddot{\boldsymbol{q}})$，在每个离散点上调用 4 次即可得到：

$$
\boldsymbol{\tau}_b=\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{0},\boldsymbol{q}')-\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{0},\boldsymbol{0}),\qquad
\boldsymbol{\tau}_a=\boldsymbol{\tau}(\boldsymbol{q},\sqrt{2}\,\boldsymbol{q}',2\boldsymbol{q}'')-\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{q}',\boldsymbol{q}''),\qquad
\boldsymbol{\tau}_0=\boldsymbol{\tau}(\boldsymbol{q},\boldsymbol{q}',\boldsymbol{q}'')-\boldsymbol{\tau}_a .
$$

第二式用到 $\boldsymbol{C}$ 对速度是一次齐次的：速度乘以 $\sqrt{2}$、加速度乘以 2 时，惯性力和科氏力、离心力都变为 2 倍，重力和摩擦不变。COPP 的力矩约束接口就是这样计算的，用户只需提供逆动力学函数；没有提供时，COPP 按质点模型 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算。约束 $\tau_{j,\text{min}}\le\tau_j\le\tau_{j,\text{max}}$ 对应两行：

| 行   | $f_a$          | $f_b$          | $f_\text{max}$                     |
| ---- | -------------- | -------------- | ---------------------------------- |
| 上限 | $\tau_{a,j}$   | $\tau_{b,j}$   | $\tau_{j,\text{max}}-\tau_{0,j}$   |
| 下限 | $-\tau_{a,j}$  | $-\tau_{b,j}$  | $\tau_{0,j}-\tau_{j,\text{min}}$   |

右端为正要求 $\tau_{j,\text{min}}<\tau_{0,j}(s)<\tau_{j,\text{max}}$，即在路径上每一点，重力和摩擦所需的力矩都在范围之内。如果某处的重力矩超过了力矩上限，问题从一开始就不可行。

!!! warning "逆动力学要是上式的形式"
    $\boldsymbol{C}$ 对速度要是一次齐次的，摩擦只能取决于速度的方向。粘性摩擦等与 $\dot{\boldsymbol{q}}$ 成正比的项不能写成 $a$、$b$ 的线性式，处理方法见[力矩约束](../guide/constraints.md#torque-model)。

### 切向加速度 { #tangential-acceleration }

合成速度 $\lVert\dot{\boldsymbol{q}}\rVert$ 对时间的导数是切向加速度：

$$
\frac{\mathrm{d}}{\mathrm{d}t}\lVert\dot{\boldsymbol{q}}\rVert
=\frac{\boldsymbol{q}'\cdot\boldsymbol{q}''}{\lVert\boldsymbol{q}'\rVert}\,a+\lVert\boldsymbol{q}'\rVert\,b.
$$

上限、下限各对应一行二阶约束，系数取上式中 $a$、$b$ 前的因子及其相反数。

## 三阶约束 { #third-order }

含 $\dddot{s}$ 的约束写成 $\sqrt{a}\,(g_a a+g_b b+g_c c+g_d)\le g_\text{max}$。

### 各轴加加速度 { #axial-jerk }

第 $j$ 轴的加加速度是 $\dddot{q}_j=\sqrt{a}\,\bigl(q_j'''a+3q_j''b+q_j'c\bigr)$。约束 $\dddot{q}_{j,\text{min}}\le\dddot{q}_j\le\dddot{q}_{j,\text{max}}$ 对应两行：

| 行   | $g_a$       | $g_b$      | $g_c$     | $g_d$ | $g_\text{max}$              |
| ---- | ----------- | ---------- | --------- | ----- | --------------------------- |
| 上限 | $q_j'''$    | $3q_j''$   | $q_j'$    | $0$   | $\dddot{q}_{j,\text{max}}$  |
| 下限 | $-q_j'''$   | $-3q_j''$  | $-q_j'$   | $0$   | $-\dddot{q}_{j,\text{min}}$ |

### 力矩变化率 { #torque-rate }

对 $\boldsymbol{\tau}=\boldsymbol{\tau}_a a+\boldsymbol{\tau}_b b+\boldsymbol{\tau}_0$ 求时间导数，利用 $\dot{(\cdot)}=\sqrt{a}\,(\cdot)'$、$a'=2b$、$b'=c$，得到

$$
\dot{\boldsymbol{\tau}}=\sqrt{a}\,\bigl(\boldsymbol{\tau}_a'\,a+(2\boldsymbol{\tau}_a+\boldsymbol{\tau}_b')\,b+\boldsymbol{\tau}_b\,c+\boldsymbol{\tau}_0'\bigr),
$$

其中 $\boldsymbol{\tau}_a'$、$\boldsymbol{\tau}_b'$、$\boldsymbol{\tau}_0'$ 是三个系数对 $s$ 的导数，可以解析求出，也可以沿离散点做数值差分。约束 $\dot{\tau}_{j,\text{min}}\le\dot{\tau}_j\le\dot{\tau}_{j,\text{max}}$ 的上限一行为

$$
g_a=\tau_{a,j}',\quad g_b=2\tau_{a,j}+\tau_{b,j}',\quad g_c=\tau_{b,j},\quad g_d=\tau_{0,j}',\quad g_\text{max}=\dot{\tau}_{j,\text{max}},
$$

下限一行把前四个系数取相反数，并取 $g_\text{max}=-\dot{\tau}_{j,\text{min}}$。这里 $g_d=\tau_{0,j}'$ 一般不为零，这正是一般形式中保留 $g_d$ 的原因。开源版没有力矩变化率的标准接口，需要按上式算出系数，用底层三阶约束接口加入。

### 三阶约束为什么要特殊处理 { #third-order-nonconvex }

三阶约束中 $\sqrt{a}$ 与 $a$、$b$、$c$ 相乘，约束是非凸的，不能像一阶、二阶约束那样直接交给凸优化求解。COPP 先在一条参考曲线附近把它线性化，再求解，见[三阶约束的线性化](solver-guarantees.md#linearization)。

## 约束与接口 { #interfaces }

| 约束                     | 阶次 | 加入方式                           |
| ------------------------ | ---- | ---------------------------------- |
| 各轴速度                 | 一阶 | 标准接口                           |
| 合成速度、法向加速度     | 一阶 | 底层一阶约束接口                   |
| 各轴加速度               | 二阶 | 标准接口                           |
| 力矩                     | 二阶 | 标准接口，需要提供逆动力学         |
| 切向加速度               | 二阶 | 底层二阶约束接口                   |
| 各轴加加速度             | 三阶 | 标准接口                           |
| 力矩变化率               | 三阶 | 底层三阶约束接口                   |

各接口在五种语言中的名称和参数见[设置约束](../guide/constraints.md)。
