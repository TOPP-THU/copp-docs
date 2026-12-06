# 输出与时间重建

求解器给出的是各离散点上的 $a_k$；三阶求解器还给出 $b_k$ 和静止区间数 $N_\text{s}$、$N_\text{f}$。本页说明怎样由它们得到到达各离散点的时刻 $t(s_k)$、任意时刻的路径参数 $s(t)$，以及插补时刻的速度、加速度、加加速度。COPP 的时间重建函数（`s_to_t_topp2`、`t_to_s_topp2`、`s_to_t_topp3`、`t_to_s_topp3` 等）用的就是本页的解析式，所以插补本身不引入误差。这些函数的用法见[输出到控制周期](../guide/output-sampling.md)，记号见[符号与约定](notation.md)。

## 各离散点的时刻 { #time-at-grid }

区间内的运动由[离散化](discretization.md)的规则确定，所以经过每个区间的用时 $\Delta t_k$ 都可以精确算出。累加得到到达各离散点的时刻和终端时间：

$$
t(s_0)=t_0,\qquad t(s_{k+1})=t(s_k)+\Delta t_k,\qquad t_\text{f}=t(s_N)-t_0 .
$$

代码中，$t(s_k)$ 是 `t_s`，最后一个时刻 $t(s_N)$ 是 `t_final`。起始时刻 $t_0$ 一般取 0，这时 `t_final` 就是终端时间 $t_\text{f}$。

## 二阶轨迹 { #second-order }

区间 $[s_k,s_{k+1}]$ 内 $\ddot{s}=b_k$ 是常数，$b_k=(a_{k+1}-a_k)/(2\Delta s_k)$。记 $\tau=t-t(s_k)$，区间内是匀加速运动：

$$
s(t)=s_k+\sqrt{a_k}\,\tau+\tfrac12 b_k\,\tau^2,\qquad
\dot{s}=\sqrt{a_k}+b_k\,\tau,\qquad
\ddot{s}=b_k,
$$

经过这个区间的用时为

$$
\Delta t_k=\frac{2\Delta s_k}{\sqrt{a_k}+\sqrt{a_{k+1}}} .
$$

$\dot{s}$ 在离散点处连续，$\ddot{s}$ 在离散点处跳变，所以二阶轨迹的速度连续、加速度可以跳变。

## 三阶轨迹 { #third-order }

普通区间 $[s_k,s_{k+1}]$ 内 $c_k=(b_{k+1}-b_k)/\Delta s_k$ 是常数。记 $\sigma=s-s_k$，区间内

$$
a(s)=a_k+2b_k\,\sigma+c_k\,\sigma^2,\qquad b(s)=b_k+c_k\,\sigma .
$$

由 $\mathrm{d}t=\mathrm{d}s/\sqrt{a}$，从 $s_k$ 走到 $s$ 的用时 $\tau=\int_0^\sigma\mathrm{d}\sigma/\sqrt{a}$，以及它的反函数 $\sigma(\tau)$，都有解析式，按 $c_k$ 的符号分几种情况，见下面的折叠块。$c_k=0$ 时区间内 $\ddot{s}$ 是常数，与二阶的情况相同。

??? info "三阶区间内 $t(s)$ 与 $s(t)$ 的解析式"
    记 $a=a_k$、$b=b_k$、$c=c_k$，$D=b^2-ac$，$a(\sigma)=a+2b\sigma+c\sigma^2$。从 $s_k$ 走过 $\sigma$ 的用时为

    $$
    \tau(\sigma)=
    \begin{cases}
    \dfrac{1}{\sqrt{c}}\ln\left|\dfrac{c\sigma+b+\sqrt{c\,a(\sigma)}}{b+\sqrt{ca}}\right|, & c>0,\\[2ex]
    \dfrac{1}{\sqrt{-c}}\left[\arcsin\dfrac{-c\sigma-b}{\sqrt{D}}-\arcsin\dfrac{-b}{\sqrt{D}}\right], & c<0,\\[2ex]
    \dfrac{\sqrt{a+2b\sigma}-\sqrt{a}}{b}, & c=0,\ b\ne0,\\[2ex]
    \dfrac{\sigma}{\sqrt{a}}, & c=b=0.
    \end{cases}
    $$

    反过来，经过时间 $\tau$ 后走过的 $\sigma$ 为

    $$
    \sigma(\tau)=
    \begin{cases}
    \dfrac{X_0e^{\sqrt{c}\,\tau}+(D/X_0)\,e^{-\sqrt{c}\,\tau}-2b}{2c},\quad X_0=b+\sqrt{ca}, & c>0,\\[2ex]
    \dfrac{b+\sqrt{D}\,\sin\bigl(\sqrt{-c}\,\tau+\theta_0\bigr)}{-c},\quad \theta_0=\arcsin\dfrac{-b}{\sqrt{D}}, & c<0,\\[2ex]
    \sqrt{a}\,\tau+\tfrac12 b\,\tau^2, & c=0.
    \end{cases}
    $$

    $\Delta t_k=\tau(\Delta s_k)$。这些公式要求区间内 $a(\sigma)>0$，求解器的结果满足这一点。

$a$、$b$ 在离散点处连续，$c$ 可以跳变，所以三阶轨迹的速度、加速度连续，加加速度可以跳变。

## 静止区间 { #stationary }

从静止出发时，开头 $N_\text{s}$ 个区间内 $\dddot{s}$ 是常数（见[静止边界](discretization.md#stationary)）。记这一段的长度 $\ell=s_{N_\text{s}}-s_0$，$\tau=t-t_0$，这一段内

$$
s(t)=s_0+\tfrac16\dddot{s}_0\,\tau^3,\qquad
\dot{s}=\tfrac12\dddot{s}_0\,\tau^2,\qquad
\ddot{s}=\dddot{s}_0\,\tau,\qquad
\dddot{s}_0=\frac{2a_{N_\text{s}}^{3/2}}{9\ell^2}.
$$

经过这一段的用时为 $3\ell/\sqrt{a_{N_\text{s}}}$，段内离散点的时刻为

$$
t(s_k)=t_0+\frac{3\ell}{\sqrt{a_{N_\text{s}}}}\left(\frac{s_k-s_0}{\ell}\right)^{1/3},\qquad 0\le k\le N_\text{s}.
$$

停到静止时，末尾 $N_\text{f}$ 个区间按时间反过来同样处理。时间重建函数需要知道 $N_\text{s}$、$N_\text{f}$，所以三阶的函数要传入完整的结果（profile），而不只是 $a$、$b$。

## 插补与前馈 { #sampling }

给定插补周期 $T_\text{s}$，插补时刻为 $t_i=t_0+iT_\text{s}$。对每个 $t_i$：

1. 找到满足 $t(s_k)\le t_i<t(s_{k+1})$ 的区间 $k$。
2. 用上面的公式算出 $s(t_i)$，得到位置 $\boldsymbol{q}(s(t_i))$。
3. 需要前馈时，在 $s=s(t_i)$ 处算出 $\dot{s}$、$\ddot{s}$、$\dddot{s}$，再用[链式法则](notation.md#chain-rule)换算成关节空间的量。

最后一个插补时刻一般不正好落在 $t_\text{f}$ 上，时间重建函数可以选择在末尾补上 $t=t_\text{f}$ 的点。

区间内任意一点的 $\dot{s}$、$\ddot{s}$、$\dddot{s}$ 可以直接由 $a(s)$、$b(s)$ 算出，不需要对插补结果做数值差分：

| 量          | 二阶，区间 $k$ 内 | 三阶，普通区间 $k$ 内 |
| ----------- | ----------------- | --------------------- |
| $\dot{s}$   | $\sqrt{a(s)}$，$a(s)=a_k+2b_k\sigma$ | $\sqrt{a(s)}$，$a(s)=a_k+2b_k\sigma+c_k\sigma^2$ |
| $\ddot{s}$  | $b_k$             | $b(s)=b_k+c_k\sigma$  |
| $\dddot{s}$ | 区间内为 0，离散点处 $\ddot{s}$ 跳变 | $c_k\sqrt{a(s)}$      |

静止区间内用上一节的公式。于是

$$
\dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s},\qquad
\ddot{\boldsymbol{q}}=\boldsymbol{q}''\dot{s}^2+\boldsymbol{q}'\ddot{s},\qquad
\dddot{\boldsymbol{q}}=\boldsymbol{q}'''\dot{s}^3+3\boldsymbol{q}''\dot{s}\ddot{s}+\boldsymbol{q}'\dddot{s},
$$

其中 $\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$ 在 $s(t_i)$ 处求值。用这些公式核验约束时，得到的是区间内部的真实值，见[离散点之间的约束](discretization.md#between-grid)。
