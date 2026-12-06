# 结果核验

求解器给出结果后，建议做两步检查。先用 `exceed_topp2` 或 `exceed_topp3` 检查离散点上的约束，确认求解器给出的是可行解；再把轨迹按控制周期采样，在时间域检查下发给控制器的序列，这一步还能发现离散点之间的超出。本页的代码沿用[快速上手](../get-started/quickstart.md)二阶部分的变量。

## 离散点上的检查 { #exceed }

`exceed_topp2`、`exceed_topp3` 按求解器所用的离散方式，在每个离散点上检查 `Robot` 中存储的约束，返回各阶约束的最大超出量。二阶结果（TOPP2-RA、COPP2-SOCP）只有 $a$，用 `exceed_topp2` 检查；三阶结果（TOPP3-SOCP、TOPP3-LP、COPP3-SOCP）包括 $a$、$b$ 和静止区间数，用 `exceed_topp3` 检查。调用方法见快速上手的[二阶](../get-started/quickstart.md#topp2-step-7)和[三阶](../get-started/quickstart.md#topp3-step-6)部分。

### 检查的内容 { #exceed-what }

| 返回值 | 检查的约束 | $b$、$c$ 的取法 |
| ------ | ---------- | --------------- |
| 一阶 | $0\le a_k\le a_{\max,k}$。速度约束已经化为 $a$ 的上界，见[约束的分类](constraints.md#kinds) | — |
| 二阶 | 每一行 $f_a a+f_b b\le f_{\max}$，包括加速度、力矩约束和底层接口加入的二阶约束 | `exceed_topp2` 由相邻两点的 $a$ 算出各区间的 $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$，在区间两端各检查一次；`exceed_topp3` 用结果中各离散点的 $b_k$ |
| 三阶 | 原始的非线性约束 $\sqrt a\,(g_a a+g_b b+g_c c+g_d)\le g_{\max}$，而不是线性化后的约束；只有 `exceed_topp3` 检查 | 由相邻两点的 $b$ 算出各区间的 $c_k=(b_{k+1}-b_k)/\Delta s_k$，在区间两端各检查一次；两端的静止区间按另一种规则运动，不检查 |

$b$、$c$ 的取法与求解器的离散方式相同，见[离散化](../formulation/discretization.md)。使用时注意：

- **二阶结果用 `exceed_topp2`，三阶结果用 `exceed_topp3`。** 两者取 $b$ 的方式不同。把快速上手三阶结果的 $a$ 交给 `exceed_topp2`，它按二阶的方式重新算出 $b$，报告二阶约束超出 0.0118；而 `exceed_topp3` 用结果中的 $b$，三项都是 0。
- **检查的是调用时 `Robot` 中的约束**，包括底层接口加入的约束。用 `amax_substitute` 替换过 $a$ 的上界后（见[三阶工作流](third-order.md#amax-substitute)），一阶约束按替换后的上界检查，原来由速度约束给出的上界不再参与检查。
- **只检查一部分离散点时**，传入结果第一个点的全局编号 `idx_s_start`，见[离散点缓冲区](grid.md#station-buffer)。
- **核验最终使用的结果。** 对 $a$、$b$ 做过修改，要在修改之后检查。分段规划时，逐段检查发现不了段与段之间的跳变（见[分段规划时的衔接](boundary.md#junction)），要在时间域检查拼接后的整条轨迹。

### 返回值与容差 { #exceed-tolerance }

- **不大于 0 表示满足，正数是超出量。** 每一项是该阶所有约束行中最大的超出量，单位与那一行约束相同；一阶约束的单位是 $a$ 的单位，不是速度的单位。同一阶中可能有单位不同的行，例如加速度和力矩都是二阶约束，所以这个数只说明有没有超出，不能直接换算成百分比。要知道是哪个轴、在哪里超出，在[时间域](#time-domain)逐轴检查。
- **很小的正数来自数值误差。** TOPP2-RA 和基于 Clarabel 的求解器都在一定的数值容差内满足约束，默认的容差都在 $10^{-8}$ 量级。快速上手的例子中（约束上限为 1～10），TOPP2-RA 的二阶超出量为 $2\times10^{-8}$，COPP2-SOCP 在 $10^{-9}$ 量级，三阶求解器为 0。判断时要留一点余量，余量与约束的量级相称，例如快速上手的例子可以取 $10^{-6}$。
- **`AlmostSolved` 的结果精度略低。** Clarabel 以 `AlmostSolved` 结束时，只满足放宽的精度要求（可行性容差默认从 $10^{-8}$ 放宽到 $10^{-4}$），超出量可能更大。是否接受这样的结果由 `allow_almost_solved` 选项决定，见[开源算法之间的取舍](choose-solver.md#tradeoffs)；结束状态可以在 Summary 日志中看到，见[日志级别](diagnostics.md#levels)。
- **NaN 表示无法检查**：$a$、$b$ 的长度不同或少于 2 个点，离散点不在 `Robot` 中，或者结果中有 NaN、无穷大。NaN 与任何数比较都不成立，所以判断条件要写成“不满足 $e\le$ 容差就报错”，而不是“$e>$ 容差才报错”。

=== "Rust"

    ```rust
    let tol = 1e-6; // in the units of the constraints
    let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
    if !(e1 <= tol && e2 <= tol) {
        // NaN also fails here
        eprintln!("constraint check failed: exceed = ({e1}, {e2})");
    }
    ```

=== "Python"

    ```python
    tol = 1e-6  # in the units of the constraints
    e1, e2 = robot.constraints.exceed_topp2(a_ra)
    if not (e1 <= tol and e2 <= tol):  # NaN also fails here
        raise RuntimeError(f"constraint check failed: exceed = ({e1}, {e2})")
    ```

=== "Matlab"

    $a$ 中有 NaN 或无穷大时，`exceed_topp2` 直接报错，不返回 NaN。

    ```matlab
    tol = 1e-6;  % in the units of the constraints
    [e1, e2] = robot.exceed_topp2(a_ra);
    if ~(e1 <= tol && e2 <= tol)  % NaN also fails here
        error("constraint check failed: exceed = (%g, %g)", e1, e2);
    end
    ```

=== "C++"

    ```cpp
    const double tol = 1e-6;  // in the units of the constraints
    const auto [e1, e2] = robot.constraints().exceed_topp2(a_ra);
    if (!(e1 <= tol && e2 <= tol))  // NaN also fails here
    {
        std::fprintf(stderr, "constraint check failed: exceed = (%g, %g)\n", e1, e2);
    }
    ```

=== "C"

    `e1`、`e2` 是快速上手第 7 步中声明的变量。无法检查时，函数仍返回 `COPP_STATUS_OK`，只是写入 NaN。

    ```c
    const double tol = 1e-6; /* in the units of the constraints */
    CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
    if (!(e1 <= tol && e2 <= tol)) /* NaN also fails here */
    {
        fprintf(stderr, "constraint check failed: exceed = (%g, %g)\n", e1, e2);
    }
    ```

## 时间域核验 { #time-domain }

`exceed_topp2`、`exceed_topp3` 只检查离散点。控制器执行的是按控制周期采样的序列，而离散点之间的约束可能略有超出（见[下一节](#discrete-vs-continuous)），所以还要逐轴检查这个序列：

1. 在均匀时间网格 $t_i=iT$ 上采样，算出各轴的位置 $q_i=q(s(t_i))$，方法与快速上手的[第 6 步](../get-started/quickstart.md#topp2-step-6)相同。这里不补上终点，使所有采样点等间隔。
2. 用差分得到速度和加速度：

    $$
    \dot q_i\approx\frac{q_{i+1}-q_i}{T},\qquad
    \ddot q_i\approx\frac{q_{i+1}-2q_i+q_{i-1}}{T^2}.
    $$

    三阶轨迹还要用 $\dddot q_i\approx(q_{i+2}-3q_{i+1}+3q_i-q_{i-1})/T^3$ 检查加加速度。

3. 与各轴的上下限比较。快速上手的约束上下限对称，下面的代码直接比较绝对值；上下限不对称时，正负两个方向要分别比较。

=== "Rust"

    ```rust
    // equally spaced samples: no extra sample at t_f
    let s_u = t_to_s_topp2(&s, &a_ra, &t_s, InterpolationMode::UniformTimeGrid(0.0, dt, false))?;
    let q_u = path.evaluate_q(&s_u)?.q; // shape (DIM, s_u.len())
    for j in 0..q_u.nrows() {
        let q = |i: usize| q_u[(j, i)];
        let mut vel_ratio: f64 = 0.0;
        let mut acc_ratio: f64 = 0.0;
        for i in 1..q_u.ncols() {
            vel_ratio = vel_ratio.max(((q(i) - q(i - 1)) / dt).abs() / vel_max[j]);
        }
        for i in 1..q_u.ncols() - 1 {
            let acc = (q(i + 1) - 2.0 * q(i) + q(i - 1)) / (dt * dt);
            acc_ratio = acc_ratio.max(acc.abs() / acc_max[j]);
        }
        println!("axis {}: velocity / limit = {vel_ratio:.6}, acceleration / limit = {acc_ratio:.6}", j + 1);
    }
    ```

=== "Python"

    ```python
    # equally spaced samples: no extra sample at t_f
    s_u = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s, dt, t0=0.0, include_final=False)
    q_u = path.evaluate_q(s_u).q              # shape (len(s_u), dim)
    vel = np.diff(q_u, axis=0) / dt           # (q[i+1] - q[i]) / T
    acc = np.diff(q_u, n=2, axis=0) / dt**2   # (q[i+1] - 2 q[i] + q[i-1]) / T^2
    print("velocity / limit:", np.max(np.abs(vel), axis=0) / vel_max)
    print("acceleration / limit:", np.max(np.abs(acc), axis=0) / acc_max)
    ```

=== "Matlab"

    ```matlab
    % equally spaced samples: no extra sample at t_f
    s_u = copp.interpolation.t_to_s_topp2(s, a_ra, t_s, dt=dt, include_final=false);
    q_u = path.evaluate_q(s_u);                % dim x numel(s_u)
    vel = diff(q_u, 1, 2) / dt;                % (q(i+1) - q(i)) / T
    acc = diff(q_u, 2, 2) / dt^2;              % (q(i+1) - 2 q(i) + q(i-1)) / T^2
    disp(max(abs(vel), [], 2) ./ vel_max);     % velocity / limit, one row per axis
    disp(max(abs(acc), [], 2) ./ acc_max);     % acceleration / limit
    ```

=== "C++"

    `std::max`、`std::abs` 需要 `#include <algorithm>` 和 `#include <cmath>`。

    ```cpp
    // equally spaced samples: no extra sample at t_f
    auto s_u = copp::interpolation::t_to_s_topp2_uniform(
        s, a_ra, time.t_s, dt, copp::interpolation::TimeGridOptions{0.0, false});
    auto q_u = path.evaluate_q(s_u).q; // dim x s_u.size()
    for (std::size_t j = 0; j < q_u.rows(); ++j)
    {
        double vel_ratio = 0.0, acc_ratio = 0.0;
        for (std::size_t i = 1; i < q_u.cols(); ++i)
        {
            vel_ratio = std::max(vel_ratio, std::abs(q_u(j, i) - q_u(j, i - 1)) / dt / vel_max[j]);
        }
        for (std::size_t i = 1; i + 1 < q_u.cols(); ++i)
        {
            const double acc = (q_u(j, i + 1) - 2.0 * q_u(j, i) + q_u(j, i - 1)) / (dt * dt);
            acc_ratio = std::max(acc_ratio, std::abs(acc) / acc_max[j]);
        }
        std::printf("axis %zu: velocity / limit = %.6f, acceleration / limit = %.6f\n", j + 1, vel_ratio, acc_ratio);
    }
    ```

=== "C"

    `fmax`、`fabs` 需要 `#include <math.h>`。

    ```c
    /* equally spaced samples: no extra sample at t_f */
    struct CoppVecF64 s_u = {0};
    struct CoppMatrixF64 q_u = {0}, dq_u = {0}, ddq_u = {0};
    CHECK(copp_t_to_s_uniform_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  (struct CoppSliceF64){t_s.data, t_s.len},
                                  0.0,
                                  dt,
                                  false,
                                  &s_u));
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_u.data, s_u.len}, &q_u, &dq_u, &ddq_u));
    for (size_t j = 0; j < q_u.rows; ++j)
    {
        const double *q = q_u.data + j; /* axis j of sample i is q[i * q_u.rows] */
        const size_t m = q_u.rows;
        double vel_ratio = 0.0, acc_ratio = 0.0;
        for (size_t i = 1; i < q_u.cols; ++i)
        {
            vel_ratio = fmax(vel_ratio, fabs(q[i * m] - q[(i - 1) * m]) / dt / vel_max[j]);
        }
        for (size_t i = 1; i + 1 < q_u.cols; ++i)
        {
            const double acc = (q[(i + 1) * m] - 2.0 * q[i * m] + q[(i - 1) * m]) / (dt * dt);
            acc_ratio = fmax(acc_ratio, fabs(acc) / acc_max[j]);
        }
        printf("axis %zu: velocity / limit = %.6f, acceleration / limit = %.6f\n", j + 1, vel_ratio, acc_ratio);
    }
    copp_matrix_f64_free(ddq_u);
    copp_matrix_f64_free(dq_u);
    copp_matrix_f64_free(q_u);
    copp_vec_f64_free(s_u);
    ```

快速上手的例子中，两轴的速度最大分别为上限的 92.9%、91.2%；加速度最大为上限的 1.000009 倍和 1.000019 倍，即超出 0.002%，发生在路径中段的离散点之间。三阶结果按同样的方法检查（采样方法见快速上手三阶部分的[第 5 步](../get-started/quickstart.md#topp3-step-5)），速度最大为上限的 76.2%，加速度为 1.00015 倍，加加速度为 0.9998 倍。

- **差分得到的是一个周期内的平均值**，相当于控制器只接收位置指令时实际执行的速度、加速度。持续时间比一个周期短得多的超出会被平均掉：上例在路径两端附近的离散点之间，加速度超出约 2%，但只持续约 0.7 ms（见[离散点之间的约束](grid.md#between-stations)），按 1 ms 差分看不到。
- **下发速度、加速度前馈时，要检查前馈值本身。** 前馈值是采样时刻的瞬时值，由路径导数算出（见[输出到控制周期](output-sampling.md)），不经过平均。上例中，采样时刻的加速度最大超出 0.17%，出现在路径末端附近。
- **力矩约束也可以这样检查**：在各采样时刻由位置、速度、加速度算出力矩，再与上下限比较。

## 离散约束与连续约束 { #discrete-vs-continuous }

求解器只在离散点上施加约束。区间内部的 $a$、$b$ 按[离散化](../formulation/discretization.md)中的规则变化，而路径导数 $\boldsymbol q'$、$\boldsymbol q''$、$\boldsymbol q'''$ 仍在变化，所以离散点之间的约束可能略有超出。超出量大约与区间长度的平方成正比，见[离散点之间的约束](../formulation/discretization.md#between-grid)。超出较多的地方通常是：

- **急弯。** 曲率大的地方路径导数变化快，离散点太稀时超出可达几十个百分点，见[离散网格](grid.md#between-stations)中的圆角例子。
- **路径两端。** 插值样条在两端的导数为 0 时，两端附近的超出不随加密而减小，但持续时间随加密缩短。
- **约束在区间内部变化。** 例如限速区的起止点不在离散点上。约束的分段点要取为离散点，见[网格](../formulation/discretization.md#grid)。

时间域检查发现超出时，可以加密离散点，或者把约束收紧一点。下表是快速上手的二阶问题（TOPP2-RA）按 1 ms 差分检查的结果：

| 做法 | 离散点数 | $t_\text{f}$ (s) | 加速度最大 / 上限 |
| ---- | -------: | ---------------: | ----------------: |
| 均匀网格 | 101 | 2.4032 | 1.0162 |
| 均匀网格，两端各 5% 的范围内加密到 $\Delta s=0.001$ | 192 | 2.3522 | 1.0023 |
| 均匀网格 | 1001 | 2.3369 | 1.00002 |
| 均匀网格，上下限乘以 0.98 | 101 | 2.4276 | 0.9959 |

- **加密离散点。** 101 个点时，超出最大的地方在路径末端附近（$s\approx0.965$，轴 1）。只在两端加密，轴 1 的超出就从 1.6% 降到 0.08%，剩下的 0.23% 是轴 2 在路径中段的超出；均匀加密到 1001 个点，超出降到 0.002%。局部加密的方法见[均匀网格与非均匀网格](grid.md#nonuniform)。
- **收紧约束。** 把上下限乘以一个略小于 1 的系数，系数要比超出量多留一些余量：101 个点时乘以 0.98，加速度最大为原上限的 0.996 倍；乘以 0.985 仍超出 0.1%。代价是终端时间变长，这里长了 1.0%。
- **能加密时优先加密。** 上例中，1001 个点不收紧的终端时间（2.3369 s）比 101 个点收紧后（2.4276 s）短 3.7%。三阶求解器的耗时随离散点数增长得快，离散点数往往受计算时间限制，这时收紧约束更实用。
