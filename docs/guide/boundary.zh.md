# 边界条件

求解时要给出求解区间首、末两个离散点上的状态，即边界条件。二阶算法（TOPP2-RA、COPP2-SOCP）只给出 $a=\dot{s}^2$；三阶算法（TOPP3-SOCP、TOPP3-LP、COPP3-SOCP）还要给出 $b=\ddot{s}$。本页说明边界值的含义和限制、从静止出发和停到静止的设置，以及分段求解时两段如何衔接。

## *a* 边界与 *b* 边界的含义 { #meaning }

关节速度、加速度与 $a$、$b$ 的关系是

$$
\dot{\boldsymbol{q}}=\boldsymbol{q}'(s)\sqrt{a},\qquad
\ddot{\boldsymbol{q}}=\boldsymbol{q}''(s)\,a+\boldsymbol{q}'(s)\,b .
$$

- **$a$ 决定速度的大小。** 速度的方向沿路径的切线 $\boldsymbol{q}'(s)$，由路径决定，$a$ 只决定大小。要求第 $j$ 轴以速度 $v_j$ 经过时，取 $a=(v_j/q_j')^2$。例如快速上手的路径在 $s=0.5$ 处 $\boldsymbol{q}'=(0.520,\,-1.283)$，第 2 轴以速度上限 1 经过时 $a=1/1.283^2=0.607$，这时第 1 轴的速度是 $0.520\sqrt{0.607}=0.405$。
- **$b$ 与 $a$ 一起决定加速度。** $\boldsymbol{q}''a$ 由路径和速度决定，$b$ 只改变沿切线方向的那一部分。
- **二阶算法没有 $b$ 边界。** 二阶问题中 $b$ 在每个区间内是常数，由相邻两点的 $a$ 算出（见[离散化](../formulation/discretization.md#second-order)），不能另外指定。需要指定端点的加速度时，用三阶算法。
- **端点处 $\boldsymbol{q}'=0$ 的路径。** 用默认设置构造的插值样条在两端 $\boldsymbol{q}'=\boldsymbol{q}''=0$（见[端点处的导数](path.md#endpoint-derivatives)），无论 $a$、$b$ 取多少，关节在两端的速度和加速度都是 0。这种路径的两端仍取 $a=0$（三阶再取 $b=0$）即可。

### 边界值的限制 { #limits }

- **$a\ge 0$。** 取负值时报错。
- **$a$ 不能超过该点的上界。** 一阶约束（如速度约束）给出每个离散点上 $a$ 的上界，上面 $s=0.5$ 处的上界就是 0.607。超过时求解报错，例如：

    ```text
    The initial state a_start = 0.6133… cannot be greater than the maximum feasible state a_max[0] = 0.6072… at idx_s_start = 500
    ```

- **两端的状态要能在约束内连起来。** 起点的 $a$ 太大、来不及减速时，报告前向计算（forward pass）中可达集为空；终点的 $a$ 太大、来不及加速到时，报告后向计算（backward pass）中可达集为空。例如从 $s=0.5$ 出发时取 $a=0.395$，它低于该点的上界 0.607，但从这个速度出发，即使立即以最大减速度减速，后面也来不及满足约束：

    ```text
    The reachable set is empty at index 501 during the forward pass where a_max = 0.39437…, a_min = 0.39456…
    ```

- **三阶算法中，$a=0$ 的一端对 $b$ 的符号有要求。** 起点 $a=0$ 时 $b\ge 0$，终点 $a=0$ 时 $b\le 0$，否则无法从静止出发或停到静止，会报错，例如：

    ```text
    The initial a = 0 is zero, so the initial b = -0.1 must be non-negative.
    ```

## 从静止出发、停到静止 { #rest }

起点、终点静止，即 $\dot{s}=0$，对应 $a=0$；三阶问题还要求加速度为 0，即 $a=b=0$。这是最常用的边界条件：Python、Matlab、C++ 中省略边界参数时就取这个值，Rust 和 C 中要写出（见[快速上手](../get-started/quickstart.md#topp2-step-4)）。

### 三阶问题的静止区间 { #stationary }

三阶问题在一般区间内取 $c=\dddot{s}/\dot{s}$ 为常数，按这种方式从静止出发要用无穷长的时间。所以三阶算法在 $a=b=0$ 的一端单独处理靠近端点的几个区间：这几个区间内 $\dddot{s}$ 是常数，称为静止区间（推导见[静止边界](../formulation/discretization.md#stationary)）。静止区间只在 $a=b=0$ 的一端使用，区间数的上限由 `num_stationary_max` 设置，默认每端 1 个；实际使用的区间数记录在结果的 `num_stationary` 中。时间重建要用到这个区间数，所以三阶的时间重建函数要传入完整的结果。

静止区间内的全部约束都化为对同一个变量的约束，区间越多越保守。快速上手的三阶例子（2 次线性化）中：

| `num_stationary_max` | 结果中的 `num_stationary` | $t_\text{f}$ (s) |
| -------------------: | ------------------------: | ---------------: |
|                    0 |                        —  |         求解失败 |
|             1（默认） |                    (1, 1) |            2.669 |
|                    2 |                    (2, 2) |   2.708（+1.5%） |
|                    5 |                    (5, 5) |   2.792（+4.6%） |

取 0 时，端点附近仍按一般区间处理，数值上很难求解，本例 Clarabel 返回 `InsufficientProgress`。保持默认值 1 即可。需要修改时：Python、Matlab 用 `num_stationary_max` 参数，可以给一个数，也可以分别给出起点、终点的值；Rust 用 `with_num_stationary_max` 或 `with_num_stationary_max_pair`；C++ 是 `Problem` 构造函数的第 5 个参数；C 是 `num_stationary_max_start`、`num_stationary_max_end` 字段。

三阶问题的求解区间两端各占用至少 1 个区间（有静止区间时占用 `num_stationary` 个），中间至少还要有 1 个区间，所以默认设置下求解区间至少要有 3 个区间，否则报错：

```text
2 station intervals must exceed num_stationary.0.max(1) + num_stationary.1.max(1) = 2 (num_stationary = (1, 1))
```

### 在中途停下 { #stop-midway }

要在路径中间某处停下（例如在路径点 $P_2$ 处停留），就在该处把路径分成两段，前一段的终点和后一段的起点都取静止。两段都是从静止到静止的普通问题，分别求解即可，求解区间的写法见下一节的代码；三阶问题各段的参考曲线用该段的 TOPP2-RA 结果。快速上手的路径在 $P_2$（$s=0.5$）处停下：

| 算法                     |    不停 | 在 $s=0.5$ 处停下 | 前一段 + 后一段   |
| ------------------------ | ------: | ----------------: | ----------------- |
| TOPP2-RA                 | 2.337 s |           2.638 s | 1.339 s + 1.299 s |
| TOPP3-SOCP（2 次线性化） | 2.669 s |           3.226 s | 1.639 s + 1.587 s |

表中不含停留的时长，输出时在两段之间插入即可。

## 分段规划时的衔接 { #junction }

两段在同一个离散点 $m$ 处衔接：前一段的求解区间是 $[0,m]$，后一段是 $[m,N]$，离散点 $m$ 同时属于两段。衔接处两侧的状态必须相同：二阶取相同的 $a$，三阶取相同的 $a$ 和 $b$。时间上，后一段从前一段的终止时刻接着算，即时间重建时把起始时刻 `t0` 设为前一段的终止时刻。

衔接处的 $a$ 可以取前一段的结果（[滚动窗口](grid.md#receding-window)就是这样做的），也可以按工艺要求给定（按[上一节](#meaning)换算），取 0 就是在该处停下。

### 二阶算法 { #junction-2nd }

下面把快速上手的问题在 $s=0.5$（编号 500）处分成两段求解，衔接处的 $a$ 取整体求解结果 `a_ra` 在该点的值。代码延续快速上手中的变量。

=== "Rust"

    ```rust
    let m = 500; // junction station, s = 0.5
    let a_m = a_ra[m]; // a at the junction (0.0 to stop there)
    let ra_options = ReachSet2OptionsBuilder::new().build()?;
    let a1 = {
        let problem = Topp2ProblemBuilder::new(&robot, (0, m), (0.0, a_m)).build()?;
        topp2_ra(&problem, &ra_options)?
    };
    let a2 = {
        let problem = Topp2ProblemBuilder::new(&robot, (m, n - 1), (a_m, 0.0)).build()?;
        topp2_ra(&problem, &ra_options)?
    };
    let (t1, t_s1) = s_to_t_topp2(&s[..=m], &a1, 0.0)?;
    let (t2, t_s2) = s_to_t_topp2(&s[m..], &a2, t1)?; // the second segment starts at t1
    ```

=== "Python"

    ```python
    ra = copp.solver.topp2_ra
    m = 500                   # junction station, s = 0.5
    a_m = a_ra[m]             # a at the junction (0.0 to stop there)
    problem1 = ra.Problem(robot.constraints, idx_s_interval=(0, m), a_boundary=(0.0, a_m))
    problem2 = ra.Problem(robot.constraints, idx_s_interval=(m, n - 1), a_boundary=(a_m, 0.0))
    a1 = ra.solve(problem1, ra.Options())
    a2 = ra.solve(problem2, ra.Options())
    t1, t_s1 = copp.interpolation.s_to_t_topp2(s[: m + 1], a1, 0.0)
    t2, t_s2 = copp.interpolation.s_to_t_topp2(s[m:], a2, t1)  # the second segment starts at t1
    ```

=== "Matlab"

    Matlab 中离散点的编号从 1 开始，$s=0.5$ 是第 501 个离散点。

    ```matlab
    m = 501;                % junction station (1-based), s = 0.5
    a_m = a_ra(m);          % a at the junction (0 to stop there)
    options = copp.solver.topp2_ra.Options();
    problem1 = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, m], a_boundary=[0, a_m]);
    problem2 = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[m, n], a_boundary=[a_m, 0]);
    a1 = copp.solver.topp2_ra.solve(problem1, options);
    a2 = copp.solver.topp2_ra.solve(problem2, options);
    [t1, t_s1] = copp.interpolation.s_to_t_topp2(s(1:m), a1);
    [t2, t_s2] = copp.interpolation.s_to_t_topp2(s(m:end), a2, t0=t1);  % the second segment starts at t1
    ```

=== "C++"

    ```cpp
    namespace topp2 = copp::solver::topp2_ra;
    const std::size_t m = 500;   // junction station, s = 0.5
    const double a_m = a_ra[m];  // a at the junction (0.0 to stop there)
    topp2::Problem problem1{robot.constraints(), copp::IndexInterval{0, m}, copp::Boundary2{0.0, a_m}};
    topp2::Problem problem2{robot.constraints(), copp::IndexInterval{m, n - 1}, copp::Boundary2{a_m, 0.0}};
    const auto a1 = topp2::solve(problem1);
    const auto a2 = topp2::solve(problem2);
    const auto time1 = copp::interpolation::s_to_t_topp2(copp::Span<const double>(s.data(), m + 1), a1, 0.0);
    const auto time2 = copp::interpolation::s_to_t_topp2(
        copp::Span<const double>(s.data() + m, n - m), a2, time1.t_final);  // starts at time1.t_final
    ```

=== "C"

    结果用完后要释放。

    ```c
    const size_t m = 500;            /* junction station, s = 0.5 */
    const double a_m = a_ra.data[m]; /* a at the junction (0.0 to stop there) */
    struct CoppVecF64 a1 = {0}, a2 = {0}, t_s1 = {0}, t_s2 = {0};
    double t1 = 0.0, t2 = 0.0;
    struct Topp2Problem problem1 = {robot, 0, m, 0.0, a_m};
    struct Topp2Problem problem2 = {robot, m, NUM_S - 1, a_m, 0.0};
    CHECK(topp2_ra(problem1, ra_options, &a1));
    CHECK(topp2_ra(problem2, ra_options, &a2));
    CHECK(copp_s_to_t_2nd(
        (struct CoppSliceF64){s, m + 1}, (struct CoppSliceF64){a1.data, a1.len}, 0.0, &t1, &t_s1));
    CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s + m, NUM_S - m},
                          (struct CoppSliceF64){a2.data, a2.len},
                          t1, /* the second segment starts at t1 */
                          &t2,
                          &t_s2));
    copp_vec_f64_free(t_s2);
    copp_vec_f64_free(t_s1);
    copp_vec_f64_free(a2);
    copp_vec_f64_free(a1);
    ```

两段分别在 1.218 s 和 2.337 s 结束，与整体求解相同，两段的 $a$ 与 `a_ra` 相差不到 $10^{-10}$。时间最优解的任何一段，在同样的边界条件下仍是那一段上的最优解，所以按最优解的状态分段不会损失时间，滚动窗口也正是利用了这一点。

衔接处的 $a$ 偏离最优解时，两段中总有一段受影响。例如把它提高到 1.2 倍：后一段可以求解，用时从 1.119 s 缩短到 1.112 s；但前一段从静止出发，到 $s=0.5$ 时加速不到这个值，报告后向计算中可达集为空。整体最优解在这一点已经达到了从起点能加速到的最大值。

### 三阶算法 { #junction-3rd }

三阶问题的衔接还有两点要注意：

- **$b$ 也要相同。** 两段在衔接处的 $b$ 不同，$\ddot{s}$ 就会跳变，关节加速度 $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a+\boldsymbol{q}'b$ 随之跳变，失去了三阶规划的意义。这种跳变发生在两段之间，对每段单独做的约束检查（`exceed_topp3`）发现不了。衔接处的 $(a,b)$ 要取自三阶求解的结果；二阶结果中的 $b$ 按区间定义，离散方式不同，不能使用。
- **参考曲线要与衔接状态相容。** 从非静止的状态出发时，三阶求解对线性化的参考曲线比较敏感。下面的例子从整条路径三阶结果的 $s=0.5$ 处出发，重新求解后半段：以整体结果的后半段（$a$ 和 $b$）作参考曲线，求解成功；改用从同一个 $a$ 出发的 TOPP2-RA 结果作参考，求解失败，Clarabel 返回 `AlmostPrimalInfeasible` 或 `InsufficientProgress`。

代码延续快速上手三阶部分的变量：`profile` 是 2 次线性化的结果，`t_s3`（C++ 中为 `time3.t_s`）是各离散点的时刻，`options` 是 Clarabel 的选项。

=== "Rust"

    ```rust
    let m = 500; // junction station, s = 0.5
    let (a_m, b_m) = (profile.a[m], profile.b[m]); // state of the third-order result at the junction
    let profile2 = {
        let problem = Topp3ProblemBuilder::new(&mut robot, m, &profile.a[m..], (a_m, 0.0), (b_m, 0.0))
            .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b[m..]))
            .build_with_linearization()?;
        topp3_socp(&problem, &options)?
    };
    let (t_final2, t_s2) = s_to_t_topp3(&s[m..], profile2.as_parts(), t_s3[m])?; // starts at t_s3[m]
    ```

=== "Python"

    ```python
    m = 500                                 # junction station, s = 0.5
    a_m, b_m = profile.a[m], profile.b[m]   # state of the third-order result at the junction
    problem2 = copp.solver.topp3_socp.Problem(
        robot.constraints,
        profile.a[m:],                      # linearize around the same result
        idx_s_start=m,
        a_boundary=(a_m, 0.0),
        b_boundary=(b_m, 0.0),
        b_linearization=profile.b[m:],
    )
    profile2 = copp.solver.topp3_socp.solve(problem2, options)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp3(s[m:], profile2, t_s3[m])  # starts at t_s3[m]
    ```

=== "Matlab"

    ```matlab
    m = 501;                                 % junction station (1-based), s = 0.5
    a_m = profile.a(m); b_m = profile.b(m);  % state of the third-order result at the junction
    problem2 = copp.solver.topp3_socp.Problem(robot, profile.a(m:end), ...
        idx_s_start=m, a_boundary=[a_m, 0], b_boundary=[b_m, 0], ...
        b_linearization=profile.b(m:end));
    profile2 = copp.solver.topp3_socp.solve(problem2, options);
    [t_final2, t_s2] = copp.interpolation.s_to_t_topp3(s(m:end), profile2, t0=t_s3(m));
    ```

=== "C++"

    ```cpp
    const std::size_t m = 500;                            // junction station, s = 0.5
    const double a_m = profile.a[m], b_m = profile.b[m];  // state of the third-order result at the junction
    const copp::Span<const double> a_ref(profile.a.data() + m, n - m);
    const copp::Span<const double> b_ref(profile.b.data() + m, n - m);
    copp::solver::topp3::Problem problem2{
        robot.constraints(), a_ref, m, copp::Boundary3{a_m, 0.0, b_m, 0.0}, 1, 1.0e-10, b_ref};
    auto profile2 = copp::solver::topp3_socp::solve(problem2, options);
    auto time2 = copp::interpolation::s_to_t_topp3(
        copp::Span<const double>(s.data() + m, n - m), profile2, time3.t_s[m]);  // starts at time3.t_s[m]
    ```

=== "C"

    结果用完后要释放。

    ```c
    const size_t m = 500; /* junction station, s = 0.5 */
    struct CoppProfile3rd profile2 = {0};
    struct CoppVecF64 t_s2 = {0};
    double t_final2 = 0.0;
    struct Topp3Problem problem2 = {
        robot,
        m,
        (struct CoppSliceF64){profile.a.data + m, profile.a.len - m}, /* linearize around the same result */
        profile.a.data[m], 0.0, /* a_start, a_final */
        profile.b.data[m], 0.0, /* b_start, b_final */
        1, 1,                   /* num_stationary_max_start, num_stationary_max_end */
        1e-10,                  /* a_linearization_floor */
        (struct CoppSliceF64){profile.b.data + m, profile.b.len - m}, /* b_linearization */
    };
    CHECK(topp3_socp(problem2, options, &profile2));
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s + m, NUM_S - m},
                          (struct CoppSliceF64){profile2.a.data, profile2.a.len},
                          (struct CoppSliceF64){profile2.b.data, profile2.b.len},
                          profile2.num_stationary_start,
                          profile2.num_stationary_end,
                          t_s3.data[m], /* starts at the time of station m */
                          &t_final2,
                          &t_s2));
    copp_vec_f64_free(t_s2);
    copp_profile_3rd_free(profile2);
    ```

衔接处 $a=0.185$、$b=0.120$。后一段从 1.369 s 开始，到 2.656 s 结束，比整体结果的 2.669 s 稍短：后一段以整体结果为参考曲线又线性化了一次，相当于做了第 3 次线性化（见[线性化次数与终端时间](../get-started/quickstart.md#topp3-step-4)）。

!!! warning "三阶问题的滚动窗口"
    [滚动窗口](grid.md#receding-window)中，新窗口超出上一个窗口的部分没有三阶结果可以作参考曲线，一般只能用 TOPP2-RA 的结果，这时不能保证每个窗口都有解。用本页的例子试验，每个窗口线性化 2 次：$W=400$、$C=200$ 时 4 个窗口都能求解，$t_\text{f}=2.670\ \text{s}$；$W=500$、$C=250$ 时第 2 个窗口求解失败。需要分段、又必须保证有解时，可以在静止处分段（见[在中途停下](#stop-midway)），代价是用时更长。
