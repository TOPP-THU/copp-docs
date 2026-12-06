# 一般凸目标

时间最优轨迹用时最短，代价是加速度、力矩等经常贴着约束边界，在上限、下限之间跳变或来回切换。COPP2-SOCP（二阶）和 COPP3-SOCP（三阶）的目标是若干项的加权和：在时间之外加入热能耗散、力矩全变分或线性目标，可以用少量的时间换取更平缓的轨迹。本页说明各项目标的写法、两个求解器的用法和权重的选取，以及结果与时间最优轨迹的区别。各项目标的数学定义见[目标函数](../formulation/objectives.md)。

## 可用的目标 { #terms }

| 目标       | 名称                   | 参数                     | 作用                                   |
| ---------- | ---------------------- | ------------------------ | -------------------------------------- |
| 时间       | `Time`                 | 权重                     | 终端时间 $t_\text{f}$，一般都要包含     |
| 热能耗散   | `ThermalEnergy`        | 权重、归一化系数 $\nu$    | 力矩平方对时间的积分，使力矩整体变小     |
| 力矩全变分 | `TotalVariationTorque` | 权重、归一化系数 $\nu$    | 力矩沿路径起伏的总量，抑制力矩来回变化   |
| 线性       | `Linear`               | 权重、$\alpha$、$\beta$   | $a$、$b$ 的加权和，让指定区段走得更慢    |

- **总目标是各项的加权和**，权重不能为负。各项都是凸的：COPP2-SOCP 求出的是离散问题的最优解；COPP3-SOCP 与 TOPP3-SOCP 一样，每次线性化后求解一个凸问题，见[求解器的问题形式与保证](../formulation/solver-guarantees.md)。
- **热能耗散和力矩全变分按关节力矩计算。** 力矩由 `Robot` 上设置的逆动力学算出，见[力矩约束](constraints.md#torque)。没有设置逆动力学时按 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算，这时两项分别是加速度平方的积分和加速度起伏的总量，同样可以让轨迹更平缓。
- **归一化系数 $\nu$ 每个关节一个值**，用来统一各关节的量级，一般取力矩上限的倒数；按 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算时取加速度上限的倒数。这时 $\nu_j\tau_j$ 是力矩占上限的比例，各关节按各自的能力折算。

## COPP2-SOCP 的用法 { #copp2 }

COPP2-SOCP 的求解区间和边界条件与 TOPP2-RA 相同，另外要给出目标列表。它用锥规划求解器 Clarabel 求解，选项与三阶求解器相同。结果也与 TOPP2-RA 一样是各离散点上的 $a$，时间重建、按控制周期输出和核验都用二阶的函数。

下面在快速上手的例子上求解“时间 + 0.1 × 热能耗散”。例子没有设置逆动力学，所以 $\nu$ 取加速度上限的倒数。代码延续快速上手中的变量。

=== "Rust"

    目标是 `CoppObjective` 的数组，`ThermalEnergy` 借用 `nu` 的切片。`ClarabelOptionsBuilder` 已在快速上手中从 `topp3_socp` 导入：各求解器模块导出的 `ClarabelOptionsBuilder`、`CoppObjective` 是同一个类型，同一个文件中每个名字只能导入一次。

    ```rust
    use copp::solver::copp2_socp::{Copp2ProblemBuilder, CoppObjective, copp2_socp};

    let nu: Vec<f64> = acc_max.iter().map(|v| 1.0 / v).collect(); // without inverse dynamics, torque = ddq
    let objectives = [CoppObjective::Time(1.0), CoppObjective::ThermalEnergy(0.1, &nu)];
    let a_th = {
        let problem = Copp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0), &objectives).build()?;
        copp2_socp(&problem, &ClarabelOptionsBuilder::new().build()?)?
    };
    let (t_final_th, t_s_th) = s_to_t_topp2(&s, &a_th, 0.0)?;
    ```

=== "Python"

    与 TOPP2-RA 不同，这里传入 `robot` 本身，而不是 `robot.constraints`：力矩类目标要用到它的动力学模型。

    ```python
    nu = 1.0 / acc_max  # without inverse dynamics, torque = ddq
    objectives = [copp.objective.Time(1.0), copp.objective.ThermalEnergy(0.1, nu)]
    problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
    a_th = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())
    t_final_th, t_s_th = copp.interpolation.s_to_t_topp2(s, a_th, 0.0)
    ```

=== "Matlab"

    目标放在 cell 数组中。Matlab 中目标的名称是小写加下划线：`copp.objective.time`、`thermal_energy`、`total_variation_torque`、`linear`。

    ```matlab
    nu = 1 ./ acc_max;  % without inverse dynamics, torque = ddq
    objectives = {copp.objective.time(1.0), copp.objective.thermal_energy(0.1, nu)};
    problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_th = copp.solver.copp2_socp.solve(problem);
    [t_final_th, t_s_th] = copp.interpolation.s_to_t_topp2(s, a_th);
    ```

=== "C++"

    与 TOPP2-RA 不同，这里传入 `robot` 本身，而不是 `robot.constraints()`：力矩类目标要用到它的动力学模型。`solve` 不传选项时使用默认选项。

    ```cpp
    std::vector<double> nu(dim);
    for (std::size_t j = 0; j < dim; ++j)
    {
        nu[j] = 1.0 / acc_max[j];  // without inverse dynamics, torque = ddq
    }
    const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                     copp::objective::ThermalEnergy(0.1, nu)};
    copp::solver::copp2_socp::Problem copp2_problem{robot, objectives, copp::IndexInterval{0, n - 1},
                                                    copp::Boundary2{0.0, 0.0}};
    const auto a_th = copp::solver::copp2_socp::solve(copp2_problem);
    const auto time_th = copp::interpolation::s_to_t_topp2(s, a_th, 0.0);  // time_th.t_final, time_th.t_s
    ```

=== "C"

    目标是 `struct CoppObjective` 的数组，字段依次是种类、权重、`alpha`、`beta`、`normalize`，用不到的字段填空切片。种类有 `COPP_OBJECTIVE_KIND_TIME`、`COPP_OBJECTIVE_KIND_THERMAL_ENERGY`、`COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE`、`COPP_OBJECTIVE_KIND_LINEAR`。结果用完后要释放。

    ```c
    double nu[DIM];
    for (size_t j = 0; j < DIM; ++j)
    {
        nu[j] = 1.0 / acc_max[j]; /* without inverse dynamics, torque = ddq */
    }
    const struct CoppSliceF64 empty = {NULL, 0};
    const struct CoppObjective objectives[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, 0.1, empty, empty, (struct CoppSliceF64){nu, DIM}},
    };
    struct CoppClarabelOptions copp2_options;
    CHECK(copp_clarabel_default_options(&copp2_options));
    struct Copp2Problem copp2_problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives, 2};
    struct CoppVecF64 a_th = {0}, t_s_th = {0};
    double t_final_th = 0.0;
    CHECK(copp2_socp(copp2_problem, copp2_options, &a_th));
    CHECK(copp_s_to_t_2nd(
        (struct CoppSliceF64){s, NUM_S}, (struct CoppSliceF64){a_th.data, a_th.len}, 0.0, &t_final_th, &t_s_th));
    copp_vec_f64_free(t_s_th);
    copp_vec_f64_free(a_th);
    ```

本例求解一次约 0.1 s（Python，普通台式机），TOPP2-RA 只需 0.2 ms。热能的权重 $w$ 取不同的值时，结果如下，其中热能耗散按 $\nu_j=1/A$ 计算：

| 目标                 | $t_\text{f}$ (s) | 热能耗散 $J_\text{th}$ |
| -------------------- | ---------------: | ---------------------: |
| 只有时间（TOPP2-RA） |            2.337 |                   2.97 |
| 时间 + 0.01 × 热能   |  2.337（+0.01%） |            2.94（−1%） |
| 时间 + 0.1 × 热能    |   2.356（+0.8%） |           2.58（−13%） |
| 时间 + 1 × 热能      |    3.062（+31%） |           1.02（−66%） |
| 时间 + 10 × 热能     |   5.443（+133%） |           0.18（−94%） |

- **小权重几乎不增加用时。** 权重取 0.1 时，加速度的跳变已经变成斜坡，用时只多 0.8%，见[与时间最优轨迹的对比](#vs-time-optimal)中的图。权重越大，加速度离约束边界越远，用时也越长。
- **只有热能、没有时间时，轨迹会非常慢。** 去掉 `Time` 后，本例的终端时间约 3950 s：按 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算时，走得越慢，热能越小。有重力等需要持续出力的因素时，只优化热能也有确定的用时（见[只优化热能为什么不会无限慢](../examples/torque-thermal.md#gravity)），但同样偏慢。所以热能耗散和力矩全变分一般都要与时间一起使用。

!!! warning "COPP2-SOCP 暂不要使用力矩全变分"
    在 v0.2.3 中，COPP2-SOCP 的 `TotalVariationTorque` 目标计算有误，会把轨迹明显拖慢：本例只加一项权重为 $10^{-5}$ 的力矩全变分，终端时间就从 2.337 s 增加到 3.233 s。二阶问题需要更平缓的轨迹时，用热能耗散；需要力矩全变分时，改用 COPP3-SOCP。

## COPP3-SOCP 的用法 { #copp3 }

COPP3-SOCP 的求解流程与 TOPP3-SOCP 相同（见[三阶工作流](third-order.md)）：先以 TOPP2-RA 的结果为参考曲线线性化并求解，再以上一次结果的 $a$、$b$ 为参考曲线重新线性化，迭代几次。区别只是问题中多一个目标列表。结果也是包含 $a$、$b$ 的 profile，时间重建和输出用三阶的函数。

下面求解“时间 + 0.01 × 力矩全变分”，线性化 2 次。代码延续快速上手三阶部分的变量（`a_ra` 是 TOPP2-RA 的结果，`options` 是 Clarabel 的选项），以及上一节的归一化系数 `nu`。

=== "Rust"

    如果同一个文件中已经从 `copp2_socp` 导入了 `CoppObjective`，这里不要再导入：两者是同一个类型。

    ```rust
    use copp::solver::copp3_socp::{Copp3ProblemBuilder, CoppObjective, copp3_socp};

    let objectives_tv = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.01, &nu)];
    // 1st linearization: at the TOPP2-RA result
    let mut profile_tv = {
        let problem = Copp3ProblemBuilder::new(&mut robot, &objectives_tv, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    // 2nd linearization: at the previous result, a and b
    profile_tv = {
        let problem =
            Copp3ProblemBuilder::new(&mut robot, &objectives_tv, 0, &profile_tv.a, (0.0, 0.0), (0.0, 0.0))
                .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile_tv.b))
                .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    let (t_final_tv, t_s_tv) = s_to_t_topp3(&s, profile_tv.as_parts(), 0.0)?;
    ```

=== "Python"

    ```python
    objectives_tv = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.01, nu)]
    a_lin, b_lin = a_ra, None  # the 1st linearization is at the TOPP2-RA result
    for _ in range(2):
        problem = copp.solver.copp3_socp.Problem(
            robot,
            objectives_tv,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile_tv = copp.solver.copp3_socp.solve(problem, options)
        a_lin, b_lin = profile_tv.a, profile_tv.b
    t_final_tv, t_s_tv = copp.interpolation.s_to_t_topp3(s, profile_tv, 0.0)
    ```

=== "Matlab"

    ```matlab
    objectives_tv = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.01, nu)};
    a_lin = a_ra;  % the 1st linearization is at the TOPP2-RA result
    b_lin = [];
    for k = 1:2
        problem = copp.solver.copp3_socp.Problem(robot, objectives_tv, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile_tv = copp.solver.copp3_socp.solve(problem, options);
        a_lin = profile_tv.a;
        b_lin = profile_tv.b;
    end
    [t_final_tv, t_s_tv] = copp.interpolation.s_to_t_topp3(s, profile_tv);
    ```

=== "C++"

    构造函数的参数依次是：`Robot`、目标列表、$a$ 参考曲线、起始离散点、边界、起止静止段的最大区间数、$a$ 的下限保护值、$b$ 参考曲线（为空时直接线性化）。`boundary` 沿用快速上手中的变量，起止都是静止。

    ```cpp
    const std::vector<copp::Objective> objectives_tv = {copp::objective::Time(1.0),
                                                        copp::objective::TotalVariationTorque(0.01, nu)};
    std::vector<double> a_lin = a_ra, b_lin;  // the 1st linearization is at the TOPP2-RA result
    copp::Profile3rd profile_tv;
    for (int k = 0; k < 2; ++k)
    {
        copp::solver::copp3_socp::Problem copp3_problem{
            robot, objectives_tv, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile_tv = copp::solver::copp3_socp::solve(copp3_problem, options);
        a_lin = profile_tv.a;
        b_lin = profile_tv.b;
    }
    const auto time_tv = copp::interpolation::s_to_t_topp3(s, profile_tv, 0.0);
    ```

=== "C"

    `empty` 是上一节的空切片，`next` 沿用快速上手中的变量。

    ```c
    const struct CoppObjective objectives_tv[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.01, empty, empty, (struct CoppSliceF64){nu, DIM}},
    };
    struct Copp3Problem copp3_problem = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len}, /* the 1st linearization is at the TOPP2-RA result */
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
        objectives_tv,
        2,
    };
    struct CoppProfile3rd profile_tv = {0};
    for (int k = 0; k < 2; ++k)
    {
        CHECK(copp3_socp(copp3_problem, options, &next));
        copp_profile_3rd_free(profile_tv);
        profile_tv = next;
        next = (struct CoppProfile3rd){0};
        copp3_problem.a_linearization = (struct CoppSliceF64){profile_tv.a.data, profile_tv.a.len};
        copp3_problem.b_linearization = (struct CoppSliceF64){profile_tv.b.data, profile_tv.b.len};
    }
    double t_final_tv = 0.0;
    struct CoppVecF64 t_s_tv = {0};
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){profile_tv.a.data, profile_tv.a.len},
                          (struct CoppSliceF64){profile_tv.b.data, profile_tv.b.len},
                          profile_tv.num_stationary_start,
                          profile_tv.num_stationary_end,
                          0.0,
                          &t_final_tv,
                          &t_s_tv));
    copp_vec_f64_free(t_s_tv);
    copp_profile_3rd_free(profile_tv);
    ```

TOPP3-SOCP 线性化 2 次的终端时间是 2.6688 s；加入力矩全变分后为 2.6693 s，只多 0.02%，而加加速度不再来回切换，见[与时间最优轨迹的对比](#vs-time-optimal)中的图。COPP3-SOCP 每次线性化约 0.15 s，与 TOPP3-SOCP 的约 0.11 s 相近。

## 权重的选取 { #weights }

- **时间的权重取 1，只调其他项。** 所有权重乘以同一个正数，最优解不变，起作用的只是它们之间的比值。
- **先定归一化系数，再调权重。** 按上面的取法，$\nu_j\tau_j$ 是力矩占上限的比例，热能耗散的单位是秒（相当于以上限力矩持续出力的时间），可以直接与终端时间比较。按电机参数折算成焦耳的取法见[权重与归一化系数怎么取](../examples/torque-thermal.md#weights)。
- **按 10 倍的间隔试几个权重。** 例如 0.01、0.1、1、10，各求一次，看终端时间增加多少、关心的量（热能、力矩峰值、加加速度的切换）改善多少，再取满足要求的最小权重。上面热能的例子中，权重从 0.1 增加到 1，用时的增加从 0.8% 变为 31%。
- **权重太小可能完全不起作用**，三阶问题尤其如此。本例的 COPP3-SOCP 中，热能的权重取 0.1 及以下时，结果与 TOPP3-SOCP 相同；取 0.5 时用时多 7%；取 1 时用时多 23%，热能少 54%。看不到变化时，继续增大权重。
- **路径、约束或归一化系数改变后，重新试算。** 各项的大小与路径长度、机型有关，在一条路径上选好的权重，不一定适合另一条路径。

## 线性目标 { #linear }

线性目标 $\int(\alpha a+\beta b)\,\mathrm{d}s$ 中的 $\alpha$、$\beta$ 逐点给出，用来表达对某些区段速度的偏好。目标是求最小值，所以 $\alpha>0$ 的区段倾向于让 $a$ 变小，即走得更慢。

- **长度。** `alpha` 每个离散点一个值；`beta` 在 COPP2-SOCP 中每个区间一个值（共 $N$ 个），在 COPP3-SOCP 中每个离散点一个值（共 $N+1$ 个）。长度不对时报错。
- **离散后是逐点求和，不乘区间长度**，即 $\sum_k\alpha_k a_k+\sum_k\beta_k b_k$。要近似上面的积分，取 $\alpha_k=\alpha(s_k)\,\Delta s$（$\Delta s$ 是区间长度，$\beta$ 同理）。否则离散点越密，这一项的作用越大：在下面例子的区段上取 $\alpha_k=1$，1001 个离散点时终端时间是 4.52 s，2001 个离散点时变为 5.20 s。
- **`beta` 一般取 0。** 由 $\mathrm{d}a/\mathrm{d}s=2b$，常数 $\beta$ 在一个区段上的积分只取决于区段两端 $a$ 的差，很少需要。

下面让快速上手的轨迹在 $s\in[0.4,0.6]$ 上放慢：在这一段取 $\alpha_k=c\,\Delta s$，$c=10$，其余为 0。代码的写法和导入与 [COPP2-SOCP 的用法](#copp2)相同。

=== "Rust"

    ```rust
    let c = 10.0; // penalty per unit of a and of s
    let ds = s[1] - s[0]; // uniform grid
    let alpha: Vec<f64> = s.iter().map(|&sk| if (0.4..=0.6).contains(&sk) { c * ds } else { 0.0 }).collect();
    let beta = vec![0.0; n - 1]; // COPP2: one value per interval
    let objectives_slow = [CoppObjective::Time(1.0), CoppObjective::Linear(1.0, &alpha, &beta)];
    let a_slow = {
        let problem = Copp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0), &objectives_slow).build()?;
        copp2_socp(&problem, &ClarabelOptionsBuilder::new().build()?)?
    };
    ```

=== "Python"

    ```python
    c = 10.0                                            # penalty per unit of a and of s
    slow = (s >= 0.4) & (s <= 0.6)                      # the region to slow down in
    alpha = np.where(slow, c * (s[1] - s[0]), 0.0)      # one value per station, times the interval length
    beta = np.zeros(n - 1)                              # COPP2: one value per interval
    objectives_slow = [copp.objective.Time(1.0), copp.objective.Linear(1.0, alpha, beta)]
    problem = copp.solver.copp2_socp.Problem(
        robot, objectives_slow, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
    )
    a_slow = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())
    ```

=== "Matlab"

    ```matlab
    c = 10;                                     % penalty per unit of a and of s
    slow = s >= 0.4 & s <= 0.6;                 % the region to slow down in
    alpha = c * (s(2) - s(1)) * double(slow);   % one value per station, times the interval length
    beta = zeros(n - 1, 1);                     % COPP2: one value per interval
    objectives_slow = {copp.objective.time(1.0), copp.objective.linear(1.0, alpha, beta)};
    problem = copp.solver.copp2_socp.Problem(robot, objectives_slow, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_slow = copp.solver.copp2_socp.solve(problem);
    ```

=== "C++"

    ```cpp
    const double c = 10.0;              // penalty per unit of a and of s
    std::vector<double> alpha(n, 0.0);  // one value per station
    for (std::size_t k = 0; k < n; ++k)
    {
        if (s[k] >= 0.4 && s[k] <= 0.6)
        {
            alpha[k] = c * (s[1] - s[0]);  // times the interval length
        }
    }
    const std::vector<double> beta(n - 1, 0.0);  // COPP2: one value per interval
    copp::solver::copp2_socp::Problem slow_problem{
        robot,
        {copp::objective::Time(1.0), copp::objective::Linear(1.0, alpha, beta)},
        copp::IndexInterval{0, n - 1},
        copp::Boundary2{0.0, 0.0}};
    const auto a_slow = copp::solver::copp2_socp::solve(slow_problem);
    ```

=== "C"

    `empty` 和 `copp2_options` 沿用 [COPP2-SOCP 的用法](#copp2)中的变量。

    ```c
    const double c = 10.0;                     /* penalty per unit of a and of s */
    double alpha[NUM_S] = {0}, beta[NUM_S - 1] = {0}; /* COPP2: alpha per station, beta per interval */
    for (size_t k = 0; k < NUM_S; ++k)
    {
        if (s[k] >= 0.4 && s[k] <= 0.6)
        {
            alpha[k] = c * (s[1] - s[0]); /* times the interval length */
        }
    }
    const struct CoppObjective objectives_slow[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_LINEAR,
         1.0,
         (struct CoppSliceF64){alpha, NUM_S},
         (struct CoppSliceF64){beta, NUM_S - 1},
         empty},
    };
    struct Copp2Problem slow_problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives_slow, 2};
    struct CoppVecF64 a_slow = {0};
    CHECK(copp2_socp(slow_problem, copp2_options, &a_slow));
    copp_vec_f64_free(a_slow);
    ```

终端时间从 2.337 s 增加到 2.427 s（+3.8%），这一段的 $a$ 原为 0.14～0.30，现在大多在 0.14 左右。在约束不起作用的地方，$t_\text{f}+c\int a\,\mathrm{d}s$ 在 $a=(2c)^{-2/3}$ 处最小，$c=10$ 时为 0.136，与结果一致。

- **由目标速度定 $c$。** 想让这一段的 $\dot{s}$ 约为 $v$（与关节速度的换算见[边界条件](boundary.md#meaning)），取 $c=1/(2v^3)$。$c=100$ 时 $a$ 降到约 0.03，用时多 32%；$c=1$ 时 $(2c)^{-2/3}=0.63$，比时间最优解在这一段的 $a$ 还大，结果不变。
- **线性目标只是偏好。** 它让这一段倾向于更慢，但不保证速度不超过某个值。必须限速时，只在这一段上添加速度约束（见[非对称约束与分段约束](constraints.md#asymmetric-piecewise)），用 TOPP2-RA 求解即可。

## 与时间最优轨迹的对比 { #vs-time-optimal }

下图是快速上手的例子中第 2 轴的加速度（二阶）和加加速度（三阶），虚线是约束。

<figure markdown="span">
  ![上：二阶时间最优与加入热能后的第 2 轴加速度；下：三阶时间最优与加入力矩全变分后的第 2 轴加加速度](../assets/images/guide/convex-compare.svg)
</figure>

- **时间最优轨迹贴着约束走。** 二阶时间最优轨迹（TOPP2-RA）的加速度在上限、下限之间直接跳变。三阶时间最优轨迹（TOPP3-SOCP）的加速度连续，但加加速度在一些区段（例如 0.8～1.3 s）快速来回切换。
- **加入很小的一项就能改善。** 二阶加入权重 0.1 的热能，跳变变成斜坡，用时多 0.8%；三阶加入权重 0.01 的力矩全变分，来回切换消失，用时只多 0.02%。权重再大，轨迹整体离开约束边界，更平缓，用时也明显增加：热能权重取 1 时用时多 31%。
- **计算更慢。** COPP2-SOCP 求解一次约 0.1 s，是 TOPP2-RA 的数百倍；COPP3-SOCP 每次线性化的耗时与 TOPP3-SOCP 相近。在线规划用 TOPP2-RA；需要一般凸目标时，一般离线求解。各求解器的取舍见[选择求解器](choose-solver.md#objective)。
- **核验方法相同。** 结果在离散点上满足的约束与时间最优求解器相同，同样按[结果核验](verify.md)检查。

更多例子：[力矩约束与热能目标](../examples/torque-thermal.md)在带逆动力学的二连杆机械臂上加入热能耗散；[二阶与三阶对比](../examples/second-vs-third.md#step-5)在七轴机械臂上用力矩全变分抑制加加速度的来回切换。
