# 二阶与三阶对比

同一条 7 关节路径，先用 TOPP2-RA 求二阶轨迹，再加上加加速度约束，求三阶轨迹，并把加加速度上限从宽松逐步收紧。本页回答四个问题：

- 加了加加速度约束，用时增加多少；
- 三阶问题要线性化几次；
- TOPP3-SOCP 和 TOPP3-LP 怎么选；
- 三阶时间最优轨迹的加加速度来回切换，怎样抑制。

三阶问题为什么要线性化、怎样迭代，见快速上手的[三阶轨迹](../get-started/quickstart.md#third-order)，本页不再重复。完整程序见[完整代码](#full-code)。

## 问题设置 { #setup }

一台 7 关节机械臂从静止出发，经过 10 个关节空间路径点后停下。为了让五种语言生成同一条路径，路径点由一个公式给出：

$$
q_{k,j}=0.5\sin\left(1.9k+2.7j+0.37kj\right),\qquad k=0,\dots,9,\quad j=0,\dots,6,
$$

其中 $k$ 是路径点的序号，$j$ 是关节的序号（都从 0 开始），单位为 rad。各关节角都在 $\pm 0.5\ \text{rad}$ 之内，看起来接近随机。

各关节的约束相同，上下限对称：

| 约束                 | 上限                       |
| -------------------- | -------------------------- |
| 速度                 | 2 rad/s                    |
| 加速度 $A$           | 10 rad/s²                  |
| 加加速度 $J$（三阶） | 1000、100、10 rad/s³ 三档 |

加加速度上限的大小可以换算成时间来理解：加速度的变化率不超过 $J$，所以加速度从 0 升到上限 $A$ 至少需要 $A/J$ 的时间。上面三档分别是 10 ms、0.1 s 和 1 s。二阶轨迹的加速度可以跳变，相当于 $J=\infty$。按 1 ms 差分估计，本例二阶轨迹的加加速度峰值超过 4000 rad/s³。

## 第 1 步：由公式生成路径点 { #step-1 }

=== "Rust"

    `DMatrix::from_fn` 按（行，列）即（关节，路径点）逐个填入，每列是一个路径点。需要在 `Cargo.toml` 中加入 `nalgebra = "0.35"`。

    ```rust
    // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    let waypoints = DMatrix::from_fn(DIM, NUM_WAYPOINTS, |j, k| {
        let (j, k) = (j as f64, k as f64); // joint index, waypoint index
        0.5 * (1.9 * k + 2.7 * j + 0.37 * k * j).sin()
    }); // one waypoint per column
    let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;
    ```

=== "Python"

    `waypoints` 的每行是一个路径点。

    ```python
    # Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    dim, num_waypoints = 7, 10
    k = np.arange(num_waypoints)[:, None]  # waypoint index
    j = np.arange(dim)[None, :]  # joint index
    waypoints = 0.5 * np.sin(1.9 * k + 2.7 * j + 0.37 * k * j)  # one waypoint per row
    path = copp.Path.from_waypoints_interpolating(waypoints)
    ```

=== "Matlab"

    `ndgrid` 生成关节序号和路径点序号的网格，`waypoints` 的每列是一个路径点。

    ```matlab
    % Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    dim = 7;
    num_waypoints = 10;
    [j, k] = ndgrid(0:dim-1, 0:num_waypoints-1);   % joint index, waypoint index
    waypoints = 0.5 * sin(1.9 * k + 2.7 * j + 0.37 * k .* j);   % one waypoint per column
    path = copp.Path.from_waypoints_interpolating(waypoints);
    ```

=== "C++"

    ```cpp
    // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
    std::vector<double> waypoints(dim * num_waypoints); // column-major, one waypoint per column
    for (std::size_t k = 0; k < num_waypoints; ++k)     // waypoint index
    {
        for (std::size_t j = 0; j < dim; ++j) // joint index
        {
            const double kd = static_cast<double>(k), jd = static_cast<double>(j);
            waypoints[j + k * dim] = 0.5 * std::sin(1.9 * kd + 2.7 * jd + 0.37 * kd * jd);
        }
    }
    auto path = copp::Path::from_waypoints_interpolating(
        copp::MatrixView::column_major(waypoints.data(), dim, num_waypoints));
    ```

=== "C"

    ```c
    /* Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path */
    double waypoints[DIM * NUM_WAYPOINTS]; /* column-major, one waypoint per column */
    for (size_t k = 0; k < NUM_WAYPOINTS; ++k) /* waypoint index */
    {
        for (size_t j = 0; j < DIM; ++j) /* joint index */
        {
            waypoints[j + k * DIM] = 0.5 * sin(1.9 * (double)k + 2.7 * (double)j + 0.37 * (double)(k * j));
        }
    }
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));
    ```

## 第 2 步：构造 Robot，求解 TOPP2-RA { #step-2 }

后面要用不同的加加速度上限反复构造 `Robot`，所以写成一个函数：总是加上速度、加速度约束，给了加加速度上限时再加上加加速度约束。然后不加加加速度约束，求解 TOPP2-RA，得到二阶轨迹；它的 $a(s)$ 在第 3 步还要用作线性化的参考曲线。

=== "Rust"

    `jerk` 为 `None` 时不加加加速度约束。

    ```rust
    // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    fn build_robot(path: &Path, s: &[f64], jerk: Option<f64>) -> Result<Robot<usize>, CoppError> {
        let mut robot = Robot::with_capacity(DIM, N);
        robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
        robot
            .with_axial_velocity((&[VEL_MAX; DIM][..], N), (&[-VEL_MAX; DIM][..], N), 0)?
            .with_axial_acceleration((&[ACC_MAX; DIM][..], N), (&[-ACC_MAX; DIM][..], N), 0)?;
        if let Some(jerk) = jerk {
            robot.with_axial_jerk((&[jerk; DIM][..], N), (&[-jerk; DIM][..], N), 0)?;
        }
        Ok(robot)
    }

    let robot2 = build_robot(&path, &s, None)?;
    let problem2 = Topp2ProblemBuilder::new(&robot2, (0, N - 1), (0.0, 0.0)).build()?;
    let a_ra = topp2_ra(&problem2, &ReachSet2OptionsBuilder::new().build()?)?;
    let (t_final2, _) = s_to_t_topp2(&s, &a_ra, 0.0)?;
    println!("TOPP2-RA: t_f = {t_final2:.3} s");
    ```

=== "Python"

    `jerk` 为 `None` 时不加加加速度约束。

    ```python
    # Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    def build_robot(jerk=None):
        robot = copp.Robot(dim, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
        if jerk is not None:
            jerk_max = np.full(dim, jerk)
            robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
        return robot


    robot2 = build_robot()
    problem2 = copp.solver.topp2_ra.Problem(
        robot2.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
    )
    a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options())
    t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    print(f"TOPP2-RA: t_f = {t_final2:.3f} s")
    ```

=== "Matlab"

    `jerk` 为 `[]` 时不加加加速度约束。函数写在脚本末尾。

    ```matlab
    robot2 = build_robot(path, s, vel_max, acc_max, []);
    problem2 = copp.solver.topp2_ra.Problem(robot2, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options());
    t_final2 = copp.interpolation.s_to_t_topp2(s, a_ra);
    fprintf("TOPP2-RA: t_f = %.3f s\n", t_final2);

    % Step 2: velocity and acceleration limits; jerk limits only when jerk is not empty
    function robot = build_robot(path, s, vel, acc, jerk)
        robot = copp.Robot(numel(vel), Capacity=numel(s));
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        robot.add_velocity_limits(vel, -vel);
        robot.add_acceleration_limits(acc, -acc);
        if ~isempty(jerk)
            jerk_max = jerk * ones(numel(vel), 1);
            robot.add_jerk_limits(jerk_max, -jerk_max);
        end
    end
    ```

=== "C++"

    `jerk` 为 `std::nullopt` 时不加加加速度约束。

    ```cpp
    // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
    copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s, std::optional<double> jerk)
    {
        copp::Robot robot(dim, n);
        robot.append_s(s).set_q_from_path_3rd(path, 0, n);
        robot.add_velocity_limits(std::vector<double>(dim, vel_max), std::vector<double>(dim, -vel_max), 0, n)
            .add_acceleration_limits(std::vector<double>(dim, acc_max), std::vector<double>(dim, -acc_max), 0, n);
        if (jerk)
        {
            robot.add_jerk_limits(std::vector<double>(dim, *jerk), std::vector<double>(dim, -*jerk), 0, n);
        }
        return robot;
    }

    copp::Robot robot2 = build_robot(path, s, std::nullopt);
    copp::solver::topp2_ra::Problem problem2{robot2.constraints(), copp::IndexInterval{0, n - 1},
                                             copp::Boundary2{0.0, 0.0}};
    auto a_ra = copp::solver::topp2_ra::solve(problem2);
    const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0).t_final;
    std::printf("TOPP2-RA: t_f = %.3f s\n", t_final2);
    ```

=== "C"

    `jerk` 不大于 0 时不加加加速度约束。

    ```c
    /* Step 2: velocity and acceleration limits; jerk limits only when jerk > 0 */
    static void fill_limits(double value, double upper[DIM], double lower[DIM])
    {
        for (size_t j = 0; j < DIM; ++j)
        {
            upper[j] = value;
            lower[j] = -value;
        }
    }

    static enum CoppStatus build_robot(const struct CoppPath *path, const double *s, double jerk,
                                       struct CoppRobot **out)
    {
        double upper[DIM], lower[DIM];
        struct CoppRobot *robot = NULL;
        enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
        if (status == COPP_STATUS_OK)
            status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
        if (status == COPP_STATUS_OK)
            status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
        fill_limits(VEL_MAX, upper, lower);
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        fill_limits(ACC_MAX, upper, lower);
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        if (jerk > 0.0)
        {
            fill_limits(jerk, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_jerk_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
        }
        if (status != COPP_STATUS_OK)
        {
            copp_robot_free(robot);
            return status;
        }
        *out = robot;
        return COPP_STATUS_OK;
    }

    CHECK(build_robot(path, s, 0.0, &robot2));
    struct Topp2RaOptions options2;
    CHECK(topp2_ra_default_options(&options2));
    struct Topp2Problem problem2 = {robot2, 0, NUM_S - 1, 0.0, 0.0};
    CHECK(topp2_ra(problem2, options2, &a_ra));
    double t_final2 = 0.0;
    CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){a_ra.data, a_ra.len},
                          0.0,
                          &t_final2,
                          &t_s2));
    printf("TOPP2-RA: t_f = %.3f s\n", t_final2);
    ```

二阶轨迹用时 $t_\text{f}=6.049\ \text{s}$。TOPP2-RA 求解一次约 0.5 ms。

## 第 3 步：把三阶求解写成函数 { #step-3 }

把快速上手中“线性化、求解，再线性化、再求解”的过程写成一个函数，求解器作为参数传入，每次求解后记下终端时间：

- 第 1 次以 TOPP2-RA 的 $a(s)$ 为参考曲线，直接线性化；
- 从第 2 次起，传入上一次解出的 $a$ 和 $b$，用自适应线性化。

TOPP3-SOCP 和 TOPP3-LP 使用同一种问题描述（`Problem`），只是求解函数不同，所以同一个函数可以调用这两种求解器。

=== "Rust"

    求解器的类型是函数指针 `Topp3Solver`，`topp3_socp` 和 `topp3_lp` 都可以传入。

    ```rust
    // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    type Topp3Solver = fn(&Topp3Problem, &ClarabelOptions) -> Result<Topp3Profile, CoppError>;

    fn solve_topp3(
        robot: &mut Robot<usize>,
        s: &[f64],
        a_ra: &[f64],
        solver: Topp3Solver,
        num_iterations: usize,
    ) -> Result<Vec<f64>, CoppError> {
        let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
        let mut t_finals = Vec::with_capacity(num_iterations);
        let mut previous: Option<Topp3Profile> = None;
        for _ in 0..num_iterations {
            let profile = {
                // Direct linearization on the first solve, adaptive from the second
                let (a_lin, mode) = match &previous {
                    None => (a_ra, LinearizationModeTopp3::Direct),
                    Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                };
                let problem = Topp3ProblemBuilder::new(robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(mode)
                    .build_with_linearization()?;
                solver(&problem, &options)?
            };
            t_finals.push(s_to_t_topp3(s, profile.as_parts(), 0.0)?.0);
            previous = Some(profile);
        }
        Ok(t_finals)
    }
    ```

=== "Python"

    `solver` 是模块 `copp.solver.topp3_socp` 或 `copp.solver.topp3_lp`，两者都提供 `Options`、`Problem` 和 `solve`。`b_linearization=None` 表示直接线性化。

    ```python
    # Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    def solve_topp3(robot, solver, num_iterations):
        options = solver.Options(allow_almost_solved=True)
        a_lin, b_lin, t_finals = a_ra, None, []
        for _ in range(num_iterations):
            problem = solver.Problem(
                robot.constraints,
                a_lin,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=b_lin,  # None on the first solve, adaptive from the second
            )
            profile = solver.solve(problem, options)
            t_finals.append(copp.interpolation.s_to_t_topp3(s, profile, 0.0)[0])
            a_lin, b_lin = profile.a, profile.b
        return t_finals
    ```

=== "Matlab"

    `solve` 是函数句柄 `@copp.solver.topp3_socp.solve` 或 `@copp.solver.topp3_lp.solve`。`copp.solver.topp3.Problem` 是两种求解器共用的问题描述，`b_linearization=[]` 表示直接线性化。

    ```matlab
    % Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    function t_finals = solve_topp3(robot, s, a_ra, solve, num_iterations)
        a_lin = a_ra;
        b_lin = [];   % empty: direct linearization on the first solve
        t_finals = zeros(1, num_iterations);
        for i = 1:num_iterations
            problem = copp.solver.topp3.Problem(robot, a_lin, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
            profile = solve(problem);   % default options; allow_almost_solved is true
            t_finals(i) = copp.interpolation.s_to_t_topp3(s, profile);
            a_lin = profile.a;
            b_lin = profile.b;   % adaptive linearization from the second solve
        end
    end
    ```

=== "C++"

    求解器的类型是函数指针 `Topp3Solver`，用它接收 `topp3_socp::solve` 或 `topp3_lp::solve` 时会自动选中对应的重载。`b_lin` 为空表示直接线性化。

    ```cpp
    // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
    using Topp3Solver = copp::Profile3rd (*)(const copp::solver::topp3::Problem &, const copp::clarabel::Options &);

    std::vector<double> solve_topp3(copp::Robot &robot, const std::vector<double> &s,
                                    const std::vector<double> &a_ra, Topp3Solver solver, int num_iterations)
    {
        copp::clarabel::Options options;
        options.allow_almost_solved = true;
        const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
        std::vector<double> a_lin = a_ra, b_lin; // empty b_lin: direct linearization on the first solve
        std::vector<double> t_finals;
        for (int i = 0; i < num_iterations; ++i)
        {
            copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
            auto profile = solver(problem, options);
            t_finals.push_back(copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final);
            a_lin = profile.a;
            b_lin = profile.b; // adaptive linearization from the second solve
        }
        return t_finals;
    }
    ```

=== "C"

    求解器的类型是函数指针 `Topp3Solver`，`topp3_socp` 和 `topp3_lp` 都可以传入。`b_linearization` 为空表示直接线性化。

    ```c
    /* Step 3: linearize num_iterations times with the given solver, write t_f after each solve */
    typedef enum CoppStatus (*Topp3Solver)(struct Topp3Problem, struct CoppClarabelOptions,
                                           struct CoppProfile3rd *);

    static enum CoppStatus solve_topp3(struct CoppRobot *robot, const double *s, struct CoppVecF64 a_ra,
                                       Topp3Solver solver, size_t num_iterations, double *t_finals)
    {
        struct CoppClarabelOptions options;
        struct CoppProfile3rd profile = {0}, next = {0};
        struct CoppVecF64 t_s = {0};
        enum CoppStatus status = copp_clarabel_default_options(&options);
        options.allow_almost_solved = true;
        struct Topp3Problem problem = {
            robot,
            0,
            (struct CoppSliceF64){a_ra.data, a_ra.len},
            0.0, 0.0, /* a_start, a_final */
            0.0, 0.0, /* b_start, b_final */
            1, 1,     /* num_stationary_max_start, num_stationary_max_end */
            1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
        };
        for (size_t i = 0; i < num_iterations && status == COPP_STATUS_OK; ++i)
        {
            status = solver(problem, options, &next);
            if (status != COPP_STATUS_OK)
                break;
            copp_profile_3rd_free(profile);
            profile = next;
            next = (struct CoppProfile3rd){0};
            copp_vec_f64_free(t_s);
            t_s = (struct CoppVecF64){0};
            status = copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                     (struct CoppSliceF64){profile.a.data, profile.a.len},
                                     (struct CoppSliceF64){profile.b.data, profile.b.len},
                                     profile.num_stationary_start,
                                     profile.num_stationary_end,
                                     0.0,
                                     &t_finals[i],
                                     &t_s);
            /* adaptive linearization from the second solve */
            problem.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
            problem.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        }
        copp_vec_f64_free(t_s);
        copp_profile_3rd_free(profile);
        return status;
    }
    ```

## 第 4 步：收紧加加速度上限，比较两种求解器 { #step-4 }

对 1000、100、10 rad/s³ 三档加加速度上限，分别用 TOPP3-SOCP 和 TOPP3-LP 各线性化 3 次，记下终端时间和计算时间。

=== "Rust"

    ```rust
    // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    let solvers: [(&str, Topp3Solver); 2] = [("TOPP3-SOCP", topp3_socp), ("TOPP3-LP", topp3_lp)];
    for jerk in [1000.0, 100.0, 10.0] {
        let mut robot = build_robot(&path, &s, Some(jerk))?;
        for (name, solver) in solvers {
            let start = Instant::now();
            let t_finals = solve_topp3(&mut robot, &s, &a_ra, solver, 3)?;
            let elapsed_ms = 1e3 * start.elapsed().as_secs_f64();
            let increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            let t_text: Vec<String> = t_finals.iter().map(|t| format!("{t:.3}")).collect();
            println!(
                "jerk_max = {jerk:4.0}: {name:<10} t_f = {} s ({increase:+.1} %), {elapsed_ms:.0} ms",
                t_text.join(" / ")
            );
        }
    }
    ```

=== "Python"

    ```python
    # Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    solvers = [("TOPP3-SOCP", copp.solver.topp3_socp), ("TOPP3-LP", copp.solver.topp3_lp)]
    for jerk in [1000.0, 100.0, 10.0]:
        robot = build_robot(jerk)
        for name, solver in solvers:
            start = time.perf_counter()
            t_finals = solve_topp3(robot, solver, 3)
            elapsed_ms = 1e3 * (time.perf_counter() - start)
            increase = 100.0 * (t_finals[-1] / t_final2 - 1.0)
            print(
                f"jerk_max = {jerk:4.0f}: {name:<10} t_f = "
                + " / ".join(f"{t:.3f}" for t in t_finals)
                + f" s ({increase:+.1f} %), {elapsed_ms:.0f} ms"
            )
    ```

=== "Matlab"

    ```matlab
    % Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    solvers = {"TOPP3-SOCP", @copp.solver.topp3_socp.solve; "TOPP3-LP", @copp.solver.topp3_lp.solve};
    for jerk = [1000, 100, 10]
        robot = build_robot(path, s, vel_max, acc_max, jerk);
        for m = 1:size(solvers, 1)
            tic;
            t_finals = solve_topp3(robot, s, a_ra, solvers{m, 2}, 3);
            elapsed_ms = 1e3 * toc;
            increase = 100 * (t_finals(end) / t_final2 - 1);
            fprintf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", ...
                jerk, solvers{m, 1}, t_finals, increase, elapsed_ms);
        end
    end
    ```

=== "C++"

    ```cpp
    // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
    const struct
    {
        const char *name;
        Topp3Solver solve;
    } solvers[] = {{"TOPP3-SOCP", copp::solver::topp3_socp::solve}, {"TOPP3-LP", copp::solver::topp3_lp::solve}};
    for (double jerk : {1000.0, 100.0, 10.0})
    {
        copp::Robot robot = build_robot(path, s, jerk);
        for (const auto &solver : solvers)
        {
            const auto start = std::chrono::steady_clock::now();
            auto t_finals = solve_topp3(robot, s, a_ra, solver.solve, 3);
            const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
            const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            std::printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerk,
                        solver.name, t_finals[0], t_finals[1], t_finals[2], increase, elapsed.count());
        }
    }
    ```

=== "C"

    ```c
    /* Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each */
    const char *names[2] = {"TOPP3-SOCP", "TOPP3-LP"};
    const Topp3Solver solvers[2] = {topp3_socp, topp3_lp};
    const double jerks[3] = {1000.0, 100.0, 10.0};
    for (size_t i = 0; i < 3; ++i)
    {
        CHECK(build_robot(path, s, jerks[i], &robot));
        for (size_t m = 0; m < 2; ++m)
        {
            double t_finals[3];
            const double start = wall_ms();
            CHECK(solve_topp3(robot, s, a_ra, solvers[m], 3, t_finals));
            const double elapsed_ms = wall_ms() - start;
            const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
            printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerks[i],
                   names[m], t_finals[0], t_finals[1], t_finals[2], increase, elapsed_ms);
        }
        copp_robot_free(robot);
        robot = NULL;
    }
    ```

两种求解器给出的终端时间在小数点后三位上完全相同：

| 加加速度上限 $J$ (rad/s³) | $A/J$  | 线性化 1 次 | 2 次    | 3 次    | 比二阶多用 |
| ------------------------: | -----: | ----------: | ------: | ------: | ---------: |
|                      1000 |  10 ms |     6.082 s | 6.071 s | 6.069 s |       0.3% |
|                       100 |  0.1 s |     6.347 s | 6.230 s | 6.211 s |       2.7% |
|                        10 |    1 s |    11.526 s | 9.971 s | 9.851 s |      62.9% |

## 第 5 步：抑制加加速度的来回切换 { #step-5 }

第 4 步得到的三阶轨迹中，加加速度在一些区段会在正负之间快速来回切换（见[结果](#results)中的图），这在时间最优解中很常见。改用 COPP3-SOCP，在用时之外再加一项很小的 `TotalVariationTorque` 目标，就可以抑制：

$$
\min\quad t_\text{f}+w\sum_{j}\nu_j\sum_{k}\bigl|\tau_j(s_{k+1})-\tau_j(s_k)\bigr|.
$$

本例没有设置逆动力学，COPP 按 $\boldsymbol{\tau}=\ddot{\boldsymbol{q}}$ 计算力矩，所以第二项就是各关节加速度沿路径的总变化量：加加速度每来回切换一次，加速度就多一次起伏，这一项随之增大。这里取 $\nu_j=1/A$、$w=0.001$，加加速度上限取 $J=100$。COPP3-SOCP 的问题描述比 TOPP3 多一个目标函数列表，并且要传入 `Robot` 本身而不是它的约束，因为力矩类目标要用到 `Robot` 的动力学模型；线性化和迭代的写法与第 3 步相同。

=== "Rust"

    目标函数是 `CoppObjective` 的数组。

    ```rust
    // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    let mut robot = build_robot(&path, &s, Some(100.0))?;
    let normalize = [1.0 / ACC_MAX; DIM];
    let objectives = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.001, &normalize)];
    let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
    let mut profile = {
        let problem = Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        copp3_socp(&problem, &options)?
    };
    for _ in 1..3 {
        profile = {
            let problem =
                Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                    .build_with_linearization()?;
            copp3_socp(&problem, &options)?
        };
    }
    let (t_final, _) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
    let increase = 100.0 * (t_final / t_final2 - 1.0);
    println!("jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3} s ({increase:+.1} %)");
    ```

=== "Python"

    ```python
    # Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    robot = build_robot(100.0)
    objectives = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.001, 1.0 / acc_max)]
    options = copp.solver.copp3_socp.Options(allow_almost_solved=True)
    a_lin, b_lin = a_ra, None
    for _ in range(3):
        problem = copp.solver.copp3_socp.Problem(
            robot,
            objectives,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile = copp.solver.copp3_socp.solve(problem, options)
        a_lin, b_lin = profile.a, profile.b
    t_final, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
    increase = 100.0 * (t_final / t_final2 - 1.0)
    print(f"jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3f} s ({increase:+.1f} %)")
    ```

=== "Matlab"

    目标函数放在 cell 数组中。

    ```matlab
    % Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    robot = build_robot(path, s, vel_max, acc_max, 100);
    objectives = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.001, 1 ./ acc_max)};
    a_lin = a_ra;
    b_lin = [];
    for i = 1:3
        problem = copp.solver.copp3_socp.Problem(robot, objectives, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile = copp.solver.copp3_socp.solve(problem);
        a_lin = profile.a;
        b_lin = profile.b;
    end
    t_final = copp.interpolation.s_to_t_topp3(s, profile);
    fprintf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", ...
        t_final, 100 * (t_final / t_final2 - 1));
    ```

=== "C++"

    ```cpp
    // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
    copp::Robot robot = build_robot(path, s, 100.0);
    const std::vector<double> normalize(dim, 1.0 / acc_max);
    const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                     copp::objective::TotalVariationTorque(0.001, normalize)};
    copp::clarabel::Options options;
    options.allow_almost_solved = true;
    const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
    std::vector<double> a_lin = a_ra, b_lin;
    copp::Profile3rd profile;
    for (int i = 0; i < 3; ++i)
    {
        copp::solver::copp3_socp::Problem problem{robot, objectives, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile = copp::solver::copp3_socp::solve(problem, options);
        a_lin = profile.a;
        b_lin = profile.b;
    }
    const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
    std::printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                100.0 * (t_final / t_final2 - 1.0));
    ```

=== "C"

    目标函数是 `struct CoppObjective` 的数组，用不到的字段填空切片。

    ```c
    /* Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq) */
    CHECK(build_robot(path, s, 100.0, &robot));
    double normalize[DIM];
    for (size_t j = 0; j < DIM; ++j)
    {
        normalize[j] = 1.0 / ACC_MAX;
    }
    const struct CoppSliceF64 empty = {NULL, 0};
    const struct CoppObjective objectives[2] = {
        {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
        {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.001, empty, empty, (struct CoppSliceF64){normalize, DIM}},
    };
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.allow_almost_solved = true;
    struct Copp3Problem problem3 = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len},
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
        objectives,
        2,
    };
    for (size_t i = 0; i < 3; ++i)
    {
        CHECK(copp3_socp(problem3, options, &next));
        copp_profile_3rd_free(profile);
        profile = next;
        next = (struct CoppProfile3rd){0};
        problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
        problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
    }
    double t_final = 0.0;
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                          profile.num_stationary_start,
                          profile.num_stationary_end,
                          0.0,
                          &t_final,
                          &t_s3));
    printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
           100.0 * (t_final / t_final2 - 1.0));
    ```

用时 6.212 s，比第 4 步 TOPP3-SOCP 的 6.211 s 只多 0.02%。

## 结果 { #results }

为了画出完整的曲线，下图用同样的程序把加加速度上限从 3 rad/s³ 扫到 1000 rad/s³，每档线性化 8 次，把第 8 次的结果作为收敛值（最后两次的终端时间相差不到 $10^{-6}$ s）。

<figure markdown="span">
  ![左：三阶比二阶多用的时间随加加速度上限的变化；右：线性化 1、2、3 次时比收敛值多用的时间](../assets/images/examples/second-vs-third/tradeoff.svg)
</figure>

- **$A/J$ 不超过 0.1 s 时，三阶只比二阶多用约 3%。** 每次加速度由一个值变到另一个值，三阶轨迹都要多花大约 $A/J$ 量级的时间爬坡；$A/J$ 远小于整段用时，代价就很小。
- **$A/J$ 接近 1 s 时，代价急剧增加**：$J=10$ 时多用 63%，$J=3$ 时多用 144%。这时加速度还没升到上限就要开始下降：$J=10$ 时，所有关节的加速度都不超过 5.2 rad/s²，加速度上限已经不起作用。
- **加加速度约束越紧，第 1 次线性化越保守。** $J=1000$ 时，第 1 次的结果只比收敛值多 0.2%；$J=10$ 时多 17%。第 1 次以 TOPP2-RA 的 $a(s)$ 为参考曲线，约束越紧，三阶解离二阶解越远，在二阶解处线性化就越保守。
- **第 2 次线性化就能追回大部分差距**：在整个扫描范围内，第 2 次与收敛值的差距都在 3% 以内，第 3 次都在 0.6% 以内。约束宽松时（$J\ge 300$）迭代 2 次即可，差距不到 0.12%；约束很紧时，多迭代一两次很划算。

下图是关节 4 在前 2.5 s 的加速度和加加速度，按 1 ms 插补序列差分得到。在二阶轨迹中，这个关节的加速度达到上限的时间最长。

<figure markdown="span">
  ![关节 4 的加速度与加加速度：二阶 TOPP2-RA、三阶 J=100 与 J=10](../assets/images/examples/second-vs-third/acceleration.svg)
</figure>

- 二阶轨迹的加速度在 $\pm 10\ \text{rad/s}^2$ 之间直接跳变。$J=100$ 的三阶轨迹以 100 rad/s³ 的斜率爬升，约 0.1 s 升到上限，其余部分与二阶轨迹基本一致。$J=10$ 的三阶轨迹整体慢得多，加速度始终没有达到上限。
- 三阶轨迹的加加速度都在上限之内。$J=100$ 时，有些区段（例如 0.3～0.45 s）的加加速度在正负之间快速来回切换。

下图是第 5 步的效果：同样 $J=100$，关节 4 在整段轨迹上的加加速度。

<figure markdown="span">
  ![关节 4 的加加速度：TOPP3-SOCP 与加了 TotalVariationTorque 的 COPP3-SOCP](../assets/images/examples/second-vs-third/smoothing.svg)
</figure>

- **加上 TotalVariationTorque 后，加加速度不再来回切换**，只在上限、下限和 0 之间整段变化。按 1 ms 插补序列统计 7 个关节中超过上限 20% 的加加速度，正负切换的次数从 710 次降到 100 次。
- **代价很小**：用时只多 0.02%。权重越大，轨迹越平缓，用时也越长：本例权重取 0.01 时用时增加 1.3%，取 0.03 时增加 7%。取能消除来回切换的最小权重即可。

## 怎么选 { #choose }

**二阶还是三阶。** TOPP2-RA 求解一次不到 1 ms，适合在线规划，或者像[六轴关节路径](six-axis.md#step-5)那样反复求解、做筛选。但二阶轨迹的加速度会跳变，只能靠驱动器、控制器的滤波来平滑，容易激起振动。需要加速度连续、限制冲击时，用三阶。三阶的代价有两项：

- 用时增加，本例中 $A/J$ 不超过 0.1 s 时约 3% 以内；
- 计算时间：本例中 TOPP3-SOCP 每次求解约 0.3～0.4 s（Python，普通台式机），迭代几次就要乘以几。

**线性化几次。** 一般 2 次就够了；加加速度上限很紧（$A/J$ 与各段用时相当）时，第 1 次的结果明显偏保守，可以迭代 3 次。

**TOPP3-SOCP 还是 TOPP3-LP。** 本例中两者的终端时间完全相同。加加速度约束越紧，TOPP3-LP 相对越快：$J=10$ 时，它的计算时间约为 TOPP3-SOCP 的 60%，$J=1000$ 时约为 90%。不过 TOPP3-LP 的目标是让 $\int a\,\mathrm{d}s$ 最大，并不直接最小化用时，在其他路径上可能略差于 TOPP3-SOCP，见[开源版与 PRO](../reference/oss-vs-pro.md#algorithm-selection)。如果打算用 TOPP3-LP，先在几条有代表性的路径上与 TOPP3-SOCP 对比一下。

**COPP3-SOCP。** 只用时间目标时，COPP3-SOCP 与 TOPP3-SOCP 求解的是同一个问题：本例 $J=100$ 时，3 次线性化的结果都是 6.347 s、6.230 s、6.211 s。它的用处是在时间之外加入其他目标，例如第 5 步用一个很小的 TotalVariationTorque 抑制加加速度的来回切换；热能等力矩类目标见[力矩约束与热能目标](torque-thermal.md)。

## 可以调整的参数 { #parameters }

| 参数           | 本例取值              | 说明                                                                       |
| -------------- | --------------------- | -------------------------------------------------------------------------- |
| 加加速度上限   | 1000、100、10 rad/s³ | 第 4 步中的列表；也可以每个关节不同，见[设置约束](../guide/constraints.md) |
| 线性化次数     | 3                     | 第 4 步中 `solve_topp3` 的最后一个参数                                     |
| 求解器         | TOPP3-SOCP、TOPP3-LP  | 第 4 步中的 `solvers`                                                      |
| 总变化项权重 $w$ | 0.001               | 第 5 步；越大轨迹越平缓，用时也越长                                        |
| 离散点数 $N+1$ | 1001                  | 离散点越多，结果越精细，计算时间也越长                                     |

## 完整代码 { #full-code }

??? example "完整代码"

    === "Rust"

        `Cargo.toml` 中需要：

        ```toml
        [dependencies]
        copp = "0.2.3"
        nalgebra = "0.35"
        ```

        ```rust
        use copp::diag::CoppError;
        use copp::path::{Path, SplineConfig};
        use copp::robot::Robot;
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, topp2_ra};
        use copp::solver::topp3_socp::{
            ClarabelOptions, ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3Problem,
            Topp3ProblemBuilder, Topp3Profile, s_to_t_topp3,
        };
        use copp::solver::copp3_socp::{Copp3ProblemBuilder, CoppObjective, copp3_socp};
        use copp::solver::{topp3_lp::topp3_lp, topp3_socp::topp3_socp};
        use nalgebra::DMatrix;
        use std::time::Instant;

        const DIM: usize = 7;
        const NUM_WAYPOINTS: usize = 10;
        const N: usize = 1001;
        const VEL_MAX: f64 = 2.0; // rad/s
        const ACC_MAX: f64 = 10.0; // rad/s^2

        // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        fn build_robot(path: &Path, s: &[f64], jerk: Option<f64>) -> Result<Robot<usize>, CoppError> {
            let mut robot = Robot::with_capacity(DIM, N);
            robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
            robot
                .with_axial_velocity((&[VEL_MAX; DIM][..], N), (&[-VEL_MAX; DIM][..], N), 0)?
                .with_axial_acceleration((&[ACC_MAX; DIM][..], N), (&[-ACC_MAX; DIM][..], N), 0)?;
            if let Some(jerk) = jerk {
                robot.with_axial_jerk((&[jerk; DIM][..], N), (&[-jerk; DIM][..], N), 0)?;
            }
            Ok(robot)
        }

        // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        type Topp3Solver = fn(&Topp3Problem, &ClarabelOptions) -> Result<Topp3Profile, CoppError>;

        fn solve_topp3(
            robot: &mut Robot<usize>,
            s: &[f64],
            a_ra: &[f64],
            solver: Topp3Solver,
            num_iterations: usize,
        ) -> Result<Vec<f64>, CoppError> {
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut t_finals = Vec::with_capacity(num_iterations);
            let mut previous: Option<Topp3Profile> = None;
            for _ in 0..num_iterations {
                let profile = {
                    // Direct linearization on the first solve, adaptive from the second
                    let (a_lin, mode) = match &previous {
                        None => (a_ra, LinearizationModeTopp3::Direct),
                        Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                    };
                    let problem = Topp3ProblemBuilder::new(robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                        .with_linearization_mode(mode)
                        .build_with_linearization()?;
                    solver(&problem, &options)?
                };
                t_finals.push(s_to_t_topp3(s, profile.as_parts(), 0.0)?.0);
                previous = Some(profile);
            }
            Ok(t_finals)
        }

        fn main() -> Result<(), CoppError> {
            // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
            let waypoints = DMatrix::from_fn(DIM, NUM_WAYPOINTS, |j, k| {
                let (j, k) = (j as f64, k as f64); // joint index, waypoint index
                0.5 * (1.9 * k + 2.7 * j + 0.37 * k * j).sin()
            }); // one waypoint per column
            let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;

            let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
            let robot2 = build_robot(&path, &s, None)?;
            let problem2 = Topp2ProblemBuilder::new(&robot2, (0, N - 1), (0.0, 0.0)).build()?;
            let a_ra = topp2_ra(&problem2, &ReachSet2OptionsBuilder::new().build()?)?;
            let (t_final2, _) = s_to_t_topp2(&s, &a_ra, 0.0)?;
            println!("TOPP2-RA: t_f = {t_final2:.3} s");

            // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
            let solvers: [(&str, Topp3Solver); 2] = [("TOPP3-SOCP", topp3_socp), ("TOPP3-LP", topp3_lp)];
            for jerk in [1000.0, 100.0, 10.0] {
                let mut robot = build_robot(&path, &s, Some(jerk))?;
                for (name, solver) in solvers {
                    let start = Instant::now();
                    let t_finals = solve_topp3(&mut robot, &s, &a_ra, solver, 3)?;
                    let elapsed_ms = 1e3 * start.elapsed().as_secs_f64();
                    let increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    let t_text: Vec<String> = t_finals.iter().map(|t| format!("{t:.3}")).collect();
                    println!(
                        "jerk_max = {jerk:4.0}: {name:<10} t_f = {} s ({increase:+.1} %), {elapsed_ms:.0} ms",
                        t_text.join(" / ")
                    );
                }
            }

            // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
            let mut robot = build_robot(&path, &s, Some(100.0))?;
            let normalize = [1.0 / ACC_MAX; DIM];
            let objectives = [CoppObjective::Time(1.0), CoppObjective::TotalVariationTorque(0.001, &normalize)];
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut profile = {
                let problem = Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
                    .build_with_linearization()?;
                copp3_socp(&problem, &options)?
            };
            for _ in 1..3 {
                profile = {
                    let problem =
                        Copp3ProblemBuilder::new(&mut robot, &objectives, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                            .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                            .build_with_linearization()?;
                    copp3_socp(&problem, &options)?
                };
            }
            let (t_final, _) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
            let increase = 100.0 * (t_final / t_final2 - 1.0);
            println!("jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3} s ({increase:+.1} %)");
            Ok(())
        }
        ```

    === "Python"

        ```python
        import time

        import numpy as np
        import copp_py as copp

        # Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
        dim, num_waypoints = 7, 10
        k = np.arange(num_waypoints)[:, None]  # waypoint index
        j = np.arange(dim)[None, :]  # joint index
        waypoints = 0.5 * np.sin(1.9 * k + 2.7 * j + 0.37 * k * j)  # one waypoint per row
        path = copp.Path.from_waypoints_interpolating(waypoints)

        n = 1001
        s = np.linspace(0.0, 1.0, n)
        vel_max = np.full(dim, 2.0)  # rad/s
        acc_max = np.full(dim, 10.0)  # rad/s^2


        # Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        def build_robot(jerk=None):
            robot = copp.Robot(dim, capacity=n)
            robot.append_s(s)
            robot.set_q_from_path_3rd(path, 0, n)
            robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
            robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
            if jerk is not None:
                jerk_max = np.full(dim, jerk)
                robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
            return robot


        robot2 = build_robot()
        problem2 = copp.solver.topp2_ra.Problem(
            robot2.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
        )
        a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options())
        t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
        print(f"TOPP2-RA: t_f = {t_final2:.3f} s")


        # Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        def solve_topp3(robot, solver, num_iterations):
            options = solver.Options(allow_almost_solved=True)
            a_lin, b_lin, t_finals = a_ra, None, []
            for _ in range(num_iterations):
                problem = solver.Problem(
                    robot.constraints,
                    a_lin,
                    idx_s_start=0,
                    a_boundary=(0.0, 0.0),
                    b_boundary=(0.0, 0.0),
                    b_linearization=b_lin,  # None on the first solve, adaptive from the second
                )
                profile = solver.solve(problem, options)
                t_finals.append(copp.interpolation.s_to_t_topp3(s, profile, 0.0)[0])
                a_lin, b_lin = profile.a, profile.b
            return t_finals


        # Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
        solvers = [("TOPP3-SOCP", copp.solver.topp3_socp), ("TOPP3-LP", copp.solver.topp3_lp)]
        for jerk in [1000.0, 100.0, 10.0]:
            robot = build_robot(jerk)
            for name, solver in solvers:
                start = time.perf_counter()
                t_finals = solve_topp3(robot, solver, 3)
                elapsed_ms = 1e3 * (time.perf_counter() - start)
                increase = 100.0 * (t_finals[-1] / t_final2 - 1.0)
                print(
                    f"jerk_max = {jerk:4.0f}: {name:<10} t_f = "
                    + " / ".join(f"{t:.3f}" for t in t_finals)
                    + f" s ({increase:+.1f} %), {elapsed_ms:.0f} ms"
                )

        # Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
        robot = build_robot(100.0)
        objectives = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(0.001, 1.0 / acc_max)]
        options = copp.solver.copp3_socp.Options(allow_almost_solved=True)
        a_lin, b_lin = a_ra, None
        for _ in range(3):
            problem = copp.solver.copp3_socp.Problem(
                robot,
                objectives,
                a_lin,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=b_lin,
            )
            profile = copp.solver.copp3_socp.solve(problem, options)
            a_lin, b_lin = profile.a, profile.b
        t_final, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        increase = 100.0 * (t_final / t_final2 - 1.0)
        print(f"jerk_max =  100: COPP3-SOCP + total variation t_f = {t_final:.3f} s ({increase:+.1f} %)")
        ```

    === "Matlab"

        ```matlab
        % Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
        dim = 7;
        num_waypoints = 10;
        [j, k] = ndgrid(0:dim-1, 0:num_waypoints-1);   % joint index, waypoint index
        waypoints = 0.5 * sin(1.9 * k + 2.7 * j + 0.37 * k .* j);   % one waypoint per column
        path = copp.Path.from_waypoints_interpolating(waypoints);

        n = 1001;
        s = linspace(0, 1, n).';
        vel_max = 2.0 * ones(dim, 1);    % rad/s
        acc_max = 10.0 * ones(dim, 1);   % rad/s^2
        robot2 = build_robot(path, s, vel_max, acc_max, []);
        problem2 = copp.solver.topp2_ra.Problem(robot2, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_ra = copp.solver.topp2_ra.solve(problem2, copp.solver.topp2_ra.Options());
        t_final2 = copp.interpolation.s_to_t_topp2(s, a_ra);
        fprintf("TOPP2-RA: t_f = %.3f s\n", t_final2);

        % Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
        solvers = {"TOPP3-SOCP", @copp.solver.topp3_socp.solve; "TOPP3-LP", @copp.solver.topp3_lp.solve};
        for jerk = [1000, 100, 10]
            robot = build_robot(path, s, vel_max, acc_max, jerk);
            for m = 1:size(solvers, 1)
                tic;
                t_finals = solve_topp3(robot, s, a_ra, solvers{m, 2}, 3);
                elapsed_ms = 1e3 * toc;
                increase = 100 * (t_finals(end) / t_final2 - 1);
                fprintf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", ...
                    jerk, solvers{m, 1}, t_finals, increase, elapsed_ms);
            end
        end

        % Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
        robot = build_robot(path, s, vel_max, acc_max, 100);
        objectives = {copp.objective.time(1.0), copp.objective.total_variation_torque(0.001, 1 ./ acc_max)};
        a_lin = a_ra;
        b_lin = [];
        for i = 1:3
            problem = copp.solver.copp3_socp.Problem(robot, objectives, a_lin, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
            profile = copp.solver.copp3_socp.solve(problem);
            a_lin = profile.a;
            b_lin = profile.b;
        end
        t_final = copp.interpolation.s_to_t_topp3(s, profile);
        fprintf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", ...
            t_final, 100 * (t_final / t_final2 - 1));

        % Step 2: velocity and acceleration limits; jerk limits only when jerk is not empty
        function robot = build_robot(path, s, vel, acc, jerk)
            robot = copp.Robot(numel(vel), Capacity=numel(s));
            robot.append_s(s);
            robot.set_q_from_path_3rd(path);
            robot.add_velocity_limits(vel, -vel);
            robot.add_acceleration_limits(acc, -acc);
            if ~isempty(jerk)
                jerk_max = jerk * ones(numel(vel), 1);
                robot.add_jerk_limits(jerk_max, -jerk_max);
            end
        end

        % Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        function t_finals = solve_topp3(robot, s, a_ra, solve, num_iterations)
            a_lin = a_ra;
            b_lin = [];   % empty: direct linearization on the first solve
            t_finals = zeros(1, num_iterations);
            for i = 1:num_iterations
                problem = copp.solver.topp3.Problem(robot, a_lin, ...
                    idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
                profile = solve(problem);   % default options; allow_almost_solved is true
                t_finals(i) = copp.interpolation.s_to_t_topp3(s, profile);
                a_lin = profile.a;
                b_lin = profile.b;   % adaptive linearization from the second solve
            end
        end
        ```

    === "C++"

        ```cpp
        #include <chrono>
        #include <cmath>
        #include <cstdio>
        #include <optional>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr std::size_t dim = 7;
        constexpr std::size_t num_waypoints = 10;
        constexpr std::size_t n = 1001;
        constexpr double vel_max = 2.0;  // rad/s
        constexpr double acc_max = 10.0; // rad/s^2

        // Step 2: velocity and acceleration limits; jerk limits only when jerk is given
        copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s, std::optional<double> jerk)
        {
            copp::Robot robot(dim, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            robot.add_velocity_limits(std::vector<double>(dim, vel_max), std::vector<double>(dim, -vel_max), 0, n)
                .add_acceleration_limits(std::vector<double>(dim, acc_max), std::vector<double>(dim, -acc_max), 0, n);
            if (jerk)
            {
                robot.add_jerk_limits(std::vector<double>(dim, *jerk), std::vector<double>(dim, -*jerk), 0, n);
            }
            return robot;
        }

        // Step 3: linearize num_iterations times with the given solver, return t_f after each solve
        using Topp3Solver = copp::Profile3rd (*)(const copp::solver::topp3::Problem &, const copp::clarabel::Options &);

        std::vector<double> solve_topp3(copp::Robot &robot, const std::vector<double> &s,
                                        const std::vector<double> &a_ra, Topp3Solver solver, int num_iterations)
        {
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            std::vector<double> a_lin = a_ra, b_lin; // empty b_lin: direct linearization on the first solve
            std::vector<double> t_finals;
            for (int i = 0; i < num_iterations; ++i)
            {
                copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
                auto profile = solver(problem, options);
                t_finals.push_back(copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final);
                a_lin = profile.a;
                b_lin = profile.b; // adaptive linearization from the second solve
            }
            return t_finals;
        }

        int main()
        {
            // Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path
            std::vector<double> waypoints(dim * num_waypoints); // column-major, one waypoint per column
            for (std::size_t k = 0; k < num_waypoints; ++k)     // waypoint index
            {
                for (std::size_t j = 0; j < dim; ++j) // joint index
                {
                    const double kd = static_cast<double>(k), jd = static_cast<double>(j);
                    waypoints[j + k * dim] = 0.5 * std::sin(1.9 * kd + 2.7 * jd + 0.37 * kd * jd);
                }
            }
            auto path = copp::Path::from_waypoints_interpolating(
                copp::MatrixView::column_major(waypoints.data(), dim, num_waypoints));

            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            copp::Robot robot2 = build_robot(path, s, std::nullopt);
            copp::solver::topp2_ra::Problem problem2{robot2.constraints(), copp::IndexInterval{0, n - 1},
                                                     copp::Boundary2{0.0, 0.0}};
            auto a_ra = copp::solver::topp2_ra::solve(problem2);
            const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0).t_final;
            std::printf("TOPP2-RA: t_f = %.3f s\n", t_final2);

            // Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each
            const struct
            {
                const char *name;
                Topp3Solver solve;
            } solvers[] = {{"TOPP3-SOCP", copp::solver::topp3_socp::solve}, {"TOPP3-LP", copp::solver::topp3_lp::solve}};
            for (double jerk : {1000.0, 100.0, 10.0})
            {
                copp::Robot robot = build_robot(path, s, jerk);
                for (const auto &solver : solvers)
                {
                    const auto start = std::chrono::steady_clock::now();
                    auto t_finals = solve_topp3(robot, s, a_ra, solver.solve, 3);
                    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
                    const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    std::printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerk,
                                solver.name, t_finals[0], t_finals[1], t_finals[2], increase, elapsed.count());
                }
            }

            // Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq)
            copp::Robot robot = build_robot(path, s, 100.0);
            const std::vector<double> normalize(dim, 1.0 / acc_max);
            const std::vector<copp::Objective> objectives = {copp::objective::Time(1.0),
                                                             copp::objective::TotalVariationTorque(0.001, normalize)};
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            std::vector<double> a_lin = a_ra, b_lin;
            copp::Profile3rd profile;
            for (int i = 0; i < 3; ++i)
            {
                copp::solver::copp3_socp::Problem problem{robot, objectives, a_lin, 0, boundary, 1, 1.0e-10, b_lin};
                profile = copp::solver::copp3_socp::solve(problem, options);
                a_lin = profile.a;
                b_lin = profile.b;
            }
            const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
            std::printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                        100.0 * (t_final / t_final2 - 1.0));
            return 0;
        }
        ```

    === "C"

        ```c
        #include <math.h>
        #include <stdbool.h>
        #include <stdio.h>
        #include <time.h>

        #include "copp/copp.h"

        #define CHECK(call)                                                            \
            do                                                                         \
            {                                                                          \
                enum CoppStatus status_ = (call);                                      \
                if (status_ != COPP_STATUS_OK)                                         \
                {                                                                      \
                    fprintf(stderr, "%s failed: %s\n", #call,                          \
                            copp_status_message(status_));                             \
                    goto cleanup;                                                      \
                }                                                                      \
            } while (0)

        enum
        {
            DIM = 7,
            NUM_WAYPOINTS = 10,
            NUM_S = 1001
        };

        static const double VEL_MAX = 2.0;  /* rad/s */
        static const double ACC_MAX = 10.0; /* rad/s^2 */

        static double wall_ms(void)
        {
            struct timespec ts;
            timespec_get(&ts, TIME_UTC);
            return 1e3 * (double)ts.tv_sec + 1e-6 * (double)ts.tv_nsec;
        }

        /* Step 2: velocity and acceleration limits; jerk limits only when jerk > 0 */
        static void fill_limits(double value, double upper[DIM], double lower[DIM])
        {
            for (size_t j = 0; j < DIM; ++j)
            {
                upper[j] = value;
                lower[j] = -value;
            }
        }

        static enum CoppStatus build_robot(const struct CoppPath *path, const double *s, double jerk,
                                           struct CoppRobot **out)
        {
            double upper[DIM], lower[DIM];
            struct CoppRobot *robot = NULL;
            enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
            if (status == COPP_STATUS_OK)
                status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
            if (status == COPP_STATUS_OK)
                status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
            fill_limits(VEL_MAX, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_velocity_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            fill_limits(ACC_MAX, upper, lower);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_acceleration_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            if (jerk > 0.0)
            {
                fill_limits(jerk, upper, lower);
                if (status == COPP_STATUS_OK)
                    status = copp_add_axial_jerk_limits(
                        robot, 0, NUM_S, (struct CoppSliceF64){upper, DIM}, (struct CoppSliceF64){lower, DIM});
            }
            if (status != COPP_STATUS_OK)
            {
                copp_robot_free(robot);
                return status;
            }
            *out = robot;
            return COPP_STATUS_OK;
        }

        /* Step 3: linearize num_iterations times with the given solver, write t_f after each solve */
        typedef enum CoppStatus (*Topp3Solver)(struct Topp3Problem, struct CoppClarabelOptions,
                                               struct CoppProfile3rd *);

        static enum CoppStatus solve_topp3(struct CoppRobot *robot, const double *s, struct CoppVecF64 a_ra,
                                           Topp3Solver solver, size_t num_iterations, double *t_finals)
        {
            struct CoppClarabelOptions options;
            struct CoppProfile3rd profile = {0}, next = {0};
            struct CoppVecF64 t_s = {0};
            enum CoppStatus status = copp_clarabel_default_options(&options);
            options.allow_almost_solved = true;
            struct Topp3Problem problem = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
            };
            for (size_t i = 0; i < num_iterations && status == COPP_STATUS_OK; ++i)
            {
                status = solver(problem, options, &next);
                if (status != COPP_STATUS_OK)
                    break;
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
                copp_vec_f64_free(t_s);
                t_s = (struct CoppVecF64){0};
                status = copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                         (struct CoppSliceF64){profile.a.data, profile.a.len},
                                         (struct CoppSliceF64){profile.b.data, profile.b.len},
                                         profile.num_stationary_start,
                                         profile.num_stationary_end,
                                         0.0,
                                         &t_finals[i],
                                         &t_s);
                /* adaptive linearization from the second solve */
                problem.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            }
            copp_vec_f64_free(t_s);
            copp_profile_3rd_free(profile);
            return status;
        }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot2 = NULL, *robot = NULL;
            struct CoppVecF64 a_ra = {0}, t_s2 = {0}, t_s3 = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            double s[NUM_S];

            /* Step 1: 10 waypoints of a 7-joint arm in rad, from a formula so that every language builds the same path */
            double waypoints[DIM * NUM_WAYPOINTS]; /* column-major, one waypoint per column */
            for (size_t k = 0; k < NUM_WAYPOINTS; ++k) /* waypoint index */
            {
                for (size_t j = 0; j < DIM; ++j) /* joint index */
                {
                    waypoints[j + k * DIM] = 0.5 * sin(1.9 * (double)k + 2.7 * (double)j + 0.37 * (double)(k * j));
                }
            }
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));

            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            CHECK(build_robot(path, s, 0.0, &robot2));
            struct Topp2RaOptions options2;
            CHECK(topp2_ra_default_options(&options2));
            struct Topp2Problem problem2 = {robot2, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(problem2, options2, &a_ra));
            double t_final2 = 0.0;
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  0.0,
                                  &t_final2,
                                  &t_s2));
            printf("TOPP2-RA: t_f = %.3f s\n", t_final2);

            /* Step 4: tighten the jerk limit, solve with TOPP3-SOCP and TOPP3-LP, three linearizations each */
            const char *names[2] = {"TOPP3-SOCP", "TOPP3-LP"};
            const Topp3Solver solvers[2] = {topp3_socp, topp3_lp};
            const double jerks[3] = {1000.0, 100.0, 10.0};
            for (size_t i = 0; i < 3; ++i)
            {
                CHECK(build_robot(path, s, jerks[i], &robot));
                for (size_t m = 0; m < 2; ++m)
                {
                    double t_finals[3];
                    const double start = wall_ms();
                    CHECK(solve_topp3(robot, s, a_ra, solvers[m], 3, t_finals));
                    const double elapsed_ms = wall_ms() - start;
                    const double increase = 100.0 * (t_finals[2] / t_final2 - 1.0);
                    printf("jerk_max = %4.0f: %-10s t_f = %.3f / %.3f / %.3f s (%+.1f %%), %.0f ms\n", jerks[i],
                           names[m], t_finals[0], t_finals[1], t_finals[2], increase, elapsed_ms);
                }
                copp_robot_free(robot);
                robot = NULL;
            }

            /* Step 5: COPP3-SOCP, time plus a small total-variation term (without inverse dynamics, torque = ddq) */
            CHECK(build_robot(path, s, 100.0, &robot));
            double normalize[DIM];
            for (size_t j = 0; j < DIM; ++j)
            {
                normalize[j] = 1.0 / ACC_MAX;
            }
            const struct CoppSliceF64 empty = {NULL, 0};
            const struct CoppObjective objectives[2] = {
                {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
                {COPP_OBJECTIVE_KIND_TOTAL_VARIATION_TORQUE, 0.001, empty, empty, (struct CoppSliceF64){normalize, DIM}},
            };
            struct CoppClarabelOptions options;
            CHECK(copp_clarabel_default_options(&options));
            options.allow_almost_solved = true;
            struct Copp3Problem problem3 = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor */
                objectives,
                2,
            };
            for (size_t i = 0; i < 3; ++i)
            {
                CHECK(copp3_socp(problem3, options, &next));
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
                problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            }
            double t_final = 0.0;
            CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  0.0,
                                  &t_final,
                                  &t_s3));
            printf("jerk_max =  100: COPP3-SOCP + total variation t_f = %.3f s (%+.1f %%)\n", t_final,
                   100.0 * (t_final / t_final2 - 1.0));
            rc = 0;

        cleanup:
            copp_vec_f64_free(t_s3);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_vec_f64_free(t_s2);
            copp_vec_f64_free(a_ra);
            copp_robot_free(robot);
            copp_robot_free(robot2);
            copp_path_free(path);
            return rc;
        }
        ```

运行后的输出如下。五种语言实测，终端时间相同；计算时间因机器和语言而异，这里是 Python 在普通台式机上的结果。

```text
TOPP2-RA: t_f = 6.049 s
jerk_max = 1000: TOPP3-SOCP t_f = 6.082 / 6.071 / 6.069 s (+0.3 %), 1076 ms
jerk_max = 1000: TOPP3-LP   t_f = 6.082 / 6.071 / 6.069 s (+0.3 %), 962 ms
jerk_max =  100: TOPP3-SOCP t_f = 6.347 / 6.230 / 6.211 s (+2.7 %), 1044 ms
jerk_max =  100: TOPP3-LP   t_f = 6.347 / 6.230 / 6.211 s (+2.7 %), 834 ms
jerk_max =   10: TOPP3-SOCP t_f = 11.526 / 9.971 / 9.851 s (+62.9 %), 901 ms
jerk_max =   10: TOPP3-LP   t_f = 11.526 / 9.971 / 9.851 s (+62.9 %), 559 ms
jerk_max =  100: COPP3-SOCP + total variation t_f = 6.212 s (+2.7 %)
```

## 相关页面 { #related }

- [快速上手：三阶轨迹](../get-started/quickstart.md#third-order)：线性化的原理和迭代的写法。
- [三阶工作流](../guide/third-order.md)：三阶问题的完整步骤。
- [选择求解器](../guide/choose-solver.md)：各种开源求解器的取舍。
- [开源版与 PRO](../reference/oss-vs-pro.md#benchmark)：在 100 条随机 7 轴路径上的 Benchmark。
