# 密集折线容差拟合

CAM 软件、示教或测量给出的路径往往是一长串很密的点，坐标还只保留到固定的小数位。本页用一条凸轮轮廓的密集点列，比较两种构造路径的方式：经过每个点的插值样条，以及开源版的容差拟合 `from_waypoints_fitting`，再分别求二阶和三阶时间最优轨迹。本页回答四个问题：

- 坐标的舍入误差对规划有多大影响；
- 容差拟合能挽回多少用时；
- 容差怎么取；
- 拟合后要核对什么。

容差拟合的各个选项见使用指南的[容差拟合](../guide/path.md#fitting)，本页不再重复。完整程序见[完整代码](#full-code)。

## 问题设置 { #setup }

一台 XY 平台沿一条五瓣凸轮轮廓走一圈，起点和终点都在 $(23,0)$ 处，速度为 0。轮廓的极坐标方程是

$$
r(\theta)=20+3\cos 5\theta\ \ \text{(mm)},\qquad \theta\in[0,2\pi],
$$

周长约 141.9 mm。按 $\theta$ 等间隔取 701 个点，相邻两点相距 0.15～0.23 mm；坐标保留到 0.001 mm，相当于 G 代码中保留三位小数，每个坐标的舍入误差不超过 0.5 µm。轮廓有 5 处凹进去的地方（图中 V1～V5），曲率半径最小，约 5 mm。

<figure markdown="span">
  ![五瓣凸轮轮廓的 701 个点，标出起点和 5 处凹处](../assets/images/examples/polyline-fitting/contour.svg)
</figure>

两个轴的约束相同，上下限对称：

| 约束     | 上限                   |
| -------- | ---------------------- |
| 速度     | 150 mm/s               |
| 加速度   | 3000 mm/s²             |
| 加加速度 | $10^5$ mm/s³           |

0.5 µm 的舍入误差比轮廓本身小得多，但求导会把它放大：点距只有 0.2 mm 左右，误差在相邻点之间来回变化，求一次导数大约就要除以一次点距。三阶问题要用到 $\boldsymbol{q}'''$，受的影响最大。

## 第 1 步：生成折线数据 { #step-1 }

实际使用时，点列从 CAM 文件等处读入。这里由公式生成，以便五种语言得到同样的数据。同时算出各点处沿折线的累计弦长，第 4 步用它作为容差拟合的路径参数。

=== "Rust"

    `DMatrix::from_fn` 按（轴，点）逐个填入，每列是一个点，再用 `map` 舍入。需要在 `Cargo.toml` 中加入 `nalgebra = "0.35"`。

    ```rust
    // Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
    let points = DMatrix::from_fn(2, NUM_POINTS, |axis, k| {
        let theta = 2.0 * PI * k as f64 / (NUM_POINTS - 1) as f64;
        let radius = 20.0 + 3.0 * (5.0 * theta).cos(); // mm
        if axis == 0 { radius * theta.cos() } else { radius * theta.sin() }
    }) // one point per column
    .map(|x| (x * 1000.0 + 0.5).floor() / 1000.0); // round to 0.001 mm
    let mut chord = vec![0.0; NUM_POINTS]; // chord length (mm)
    for k in 1..NUM_POINTS {
        let (dx, dy) = (points[(0, k)] - points[(0, k - 1)], points[(1, k)] - points[(1, k - 1)]);
        chord[k] = chord[k - 1] + (dx * dx + dy * dy).sqrt();
    }
    let length = chord[NUM_POINTS - 1];
    println!("{NUM_POINTS} points, polyline length {length:.3} mm");
    ```

=== "Python"

    `points` 的每行是一个点。

    ```python
    # Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
    num_points = 701
    theta = 2.0 * np.pi * np.arange(num_points) / (num_points - 1)
    radius = 20.0 + 3.0 * np.cos(5.0 * theta)  # mm
    points = np.column_stack([radius * np.cos(theta), radius * np.sin(theta)])  # one point per row
    points = np.floor(points * 1000.0 + 0.5) / 1000.0  # round to 0.001 mm
    step = np.diff(points, axis=0)
    chord = np.concatenate([[0.0], np.cumsum(np.sqrt(step[:, 0] ** 2 + step[:, 1] ** 2))])  # chord length (mm)
    print(f"{num_points} points, polyline length {chord[-1]:.3f} mm")
    ```

=== "Matlab"

    `points` 的每列是一个点。

    ```matlab
    % Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
    num_points = 701;
    theta = 2 * pi * (0:num_points-1) / (num_points - 1);
    radius = 20 + 3 * cos(5 * theta);   % mm
    points = [radius .* cos(theta); radius .* sin(theta)];   % one point per column
    points = floor(points * 1000 + 0.5) / 1000;   % round to 0.001 mm
    step = diff(points, 1, 2);
    chord = [0, cumsum(sqrt(step(1, :) .^ 2 + step(2, :) .^ 2))];   % chord length (mm)
    fprintf("%d points, polyline length %.3f mm\n", num_points, chord(end));
    ```

=== "C++"

    `points` 按列存储，每列是一个点。

    ```cpp
    // Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
    const double pi = 3.14159265358979323846;
    std::vector<double> points(2 * num_points); // column-major 2 x num_points: one point per column
    for (std::size_t k = 0; k < num_points; ++k)
    {
        const double theta = 2.0 * pi * static_cast<double>(k) / static_cast<double>(num_points - 1);
        const double radius = 20.0 + 3.0 * std::cos(5.0 * theta); // mm
        points[2 * k] = std::floor(radius * std::cos(theta) * 1000.0 + 0.5) / 1000.0; // round to 0.001 mm
        points[2 * k + 1] = std::floor(radius * std::sin(theta) * 1000.0 + 0.5) / 1000.0;
    }
    std::vector<double> chord(num_points, 0.0); // chord length (mm)
    for (std::size_t k = 1; k < num_points; ++k)
    {
        const double dx = points[2 * k] - points[2 * k - 2], dy = points[2 * k + 1] - points[2 * k - 1];
        chord[k] = chord[k - 1] + std::sqrt(dx * dx + dy * dy);
    }
    const double length = chord.back();
    std::printf("%zu points, polyline length %.3f mm\n", num_points, length);
    const auto points_view = copp::MatrixView::column_major(points.data(), 2, num_points);
    ```

=== "C"

    `points` 按列存储，每列是一个点。

    ```c
    /* Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code.
     * points is column-major 2 x NUM_POINTS: one point per column */
    for (size_t k = 0; k < NUM_POINTS; ++k)
    {
        const double theta = 2.0 * 3.14159265358979323846 * (double)k / (double)(NUM_POINTS - 1);
        const double radius = 20.0 + 3.0 * cos(5.0 * theta); /* mm */
        points[2 * k] = floor(radius * cos(theta) * 1000.0 + 0.5) / 1000.0; /* round to 0.001 mm */
        points[2 * k + 1] = floor(radius * sin(theta) * 1000.0 + 0.5) / 1000.0;
    }
    chord[0] = 0.0; /* chord length (mm) */
    for (size_t k = 1; k < NUM_POINTS; ++k)
    {
        const double dx = points[2 * k] - points[2 * k - 2], dy = points[2 * k + 1] - points[2 * k - 1];
        chord[k] = chord[k - 1] + sqrt(dx * dx + dy * dy);
    }
    printf("%d points, polyline length %.3f mm\n", NUM_POINTS, chord[NUM_POINTS - 1]);
    ```

## 第 2 步：把规划写成函数 { #step-2 }

后面要对多条路径做同样的规划，所以写成一个函数：加上速度、加速度和加加速度约束，先求 TOPP2-RA，再以它为参考曲线求解 TOPP3-SOCP，线性化 2 次，返回二阶和三阶轨迹的终端时间。三阶问题的线性化和迭代见[二阶与三阶对比](second-vs-third.md#step-3)。

离散点取 2801 个，相邻离散点相距约 0.05 mm，每段折线约有 4 个离散点。离散点要比数据点密，才能反映路径在相邻数据点之间的变化：本例中，插值样条取 701 个离散点（与数据点一样多）时，三阶问题的终端时间超过 70 s；取 1401 个以上时稳定在 2.7 s 左右。

=== "Rust"

    第 1 次求解用直接线性化（`Direct`），第 2 次以上一次的解为参考，用自适应线性化（`GivenFeasibleAdaptive`）。

    ```rust
    const N: usize = 2801; // stations 0.05 mm apart, about 4 per polyline segment
    const VEL_MAX: [f64; 2] = [150.0; 2]; // mm/s
    const ACC_MAX: [f64; 2] = [3000.0; 2]; // mm/s^2
    const JERK_MAX: [f64; 2] = [1.0e5; 2]; // mm/s^3

    // Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
    fn plan(path: &Path, s: &[f64]) -> Result<(f64, f64), CoppError> {
        let mut robot = Robot::with_capacity(2, N);
        robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
        let negative = |limit: [f64; 2]| limit.map(|x| -x);
        robot
            .with_axial_velocity((&VEL_MAX[..], N), (&negative(VEL_MAX)[..], N), 0)?
            .with_axial_acceleration((&ACC_MAX[..], N), (&negative(ACC_MAX)[..], N), 0)?
            .with_axial_jerk((&JERK_MAX[..], N), (&negative(JERK_MAX)[..], N), 0)?;
        let problem = Topp2ProblemBuilder::new(&robot, (0, N - 1), (0.0, 0.0)).build()?;
        let a_ra = topp2_ra(&problem, &ReachSet2OptionsBuilder::new().build()?)?;
        let (t_final2, _) = s_to_t_topp2(s, &a_ra, 0.0)?;
        let options = ClarabelOptionsBuilder::new().build()?;
        let mut t_final3 = 0.0;
        let mut previous: Option<Topp3Profile> = None;
        for _ in 0..2 {
            let profile = {
                // Direct linearization on the first solve, adaptive from the second
                let (a_lin, mode) = match &previous {
                    None => (a_ra.as_slice(), LinearizationModeTopp3::Direct),
                    Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                };
                let problem = Topp3ProblemBuilder::new(&mut robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(mode)
                    .build_with_linearization()?;
                topp3_socp(&problem, &options)?
            };
            t_final3 = s_to_t_topp3(s, profile.as_parts(), 0.0)?.0;
            previous = Some(profile);
        }
        Ok((t_final2, t_final3))
    }
    ```

=== "Python"

    `b_linearization=None` 表示直接线性化。

    ```python
    # Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
    n = 2801  # stations 0.05 mm apart, about 4 per polyline segment
    s = np.arange(n) / (n - 1)
    vel_max = np.full(2, 150.0)  # mm/s
    acc_max = np.full(2, 3000.0)  # mm/s^2
    jerk_max = np.full(2, 1.0e5)  # mm/s^3


    def plan(path):
        robot = copp.Robot(2, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
        robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
        problem = copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
        a_lin = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
        t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_lin, 0.0)
        b_lin = None  # None on the first solve: direct linearization; adaptive from the second
        for _ in range(2):
            problem = copp.solver.topp3_socp.Problem(
                robot.constraints,
                a_lin,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=b_lin,
            )
            profile = copp.solver.topp3_socp.solve(problem, copp.solver.topp3_socp.Options())
            a_lin, b_lin = profile.a, profile.b
        t_final3, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        return t_final2, t_final3
    ```

=== "Matlab"

    `plan` 写在脚本末尾。`b_linearization=[]` 表示直接线性化。

    ```matlab
    s = linspace(0, 1, 2801).';   % stations 0.05 mm apart, about 4 per polyline segment

    % Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
    function [t_final2, t_final3] = plan(path, s)
        vel_max = [150; 150];     % mm/s
        acc_max = [3000; 3000];   % mm/s^2
        jerk_max = [1e5; 1e5];    % mm/s^3
        n = numel(s);
        robot = copp.Robot(2, Capacity=n);
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        robot.add_velocity_limits(vel_max, -vel_max);
        robot.add_acceleration_limits(acc_max, -acc_max);
        robot.add_jerk_limits(jerk_max, -jerk_max);
        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_lin = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
        t_final2 = copp.interpolation.s_to_t_topp2(s, a_lin);
        b_lin = [];   % empty on the first solve: direct linearization; adaptive from the second
        for i = 1:2
            problem = copp.solver.topp3.Problem(robot, a_lin, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
            profile = copp.solver.topp3_socp.solve(problem);
            a_lin = profile.a;
            b_lin = profile.b;
        end
        t_final3 = copp.interpolation.s_to_t_topp3(s, profile);
    end
    ```

=== "C++"

    `b_lin` 为空表示直接线性化。

    ```cpp
    constexpr std::size_t n = 2801; // stations 0.05 mm apart, about 4 per polyline segment
    const std::vector<double> vel_max(2, 150.0), vel_min(2, -150.0);   // mm/s
    const std::vector<double> acc_max(2, 3000.0), acc_min(2, -3000.0); // mm/s^2
    const std::vector<double> jerk_max(2, 1.0e5), jerk_min(2, -1.0e5); // mm/s^3

    // Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
    std::pair<double, double> plan(const copp::Path &path, const std::vector<double> &s)
    {
        copp::Robot robot(2, n);
        robot.append_s(s).set_q_from_path_3rd(path, 0, n);
        robot.add_velocity_limits(vel_max, vel_min, 0, n)
            .add_acceleration_limits(acc_max, acc_min, 0, n)
            .add_jerk_limits(jerk_max, jerk_min, 0, n);
        copp::solver::topp2_ra::Problem problem2{robot.constraints(), copp::IndexInterval{0, n - 1},
                                                 copp::Boundary2{0.0, 0.0}};
        std::vector<double> a_lin = copp::solver::topp2_ra::solve(problem2);
        const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_lin, 0.0).t_final;
        std::vector<double> b_lin; // empty on the first solve: direct linearization; adaptive from the second
        double t_final3 = 0.0;
        for (int i = 0; i < 2; ++i)
        {
            copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, copp::Boundary3{0.0, 0.0, 0.0, 0.0},
                                                 1, 1.0e-10, b_lin};
            auto profile = copp::solver::topp3_socp::solve(problem);
            t_final3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
            a_lin = profile.a;
            b_lin = profile.b;
        }
        return {t_final2, t_final3};
    }
    ```

=== "C"

    `NUM_S` 在文件开头定义为 2801。`b_linearization` 为空表示直接线性化。`plan` 成功时返回 0，中途出错时释放已分配的资源后返回 1。

    ```c
    /* Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice.
     * plan returns 0 on success. */
    static const double VEL_MAX[2] = {150.0, 150.0}, VEL_MIN[2] = {-150.0, -150.0};     /* mm/s */
    static const double ACC_MAX[2] = {3000.0, 3000.0}, ACC_MIN[2] = {-3000.0, -3000.0}; /* mm/s^2 */
    static const double JERK_MAX[2] = {1.0e5, 1.0e5}, JERK_MIN[2] = {-1.0e5, -1.0e5};   /* mm/s^3 */

    static int plan(const struct CoppPath *path, const double *s, double *t_final2, double *t_final3)
    {
        int rc = 1;
        struct CoppRobot *robot = NULL;
        struct CoppVecF64 a_ra = {0}, t_s = {0};
        struct CoppProfile3rd profile = {0}, next = {0};
        CHECK(copp_robot_create(2, NUM_S, &robot));
        CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
        CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
        CHECK(copp_add_axial_velocity_limits(
            robot, 0, NUM_S, (struct CoppSliceF64){VEL_MAX, 2}, (struct CoppSliceF64){VEL_MIN, 2}));
        CHECK(copp_add_axial_acceleration_limits(
            robot, 0, NUM_S, (struct CoppSliceF64){ACC_MAX, 2}, (struct CoppSliceF64){ACC_MIN, 2}));
        CHECK(copp_add_axial_jerk_limits(
            robot, 0, NUM_S, (struct CoppSliceF64){JERK_MAX, 2}, (struct CoppSliceF64){JERK_MIN, 2}));

        struct Topp2RaOptions options2;
        CHECK(topp2_ra_default_options(&options2));
        struct Topp2Problem problem2 = {robot, 0, NUM_S - 1, 0.0, 0.0};
        CHECK(topp2_ra(problem2, options2, &a_ra));
        CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S}, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0.0,
                              t_final2, &t_s));

        struct CoppClarabelOptions options3;
        CHECK(copp_clarabel_default_options(&options3));
        struct Topp3Problem problem3 = {
            robot,
            0,
            (struct CoppSliceF64){a_ra.data, a_ra.len},
            0.0, 0.0, /* a_start, a_final */
            0.0, 0.0, /* b_start, b_final */
            1, 1,     /* num_stationary_max_start, num_stationary_max_end */
            1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
        };
        for (size_t i = 0; i < 2; ++i)
        {
            CHECK(topp3_socp(problem3, options3, &next));
            copp_profile_3rd_free(profile);
            profile = next;
            next = (struct CoppProfile3rd){0};
            /* adaptive linearization from the second solve */
            problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
            problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        }
        copp_vec_f64_free(t_s);
        t_s = (struct CoppVecF64){0};
        CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                              (struct CoppSliceF64){profile.a.data, profile.a.len},
                              (struct CoppSliceF64){profile.b.data, profile.b.len},
                              profile.num_stationary_start,
                              profile.num_stationary_end,
                              0.0,
                              t_final3,
                              &t_s));
        rc = 0;

    cleanup:
        copp_vec_f64_free(t_s);
        copp_profile_3rd_free(next);
        copp_profile_3rd_free(profile);
        copp_vec_f64_free(a_ra);
        copp_robot_free(robot);
        return rc;
    }
    ```

## 第 3 步：插值样条 { #step-3 }

先用插值样条经过全部 701 个点，作为比较的基准。插值样条的路径点在 $[0,1]$ 上均匀分布；本例的点距相差不大，这样做没有问题，点距相差悬殊时见[路径点间距不均匀时](../guide/path.md#uneven-spacing)。

=== "Rust"

    ```rust
    // Step 3: interpolating spline through every point, uniform parameters on [0, 1]
    let path = Path::from_waypoints_interpolating(&points, SplineConfig::default())?;
    let (t_final2, t_final3) = plan(&path, &s)?;
    println!("{:<55}TOPP2-RA t_f = {t_final2:.3} s, TOPP3-SOCP t_f = {t_final3:.3} s", "interpolating:");
    ```

=== "Python"

    ```python
    # Step 3: interpolating spline through every point, uniform parameters on [0, 1]
    path = copp.Path.from_waypoints_interpolating(points)
    t_final2, t_final3 = plan(path)
    print(f"{'interpolating:':<55}TOPP2-RA t_f = {t_final2:.3f} s, TOPP3-SOCP t_f = {t_final3:.3f} s")
    ```

=== "Matlab"

    ```matlab
    % Step 3: interpolating spline through every point, uniform parameters on [0, 1]
    path = copp.Path.from_waypoints_interpolating(points);
    [t_final2, t_final3] = plan(path, s);
    fprintf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);
    ```

=== "C++"

    ```cpp
    // Step 3: interpolating spline through every point, uniform parameters on [0, 1]
    const auto [t_final2, t_final3] = plan(copp::Path::from_waypoints_interpolating(points_view), s);
    std::printf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);
    ```

=== "C"

    ```c
    /* Step 3: interpolating spline through every point, uniform parameters on [0, 1] */
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(points, 2, NUM_POINTS), path_options, &path));
    if (plan(path, s, &t_final2, &t_final3) != 0)
        goto cleanup;
    printf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);
    ```

二阶轨迹用时 1.046 s，三阶轨迹用时 2.697 s。作为参考，用同样的方法规划没有舍入的同一组点，二阶轨迹用时 1.010 s，三阶轨迹用时 1.265 s。舍入误差只让二阶轨迹慢了 3.6%，却让三阶轨迹慢了一倍多。

## 第 4 步：容差拟合 { #step-4 }

改用容差拟合，容差取 1、5、20、50 µm。路径参数取各点的累计弦长，归一化到 $[0,1]$。拟合后从构造报告中读出所用的段数和各轴误差的上界，再用第 2 步的函数规划。

=== "Rust"

    `SmoothingTolerance::Uniform` 对两个轴用同一个容差。`smoothing_report()` 返回 `Option`，只有容差拟合构造的路径才有报告。

    ```rust
    // Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
    let parameters: Vec<f64> = chord.iter().map(|c| c / length).collect();
    let tolerances = [0.001, 0.005, 0.02, 0.05]; // mm
    for tolerance in tolerances {
        let config = SmoothingConfig {
            tolerance: SmoothingTolerance::Uniform(tolerance),
            parameters: Some(parameters.clone()),
            ..SmoothingConfig::default()
        };
        let path = Path::from_waypoints_fitting(&points, config)?;
        let report = path.smoothing_report().expect("a fitted path has a report");
        let error: Vec<f64> = report.max_errors.iter().map(|e| 1000.0 * e).collect(); // um
        let (t_final2, t_final3) = plan(&path, &s)?;
        println!(
            "fitting {:2.0} um: {:4} spans, max error {:5.2} / {:5.2} um, TOPP2-RA t_f = {t_final2:.3} s, TOPP3-SOCP t_f = {t_final3:.3} s",
            1000.0 * tolerance,
            report.segments,
            error[0],
            error[1]
        );
    }
    ```

=== "Python"

    `smoothing_report` 是属性；`max_errors` 按轴的顺序给出各轴误差的上界，单位与数据相同。

    ```python
    # Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
    tolerances = [0.001, 0.005, 0.02, 0.05]  # mm
    for tolerance in tolerances:
        path = copp.Path.from_waypoints_fitting(points, tolerance=tolerance, parameters=chord / chord[-1])
        report = path.smoothing_report
        error = 1000.0 * np.asarray(report.max_errors)  # um
        t_final2, t_final3 = plan(path)
        print(
            f"fitting {1000.0 * tolerance:2.0f} um: {report.segments:4d} spans, max error {error[0]:5.2f} / {error[1]:5.2f} um, "
            f"TOPP2-RA t_f = {t_final2:.3f} s, TOPP3-SOCP t_f = {t_final3:.3f} s"
        )
    ```

=== "Matlab"

    `smoothing_report()` 返回结构体；`max_errors` 是列向量，按轴的顺序给出各轴误差的上界。

    ```matlab
    % Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
    for tolerance = [0.001, 0.005, 0.02, 0.05]   % mm
        path = copp.Path.from_waypoints_fitting(points, tolerance=tolerance, parameters=chord / chord(end));
        report = path.smoothing_report();
        [t_final2, t_final3] = plan(path, s);
        fprintf("fitting %2.0f um: %4d spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", ...
            1000 * tolerance, report.segments, 1000 * report.max_errors, t_final2, t_final3);
    end
    ```

=== "C++"

    `smoothing_report()` 返回 `std::optional`，只有容差拟合构造的路径才有报告。

    ```cpp
    // Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
    std::vector<double> parameters(num_points);
    for (std::size_t k = 0; k < num_points; ++k)
    {
        parameters[k] = chord[k] / length;
    }
    for (double tolerance : {0.001, 0.005, 0.02, 0.05}) // mm
    {
        copp::SmoothingConfig config;
        config.tolerance = tolerance;
        config.parameters = parameters;
        const auto path = copp::Path::from_waypoints_fitting(points_view, config);
        const auto report = path.smoothing_report();
        const auto [fit_t_final2, fit_t_final3] = plan(path, s);
        std::printf("fitting %2.0f um: %4zu spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, "
                    "TOPP3-SOCP t_f = %.3f s\n",
                    1000.0 * tolerance, report->segments, 1000.0 * report->max_errors[0],
                    1000.0 * report->max_errors[1], fit_t_final2, fit_t_final3);
    }
    ```

=== "C"

    构造报告中的数组由库分配，用完要用 `copp_smoothing_report_free` 释放。

    ```c
    /* Step 4: tolerance fitting with chord-length parameters normalized to [0, 1] */
    for (size_t k = 0; k < NUM_POINTS; ++k)
    {
        parameters[k] = chord[k] / chord[NUM_POINTS - 1];
    }
    const double tolerances[4] = {0.001, 0.005, 0.02, 0.05}; /* mm */
    for (size_t i = 0; i < 4; ++i)
    {
        copp_path_free(path);
        path = NULL;
        struct CoppSmoothingOptions fit_options;
        CHECK(copp_smoothing_default_options(&fit_options));
        fit_options.tolerance = tolerances[i];
        fit_options.parameters = (struct CoppSliceF64){parameters, NUM_POINTS};
        CHECK(copp_path_from_waypoints_fitting(
            COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(points, 2, NUM_POINTS), fit_options, &path));
        bool has_report = false;
        CHECK(copp_path_smoothing_report(path, &has_report, &report));
        if (plan(path, s, &t_final2, &t_final3) != 0)
            goto cleanup;
        printf("fitting %2.0f um: %4zu spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, "
               "TOPP3-SOCP t_f = %.3f s\n",
               1000.0 * tolerances[i], report.segments, 1000.0 * report.max_errors.data[0],
               1000.0 * report.max_errors.data[1], t_final2, t_final3);
        copp_smoothing_report_free(report);
        report = (struct CoppSmoothingReport){0};
    }
    ```

| 路径           |   段数 | 误差上界 x / y (µm) | TOPP2-RA $t_\text{f}$ | TOPP3-SOCP $t_\text{f}$ |
| -------------- | -----: | ------------------: | --------------------: | ----------------------: |
| 插值样条       |      — |       经过每个点 |               1.046 s |                 2.697 s |
| 容差拟合 1 µm  |   1846 |         0.38 / 0.31 |               1.280 s |                 4.794 s |
| 容差拟合 5 µm  |    922 |         1.93 / 2.00 |               1.053 s |                 2.863 s |
| 容差拟合 20 µm |    412 |         7.83 / 5.38 |               0.993 s |                 1.645 s |
| 容差拟合 50 µm |    250 |        8.38 / 12.86 |               0.996 s |                 1.456 s |

折线本身有 700 段。拟合一次只需几毫秒（Python，普通台式机，表中四种容差都不到 3 ms），与规划的时间相比可以忽略。

## 结果 { #results }

下图比较插值样条和容差 20 µm 的拟合路径。上图是路径对弧长的三阶导数，下图是三阶时间最优轨迹沿轮廓的速度，灰色虚线是没有舍入时的参考。

<figure markdown="span">
  ![插值样条与容差 20 µm 拟合路径的三阶导数和三阶轨迹速度](../assets/images/examples/polyline-fitting/derivative.svg)
</figure>

- **插值样条把舍入误差原样带进了路径。** 它的三阶导数沿整条轮廓来回起伏，中位数是没有舍入时的 13 倍；三阶轨迹的速度也就处处受限，大多在 42～68 mm/s 之间。
- **容差拟合抹平了大部分舍入误差。** 拟合路径三阶导数的中位数比插值样条低一个数量级，速度大多在 56～130 mm/s 之间，终端时间从 2.697 s 降到 1.645 s，少 39%。
- **拟合路径在凹处仍有较大的三阶导数。** 在 V1～V5 附近，轮廓弯得最急，拟合路径的三阶导数局部升到与插值样条相当，速度在这些地方明显下降，最低约 35 mm/s，所以它比没有舍入时的参考（1.265 s）仍慢 30%。

下图把容差从 0.5 µm 扫到 100 µm：

<figure markdown="span">
  ![左：终端时间随容差的变化；右：拟合所用的段数随容差的变化](../assets/images/examples/polyline-fitting/tolerance.svg)
</figure>

- **容差太小，拟合反而比插值更慢。** 容差拟合逼近的是折线，即相邻点之间的直线段，而不是原来的光滑曲线。折线在每个点处都有一个小折角，在两点之间偏离原曲线，偏离量（弦高）约为 $c^2/(8R)$：本例点距 $c\approx0.2\ \text{mm}$、曲率半径 $R\approx5\ \text{mm}$，弦高约 1 µm。容差不超过 2 µm 时，拟合路径只能贴着折线走，在每个折点处急转，用的段数（1612～2030）比折线的 700 段还多，三阶轨迹用时 4.3～5.5 s，比插值样条更慢。
- **容差 5 µm 时与插值样条相当，10 µm 以上明显更快**：20 µm 时少 39%，50 µm 时少 46%。再放大到 100 µm，用时只从 1.456 s 降到 1.446 s。
- **二阶轨迹几乎不受影响。** 容差不小于 5 µm 时，二阶轨迹用时都在 0.99～1.05 s 之间，与插值样条的 1.046 s 相差不大。舍入误差主要影响三阶问题。

## 容差怎么取 { #tolerance }

**下限：明显大于数据的误差。** 这里的误差包括坐标的舍入误差（本例 0.5 µm）和折线本身的弦高（本例约 1 µm）。本例中，容差要到 10 µm 左右，拟合才明显好过插值样条。CAM 输出点列时一般还有自己的弦高容差，也要计入。

**上限：工艺允许的路径偏差。** 容差约束的是拟合路径与折线在同一参数处、逐轴计算的偏差，而不是与原曲线的距离，也不是笛卡尔空间中的距离。折线本身就偏离原曲线，所以拟合路径与原曲线的距离可能比构造报告中的误差上界还大：本例容差 20 µm 时，报告的误差上界为 7.83 / 5.38 µm，拟合路径沿径向偏离原轮廓最多 9.1 µm；容差 5 µm 和 50 µm 时分别为 2.3 µm 和 16.2 µm。

在这两者之间，容差越大，路径越光滑，用时越短，但收益递减。本例取 20～50 µm 比较合适。

**拟合后核对：**

- 构造报告中的误差上界不超过容差。达不到容差时，构造会报错，不会返回超差的路径。
- 段数比折线的段数还多，说明容差太小，拟合路径在跟着折角走。
- 与插值样条比较三阶轨迹的终端时间，确认拟合确实带来了改善。

## 可以调整的参数 { #parameters }

| 参数                       | 本例取值                       | 说明                                                                       |
| -------------------------- | ------------------------------ | -------------------------------------------------------------------------- |
| 容差                       | 1、5、20、50 µm                | 第 4 步；也可以逐轴给出，见[容差拟合](../guide/path.md#fitting)            |
| 路径参数                   | 累计弦长，归一化到 $[0,1]$     | 第 4 步；点距不均匀时尤其要按弦长给出                                      |
| 速度、加速度、加加速度上限 | 150 mm/s、3000 mm/s²、$10^5$ mm/s³ | 第 2 步                                                                |
| 离散点数 $N+1$             | 2801                           | 第 2 步；要比数据点密。更密时三阶结果略有增加：20 µm 的拟合路径取 4201 个离散点时为 1.696 s |
| 线性化次数                 | 2                              | 第 2 步；再多迭代一两次，本例的结果变化都不到 2.5%                             |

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
        use copp::path::{Path, SmoothingConfig, SmoothingTolerance, SplineConfig};
        use copp::robot::Robot;
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, topp2_ra};
        use copp::solver::topp3_socp::{
            ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3ProblemBuilder, Topp3Profile, s_to_t_topp3, topp3_socp,
        };
        use nalgebra::DMatrix;
        use std::f64::consts::PI;

        const NUM_POINTS: usize = 701;
        const N: usize = 2801; // stations 0.05 mm apart, about 4 per polyline segment
        const VEL_MAX: [f64; 2] = [150.0; 2]; // mm/s
        const ACC_MAX: [f64; 2] = [3000.0; 2]; // mm/s^2
        const JERK_MAX: [f64; 2] = [1.0e5; 2]; // mm/s^3

        // Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
        fn plan(path: &Path, s: &[f64]) -> Result<(f64, f64), CoppError> {
            let mut robot = Robot::with_capacity(2, N);
            robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
            let negative = |limit: [f64; 2]| limit.map(|x| -x);
            robot
                .with_axial_velocity((&VEL_MAX[..], N), (&negative(VEL_MAX)[..], N), 0)?
                .with_axial_acceleration((&ACC_MAX[..], N), (&negative(ACC_MAX)[..], N), 0)?
                .with_axial_jerk((&JERK_MAX[..], N), (&negative(JERK_MAX)[..], N), 0)?;
            let problem = Topp2ProblemBuilder::new(&robot, (0, N - 1), (0.0, 0.0)).build()?;
            let a_ra = topp2_ra(&problem, &ReachSet2OptionsBuilder::new().build()?)?;
            let (t_final2, _) = s_to_t_topp2(s, &a_ra, 0.0)?;
            let options = ClarabelOptionsBuilder::new().build()?;
            let mut t_final3 = 0.0;
            let mut previous: Option<Topp3Profile> = None;
            for _ in 0..2 {
                let profile = {
                    // Direct linearization on the first solve, adaptive from the second
                    let (a_lin, mode) = match &previous {
                        None => (a_ra.as_slice(), LinearizationModeTopp3::Direct),
                        Some(p) => (p.a.as_slice(), LinearizationModeTopp3::GivenFeasibleAdaptive(&p.b)),
                    };
                    let problem = Topp3ProblemBuilder::new(&mut robot, 0, a_lin, (0.0, 0.0), (0.0, 0.0))
                        .with_linearization_mode(mode)
                        .build_with_linearization()?;
                    topp3_socp(&problem, &options)?
                };
                t_final3 = s_to_t_topp3(s, profile.as_parts(), 0.0)?.0;
                previous = Some(profile);
            }
            Ok((t_final2, t_final3))
        }

        fn main() -> Result<(), CoppError> {
            // Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
            let points = DMatrix::from_fn(2, NUM_POINTS, |axis, k| {
                let theta = 2.0 * PI * k as f64 / (NUM_POINTS - 1) as f64;
                let radius = 20.0 + 3.0 * (5.0 * theta).cos(); // mm
                if axis == 0 { radius * theta.cos() } else { radius * theta.sin() }
            }) // one point per column
            .map(|x| (x * 1000.0 + 0.5).floor() / 1000.0); // round to 0.001 mm
            let mut chord = vec![0.0; NUM_POINTS]; // chord length (mm)
            for k in 1..NUM_POINTS {
                let (dx, dy) = (points[(0, k)] - points[(0, k - 1)], points[(1, k)] - points[(1, k - 1)]);
                chord[k] = chord[k - 1] + (dx * dx + dy * dy).sqrt();
            }
            let length = chord[NUM_POINTS - 1];
            println!("{NUM_POINTS} points, polyline length {length:.3} mm");

            let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();

            // Step 3: interpolating spline through every point, uniform parameters on [0, 1]
            let path = Path::from_waypoints_interpolating(&points, SplineConfig::default())?;
            let (t_final2, t_final3) = plan(&path, &s)?;
            println!("{:<55}TOPP2-RA t_f = {t_final2:.3} s, TOPP3-SOCP t_f = {t_final3:.3} s", "interpolating:");

            // Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
            let parameters: Vec<f64> = chord.iter().map(|c| c / length).collect();
            let tolerances = [0.001, 0.005, 0.02, 0.05]; // mm
            for tolerance in tolerances {
                let config = SmoothingConfig {
                    tolerance: SmoothingTolerance::Uniform(tolerance),
                    parameters: Some(parameters.clone()),
                    ..SmoothingConfig::default()
                };
                let path = Path::from_waypoints_fitting(&points, config)?;
                let report = path.smoothing_report().expect("a fitted path has a report");
                let error: Vec<f64> = report.max_errors.iter().map(|e| 1000.0 * e).collect(); // um
                let (t_final2, t_final3) = plan(&path, &s)?;
                println!(
                    "fitting {:2.0} um: {:4} spans, max error {:5.2} / {:5.2} um, TOPP2-RA t_f = {t_final2:.3} s, TOPP3-SOCP t_f = {t_final3:.3} s",
                    1000.0 * tolerance,
                    report.segments,
                    error[0],
                    error[1]
                );
            }
            Ok(())
        }
        ```

    === "Python"

        ```python
        import numpy as np
        import copp_py as copp

        # Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
        num_points = 701
        theta = 2.0 * np.pi * np.arange(num_points) / (num_points - 1)
        radius = 20.0 + 3.0 * np.cos(5.0 * theta)  # mm
        points = np.column_stack([radius * np.cos(theta), radius * np.sin(theta)])  # one point per row
        points = np.floor(points * 1000.0 + 0.5) / 1000.0  # round to 0.001 mm
        step = np.diff(points, axis=0)
        chord = np.concatenate([[0.0], np.cumsum(np.sqrt(step[:, 0] ** 2 + step[:, 1] ** 2))])  # chord length (mm)
        print(f"{num_points} points, polyline length {chord[-1]:.3f} mm")

        # Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
        n = 2801  # stations 0.05 mm apart, about 4 per polyline segment
        s = np.arange(n) / (n - 1)
        vel_max = np.full(2, 150.0)  # mm/s
        acc_max = np.full(2, 3000.0)  # mm/s^2
        jerk_max = np.full(2, 1.0e5)  # mm/s^3


        def plan(path):
            robot = copp.Robot(2, capacity=n)
            robot.append_s(s)
            robot.set_q_from_path_3rd(path, 0, n)
            robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
            robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
            robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
            problem = copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
            a_lin = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
            t_final2, _ = copp.interpolation.s_to_t_topp2(s, a_lin, 0.0)
            b_lin = None  # None on the first solve: direct linearization; adaptive from the second
            for _ in range(2):
                problem = copp.solver.topp3_socp.Problem(
                    robot.constraints,
                    a_lin,
                    idx_s_start=0,
                    a_boundary=(0.0, 0.0),
                    b_boundary=(0.0, 0.0),
                    b_linearization=b_lin,
                )
                profile = copp.solver.topp3_socp.solve(problem, copp.solver.topp3_socp.Options())
                a_lin, b_lin = profile.a, profile.b
            t_final3, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
            return t_final2, t_final3


        # Step 3: interpolating spline through every point, uniform parameters on [0, 1]
        path = copp.Path.from_waypoints_interpolating(points)
        t_final2, t_final3 = plan(path)
        print(f"{'interpolating:':<55}TOPP2-RA t_f = {t_final2:.3f} s, TOPP3-SOCP t_f = {t_final3:.3f} s")

        # Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
        tolerances = [0.001, 0.005, 0.02, 0.05]  # mm
        for tolerance in tolerances:
            path = copp.Path.from_waypoints_fitting(points, tolerance=tolerance, parameters=chord / chord[-1])
            report = path.smoothing_report
            error = 1000.0 * np.asarray(report.max_errors)  # um
            t_final2, t_final3 = plan(path)
            print(
                f"fitting {1000.0 * tolerance:2.0f} um: {report.segments:4d} spans, max error {error[0]:5.2f} / {error[1]:5.2f} um, "
                f"TOPP2-RA t_f = {t_final2:.3f} s, TOPP3-SOCP t_f = {t_final3:.3f} s"
            )
        ```

    === "Matlab"

        ```matlab
        % Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
        num_points = 701;
        theta = 2 * pi * (0:num_points-1) / (num_points - 1);
        radius = 20 + 3 * cos(5 * theta);   % mm
        points = [radius .* cos(theta); radius .* sin(theta)];   % one point per column
        points = floor(points * 1000 + 0.5) / 1000;   % round to 0.001 mm
        step = diff(points, 1, 2);
        chord = [0, cumsum(sqrt(step(1, :) .^ 2 + step(2, :) .^ 2))];   % chord length (mm)
        fprintf("%d points, polyline length %.3f mm\n", num_points, chord(end));

        s = linspace(0, 1, 2801).';   % stations 0.05 mm apart, about 4 per polyline segment

        % Step 3: interpolating spline through every point, uniform parameters on [0, 1]
        path = copp.Path.from_waypoints_interpolating(points);
        [t_final2, t_final3] = plan(path, s);
        fprintf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);

        % Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
        for tolerance = [0.001, 0.005, 0.02, 0.05]   % mm
            path = copp.Path.from_waypoints_fitting(points, tolerance=tolerance, parameters=chord / chord(end));
            report = path.smoothing_report();
            [t_final2, t_final3] = plan(path, s);
            fprintf("fitting %2.0f um: %4d spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", ...
                1000 * tolerance, report.segments, 1000 * report.max_errors, t_final2, t_final3);
        end

        % Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
        function [t_final2, t_final3] = plan(path, s)
            vel_max = [150; 150];     % mm/s
            acc_max = [3000; 3000];   % mm/s^2
            jerk_max = [1e5; 1e5];    % mm/s^3
            n = numel(s);
            robot = copp.Robot(2, Capacity=n);
            robot.append_s(s);
            robot.set_q_from_path_3rd(path);
            robot.add_velocity_limits(vel_max, -vel_max);
            robot.add_acceleration_limits(acc_max, -acc_max);
            robot.add_jerk_limits(jerk_max, -jerk_max);
            problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
            a_lin = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
            t_final2 = copp.interpolation.s_to_t_topp2(s, a_lin);
            b_lin = [];   % empty on the first solve: direct linearization; adaptive from the second
            for i = 1:2
                problem = copp.solver.topp3.Problem(robot, a_lin, ...
                    idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
                profile = copp.solver.topp3_socp.solve(problem);
                a_lin = profile.a;
                b_lin = profile.b;
            end
            t_final3 = copp.interpolation.s_to_t_topp3(s, profile);
        end
        ```

    === "C++"

        ```cpp
        #include <cmath>
        #include <cstdio>
        #include <utility>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr std::size_t num_points = 701;
        constexpr std::size_t n = 2801; // stations 0.05 mm apart, about 4 per polyline segment
        const std::vector<double> vel_max(2, 150.0), vel_min(2, -150.0);   // mm/s
        const std::vector<double> acc_max(2, 3000.0), acc_min(2, -3000.0); // mm/s^2
        const std::vector<double> jerk_max(2, 1.0e5), jerk_min(2, -1.0e5); // mm/s^3

        // Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice
        std::pair<double, double> plan(const copp::Path &path, const std::vector<double> &s)
        {
            copp::Robot robot(2, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            robot.add_velocity_limits(vel_max, vel_min, 0, n)
                .add_acceleration_limits(acc_max, acc_min, 0, n)
                .add_jerk_limits(jerk_max, jerk_min, 0, n);
            copp::solver::topp2_ra::Problem problem2{robot.constraints(), copp::IndexInterval{0, n - 1},
                                                     copp::Boundary2{0.0, 0.0}};
            std::vector<double> a_lin = copp::solver::topp2_ra::solve(problem2);
            const double t_final2 = copp::interpolation::s_to_t_topp2(s, a_lin, 0.0).t_final;
            std::vector<double> b_lin; // empty on the first solve: direct linearization; adaptive from the second
            double t_final3 = 0.0;
            for (int i = 0; i < 2; ++i)
            {
                copp::solver::topp3::Problem problem{robot.constraints(), a_lin, 0, copp::Boundary3{0.0, 0.0, 0.0, 0.0},
                                                     1, 1.0e-10, b_lin};
                auto profile = copp::solver::topp3_socp::solve(problem);
                t_final3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
                a_lin = profile.a;
                b_lin = profile.b;
            }
            return {t_final2, t_final3};
        }

        int main()
        {
            // Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code
            const double pi = 3.14159265358979323846;
            std::vector<double> points(2 * num_points); // column-major 2 x num_points: one point per column
            for (std::size_t k = 0; k < num_points; ++k)
            {
                const double theta = 2.0 * pi * static_cast<double>(k) / static_cast<double>(num_points - 1);
                const double radius = 20.0 + 3.0 * std::cos(5.0 * theta); // mm
                points[2 * k] = std::floor(radius * std::cos(theta) * 1000.0 + 0.5) / 1000.0; // round to 0.001 mm
                points[2 * k + 1] = std::floor(radius * std::sin(theta) * 1000.0 + 0.5) / 1000.0;
            }
            std::vector<double> chord(num_points, 0.0); // chord length (mm)
            for (std::size_t k = 1; k < num_points; ++k)
            {
                const double dx = points[2 * k] - points[2 * k - 2], dy = points[2 * k + 1] - points[2 * k - 1];
                chord[k] = chord[k - 1] + std::sqrt(dx * dx + dy * dy);
            }
            const double length = chord.back();
            std::printf("%zu points, polyline length %.3f mm\n", num_points, length);
            const auto points_view = copp::MatrixView::column_major(points.data(), 2, num_points);

            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }

            // Step 3: interpolating spline through every point, uniform parameters on [0, 1]
            const auto [t_final2, t_final3] = plan(copp::Path::from_waypoints_interpolating(points_view), s);
            std::printf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);

            // Step 4: tolerance fitting with chord-length parameters normalized to [0, 1]
            std::vector<double> parameters(num_points);
            for (std::size_t k = 0; k < num_points; ++k)
            {
                parameters[k] = chord[k] / length;
            }
            for (double tolerance : {0.001, 0.005, 0.02, 0.05}) // mm
            {
                copp::SmoothingConfig config;
                config.tolerance = tolerance;
                config.parameters = parameters;
                const auto path = copp::Path::from_waypoints_fitting(points_view, config);
                const auto report = path.smoothing_report();
                const auto [fit_t_final2, fit_t_final3] = plan(path, s);
                std::printf("fitting %2.0f um: %4zu spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, "
                            "TOPP3-SOCP t_f = %.3f s\n",
                            1000.0 * tolerance, report->segments, 1000.0 * report->max_errors[0],
                            1000.0 * report->max_errors[1], fit_t_final2, fit_t_final3);
            }
            return 0;
        }
        ```

    === "C"

        ```c
        #include <math.h>
        #include <stdbool.h>
        #include <stdio.h>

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
            NUM_POINTS = 701,
            NUM_S = 2801 /* stations 0.05 mm apart, about 4 per polyline segment */
        };

        /* Step 2: per-axis velocity, acceleration and jerk limits; TOPP2-RA, then TOPP3-SOCP linearized twice.
         * plan returns 0 on success. */
        static const double VEL_MAX[2] = {150.0, 150.0}, VEL_MIN[2] = {-150.0, -150.0};     /* mm/s */
        static const double ACC_MAX[2] = {3000.0, 3000.0}, ACC_MIN[2] = {-3000.0, -3000.0}; /* mm/s^2 */
        static const double JERK_MAX[2] = {1.0e5, 1.0e5}, JERK_MIN[2] = {-1.0e5, -1.0e5};   /* mm/s^3 */

        static int plan(const struct CoppPath *path, const double *s, double *t_final2, double *t_final3)
        {
            int rc = 1;
            struct CoppRobot *robot = NULL;
            struct CoppVecF64 a_ra = {0}, t_s = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            CHECK(copp_robot_create(2, NUM_S, &robot));
            CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
            CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
            CHECK(copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){VEL_MAX, 2}, (struct CoppSliceF64){VEL_MIN, 2}));
            CHECK(copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){ACC_MAX, 2}, (struct CoppSliceF64){ACC_MIN, 2}));
            CHECK(copp_add_axial_jerk_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){JERK_MAX, 2}, (struct CoppSliceF64){JERK_MIN, 2}));

            struct Topp2RaOptions options2;
            CHECK(topp2_ra_default_options(&options2));
            struct Topp2Problem problem2 = {robot, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(problem2, options2, &a_ra));
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S}, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0.0,
                                  t_final2, &t_s));

            struct CoppClarabelOptions options3;
            CHECK(copp_clarabel_default_options(&options3));
            struct Topp3Problem problem3 = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor; b_linearization empty: direct linearization */
            };
            for (size_t i = 0; i < 2; ++i)
            {
                CHECK(topp3_socp(problem3, options3, &next));
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
                /* adaptive linearization from the second solve */
                problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            }
            copp_vec_f64_free(t_s);
            t_s = (struct CoppVecF64){0};
            CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  0.0,
                                  t_final3,
                                  &t_s));
            rc = 0;

        cleanup:
            copp_vec_f64_free(t_s);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_vec_f64_free(a_ra);
            copp_robot_free(robot);
            return rc;
        }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppSmoothingReport report = {0};
            double points[2 * NUM_POINTS], chord[NUM_POINTS], parameters[NUM_POINTS], s[NUM_S];
            double t_final2 = 0.0, t_final3 = 0.0;

            /* Step 1: a cam contour with 5 lobes, 701 points about 0.2 mm apart, rounded to 0.001 mm as in G-code.
             * points is column-major 2 x NUM_POINTS: one point per column */
            for (size_t k = 0; k < NUM_POINTS; ++k)
            {
                const double theta = 2.0 * 3.14159265358979323846 * (double)k / (double)(NUM_POINTS - 1);
                const double radius = 20.0 + 3.0 * cos(5.0 * theta); /* mm */
                points[2 * k] = floor(radius * cos(theta) * 1000.0 + 0.5) / 1000.0; /* round to 0.001 mm */
                points[2 * k + 1] = floor(radius * sin(theta) * 1000.0 + 0.5) / 1000.0;
            }
            chord[0] = 0.0; /* chord length (mm) */
            for (size_t k = 1; k < NUM_POINTS; ++k)
            {
                const double dx = points[2 * k] - points[2 * k - 2], dy = points[2 * k + 1] - points[2 * k - 1];
                chord[k] = chord[k - 1] + sqrt(dx * dx + dy * dy);
            }
            printf("%d points, polyline length %.3f mm\n", NUM_POINTS, chord[NUM_POINTS - 1]);

            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }

            /* Step 3: interpolating spline through every point, uniform parameters on [0, 1] */
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(points, 2, NUM_POINTS), path_options, &path));
            if (plan(path, s, &t_final2, &t_final3) != 0)
                goto cleanup;
            printf("%-55sTOPP2-RA t_f = %.3f s, TOPP3-SOCP t_f = %.3f s\n", "interpolating:", t_final2, t_final3);

            /* Step 4: tolerance fitting with chord-length parameters normalized to [0, 1] */
            for (size_t k = 0; k < NUM_POINTS; ++k)
            {
                parameters[k] = chord[k] / chord[NUM_POINTS - 1];
            }
            const double tolerances[4] = {0.001, 0.005, 0.02, 0.05}; /* mm */
            for (size_t i = 0; i < 4; ++i)
            {
                copp_path_free(path);
                path = NULL;
                struct CoppSmoothingOptions fit_options;
                CHECK(copp_smoothing_default_options(&fit_options));
                fit_options.tolerance = tolerances[i];
                fit_options.parameters = (struct CoppSliceF64){parameters, NUM_POINTS};
                CHECK(copp_path_from_waypoints_fitting(
                    COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(points, 2, NUM_POINTS), fit_options, &path));
                bool has_report = false;
                CHECK(copp_path_smoothing_report(path, &has_report, &report));
                if (plan(path, s, &t_final2, &t_final3) != 0)
                    goto cleanup;
                printf("fitting %2.0f um: %4zu spans, max error %5.2f / %5.2f um, TOPP2-RA t_f = %.3f s, "
                       "TOPP3-SOCP t_f = %.3f s\n",
                       1000.0 * tolerances[i], report.segments, 1000.0 * report.max_errors.data[0],
                       1000.0 * report.max_errors.data[1], t_final2, t_final3);
                copp_smoothing_report_free(report);
                report = (struct CoppSmoothingReport){0};
            }
            rc = 0;

        cleanup:
            copp_smoothing_report_free(report);
            copp_path_free(path);
            return rc;
        }
        ```

运行后的输出如下，五种语言实测结果相同。

```text
701 points, polyline length 141.876 mm
interpolating:                                         TOPP2-RA t_f = 1.046 s, TOPP3-SOCP t_f = 2.697 s
fitting  1 um: 1846 spans, max error  0.38 /  0.31 um, TOPP2-RA t_f = 1.280 s, TOPP3-SOCP t_f = 4.794 s
fitting  5 um:  922 spans, max error  1.93 /  2.00 um, TOPP2-RA t_f = 1.053 s, TOPP3-SOCP t_f = 2.863 s
fitting 20 um:  412 spans, max error  7.83 /  5.38 um, TOPP2-RA t_f = 0.993 s, TOPP3-SOCP t_f = 1.645 s
fitting 50 um:  250 spans, max error  8.38 / 12.86 um, TOPP2-RA t_f = 0.996 s, TOPP3-SOCP t_f = 1.456 s
```

## 相关页面 { #related }

- [使用指南：容差拟合](../guide/path.md#fitting)：容差拟合的全部选项。
- [二阶与三阶对比](second-vs-third.md)：三阶问题的线性化次数、TOPP3-SOCP 与 TOPP3-LP 的取舍。
- [平面轮廓：进给速度与限速区](planar-contour.md)：XY 轮廓上的合成速度约束和限速区。
- [三阶工作流](../guide/third-order.md)：三阶问题的完整步骤。
