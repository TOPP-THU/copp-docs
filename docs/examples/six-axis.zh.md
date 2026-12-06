# 六轴关节路径

一台六轴机械臂在关节空间里依次经过 6 个路径点。各关节的速度、加速度、加加速度上限各不相同，单位是度。本例求出二阶、三阶时间最优轨迹，读出经过每个路径点的时刻，再分析是哪个关节限制了节拍：把某个关节的约束放宽 20%，用时能缩短多少。

求解、时间重建和插补输出的写法与[快速上手](../get-started/quickstart.md)相同，下文只简要带过，完整程序见[完整代码](#full-code)。

## 问题设置 { #setup }

运动规划器给出 6 个关节空间路径点：机械臂从 $P_0$ 静止出发，依次经过 $P_1$～$P_4$ 而不停下，在 $P_5$ 停下。

| 路径点 | J1 (°) | J2 (°) | J3 (°) | J4 (°) | J5 (°) | J6 (°) |
| ------ | -----: | -----: | -----: | -----: | -----: | -----: |
| $P_0$  |      0 |    -20 |     40 |      0 |     70 |      0 |
| $P_1$  |     30 |    -10 |     35 |     20 |     60 |     45 |
| $P_2$  |     75 |     10 |     20 |     40 |     45 |    120 |
| $P_3$  |    110 |     -5 |     45 |     10 |     80 |    150 |
| $P_4$  |    140 |    -25 |     60 |    -30 |     65 |     90 |
| $P_5$  |    160 |    -15 |     50 |    -45 |     50 |     60 |

各关节的约束（上下限对称）：

| 关节                 |   J1 |   J2 |   J3 |   J4 |   J5 |    J6 |
| -------------------- | ---: | ---: | ---: | ---: | ---: | ----: |
| 速度 (°/s)           |  180 |  160 |  180 |  360 |  360 |   400 |
| 加速度 (°/s²)        |  450 |  400 |  450 |  900 |  900 |  1000 |
| 加加速度 (°/s³，三阶) | 4500 | 4000 | 4500 | 9000 | 9000 | 10000 |

速度上限一般能在机器人的产品手册上查到；加速度、加加速度上限通常要向厂家确认，或者按负载估算。本例按速度上限的 2.5 倍、加速度上限的 10 倍取值。

## 第 1 步：路径点和约束换算成弧度 { #step-1 }

COPP 不限定单位，但同一个问题中的各个量要一致：路径 $\boldsymbol{q}(s)$ 用弧度，速度约束就要用 rad/s，加速度约束用 rad/s²，依此类推。本例把路径点和约束都先换算成弧度，输出时再换回度。

路径用 `from_waypoints_interpolating` 构造，与快速上手相同，只是维数为 6。默认情况下，各路径点在 $s$ 上均匀分布：$P_k$ 位于 $s=k/5$。

=== "Rust"

    路径点矩阵的每列是一个路径点。需要在 `Cargo.toml` 中加入 `nalgebra = "0.35"`。

    ```rust
    // Step 1: joint-space waypoints in degrees (one waypoint per column), converted to radians
    let waypoints = DMatrix::from_row_slice(
        DIM,
        6,
        &[
            0.0, 30.0, 75.0, 110.0, 140.0, 160.0, // J1
            -20.0, -10.0, 10.0, -5.0, -25.0, -15.0, // J2
            40.0, 35.0, 20.0, 45.0, 60.0, 50.0, // J3
            0.0, 20.0, 40.0, 10.0, -30.0, -45.0, // J4
            70.0, 60.0, 45.0, 80.0, 65.0, 50.0, // J5
            0.0, 45.0, 120.0, 150.0, 90.0, 60.0, // J6
        ],
    )
    .map(f64::to_radians);
    let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;

    // Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
    let to_rad = |v: [f64; DIM]| v.map(f64::to_radians);
    let vel_max = to_rad([180.0, 160.0, 180.0, 360.0, 360.0, 400.0]);
    let acc_max = to_rad([450.0, 400.0, 450.0, 900.0, 900.0, 1000.0]);
    let jerk_max = to_rad([4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0]);
    ```

=== "Python"

    `waypoints_deg` 的每行是一个路径点。

    ```python
    # Step 1: joint-space waypoints in degrees (one waypoint per row), converted to radians
    waypoints_deg = np.array([
        [0.0, -20.0, 40.0, 0.0, 70.0, 0.0],
        [30.0, -10.0, 35.0, 20.0, 60.0, 45.0],
        [75.0, 10.0, 20.0, 40.0, 45.0, 120.0],
        [110.0, -5.0, 45.0, 10.0, 80.0, 150.0],
        [140.0, -25.0, 60.0, -30.0, 65.0, 90.0],
        [160.0, -15.0, 50.0, -45.0, 50.0, 60.0],
    ])
    path = copp.Path.from_waypoints_interpolating(np.deg2rad(waypoints_deg))

    # Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
    vel_max = np.deg2rad([180.0, 160.0, 180.0, 360.0, 360.0, 400.0])
    acc_max = np.deg2rad([450.0, 400.0, 450.0, 900.0, 900.0, 1000.0])
    jerk_max = np.deg2rad([4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0])
    ```

=== "Matlab"

    `waypoints_deg` 的每列是一个路径点。

    ```matlab
    % Step 1: joint-space waypoints in degrees (one waypoint per column), converted to radians
    waypoints_deg = [  0,  30,  75, 110, 140, 160;    % J1
                     -20, -10,  10,  -5, -25, -15;    % J2
                      40,  35,  20,  45,  60,  50;    % J3
                       0,  20,  40,  10, -30, -45;    % J4
                      70,  60,  45,  80,  65,  50;    % J5
                       0,  45, 120, 150,  90,  60];   % J6
    path = copp.Path.from_waypoints_interpolating(deg2rad(waypoints_deg));

    % Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
    vel_max = deg2rad([180; 160; 180; 360; 360; 400]);
    acc_max = deg2rad([450; 400; 450; 900; 900; 1000]);
    jerk_max = deg2rad([4500; 4000; 4500; 9000; 9000; 10000]);
    ```

=== "C++"

    这里按每行一个关节写出路径点，再用 `MatrixView::row_major` 传入：矩阵仍是“每列一个路径点”。

    ```cpp
    // Step 1: joint-space waypoints in degrees (one row per joint), converted to radians
    std::vector<double> waypoints = {
        0.0, 30.0, 75.0, 110.0, 140.0, 160.0,   // J1
        -20.0, -10.0, 10.0, -5.0, -25.0, -15.0, // J2
        40.0, 35.0, 20.0, 45.0, 60.0, 50.0,     // J3
        0.0, 20.0, 40.0, 10.0, -30.0, -45.0,    // J4
        70.0, 60.0, 45.0, 80.0, 65.0, 50.0,     // J5
        0.0, 45.0, 120.0, 150.0, 90.0, 60.0,    // J6
    };
    for (double &x : waypoints)
    {
        x *= kDegToRad;
    }
    auto path = copp::Path::from_waypoints_interpolating(
        copp::MatrixView::row_major(waypoints.data(), dim, 6));

    // Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
    std::vector<double> vel_max = {180.0, 160.0, 180.0, 360.0, 360.0, 400.0};
    std::vector<double> acc_max = {450.0, 400.0, 450.0, 900.0, 900.0, 1000.0};
    std::vector<double> jerk_max = {4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0};
    for (std::size_t j = 0; j < dim; ++j)
    {
        vel_max[j] *= kDegToRad;
        acc_max[j] *= kDegToRad;
        jerk_max[j] *= kDegToRad;
    }
    ```

=== "C"

    路径点按列主序存成 `DIM`×`NUM_WAYPOINTS` 矩阵，每列（代码中的每一行）是一个路径点。

    ```c
    /* Step 1: joint-space waypoints in degrees, one waypoint (J1..J6) per line, converted to radians */
    double waypoints[DIM * NUM_WAYPOINTS] = {
        0.0, -20.0, 40.0, 0.0, 70.0, 0.0,
        30.0, -10.0, 35.0, 20.0, 60.0, 45.0,
        75.0, 10.0, 20.0, 40.0, 45.0, 120.0,
        110.0, -5.0, 45.0, 10.0, 80.0, 150.0,
        140.0, -25.0, 60.0, -30.0, 65.0, 90.0,
        160.0, -15.0, 50.0, -45.0, 50.0, 60.0,
    };
    for (size_t i = 0; i < DIM * NUM_WAYPOINTS; ++i)
    {
        waypoints[i] *= DEG_TO_RAD;
    }
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));

    /* Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians */
    double vel_max[DIM] = {180.0, 160.0, 180.0, 360.0, 360.0, 400.0};
    double acc_max[DIM] = {450.0, 400.0, 450.0, 900.0, 900.0, 1000.0};
    double jerk_max[DIM] = {4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0};
    for (size_t j = 0; j < DIM; ++j)
    {
        vel_max[j] *= DEG_TO_RAD;
        acc_max[j] *= DEG_TO_RAD;
        jerk_max[j] *= DEG_TO_RAD;
    }
    ```

## 第 2 步：构造 Robot，求解 TOPP2-RA { #step-2 }

在 $[0,1]$ 上均匀取 1001 个离散点，把路径的导数存进 `Robot`，加上各关节的速度、加速度约束，再求解 TOPP2-RA。后面的第 5 步要换一组约束反复求解，所以这里把“构造 `Robot`”和“求解 TOPP2-RA”各写成一个函数。

=== "Rust"

    ```rust
    // Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
    fn build_robot(path: &Path, s: &[f64], vel: &[f64], acc: &[f64]) -> Result<Robot<usize>, CoppError> {
        let vel_min: Vec<f64> = vel.iter().map(|v| -v).collect();
        let acc_min: Vec<f64> = acc.iter().map(|a| -a).collect();
        let mut robot = Robot::with_capacity(DIM, N);
        robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
        robot
            .with_axial_velocity((vel, N), (vel_min.as_slice(), N), 0)?
            .with_axial_acceleration((acc, N), (acc_min.as_slice(), N), 0)?;
        Ok(robot)
    }

    fn solve_topp2(robot: &Robot<usize>) -> Result<Vec<f64>, CoppError> {
        let problem = Topp2ProblemBuilder::new(robot, (0, N - 1), (0.0, 0.0)).build()?;
        let options = ReachSet2OptionsBuilder::new().build()?;
        topp2_ra(&problem, &options)
    }
    ```

=== "Python"

    ```python
    # Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
    def build_robot(vel, acc):
        robot = copp.Robot(dim, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        robot.add_velocity_limits(vel, -vel, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc, -acc, start_idx_s=0, length=n)
        return robot


    def solve_topp2(robot):
        problem = copp.solver.topp2_ra.Problem(
            robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
        )
        return copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    ```

=== "Matlab"

    函数写在脚本末尾。

    ```matlab
    % Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
    function robot = build_robot(path, s, vel, acc)
        robot = copp.Robot(numel(vel), Capacity=numel(s));
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        robot.add_velocity_limits(vel, -vel);
        robot.add_acceleration_limits(acc, -acc);
    end

    function a = solve_topp2(robot, n)
        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
    end
    ```

=== "C++"

    ```cpp
    // Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
    copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s,
                            const std::vector<double> &vel, const std::vector<double> &acc)
    {
        std::vector<double> vel_min(dim), acc_min(dim);
        for (std::size_t j = 0; j < dim; ++j)
        {
            vel_min[j] = -vel[j];
            acc_min[j] = -acc[j];
        }
        copp::Robot robot(dim, n);
        robot.append_s(s).set_q_from_path_3rd(path, 0, n);
        robot.add_velocity_limits(vel, vel_min, 0, n).add_acceleration_limits(acc, acc_min, 0, n);
        return robot;
    }

    std::vector<double> solve_topp2(copp::Robot &robot)
    {
        namespace topp2 = copp::solver::topp2_ra;
        topp2::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{0.0, 0.0}};
        return topp2::solve(problem);
    }
    ```

=== "C"

    ```c
    /* Step 2: a robot with the given velocity and acceleration limits, and TOPP2-RA */
    static enum CoppStatus build_robot(const struct CoppPath *path, const double *s,
                                       const double *vel, const double *acc, struct CoppRobot **out)
    {
        double vel_min[DIM], acc_min[DIM];
        for (size_t j = 0; j < DIM; ++j)
        {
            vel_min[j] = -vel[j];
            acc_min[j] = -acc[j];
        }
        struct CoppRobot *robot = NULL;
        enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
        if (status == COPP_STATUS_OK)
            status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
        if (status == COPP_STATUS_OK)
            status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){vel, DIM}, (struct CoppSliceF64){vel_min, DIM});
        if (status == COPP_STATUS_OK)
            status = copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){acc, DIM}, (struct CoppSliceF64){acc_min, DIM});
        if (status != COPP_STATUS_OK)
        {
            copp_robot_free(robot);
            return status;
        }
        *out = robot;
        return COPP_STATUS_OK;
    }

    static enum CoppStatus solve_topp2(struct CoppRobot *robot, struct CoppVecF64 *out_a)
    {
        struct Topp2RaOptions options;
        enum CoppStatus status = topp2_ra_default_options(&options);
        if (status != COPP_STATUS_OK)
            return status;
        struct Topp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
        return topp2_ra(problem, options, out_a);
    }
    ```

二阶轨迹用时 $t_\text{f}=1.712\ \text{s}$，求解一次（包括构造 `Robot`）约 2 ms。

## 第 3 步：求解三阶轨迹 { #step-3 }

追加各关节的加加速度约束，以 TOPP2-RA 的结果为参考曲线求解 TOPP3-SOCP，再以第一次的解为参考曲线求解一次，写法与快速上手的[三阶轨迹](../get-started/quickstart.md#third-order)相同。三阶轨迹用时 $t_\text{f}=1.862\ \text{s}$，比二阶多 8.7%。

## 第 4 步：读出经过各路径点的时刻 { #step-4 }

求解后得到的 `t_s` 是到达每个离散点的时刻。路径点 $P_k$ 位于 $s=k/5$；本例有 $N=1000$ 个区间，能被 5 整除，所以 $P_k$ 恰好是第 $200k$ 个离散点，直接取出对应的 `t_s` 即可。夹爪、焊枪等外部设备需要在某个路径点处动作时，就用这个时刻来同步。

=== "Rust"

    ```rust
    // Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
    let times: Vec<String> = (0..6).map(|k| format!("{:.3}", t_s3[k * (N - 1) / 5])).collect();
    println!("waypoint times (s): {}", times.join(" "));
    ```

=== "Python"

    ```python
    # Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
    idx_waypoints = np.arange(6) * (n - 1) // 5
    print("waypoint times (s):", " ".join(f"{t:.3f}" for t in t_s3[idx_waypoints]))
    ```

=== "Matlab"

    ```matlab
    % Step 4: waypoint k sits at s = k/5, i.e. at station 200 k + 1 (1-based); read its arrival time
    idx_waypoints = 1 + (0:5) * (n - 1) / 5;
    fprintf("waypoint times (s):%s\n", sprintf(" %.3f", t_s3(idx_waypoints)));
    ```

=== "C++"

    ```cpp
    // Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
    std::printf("waypoint times (s):");
    for (std::size_t k = 0; k < 6; ++k)
    {
        std::printf(" %.3f", time3.t_s[k * (n - 1) / 5]);
    }
    std::printf("\n");
    ```

=== "C"

    ```c
    /* Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time */
    printf("waypoint times (s):");
    for (size_t k = 0; k < NUM_WAYPOINTS; ++k)
    {
        printf(" %.3f", t_s3.data[k * (NUM_S - 1) / 5]);
    }
    printf("\n");
    ```

| 路径点         | $P_0$ | $P_1$ | $P_2$ | $P_3$ | $P_4$ | $P_5$ |
| -------------- | ----: | ----: | ----: | ----: | ----: | ----: |
| 经过时刻 (s)   | 0.000 | 0.433 | 0.755 | 1.107 | 1.477 | 1.862 |

如果 $N$ 不能被路径点间隔数整除，路径点就落在两个离散点之间，可以取最近的离散点，或者在相邻两个离散点的时刻之间插值。

## 第 5 步：哪个关节限制了节拍 { #step-5 }

每次把一个关节的速度、加速度上限放宽 20%，其余关节不变，重新求解 TOPP2-RA，看用时缩短多少。TOPP2-RA 求解一次只要几毫秒，把 6 个关节都试一遍也很快。

=== "Rust"

    ```rust
    // Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
    for j in 0..DIM {
        let (mut vel, mut acc) = (vel_max, acc_max);
        vel[j] *= 1.2;
        acc[j] *= 1.2;
        let a_j = solve_topp2(&build_robot(&path, &s, &vel, &acc)?)?;
        let (t_j, _) = s_to_t_topp2(&s, &a_j, 0.0)?;
        println!("relax J{}: t_f = {t_j:.3} s ({:+.1} %)", j + 1, 100.0 * (t_j / t_final - 1.0));
    }
    ```

=== "Python"

    ```python
    # Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
    for j in range(dim):
        vel, acc = vel_max.copy(), acc_max.copy()
        vel[j] *= 1.2
        acc[j] *= 1.2
        t_j, _ = copp.interpolation.s_to_t_topp2(s, solve_topp2(build_robot(vel, acc)), 0.0)
        print(f"relax J{j + 1}: t_f = {t_j:.3f} s ({100.0 * (t_j / t_final - 1.0):+.1f} %)")
    ```

=== "Matlab"

    ```matlab
    % Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
    for j = 1:dim
        vel = vel_max;
        acc = acc_max;
        vel(j) = 1.2 * vel(j);
        acc(j) = 1.2 * acc(j);
        t_j = copp.interpolation.s_to_t_topp2(s, solve_topp2(build_robot(path, s, vel, acc), n));
        fprintf("relax J%d: t_f = %.3f s (%+.1f %%)\n", j, t_j, 100 * (t_j / t_final - 1));
    end
    ```

=== "C++"

    ```cpp
    // Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
    for (std::size_t j = 0; j < dim; ++j)
    {
        std::vector<double> vel = vel_max, acc = acc_max;
        vel[j] *= 1.2;
        acc[j] *= 1.2;
        copp::Robot relaxed = build_robot(path, s, vel, acc);
        auto a_j = solve_topp2(relaxed);
        const double t_j = copp::interpolation::s_to_t_topp2(s, a_j, 0.0).t_final;
        std::printf("relax J%zu: t_f = %.3f s (%+.1f %%)\n", j + 1, t_j, 100.0 * (t_j / time.t_final - 1.0));
    }
    ```

=== "C"

    ```c
    /* Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA */
    for (size_t j = 0; j < DIM; ++j)
    {
        double vel[DIM], acc[DIM], t_j = 0.0;
        for (size_t i = 0; i < DIM; ++i)
        {
            vel[i] = vel_max[i];
            acc[i] = acc_max[i];
        }
        vel[j] *= 1.2;
        acc[j] *= 1.2;
        CHECK(build_robot(path, s, vel, acc, &relaxed));
        CHECK(solve_topp2(relaxed, &a_j));
        CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                              (struct CoppSliceF64){a_j.data, a_j.len},
                              0.0,
                              &t_j,
                              &t_s_j));
        printf("relax J%zu: t_f = %.3f s (%+.1f %%)\n", j + 1, t_j, 100.0 * (t_j / t_final - 1.0));
        copp_robot_free(relaxed);
        relaxed = NULL;
        copp_vec_f64_free(a_j);
        a_j = (struct CoppVecF64){0};
        copp_vec_f64_free(t_s_j);
        t_s_j = (struct CoppVecF64){0};
    }
    ```

## 第 6 步：输出到控制器 { #step-6 }

在 1 ms 的时间网格上求出 $s(t_i)$ 和 $\boldsymbol{q}(t_i)$，换回度后下发给控制器。需要速度、加速度前馈时，按链式法则由 $\boldsymbol{q}'$、$\boldsymbol{q}''$ 换算，见[输出到控制周期](../guide/output-sampling.md)。

=== "Rust"

    ```rust
    // Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
    let dt = 1e-3;
    let s_t3 = t_to_s_topp3(
        &s,
        profile.as_parts(),
        &t_s3,
        InterpolationMode::UniformTimeGrid(0.0, dt, true),
    )?;
    let q_t3_deg = path.evaluate_q(&s_t3)?.q.map(f64::to_degrees); // shape (DIM, s_t3.len())
    ```

=== "Python"

    ```python
    # Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
    dt = 1.0e-3
    s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, dt, t0=0.0, include_final=True)
    q_t3_deg = np.rad2deg(path.evaluate_q(s_t3).q)  # shape (len(s_t3), dim)
    ```

=== "Matlab"

    ```matlab
    % Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
    dt = 1e-3;
    s_t3 = copp.interpolation.t_to_s_topp3(s, profile, t_s3, dt=dt, include_final=true);
    q_t3_deg = rad2deg(path.evaluate_q(s_t3));   % dim x numel(s_t3)
    ```

=== "C++"

    ```cpp
    // Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
    const double dt = 1.0e-3;
    auto s_t3 = copp::interpolation::t_to_s_topp3_uniform(s, profile, time3.t_s, dt);
    auto q_t3 = path.evaluate_q(s_t3).q; // dim x s_t3.size(), radians
    std::vector<double> q_last_deg(dim);
    for (std::size_t j = 0; j < dim; ++j)
    {
        q_last_deg[j] = q_t3(j, s_t3.size() - 1) / kDegToRad;
    }
    ```

=== "C"

    ```c
    /* Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller */
    const double dt = 1.0e-3;
    CHECK(copp_t_to_s_uniform_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  (struct CoppSliceF64){t_s3.data, t_s3.len},
                                  0.0,
                                  dt,
                                  true,
                                  &s_t3));
    /* q_t3 is column-major DIM x s_t3.len, in radians: joint j of sample i is q_t3.data[j + i * DIM]. */
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q_t3, &dq_t3, &ddq_t3));
    double q_last_deg[DIM];
    for (size_t j = 0; j < DIM; ++j)
    {
        q_last_deg[j] = q_t3.data[j + (s_t3.len - 1) * DIM] / DEG_TO_RAD;
    }
    ```

## 结果 { #results }

上图是三阶轨迹的各关节角；下图按 1 ms 插补序列差分，标出每个关节在哪些时间段达到了速度、加速度或加加速度上限的 98% 以上。

<figure markdown="span">
  ![三阶轨迹的关节角，以及各关节起作用的约束](../assets/images/examples/six-axis/bottleneck.svg)
</figure>

- **没有一个关节达到速度上限。** 路径点之间的距离不长，关节还没加速到最高速度就要开始减速，真正起作用的是加速度和加加速度约束。对这样的动作，提高速度上限不会缩短用时。
- **不同路段由不同的关节限制。** 开头一段主要是 J1，中间 J3、J2、J6 轮流起作用，最后一段又回到 J1、J2。J4 的约束从未起作用，J5 只有一瞬间。

把第 5 步的结果画成下图。三阶一列的做法相同：把加加速度上限也放宽 20%，再按第 3 步求解三阶轨迹。

<figure markdown="span">
  ![把一个关节的约束放宽 20% 后，二阶、三阶轨迹用时缩短的比例](../assets/images/examples/six-axis/whatif.svg)
</figure>

- **放宽 J1 最有用**：二阶用时缩短 3.3%，三阶缩短 2.7%。放宽 J4、J5 没有任何作用，和上图一致。
- **TOPP2-RA 给出的排序与三阶完全一致**：J1 > J2 > J3 > J6 > J4、J5。三阶求解一次（两次线性化）约 0.4 s，TOPP2-RA 一次约 2 ms，用 TOPP2-RA 先做筛选，再对少数候选算三阶即可。
- **放宽 20% 最多只缩短约 3%。** 每个关节只在自己起作用的那几段上带来收益，其他路段仍被别的关节限制。

## 可以调整的参数 { #parameters }

| 参数           | 本例取值                         | 说明                                                                                     |
| -------------- | -------------------------------- | ---------------------------------------------------------------------------------------- |
| 路径点         | 6 个                             | 修改第 1 步中的矩阵                                                                      |
| 各关节约束     | 见上表                           | 每个关节可以不同；也可以随 $s$ 变化，见[设置约束](../guide/constraints.md)               |
| 离散点数 $N+1$ | 1001                             | 取 $N$ 为路径点间隔数的整数倍，路径点就恰好落在离散点上                                  |
| 放宽比例       | 20%                              | 第 5 步中的 `1.2`                                                                        |

如果要在中间某个路径点停下（例如在 $P_2$ 处抓取），就把路径在 $P_2$ 处分成两段，分别规划，两段在 $P_2$ 处的边界条件都取静止，见[边界条件](../guide/boundary.md)。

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
        use copp::InterpolationMode;
        use copp::diag::CoppError;
        use copp::path::{Path, SplineConfig};
        use copp::robot::Robot;
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, topp2_ra};
        use copp::solver::topp3_socp::{
            ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3ProblemBuilder, s_to_t_topp3,
            t_to_s_topp3, topp3_socp,
        };
        use nalgebra::DMatrix;

        const DIM: usize = 6;
        const N: usize = 1001;

        // Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
        fn build_robot(path: &Path, s: &[f64], vel: &[f64], acc: &[f64]) -> Result<Robot<usize>, CoppError> {
            let vel_min: Vec<f64> = vel.iter().map(|v| -v).collect();
            let acc_min: Vec<f64> = acc.iter().map(|a| -a).collect();
            let mut robot = Robot::with_capacity(DIM, N);
            robot.with_s(s)?.with_q_from_path_3rd(path, 0, N)?;
            robot
                .with_axial_velocity((vel, N), (vel_min.as_slice(), N), 0)?
                .with_axial_acceleration((acc, N), (acc_min.as_slice(), N), 0)?;
            Ok(robot)
        }

        fn solve_topp2(robot: &Robot<usize>) -> Result<Vec<f64>, CoppError> {
            let problem = Topp2ProblemBuilder::new(robot, (0, N - 1), (0.0, 0.0)).build()?;
            let options = ReachSet2OptionsBuilder::new().build()?;
            topp2_ra(&problem, &options)
        }

        fn main() -> Result<(), CoppError> {
            // Step 1: joint-space waypoints in degrees (one waypoint per column), converted to radians
            let waypoints = DMatrix::from_row_slice(
                DIM,
                6,
                &[
                    0.0, 30.0, 75.0, 110.0, 140.0, 160.0, // J1
                    -20.0, -10.0, 10.0, -5.0, -25.0, -15.0, // J2
                    40.0, 35.0, 20.0, 45.0, 60.0, 50.0, // J3
                    0.0, 20.0, 40.0, 10.0, -30.0, -45.0, // J4
                    70.0, 60.0, 45.0, 80.0, 65.0, 50.0, // J5
                    0.0, 45.0, 120.0, 150.0, 90.0, 60.0, // J6
                ],
            )
            .map(f64::to_radians);
            let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;

            // Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
            let to_rad = |v: [f64; DIM]| v.map(f64::to_radians);
            let vel_max = to_rad([180.0, 160.0, 180.0, 360.0, 360.0, 400.0]);
            let acc_max = to_rad([450.0, 400.0, 450.0, 900.0, 900.0, 1000.0]);
            let jerk_max = to_rad([4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0]);

            let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
            let mut robot = build_robot(&path, &s, &vel_max, &acc_max)?;
            let a_ra = solve_topp2(&robot)?;
            let (t_final, _t_s) = s_to_t_topp2(&s, &a_ra, 0.0)?;
            let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
            println!("TOPP2-RA: t_f = {t_final:.3} s, exceed = ({e1:.1e}, {e2:.1e})");

            // Step 3: add jerk limits, then TOPP3-SOCP with two linearizations
            let jerk_min = jerk_max.map(|j| -j);
            robot.with_axial_jerk((jerk_max.as_slice(), N), (jerk_min.as_slice(), N), 0)?;
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut profile = {
                let problem = Topp3ProblemBuilder::new(&mut robot, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
                    .build_with_linearization()?;
                topp3_socp(&problem, &options)?
            };
            profile = {
                let problem = Topp3ProblemBuilder::new(&mut robot, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                    .build_with_linearization()?;
                topp3_socp(&problem, &options)?
            };
            let (t_final3, t_s3) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
            let (e1, e2, e3) =
                robot.constraints.exceed_topp3(0, &profile.a, &profile.b, profile.num_stationary);
            println!("TOPP3-SOCP: t_f = {t_final3:.3} s, exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})");

            // Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
            let times: Vec<String> = (0..6).map(|k| format!("{:.3}", t_s3[k * (N - 1) / 5])).collect();
            println!("waypoint times (s): {}", times.join(" "));

            // Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
            for j in 0..DIM {
                let (mut vel, mut acc) = (vel_max, acc_max);
                vel[j] *= 1.2;
                acc[j] *= 1.2;
                let a_j = solve_topp2(&build_robot(&path, &s, &vel, &acc)?)?;
                let (t_j, _) = s_to_t_topp2(&s, &a_j, 0.0)?;
                println!("relax J{}: t_f = {t_j:.3} s ({:+.1} %)", j + 1, 100.0 * (t_j / t_final - 1.0));
            }

            // Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
            let dt = 1e-3;
            let s_t3 = t_to_s_topp3(
                &s,
                profile.as_parts(),
                &t_s3,
                InterpolationMode::UniformTimeGrid(0.0, dt, true),
            )?;
            let q_t3_deg = path.evaluate_q(&s_t3)?.q.map(f64::to_degrees); // shape (DIM, s_t3.len())
            let last: Vec<String> = q_t3_deg.column(s_t3.len() - 1).iter().map(|x| format!("{x:.1}")).collect();
            println!("{} samples, last = [{}] deg", s_t3.len(), last.join(", "));
            Ok(())
        }
        ```

    === "Python"

        ```python
        import numpy as np
        import copp_py as copp

        # Step 1: joint-space waypoints in degrees (one waypoint per row), converted to radians
        waypoints_deg = np.array([
            [0.0, -20.0, 40.0, 0.0, 70.0, 0.0],
            [30.0, -10.0, 35.0, 20.0, 60.0, 45.0],
            [75.0, 10.0, 20.0, 40.0, 45.0, 120.0],
            [110.0, -5.0, 45.0, 10.0, 80.0, 150.0],
            [140.0, -25.0, 60.0, -30.0, 65.0, 90.0],
            [160.0, -15.0, 50.0, -45.0, 50.0, 60.0],
        ])
        path = copp.Path.from_waypoints_interpolating(np.deg2rad(waypoints_deg))

        # Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
        vel_max = np.deg2rad([180.0, 160.0, 180.0, 360.0, 360.0, 400.0])
        acc_max = np.deg2rad([450.0, 400.0, 450.0, 900.0, 900.0, 1000.0])
        jerk_max = np.deg2rad([4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0])

        dim, n = 6, 1001
        s = np.linspace(0.0, 1.0, n)


        # Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
        def build_robot(vel, acc):
            robot = copp.Robot(dim, capacity=n)
            robot.append_s(s)
            robot.set_q_from_path_3rd(path, 0, n)
            robot.add_velocity_limits(vel, -vel, start_idx_s=0, length=n)
            robot.add_acceleration_limits(acc, -acc, start_idx_s=0, length=n)
            return robot


        def solve_topp2(robot):
            problem = copp.solver.topp2_ra.Problem(
                robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
            )
            return copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())


        robot = build_robot(vel_max, acc_max)
        a_ra = solve_topp2(robot)
        t_final, t_s = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
        e1, e2 = robot.constraints.exceed_topp2(a_ra)
        print(f"TOPP2-RA: t_f = {t_final:.3f} s, exceed = ({e1:.1e}, {e2:.1e})")

        # Step 3: add jerk limits, then TOPP3-SOCP with two linearizations
        robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
        options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
        problem3 = copp.solver.topp3_socp.Problem(
            robot.constraints, a_ra, idx_s_start=0, a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0)
        )
        profile = copp.solver.topp3_socp.solve(problem3, options)
        problem3 = copp.solver.topp3_socp.Problem(
            robot.constraints,
            profile.a,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=profile.b,
        )
        profile = copp.solver.topp3_socp.solve(problem3, options)
        t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        e1, e2, e3 = robot.constraints.exceed_topp3(profile)
        print(f"TOPP3-SOCP: t_f = {t_final3:.3f} s, exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})")

        # Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
        idx_waypoints = np.arange(6) * (n - 1) // 5
        print("waypoint times (s):", " ".join(f"{t:.3f}" for t in t_s3[idx_waypoints]))

        # Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
        for j in range(dim):
            vel, acc = vel_max.copy(), acc_max.copy()
            vel[j] *= 1.2
            acc[j] *= 1.2
            t_j, _ = copp.interpolation.s_to_t_topp2(s, solve_topp2(build_robot(vel, acc)), 0.0)
            print(f"relax J{j + 1}: t_f = {t_j:.3f} s ({100.0 * (t_j / t_final - 1.0):+.1f} %)")

        # Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
        dt = 1.0e-3
        s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, dt, t0=0.0, include_final=True)
        q_t3_deg = np.rad2deg(path.evaluate_q(s_t3).q)  # shape (len(s_t3), dim)
        print(f"{len(s_t3)} samples, last = [" + ", ".join(f"{x:.1f}" for x in q_t3_deg[-1]) + "] deg")
        ```

    === "Matlab"

        ```matlab
        % Step 1: joint-space waypoints in degrees (one waypoint per column), converted to radians
        waypoints_deg = [  0,  30,  75, 110, 140, 160;    % J1
                         -20, -10,  10,  -5, -25, -15;    % J2
                          40,  35,  20,  45,  60,  50;    % J3
                           0,  20,  40,  10, -30, -45;    % J4
                          70,  60,  45,  80,  65,  50;    % J5
                           0,  45, 120, 150,  90,  60];   % J6
        path = copp.Path.from_waypoints_interpolating(deg2rad(waypoints_deg));

        % Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
        vel_max = deg2rad([180; 160; 180; 360; 360; 400]);
        acc_max = deg2rad([450; 400; 450; 900; 900; 1000]);
        jerk_max = deg2rad([4500; 4000; 4500; 9000; 9000; 10000]);

        dim = 6;
        n = 1001;
        s = linspace(0, 1, n).';
        robot = build_robot(path, s, vel_max, acc_max);
        a_ra = solve_topp2(robot, n);
        [t_final, t_s] = copp.interpolation.s_to_t_topp2(s, a_ra);
        [e1, e2] = robot.exceed_topp2(a_ra);
        fprintf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", t_final, e1, e2);

        % Step 3: add jerk limits, then TOPP3-SOCP with two linearizations
        robot.add_jerk_limits(jerk_max, -jerk_max);
        options = copp.solver.topp3_socp.Options();   % allow_almost_solved defaults to true
        problem = copp.solver.topp3_socp.Problem(robot, a_ra, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0]);
        profile = copp.solver.topp3_socp.solve(problem, options);
        problem = copp.solver.topp3_socp.Problem(robot, profile.a, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], ...
            b_linearization=profile.b);
        profile = copp.solver.topp3_socp.solve(problem, options);
        [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
        [e1, e2, e3] = robot.exceed_topp3(profile);
        fprintf("TOPP3-SOCP: t_f = %.3f s, exceed = (%.1e, %.1e, %.1e)\n", t_final3, e1, e2, e3);

        % Step 4: waypoint k sits at s = k/5, i.e. at station 200 k + 1 (1-based); read its arrival time
        idx_waypoints = 1 + (0:5) * (n - 1) / 5;
        fprintf("waypoint times (s):%s\n", sprintf(" %.3f", t_s3(idx_waypoints)));

        % Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
        for j = 1:dim
            vel = vel_max;
            acc = acc_max;
            vel(j) = 1.2 * vel(j);
            acc(j) = 1.2 * acc(j);
            t_j = copp.interpolation.s_to_t_topp2(s, solve_topp2(build_robot(path, s, vel, acc), n));
            fprintf("relax J%d: t_f = %.3f s (%+.1f %%)\n", j, t_j, 100 * (t_j / t_final - 1));
        end

        % Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
        dt = 1e-3;
        s_t3 = copp.interpolation.t_to_s_topp3(s, profile, t_s3, dt=dt, include_final=true);
        q_t3_deg = rad2deg(path.evaluate_q(s_t3));   % dim x numel(s_t3)
        fprintf("%d samples, last = [%s] deg\n", numel(s_t3), strjoin(compose("%.1f", q_t3_deg(:, end).'), ", "));

        % Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
        function robot = build_robot(path, s, vel, acc)
            robot = copp.Robot(numel(vel), Capacity=numel(s));
            robot.append_s(s);
            robot.set_q_from_path_3rd(path);
            robot.add_velocity_limits(vel, -vel);
            robot.add_acceleration_limits(acc, -acc);
        end

        function a = solve_topp2(robot, n)
            problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
            a = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
        end
        ```

    === "C++"

        ```cpp
        #include <cstdio>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr std::size_t dim = 6;
        constexpr std::size_t n = 1001;
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

        // Step 2: a Robot with the given velocity and acceleration limits, and TOPP2-RA
        copp::Robot build_robot(const copp::Path &path, const std::vector<double> &s,
                                const std::vector<double> &vel, const std::vector<double> &acc)
        {
            std::vector<double> vel_min(dim), acc_min(dim);
            for (std::size_t j = 0; j < dim; ++j)
            {
                vel_min[j] = -vel[j];
                acc_min[j] = -acc[j];
            }
            copp::Robot robot(dim, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            robot.add_velocity_limits(vel, vel_min, 0, n).add_acceleration_limits(acc, acc_min, 0, n);
            return robot;
        }

        std::vector<double> solve_topp2(copp::Robot &robot)
        {
            namespace topp2 = copp::solver::topp2_ra;
            topp2::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{0.0, 0.0}};
            return topp2::solve(problem);
        }

        int main()
        {
            // Step 1: joint-space waypoints in degrees (one row per joint), converted to radians
            std::vector<double> waypoints = {
                0.0, 30.0, 75.0, 110.0, 140.0, 160.0,   // J1
                -20.0, -10.0, 10.0, -5.0, -25.0, -15.0, // J2
                40.0, 35.0, 20.0, 45.0, 60.0, 50.0,     // J3
                0.0, 20.0, 40.0, 10.0, -30.0, -45.0,    // J4
                70.0, 60.0, 45.0, 80.0, 65.0, 50.0,     // J5
                0.0, 45.0, 120.0, 150.0, 90.0, 60.0,    // J6
            };
            for (double &x : waypoints)
            {
                x *= kDegToRad;
            }
            auto path = copp::Path::from_waypoints_interpolating(
                copp::MatrixView::row_major(waypoints.data(), dim, 6));

            // Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians
            std::vector<double> vel_max = {180.0, 160.0, 180.0, 360.0, 360.0, 400.0};
            std::vector<double> acc_max = {450.0, 400.0, 450.0, 900.0, 900.0, 1000.0};
            std::vector<double> jerk_max = {4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0};
            for (std::size_t j = 0; j < dim; ++j)
            {
                vel_max[j] *= kDegToRad;
                acc_max[j] *= kDegToRad;
                jerk_max[j] *= kDegToRad;
            }

            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            copp::Robot robot = build_robot(path, s, vel_max, acc_max);
            auto a_ra = solve_topp2(robot);
            auto time = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0);
            auto exceed = robot.constraints().exceed_topp2(a_ra);
            std::printf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", time.t_final, exceed[0], exceed[1]);

            // Step 3: add jerk limits, then TOPP3-SOCP with two linearizations
            std::vector<double> jerk_min(dim);
            for (std::size_t j = 0; j < dim; ++j)
            {
                jerk_min[j] = -jerk_max[j];
            }
            robot.add_jerk_limits(jerk_max, jerk_min, 0, n);
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            copp::solver::topp3::Problem problem3{robot.constraints(), a_ra, 0, boundary};
            auto profile = copp::solver::topp3_socp::solve(problem3, options);
            copp::solver::topp3::Problem refined{robot.constraints(), profile.a, 0, boundary, 1, 1.0e-10, profile.b};
            profile = copp::solver::topp3_socp::solve(refined, options);
            auto time3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0);
            auto exceed3 = robot.constraints().exceed_topp3(profile);
            std::printf("TOPP3-SOCP: t_f = %.3f s, exceed = (%.1e, %.1e, %.1e)\n",
                        time3.t_final, exceed3[0], exceed3[1], exceed3[2]);

            // Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time
            std::printf("waypoint times (s):");
            for (std::size_t k = 0; k < 6; ++k)
            {
                std::printf(" %.3f", time3.t_s[k * (n - 1) / 5]);
            }
            std::printf("\n");

            // Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA
            for (std::size_t j = 0; j < dim; ++j)
            {
                std::vector<double> vel = vel_max, acc = acc_max;
                vel[j] *= 1.2;
                acc[j] *= 1.2;
                copp::Robot relaxed = build_robot(path, s, vel, acc);
                auto a_j = solve_topp2(relaxed);
                const double t_j = copp::interpolation::s_to_t_topp2(s, a_j, 0.0).t_final;
                std::printf("relax J%zu: t_f = %.3f s (%+.1f %%)\n", j + 1, t_j, 100.0 * (t_j / time.t_final - 1.0));
            }

            // Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller
            const double dt = 1.0e-3;
            auto s_t3 = copp::interpolation::t_to_s_topp3_uniform(s, profile, time3.t_s, dt);
            auto q_t3 = path.evaluate_q(s_t3).q; // dim x s_t3.size(), radians
            std::vector<double> q_last_deg(dim);
            for (std::size_t j = 0; j < dim; ++j)
            {
                q_last_deg[j] = q_t3(j, s_t3.size() - 1) / kDegToRad;
            }
            std::printf("%zu samples, last = [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f] deg\n", s_t3.size(),
                        q_last_deg[0], q_last_deg[1], q_last_deg[2], q_last_deg[3], q_last_deg[4], q_last_deg[5]);
            return 0;
        }
        ```

    === "C"

        ```c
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
            DIM = 6,
            NUM_WAYPOINTS = 6,
            NUM_S = 1001
        };

        static const double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

        /* Step 2: a robot with the given velocity and acceleration limits, and TOPP2-RA */
        static enum CoppStatus build_robot(const struct CoppPath *path, const double *s,
                                           const double *vel, const double *acc, struct CoppRobot **out)
        {
            double vel_min[DIM], acc_min[DIM];
            for (size_t j = 0; j < DIM; ++j)
            {
                vel_min[j] = -vel[j];
                acc_min[j] = -acc[j];
            }
            struct CoppRobot *robot = NULL;
            enum CoppStatus status = copp_robot_create(DIM, NUM_S, &robot);
            if (status == COPP_STATUS_OK)
                status = copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S});
            if (status == COPP_STATUS_OK)
                status = copp_robot_sample_path_3rd(robot, path, 0, NUM_S);
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_velocity_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){vel, DIM}, (struct CoppSliceF64){vel_min, DIM});
            if (status == COPP_STATUS_OK)
                status = copp_add_axial_acceleration_limits(
                    robot, 0, NUM_S, (struct CoppSliceF64){acc, DIM}, (struct CoppSliceF64){acc_min, DIM});
            if (status != COPP_STATUS_OK)
            {
                copp_robot_free(robot);
                return status;
            }
            *out = robot;
            return COPP_STATUS_OK;
        }

        static enum CoppStatus solve_topp2(struct CoppRobot *robot, struct CoppVecF64 *out_a)
        {
            struct Topp2RaOptions options;
            enum CoppStatus status = topp2_ra_default_options(&options);
            if (status != COPP_STATUS_OK)
                return status;
            struct Topp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
            return topp2_ra(problem, options, out_a);
        }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot = NULL, *relaxed = NULL;
            struct CoppVecF64 a_ra = {0}, t_s = {0}, a_j = {0}, t_s_j = {0}, t_s3 = {0}, s_t3 = {0};
            struct CoppMatrixF64 q_t3 = {0}, dq_t3 = {0}, ddq_t3 = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            double s[NUM_S];

            /* Step 1: joint-space waypoints in degrees, one waypoint (J1..J6) per line, converted to radians */
            double waypoints[DIM * NUM_WAYPOINTS] = {
                0.0, -20.0, 40.0, 0.0, 70.0, 0.0,
                30.0, -10.0, 35.0, 20.0, 60.0, 45.0,
                75.0, 10.0, 20.0, 40.0, 45.0, 120.0,
                110.0, -5.0, 45.0, 10.0, 80.0, 150.0,
                140.0, -25.0, 60.0, -30.0, 65.0, 90.0,
                160.0, -15.0, 50.0, -45.0, 50.0, 60.0,
            };
            for (size_t i = 0; i < DIM * NUM_WAYPOINTS; ++i)
            {
                waypoints[i] *= DEG_TO_RAD;
            }
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));

            /* Joint limits in deg/s, deg/s^2, deg/s^3, converted to radians */
            double vel_max[DIM] = {180.0, 160.0, 180.0, 360.0, 360.0, 400.0};
            double acc_max[DIM] = {450.0, 400.0, 450.0, 900.0, 900.0, 1000.0};
            double jerk_max[DIM] = {4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0};
            for (size_t j = 0; j < DIM; ++j)
            {
                vel_max[j] *= DEG_TO_RAD;
                acc_max[j] *= DEG_TO_RAD;
                jerk_max[j] *= DEG_TO_RAD;
            }

            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            CHECK(build_robot(path, s, vel_max, acc_max, &robot));
            CHECK(solve_topp2(robot, &a_ra));
            double t_final = 0.0, e1 = 0.0, e2 = 0.0, e3 = 0.0;
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  0.0,
                                  &t_final,
                                  &t_s));
            CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
            printf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", t_final, e1, e2);

            /* Step 3: add jerk limits, then TOPP3-SOCP with two linearizations */
            double jerk_min[DIM];
            for (size_t j = 0; j < DIM; ++j)
            {
                jerk_min[j] = -jerk_max[j];
            }
            CHECK(copp_add_axial_jerk_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){jerk_max, DIM}, (struct CoppSliceF64){jerk_min, DIM}));
            struct CoppClarabelOptions options;
            CHECK(copp_clarabel_default_options(&options));
            options.allow_almost_solved = true;
            struct Topp3Problem problem3 = {
                robot,
                0,
                (struct CoppSliceF64){a_ra.data, a_ra.len},
                0.0, 0.0, /* a_start, a_final */
                0.0, 0.0, /* b_start, b_final */
                1, 1,     /* num_stationary_max_start, num_stationary_max_end */
                1e-10,    /* a_linearization_floor */
            };
            CHECK(topp3_socp(problem3, options, &profile));
            problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
            problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
            CHECK(topp3_socp(problem3, options, &next));
            copp_profile_3rd_free(profile);
            profile = next;
            next = (struct CoppProfile3rd){0};
            double t_final3 = 0.0;
            CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  0.0,
                                  &t_final3,
                                  &t_s3));
            CHECK(copp_robot_exceed_topp3(robot,
                                          0,
                                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                                          profile.num_stationary_start,
                                          profile.num_stationary_end,
                                          &e1,
                                          &e2,
                                          &e3));
            printf("TOPP3-SOCP: t_f = %.3f s, exceed = (%.1e, %.1e, %.1e)\n", t_final3, e1, e2, e3);

            /* Step 4: waypoint k sits at s = k/5, i.e. at station 200 k; read its arrival time */
            printf("waypoint times (s):");
            for (size_t k = 0; k < NUM_WAYPOINTS; ++k)
            {
                printf(" %.3f", t_s3.data[k * (NUM_S - 1) / 5]);
            }
            printf("\n");

            /* Step 5: relax one joint's velocity and acceleration limits by 20 %, re-solve TOPP2-RA */
            for (size_t j = 0; j < DIM; ++j)
            {
                double vel[DIM], acc[DIM], t_j = 0.0;
                for (size_t i = 0; i < DIM; ++i)
                {
                    vel[i] = vel_max[i];
                    acc[i] = acc_max[i];
                }
                vel[j] *= 1.2;
                acc[j] *= 1.2;
                CHECK(build_robot(path, s, vel, acc, &relaxed));
                CHECK(solve_topp2(relaxed, &a_j));
                CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                      (struct CoppSliceF64){a_j.data, a_j.len},
                                      0.0,
                                      &t_j,
                                      &t_s_j));
                printf("relax J%zu: t_f = %.3f s (%+.1f %%)\n", j + 1, t_j, 100.0 * (t_j / t_final - 1.0));
                copp_robot_free(relaxed);
                relaxed = NULL;
                copp_vec_f64_free(a_j);
                a_j = (struct CoppVecF64){0};
                copp_vec_f64_free(t_s_j);
                t_s_j = (struct CoppVecF64){0};
            }

            /* Step 6: 1 ms samples of the third-order trajectory, back in degrees for the controller */
            const double dt = 1.0e-3;
            CHECK(copp_t_to_s_uniform_3rd((struct CoppSliceF64){s, NUM_S},
                                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                                          profile.num_stationary_start,
                                          profile.num_stationary_end,
                                          (struct CoppSliceF64){t_s3.data, t_s3.len},
                                          0.0,
                                          dt,
                                          true,
                                          &s_t3));
            /* q_t3 is column-major DIM x s_t3.len, in radians: joint j of sample i is q_t3.data[j + i * DIM]. */
            CHECK(copp_path_evaluate_up_to_2nd(
                path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q_t3, &dq_t3, &ddq_t3));
            double q_last_deg[DIM];
            for (size_t j = 0; j < DIM; ++j)
            {
                q_last_deg[j] = q_t3.data[j + (s_t3.len - 1) * DIM] / DEG_TO_RAD;
            }
            printf("%zu samples, last = [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f] deg\n", s_t3.len,
                   q_last_deg[0], q_last_deg[1], q_last_deg[2], q_last_deg[3], q_last_deg[4], q_last_deg[5]);
            rc = 0;

        cleanup:
            copp_matrix_f64_free(ddq_t3);
            copp_matrix_f64_free(dq_t3);
            copp_matrix_f64_free(q_t3);
            copp_vec_f64_free(s_t3);
            copp_vec_f64_free(t_s3);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_vec_f64_free(t_s_j);
            copp_vec_f64_free(a_j);
            copp_vec_f64_free(t_s);
            copp_vec_f64_free(a_ra);
            copp_robot_free(relaxed);
            copp_robot_free(robot);
            copp_path_free(path);
            return rc;
        }
        ```

运行后的输出如下（五种语言实测，数值相同，打印格式可能略有差别）：

```text
TOPP2-RA: t_f = 1.712 s, exceed = (0.0e+00, 1.7e-07)
TOPP3-SOCP: t_f = 1.862 s, exceed = (-0.0e+00, 0.0e+00, 0.0e+00)
waypoint times (s): 0.000 0.433 0.755 1.107 1.477 1.862
relax J1: t_f = 1.655 s (-3.3 %)
relax J2: t_f = 1.685 s (-1.6 %)
relax J3: t_f = 1.692 s (-1.2 %)
relax J4: t_f = 1.712 s (+0.0 %)
relax J5: t_f = 1.712 s (+0.0 %)
relax J6: t_f = 1.699 s (-0.8 %)
1863 samples, last = [160.0, -15.0, 50.0, -45.0, 50.0, 60.0] deg
```

## 相关页面 { #related }

- [设置约束](../guide/constraints.md)：各关节不同的约束、随 $s$ 变化的约束。
- [边界条件](../guide/boundary.md)：在中间路径点停下、分段规划。
- [输出到控制周期](../guide/output-sampling.md)：速度、加速度前馈的换算。
- [选择求解器](../guide/choose-solver.md)：二阶、三阶求解器的取舍。
