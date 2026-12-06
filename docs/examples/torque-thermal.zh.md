# 力矩约束与热能目标

一台在竖直平面内运动的二轴连杆机械臂，用自己写的逆动力学模型加上力矩约束，先求时间最优轨迹，再把电机发热（热能）加入目标。本页回答四个问题：

- 怎样把自己写的逆动力学模型交给 COPP；
- 力矩约束下的时间最优轨迹是什么样；
- 目标中加入热能后，用时和发热怎样此消彼长；
- 热能的权重和归一化系数怎么取。

逆动力学模型要满足的形式和注意事项见使用指南的[力矩约束](../guide/constraints.md#torque)，本页不再重复。完整程序见[完整代码](#full-code)。

## 问题设置 { #setup }

两根连杆长 $L_1=0.4\ \text{m}$、$L_2=0.3\ \text{m}$，质量都集中在连杆末端：肘部 $m_1=3\ \text{kg}$，末端 $m_2=2\ \text{kg}$，连杆本身的质量忽略不计。$q_1$ 是连杆 1 与水平方向的夹角，$q_2$ 是连杆 2 相对连杆 1 的转角，重力沿 $-y$ 方向。

<figure markdown="span">
  ![二轴连杆在 4 个路径点处的姿态和末端轨迹](../assets/images/examples/torque-thermal/arm.svg)
</figure>

机械臂从 $P_0$ 出发，经过 4 个关节空间路径点后停在 $P_3$，路径是关节空间中经过这些点的五次样条（默认阶数）：

| 路径点 | $q_1$ | $q_2$ |
| ------ | ----: | ----: |
| $P_0$  |  −10° |  110° |
| $P_1$  |   40° |   50° |
| $P_2$  |  100° |  −10° |
| $P_3$  |  150° |  −70° |

逆动力学是

$$
\boldsymbol{\tau}=\boldsymbol{M}(\boldsymbol{q})\,\ddot{\boldsymbol{q}}+\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}+\boldsymbol{g}(\boldsymbol{q}),
$$

其中

$$
\begin{aligned}
\boldsymbol{M}(\boldsymbol{q})&=\begin{bmatrix}(m_1+m_2)L_1^2+m_2L_2^2+2m_2L_1L_2\cos q_2 & m_2L_2^2+m_2L_1L_2\cos q_2\\ m_2L_2^2+m_2L_1L_2\cos q_2 & m_2L_2^2\end{bmatrix},\\
\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}&=m_2L_1L_2\sin q_2\begin{bmatrix}-2\dot q_1\dot q_2-\dot q_2^2\\ \dot q_1^2\end{bmatrix},\qquad
\boldsymbol{g}(\boldsymbol{q})=g\begin{bmatrix}(m_1+m_2)L_1\cos q_1+m_2L_2\cos(q_1+q_2)\\ m_2L_2\cos(q_1+q_2)\end{bmatrix}.
\end{aligned}
$$

两个关节的约束上下限对称：

| 约束 | 关节 1     | 关节 2     |
| ---- | ---------: | ---------: |
| 速度 | 6 rad/s    | 8 rad/s    |
| 力矩 | 60 N·m     | 25 N·m     |

没有加速度约束，由力矩约束限制加减速。沿这条路径，重力力矩最大约为力矩上限的 32%（关节 1）和 4%（关节 2），其余力矩可以用于加减速。

## 第 1 步：写逆动力学模型 { #step-1 }

把上面的公式写成函数：输入 $\boldsymbol{q}$、$\dot{\boldsymbol{q}}$、$\ddot{\boldsymbol{q}}$，输出 $\boldsymbol{\tau}$。

=== "Rust"

    逆动力学模型是一个实现了 `RobotBasic`（给出关节数）和 `RobotTorque`（给出逆动力学）两个 trait 的类型。本例的模型参数都是常量，所以 `TwoLinkArm` 不带字段。

    ```rust
    // Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
    const L1: f64 = 0.4; // link lengths (m)
    const L2: f64 = 0.3;
    const M1: f64 = 3.0; // masses at the end of link 1 and link 2 (kg)
    const M2: f64 = 2.0;
    const G: f64 = 9.81; // gravity (m/s^2), pointing along -y

    struct TwoLinkArm;

    impl RobotBasic for TwoLinkArm {
        fn dim(&self) -> usize {
            DIM
        }
    }

    impl RobotTorque for TwoLinkArm {
        fn inverse_dynamics(
            &self,
            q: &[f64],
            dq: &[f64],
            ddq: &[f64],
            tau: &mut [f64],
        ) -> Result<(), RobotDynamicsError> {
            let (c1, c12) = (q[0].cos(), (q[0] + q[1]).cos());
            let (s2, c2) = q[1].sin_cos();
            let m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; // inertia matrix
            let m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
            let m22 = M2 * L2 * L2;
            let h = M2 * L1 * L2 * s2; // Coriolis and centrifugal terms
            let g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; // gravity
            let g2 = M2 * G * L2 * c12;
            tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
            tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
            Ok(())
        }
    }
    ```

=== "Python"

    参数是三个形状为 `(2,)` 的数组，返回力矩数组。

    ```python
    # Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
    L1, L2 = 0.4, 0.3  # link lengths (m)
    M1, M2 = 3.0, 2.0  # masses at the end of link 1 and link 2 (kg)
    G = 9.81  # gravity (m/s^2), pointing along -y


    def inverse_dynamics(q, dq, ddq):
        c1, c12 = np.cos(q[0]), np.cos(q[0] + q[1])
        s2, c2 = np.sin(q[1]), np.cos(q[1])
        m11 = (M1 + M2) * L1**2 + M2 * L2**2 + 2.0 * M2 * L1 * L2 * c2  # inertia matrix
        m12 = M2 * L2**2 + M2 * L1 * L2 * c2
        m22 = M2 * L2**2
        h = M2 * L1 * L2 * s2  # Coriolis and centrifugal terms
        g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12  # gravity
        g2 = M2 * G * L2 * c12
        return np.array([
            m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] ** 2) + g1,
            m12 * ddq[0] + m22 * ddq[1] + h * dq[0] ** 2 + g2,
        ])
    ```

=== "Matlab"

    参数和返回值都是列向量。函数写在脚本末尾。

    ```matlab
    % Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
    function tau = inverse_dynamics(q, dq, ddq)
        L1 = 0.4;  L2 = 0.3;   % link lengths (m)
        M1 = 3.0;  M2 = 2.0;   % masses at the end of link 1 and link 2 (kg)
        G = 9.81;              % gravity (m/s^2), pointing along -y
        c1 = cos(q(1));  c12 = cos(q(1) + q(2));
        s2 = sin(q(2));  c2 = cos(q(2));
        m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2 * M2 * L1 * L2 * c2;   % inertia matrix
        m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
        m22 = M2 * L2 * L2;
        h = M2 * L1 * L2 * s2;   % Coriolis and centrifugal terms
        g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12;   % gravity
        g2 = M2 * G * L2 * c12;
        tau = [m11 * ddq(1) + m12 * ddq(2) - h * (2 * dq(1) * dq(2) + dq(2) * dq(2)) + g1;
               m12 * ddq(1) + m22 * ddq(2) + h * dq(1) * dq(1) + g2];
    end
    ```

=== "C++"

    参数是 `copp::Span`，结果写入 `tau`。也可以写成 lambda。

    ```cpp
    // Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
    constexpr double L1 = 0.4, L2 = 0.3; // link lengths (m)
    constexpr double M1 = 3.0, M2 = 2.0; // masses at the end of link 1 and link 2 (kg)
    constexpr double G = 9.81;           // gravity (m/s^2), pointing along -y

    void inverse_dynamics(copp::Span<const double> q, copp::Span<const double> dq, copp::Span<const double> ddq,
                          copp::Span<double> tau)
    {
        const double c1 = std::cos(q[0]), c12 = std::cos(q[0] + q[1]);
        const double s2 = std::sin(q[1]), c2 = std::cos(q[1]);
        const double m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; // inertia matrix
        const double m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
        const double m22 = M2 * L2 * L2;
        const double h = M2 * L1 * L2 * s2; // Coriolis and centrifugal terms
        const double g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; // gravity
        const double g2 = M2 * G * L2 * c12;
        tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
        tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
    }
    ```

=== "C"

    `user_data` 可以用来传入模型参数，本例不用。计算成功时返回 `COPP_STATUS_OK`。

    ```c
    /* Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends */
    static const double L1 = 0.4, L2 = 0.3; /* link lengths (m) */
    static const double M1 = 3.0, M2 = 2.0; /* masses at the end of link 1 and link 2 (kg) */
    static const double G = 9.81;           /* gravity (m/s^2), pointing along -y */

    static enum CoppStatus inverse_dynamics(void *user_data, size_t dim, const double *q, const double *dq,
                                            const double *ddq, double *tau)
    {
        (void)user_data;
        (void)dim;
        const double c1 = cos(q[0]), c12 = cos(q[0] + q[1]);
        const double s2 = sin(q[1]), c2 = cos(q[1]);
        const double m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; /* inertia matrix */
        const double m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
        const double m22 = M2 * L2 * L2;
        const double h = M2 * L1 * L2 * s2; /* Coriolis and centrifugal terms */
        const double g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; /* gravity */
        const double g2 = M2 * G * L2 * c12;
        tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
        tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
        return COPP_STATUS_OK;
    }
    ```

## 第 2 步：构造带逆动力学的 Robot { #step-2 }

由路径点生成路径，取 1001 个离散点，把逆动力学交给 `Robot`，再加上速度约束和力矩约束。添加力矩约束时，COPP 在每个离散点上调用逆动力学，把力矩上下限化为 $a$、$b$ 的线性约束。

=== "Rust"

    用模型代替维数创建 `Robot`：`Robot::with_capacity(TwoLinkArm, N)`。`with_axial_torque` 添加力矩约束。`VEL_MAX`、`TAU_MAX` 定义为常量，第 3 步还要用。

    ```rust
    const VEL_MAX: [f64; DIM] = [6.0, 8.0]; // rad/s
    const TAU_MAX: [f64; DIM] = [60.0, 25.0]; // N m

    // Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
    let waypoints_deg = DMatrix::from_column_slice(
        DIM,
        4,
        &[-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0], // one waypoint per column
    );
    let path = Path::from_waypoints_interpolating(&waypoints_deg.map(f64::to_radians), SplineConfig::default())?;
    let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
    let mut robot = Robot::with_capacity(TwoLinkArm, N);
    robot.with_s(&s)?.with_q_from_path_3rd(&path, 0, N)?;
    let (vel_min, tau_min) = (VEL_MAX.map(|v| -v), TAU_MAX.map(|t| -t));
    robot
        .with_axial_velocity((&VEL_MAX[..], N), (&vel_min[..], N), 0)?
        .with_axial_torque((&TAU_MAX[..], N), (&tau_min[..], N), 0)?;
    ```

=== "Python"

    `inverse_dynamics=` 传入逆动力学函数。

    ```python
    # Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
    waypoints_deg = np.array([[-10.0, 110.0], [40.0, 50.0], [100.0, -10.0], [150.0, -70.0]])
    path = copp.Path.from_waypoints_interpolating(np.deg2rad(waypoints_deg))
    dim, n = 2, 1001
    s = np.linspace(0.0, 1.0, n)
    vel_max = np.array([6.0, 8.0])  # rad/s
    tau_max = np.array([60.0, 25.0])  # N m
    robot = copp.Robot(dim, capacity=n, inverse_dynamics=inverse_dynamics)
    robot.append_s(s)
    robot.set_q_from_path_3rd(path, 0, n)
    robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
    robot.add_torque_limits(tau_max, -tau_max, start_idx_s=0, length=n)
    ```

=== "Matlab"

    先用 `set_inverse_dynamics` 设置逆动力学，再添加力矩约束。`waypoints_deg` 的每列是一个路径点。

    ```matlab
    % Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
    waypoints_deg = [-10,  40, 100, 150;    % J1
                     110,  50, -10, -70];   % J2
    path = copp.Path.from_waypoints_interpolating(deg2rad(waypoints_deg));
    n = 1001;
    s = linspace(0, 1, n).';
    vel_max = [6; 8];     % rad/s
    tau_max = [60; 25];   % N m
    robot = copp.Robot(2, Capacity=n);
    robot.set_inverse_dynamics(@inverse_dynamics);
    robot.append_s(s);
    robot.set_q_from_path_3rd(path);
    robot.add_velocity_limits(vel_max, -vel_max);
    robot.add_torque_limits(tau_max, -tau_max);
    ```

=== "C++"

    逆动力学函数是 `Robot` 构造函数的第二个参数。

    ```cpp
    // Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
    std::vector<double> waypoints = {-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0}; // one waypoint per column
    for (double &x : waypoints)
    {
        x *= kDegToRad;
    }
    auto path = copp::Path::from_waypoints_interpolating(copp::MatrixView::column_major(waypoints.data(), dim, 4));
    std::vector<double> s(n);
    for (std::size_t k = 0; k < n; ++k)
    {
        s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
    }
    const std::vector<double> vel_max = {6.0, 8.0}, vel_min = {-6.0, -8.0};     // rad/s
    const std::vector<double> tau_max = {60.0, 25.0}, tau_min = {-60.0, -25.0}; // N m
    copp::Robot robot(dim, inverse_dynamics, n);
    robot.append_s(s).set_q_from_path_3rd(path, 0, n);
    robot.add_velocity_limits(vel_max, vel_min, 0, n).add_torque_limits(tau_max, tau_min, 0, n);
    ```

=== "C"

    `copp_robot_set_inverse_dynamics` 设置逆动力学，`copp_add_axial_torque_limits` 添加力矩约束。`TAU_MAX` 定义在文件开头，第 3 步还要用。

    ```c
    static const double TAU_MAX[DIM] = {60.0, 25.0}; /* N m */

    /* Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics */
    double waypoints[DIM * NUM_WAYPOINTS] = {-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0}; /* (J1, J2) pairs */
    for (size_t i = 0; i < DIM * NUM_WAYPOINTS; ++i)
    {
        waypoints[i] *= DEG_TO_RAD;
    }
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));
    for (size_t k = 0; k < NUM_S; ++k)
    {
        s[k] = (double)k / (double)(NUM_S - 1);
    }
    const double vel_max[DIM] = {6.0, 8.0}, vel_min[DIM] = {-6.0, -8.0}; /* rad/s */
    const double tau_min[DIM] = {-60.0, -25.0};                           /* N m */
    CHECK(copp_robot_create(DIM, NUM_S, &robot));
    CHECK(copp_robot_set_inverse_dynamics(robot, inverse_dynamics, NULL));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
    CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
    CHECK(copp_add_axial_velocity_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
    CHECK(copp_add_axial_torque_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){TAU_MAX, DIM}, (struct CoppSliceF64){tau_min, DIM}));
    ```

## 第 3 步：由 $a(s)$ 计算热能和力矩峰值 { #step-3 }

为了比较不同的轨迹，写一个函数，由求解结果 $a(s)$ 算出用时、热能和各关节力矩的峰值。热能用力矩上限归一化：

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_j\left(\frac{\tau_j}{\tau_{j,\max}}\right)^2\mathrm{d}t .
$$

计算方式与 COPP2-SOCP 内部一致，算出的热能就是第 5 步求解器所优化的值：在第 $k$ 个区间 $[s_k,s_{k+1}]$ 上，$\ddot s$ 取常数 $b_k=(a_{k+1}-a_k)/(2\Delta s)$，用时 $\Delta t_k=2\Delta s/(\sqrt{a_k}+\sqrt{a_{k+1}})$；在 $s_k$ 处取 $\dot{\boldsymbol{q}}=\boldsymbol{q}'\sqrt{a_k}$、$\ddot{\boldsymbol{q}}=\boldsymbol{q}''a_k+\boldsymbol{q}'b_k$，由逆动力学算出力矩 $\boldsymbol{\tau}_k$，于是

$$
J_\text{th}\approx\sum_k\Delta t_k\sum_j\left(\frac{\tau_{j,k}}{\tau_{j,\max}}\right)^2 .
$$

力矩峰值 $\max_k|\tau_{j,k}|/\tau_{j,\max}$ 不超过 1，说明在这些点上力矩没有超限。

=== "Rust"

    `evaluate_up_to_2nd` 返回 $\boldsymbol{q}$、$\boldsymbol{q}'$、$\boldsymbol{q}''$，每列是一个离散点；`dq`、`ddq` 是 `Option`。

    ```rust
    // Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
    let d = path.evaluate_up_to_2nd(&s)?; // q, q', q'' at the stations, one column per station
    let (dq_s, ddq_s) = (d.dq.as_ref().unwrap(), d.ddq.as_ref().unwrap());
    let print_report = |label: &str, a: &[f64]| -> Result<(), CoppError> {
        let (mut t_final, mut energy, mut peak) = (0.0, 0.0, [0.0; DIM]);
        let mut tau = [0.0; DIM];
        for k in 0..N - 1 {
            let ds = s[k + 1] - s[k];
            let b = (a[k + 1] - a[k]) / (2.0 * ds); // s'' on the interval
            let dt = 2.0 * ds / (a[k].sqrt() + a[k + 1].sqrt()); // time spent on the interval
            let dq: [f64; DIM] = std::array::from_fn(|j| dq_s[(j, k)] * a[k].sqrt());
            let ddq: [f64; DIM] = std::array::from_fn(|j| ddq_s[(j, k)] * a[k] + dq_s[(j, k)] * b);
            TwoLinkArm.inverse_dynamics(d.q.column(k).as_slice(), &dq, &ddq, &mut tau)?;
            for j in 0..DIM {
                energy += dt * (tau[j] / TAU_MAX[j]).powi(2);
                peak[j] = f64::max(peak[j], tau[j].abs() / TAU_MAX[j]);
            }
            t_final += dt;
        }
        println!(
            "{label:<22} t_f = {t_final:.3} s, thermal energy = {energy:.3}, peak |tau|/tau_max = ({:.3}, {:.3})",
            peak[0], peak[1]
        );
        Ok(())
    };
    ```

=== "Python"

    `d.q`、`d.dq`、`d.ddq` 的每行是一个离散点。

    ```python
    # Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
    d = path.evaluate_up_to_2nd(s)  # q, q', q'' at the stations


    def print_report(label, a):
        ds = np.diff(s)
        b = np.diff(a) / (2.0 * ds)  # s'' on each interval
        dt = 2.0 * ds / (np.sqrt(a[:-1]) + np.sqrt(a[1:]))  # time spent on each interval
        energy, peak = 0.0, np.zeros(dim)
        for k in range(n - 1):
            tau = inverse_dynamics(d.q[k], d.dq[k] * np.sqrt(a[k]), d.ddq[k] * a[k] + d.dq[k] * b[k])
            energy += dt[k] * np.sum((tau / tau_max) ** 2)
            peak = np.maximum(peak, np.abs(tau) / tau_max)
        print(
            f"{label:<22} t_f = {np.sum(dt):.3f} s, thermal energy = {energy:.3f}, "
            f"peak |tau|/tau_max = ({peak[0]:.3f}, {peak[1]:.3f})"
        )
    ```

=== "Matlab"

    `evaluate_up_to_2nd` 返回的矩阵每列是一个离散点。`print_report` 写在脚本末尾，所以要把这些矩阵作为参数传入。

    ```matlab
    [q_s, dq_s, ddq_s] = path.evaluate_up_to_2nd(s);   % q, q', q'' at the stations, one column per station

    % Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
    function print_report(label, a, s, q_s, dq_s, ddq_s, tau_max)
        a = a(:);
        ds = diff(s);
        b = diff(a) ./ (2 * ds);                                 % s'' on each interval
        dt = 2 * ds ./ (sqrt(a(1:end-1)) + sqrt(a(2:end)));      % time spent on each interval
        energy = 0;
        peak = zeros(2, 1);
        for k = 1:numel(s) - 1
            tau = inverse_dynamics(q_s(:, k), dq_s(:, k) * sqrt(a(k)), ddq_s(:, k) * a(k) + dq_s(:, k) * b(k));
            energy = energy + dt(k) * sum((tau ./ tau_max) .^ 2);
            peak = max(peak, abs(tau) ./ tau_max);
        end
        fprintf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", ...
            label, sum(dt), energy, peak);
    end
    ```

=== "C++"

    `d.q(j, k)` 是第 `k` 个离散点的第 `j` 个分量；`d.dq`、`d.ddq` 是 `std::optional`。

    ```cpp
    // Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
    const auto d = path.evaluate_up_to_2nd(s); // q, q', q'' at the stations, one column per station
    auto print_report = [&](const char *label, const std::vector<double> &a) {
        double t_final = 0.0, energy = 0.0;
        std::array<double, dim> q{}, dq{}, ddq{}, tau{}, peak{};
        for (std::size_t k = 0; k + 1 < n; ++k)
        {
            const double ds = s[k + 1] - s[k];
            const double b = (a[k + 1] - a[k]) / (2.0 * ds);                       // s'' on the interval
            const double dt = 2.0 * ds / (std::sqrt(a[k]) + std::sqrt(a[k + 1])); // time spent on the interval
            for (std::size_t j = 0; j < dim; ++j)
            {
                q[j] = d.q(j, k);
                dq[j] = (*d.dq)(j, k) * std::sqrt(a[k]);
                ddq[j] = (*d.ddq)(j, k) * a[k] + (*d.dq)(j, k) * b;
            }
            inverse_dynamics(q, dq, ddq, tau);
            for (std::size_t j = 0; j < dim; ++j)
            {
                energy += dt * (tau[j] / tau_max[j]) * (tau[j] / tau_max[j]);
                peak[j] = std::max(peak[j], std::abs(tau[j]) / tau_max[j]);
            }
            t_final += dt;
        }
        std::printf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", label,
                    t_final, energy, peak[0], peak[1]);
    };
    ```

=== "C"

    `copp_path_evaluate_up_to_2nd` 返回的矩阵按列存储，第 `k` 个离散点的第 `j` 个分量是 `data[j + k * DIM]`；用完后要用 `copp_matrix_f64_free` 释放。

    ```c
    /* Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a.
     * q_s, dq_s, ddq_s hold q, q', q'' at the stations, column-major DIM x NUM_S. */
    static void print_report(const char *label, const double *s, const struct CoppMatrixF64 *q_s,
                             const struct CoppMatrixF64 *dq_s, const struct CoppMatrixF64 *ddq_s, const double *a)
    {
        double t_final = 0.0, energy = 0.0, peak[DIM] = {0.0, 0.0}, dq[DIM], ddq[DIM], tau[DIM];
        for (size_t k = 0; k + 1 < NUM_S; ++k)
        {
            const double ds = s[k + 1] - s[k];
            const double b = (a[k + 1] - a[k]) / (2.0 * ds);             /* s'' on the interval */
            const double dt = 2.0 * ds / (sqrt(a[k]) + sqrt(a[k + 1])); /* time spent on the interval */
            for (size_t j = 0; j < DIM; ++j)
            {
                dq[j] = dq_s->data[j + k * DIM] * sqrt(a[k]);
                ddq[j] = ddq_s->data[j + k * DIM] * a[k] + dq_s->data[j + k * DIM] * b;
            }
            inverse_dynamics(NULL, DIM, &q_s->data[k * DIM], dq, ddq, tau);
            for (size_t j = 0; j < DIM; ++j)
            {
                const double ratio = tau[j] / TAU_MAX[j];
                energy += dt * ratio * ratio;
                peak[j] = fmax(peak[j], fabs(ratio));
            }
            t_final += dt;
        }
        printf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", label, t_final,
               energy, peak[0], peak[1]);
    }

    CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s, NUM_S}, &q_s, &dq_s, &ddq_s));
    ```

## 第 4 步：时间最优轨迹 { #step-4 }

先用 TOPP2-RA 求时间最优轨迹，作为比较的基准。

=== "Rust"

    ```rust
    // Step 4: time-optimal trajectory with TOPP2-RA
    let problem = Topp2ProblemBuilder::new(&robot, (0, N - 1), (0.0, 0.0)).build()?;
    let a_ra = topp2_ra(&problem, &ReachSet2OptionsBuilder::new().build()?)?;
    print_report("TOPP2-RA", &a_ra)?;
    ```

=== "Python"

    ```python
    # Step 4: time-optimal trajectory with TOPP2-RA
    problem = copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    print_report("TOPP2-RA", a_ra)
    ```

=== "Matlab"

    ```matlab
    % Step 4: time-optimal trajectory with TOPP2-RA
    problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
    print_report("TOPP2-RA", a_ra, s, q_s, dq_s, ddq_s, tau_max);
    ```

=== "C++"

    ```cpp
    // Step 4: time-optimal trajectory with TOPP2-RA
    copp::solver::topp2_ra::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1},
                                            copp::Boundary2{0.0, 0.0}};
    const auto a_ra = copp::solver::topp2_ra::solve(problem);
    print_report("TOPP2-RA", a_ra);
    ```

=== "C"

    ```c
    /* Step 4: time-optimal trajectory with TOPP2-RA */
    struct Topp2RaOptions topp2_options;
    CHECK(topp2_ra_default_options(&topp2_options));
    struct Topp2Problem topp2_problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
    CHECK(topp2_ra(topp2_problem, topp2_options, &a_ra));
    print_report("TOPP2-RA", s, &q_s, &dq_s, &ddq_s, a_ra.data);
    ```

用时 $t_\text{f}=0.577\ \text{s}$，热能 $J_\text{th}=0.304\ \text{s}$。关节 1 的力矩达到上限，关节 2 只用到上限的一半。

## 第 5 步：把热能加入目标 { #step-5 }

改用 COPP2-SOCP，目标为用时加热能：

$$
\min\quad t_\text{f}+w\,J_\text{th},\qquad J_\text{th}=\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j\bigr)^2\mathrm{d}t,\qquad \nu_j=\frac{1}{\tau_{j,\max}} .
$$

对应代码中的两个目标 `Time(1.0)` 和 `ThermalEnergy(w, ν)`，$\nu_j$ 就是 `normalize`。权重 $w$ 取 1、10、100，最后去掉 `Time`，只优化热能。

=== "Rust"

    目标函数是 `CoppObjective` 的数组。`solve_copp2` 接收 `Robot` 本身，因为热能目标要用到它的逆动力学。

    ```rust
    // Step 5: COPP2-SOCP with the given objectives
    fn solve_copp2(robot: &Robot<TwoLinkArm>, objectives: &[CoppObjective]) -> Result<Vec<f64>, CoppError> {
        let options = ClarabelOptionsBuilder::new().build()?;
        let problem = Copp2ProblemBuilder::new(robot, (0, N - 1), (0.0, 0.0), objectives).build()?;
        copp2_socp(&problem, &options)
    }

    // Step 5: time + w * thermal energy, then the thermal energy alone
    let normalize = TAU_MAX.map(|t| 1.0 / t);
    for w in [1.0, 10.0, 100.0] {
        let a = solve_copp2(&robot, &[CoppObjective::Time(1.0), CoppObjective::ThermalEnergy(w, &normalize)])?;
        print_report(&format!("time + {w} x thermal"), &a)?;
    }
    let a = solve_copp2(&robot, &[CoppObjective::ThermalEnergy(1.0, &normalize)])?;
    print_report("thermal only", &a)?;
    ```

=== "Python"

    ```python
    # Step 5: COPP2-SOCP with time + w * thermal energy, then with the thermal energy alone
    def solve_copp2(objectives):
        problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
        return copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())


    normalize = 1.0 / tau_max
    for w in [1.0, 10.0, 100.0]:
        a = solve_copp2([copp.objective.Time(1.0), copp.objective.ThermalEnergy(w, normalize)])
        print_report(f"time + {w:g} x thermal", a)
    a = solve_copp2([copp.objective.ThermalEnergy(1.0, normalize)])
    print_report("thermal only", a)
    ```

=== "Matlab"

    目标函数放在 cell 数组中。`solve_copp2` 写在脚本末尾。

    ```matlab
    % Step 5: time + w * thermal energy, then the thermal energy alone
    normalize = 1 ./ tau_max;
    for w = [1, 10, 100]
        a = solve_copp2(robot, n, {copp.objective.time(1.0), copp.objective.thermal_energy(w, normalize)});
        print_report(sprintf("time + %g x thermal", w), a, s, q_s, dq_s, ddq_s, tau_max);
    end
    a = solve_copp2(robot, n, {copp.objective.thermal_energy(1.0, normalize)});
    print_report("thermal only", a, s, q_s, dq_s, ddq_s, tau_max);

    % Step 5: COPP2-SOCP with the given objectives
    function a = solve_copp2(robot, n, objectives)
        problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options());
    end
    ```

=== "C++"

    ```cpp
    // Step 5: COPP2-SOCP with time + w * thermal energy, then with the thermal energy alone
    auto solve_copp2 = [&](std::vector<copp::Objective> objectives) {
        copp::solver::copp2_socp::Problem copp2_problem{robot, std::move(objectives), copp::IndexInterval{0, n - 1},
                                                        copp::Boundary2{0.0, 0.0}};
        return copp::solver::copp2_socp::solve(copp2_problem);
    };
    const std::vector<double> normalize = {1.0 / tau_max[0], 1.0 / tau_max[1]};
    for (double w : {1.0, 10.0, 100.0})
    {
        const auto a = solve_copp2({copp::objective::Time(1.0), copp::objective::ThermalEnergy(w, normalize)});
        char label[32];
        std::snprintf(label, sizeof(label), "time + %g x thermal", w);
        print_report(label, a);
    }
    print_report("thermal only", solve_copp2({copp::objective::ThermalEnergy(1.0, normalize)}));
    ```

=== "C"

    目标函数是 `struct CoppObjective` 的数组，用不到的字段填空切片。

    ```c
    /* Step 5: COPP2-SOCP with the given objectives */
    static enum CoppStatus solve_copp2(struct CoppRobot *robot, const struct CoppObjective *objectives,
                                       size_t num_objectives, struct CoppVecF64 *out_a)
    {
        struct CoppClarabelOptions options;
        enum CoppStatus status = copp_clarabel_default_options(&options);
        if (status != COPP_STATUS_OK)
            return status;
        struct Copp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives, num_objectives};
        return copp2_socp(problem, options, out_a);
    }

    /* Step 5: time + w * thermal energy, then the thermal energy alone */
    const double normalize[DIM] = {1.0 / TAU_MAX[0], 1.0 / TAU_MAX[1]};
    const struct CoppSliceF64 empty = {NULL, 0}, nu = {normalize, DIM};
    const double weights[3] = {1.0, 10.0, 100.0};
    for (size_t i = 0; i < 3; ++i)
    {
        const struct CoppObjective objectives[2] = {
            {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
            {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, weights[i], empty, empty, nu},
        };
        CHECK(solve_copp2(robot, objectives, 2, &a));
        char label[32];
        snprintf(label, sizeof(label), "time + %g x thermal", weights[i]);
        print_report(label, s, &q_s, &dq_s, &ddq_s, a.data);
        copp_vec_f64_free(a);
        a = (struct CoppVecF64){0};
    }
    const struct CoppObjective thermal_only = {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, 1.0, empty, empty, nu};
    CHECK(solve_copp2(robot, &thermal_only, 1, &a));
    print_report("thermal only", s, &q_s, &dq_s, &ddq_s, a.data);
    ```

| 目标                         | $t_\text{f}$ | $J_\text{th}$ | 关节 1 力矩峰值 | 关节 2 力矩峰值 |
| ---------------------------- | -----------: | ------------: | --------------: | --------------: |
| 只有用时（TOPP2-RA）         |      0.577 s |       0.304 s |           1.000 |           0.495 |
| $t_\text{f}+1\,J_\text{th}$   |      0.584 s |       0.288 s |           1.000 |           0.366 |
| $t_\text{f}+10\,J_\text{th}$  |      0.764 s |       0.192 s |           0.765 |           0.253 |
| $t_\text{f}+100\,J_\text{th}$ |      0.888 s |       0.163 s |           0.680 |           0.212 |
| 只有热能                     |      0.911 s |       0.159 s |           0.659 |           0.203 |

力矩峰值是相对力矩上限的比值。

## 结果 { #results }

下图是三条轨迹的关节力矩，虚线是力矩上下限。

<figure markdown="span">
  ![两个关节的力矩：TOPP2-RA、用时加 10 倍热能、只优化热能](../assets/images/examples/torque-thermal/torque.svg)
</figure>

- **时间最优轨迹分三段**：前 0.11 s 关节 1 的力矩贴着上限 +60 N·m 加速；0.11～0.46 s 关节 1 的速度达到上限 6 rad/s；最后 0.12 s 关节 1 的力矩贴近下限 −60 N·m 减速。在段与段的交界处，起作用的约束发生切换，关节 2 的力矩随之突变，0.46 s 处的跳变使它达到全程最大值。
- **加入热能后，力矩变得平缓**，不再贴着上限。只优化热能时，两个关节的力矩峰值分别降到上限的 66% 和 20%。

把权重 $w$ 从 0.1 到 1000 取 17 个值，各求一次，得到用时与热能的取舍曲线：

<figure markdown="span">
  ![用时与热能的取舍：权重从 0.1 到 1000](../assets/images/examples/torque-thermal/tradeoff.svg)
</figure>

- **小权重几乎不增加用时。** $w=1$ 时用时只多 1.2%，热能少 5%，关节 2 的力矩峰值从上限的 50% 降到 37%：时间最优轨迹中关节 2 在 0.46 s 处的力矩跳变被抹平了。
- **$w$ 在 1 到 10 之间，取舍最明显**：$w=10$ 时用时多 32%，热能少 37%。
- **$w\ge100$ 时已接近只优化热能**，再增大权重几乎没有变化。

### 只优化热能为什么不会无限慢 { #gravity }

热能目标不直接惩罚用时。如果没有重力，走得越慢，所需的力矩越小，热能也越小，只优化热能会得到无限慢的轨迹。本例中，关节 1 要一直托住两根连杆，走得越慢，抵抗重力的时间越长，产生的热能也越多，所以只优化热能的轨迹也有确定的用时（0.911 s）。在这条轨迹上，单是重力力矩产生的热能 $\int\sum_j(g_j/\tau_{j,\max})^2\,\mathrm{d}t$ 就占了总热能的 31%。

把重力加速度改为 0、其余不变，再只优化热能，用时达到 294.6 s，热能几乎为 0。在水平面内运动的机械臂，或者重力已经被平衡的关节，都属于这种情况。所以热能目标一般要与用时组合使用，见[目标函数：怎样组合](../formulation/objectives.md#combination)。

## 权重与归一化系数怎么取 { #weights }

**归一化系数 $\nu_j$。** 本例取 $\nu_j=1/\tau_{j,\max}$，$(\nu_j\tau_j)^2$ 是力矩占上限比例的平方，$J_\text{th}$ 的单位是秒：$J_\text{th}=0.159\ \text{s}$ 相当于一个关节以最大力矩持续出力 0.159 s 所产生的热。这样各关节的发热按各自的能力折算，大关节不会因为力矩数值大而在目标中占主导。

如果想得到以焦耳为单位的铜损，可以按电机参数取 $\nu_j$。设关节 $j$ 由电机经减速比 $n_j$ 驱动，电机的力矩常数为 $k_{t,j}$，绕组电阻为 $R_j$，忽略减速器的效率，则电流 $i_j=\tau_j/(n_jk_{t,j})$，铜损功率 $R_ji_j^2=(\nu_j\tau_j)^2$，其中

$$
\nu_j=\frac{\sqrt{R_j}}{n_j\,k_{t,j}} .
$$

这时 $J_\text{th}$ 就是整段运动的铜损（J），$w$ 的单位是 s/J。

**权重 $w$。** 用时和热能的量级都与路径、机型有关，没有通用的取值。可以像上图那样，按对数间隔取几个 $w$（例如 0.1、1、10、100）各求一次，看用时增加多少、热能减少多少，再按需要选取。本例中 COPP2-SOCP 求解一次约 0.1 s（Python，普通台式机），比 TOPP2-RA 的 0.2 ms 慢得多，但扫描几个权重的代价仍然不大。

## 可以调整的参数 { #parameters }

| 参数                 | 本例取值                     | 说明                                                                 |
| -------------------- | ---------------------------- | -------------------------------------------------------------------- |
| 连杆长度、质量       | 0.4、0.3 m；3、2 kg          | 第 1 步；换成自己的机型时，改写整个逆动力学函数                      |
| 速度上限             | 6、8 rad/s                   | 第 2 步                                                              |
| 力矩上限             | 60、25 N·m                   | 第 2 步；必须在整条路径上包含重力力矩，见[力矩约束](../guide/constraints.md#torque-model) |
| 热能权重 $w$         | 1、10、100                   | 第 5 步；越大轨迹越平缓，用时也越长                                  |
| 归一化系数 $\nu_j$   | $1/\tau_{j,\max}$            | 第 5 步；取法见[权重与归一化系数](#weights)                          |
| 离散点数 $N+1$       | 1001                         | 离散点越多，结果越精细，计算时间也越长                               |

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
        use copp::diag::{CoppError, RobotDynamicsError};
        use copp::path::{Path, SplineConfig};
        use copp::robot::{Robot, RobotBasic, RobotTorque};
        use copp::solver::copp2_socp::{ClarabelOptionsBuilder, Copp2ProblemBuilder, CoppObjective, copp2_socp};
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, topp2_ra};
        use nalgebra::DMatrix;

        const DIM: usize = 2;
        const N: usize = 1001;
        const VEL_MAX: [f64; DIM] = [6.0, 8.0]; // rad/s
        const TAU_MAX: [f64; DIM] = [60.0, 25.0]; // N m

        // Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
        const L1: f64 = 0.4; // link lengths (m)
        const L2: f64 = 0.3;
        const M1: f64 = 3.0; // masses at the end of link 1 and link 2 (kg)
        const M2: f64 = 2.0;
        const G: f64 = 9.81; // gravity (m/s^2), pointing along -y

        struct TwoLinkArm;

        impl RobotBasic for TwoLinkArm {
            fn dim(&self) -> usize {
                DIM
            }
        }

        impl RobotTorque for TwoLinkArm {
            fn inverse_dynamics(
                &self,
                q: &[f64],
                dq: &[f64],
                ddq: &[f64],
                tau: &mut [f64],
            ) -> Result<(), RobotDynamicsError> {
                let (c1, c12) = (q[0].cos(), (q[0] + q[1]).cos());
                let (s2, c2) = q[1].sin_cos();
                let m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; // inertia matrix
                let m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
                let m22 = M2 * L2 * L2;
                let h = M2 * L1 * L2 * s2; // Coriolis and centrifugal terms
                let g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; // gravity
                let g2 = M2 * G * L2 * c12;
                tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
                tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
                Ok(())
            }
        }

        // Step 5: COPP2-SOCP with the given objectives
        fn solve_copp2(robot: &Robot<TwoLinkArm>, objectives: &[CoppObjective]) -> Result<Vec<f64>, CoppError> {
            let options = ClarabelOptionsBuilder::new().build()?;
            let problem = Copp2ProblemBuilder::new(robot, (0, N - 1), (0.0, 0.0), objectives).build()?;
            copp2_socp(&problem, &options)
        }

        fn main() -> Result<(), CoppError> {
            // Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
            let waypoints_deg = DMatrix::from_column_slice(
                DIM,
                4,
                &[-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0], // one waypoint per column
            );
            let path = Path::from_waypoints_interpolating(&waypoints_deg.map(f64::to_radians), SplineConfig::default())?;
            let s: Vec<f64> = (0..N).map(|k| k as f64 / (N - 1) as f64).collect();
            let mut robot = Robot::with_capacity(TwoLinkArm, N);
            robot.with_s(&s)?.with_q_from_path_3rd(&path, 0, N)?;
            let (vel_min, tau_min) = (VEL_MAX.map(|v| -v), TAU_MAX.map(|t| -t));
            robot
                .with_axial_velocity((&VEL_MAX[..], N), (&vel_min[..], N), 0)?
                .with_axial_torque((&TAU_MAX[..], N), (&tau_min[..], N), 0)?;

            // Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
            let d = path.evaluate_up_to_2nd(&s)?; // q, q', q'' at the stations, one column per station
            let (dq_s, ddq_s) = (d.dq.as_ref().unwrap(), d.ddq.as_ref().unwrap());
            let print_report = |label: &str, a: &[f64]| -> Result<(), CoppError> {
                let (mut t_final, mut energy, mut peak) = (0.0, 0.0, [0.0; DIM]);
                let mut tau = [0.0; DIM];
                for k in 0..N - 1 {
                    let ds = s[k + 1] - s[k];
                    let b = (a[k + 1] - a[k]) / (2.0 * ds); // s'' on the interval
                    let dt = 2.0 * ds / (a[k].sqrt() + a[k + 1].sqrt()); // time spent on the interval
                    let dq: [f64; DIM] = std::array::from_fn(|j| dq_s[(j, k)] * a[k].sqrt());
                    let ddq: [f64; DIM] = std::array::from_fn(|j| ddq_s[(j, k)] * a[k] + dq_s[(j, k)] * b);
                    TwoLinkArm.inverse_dynamics(d.q.column(k).as_slice(), &dq, &ddq, &mut tau)?;
                    for j in 0..DIM {
                        energy += dt * (tau[j] / TAU_MAX[j]).powi(2);
                        peak[j] = f64::max(peak[j], tau[j].abs() / TAU_MAX[j]);
                    }
                    t_final += dt;
                }
                println!(
                    "{label:<22} t_f = {t_final:.3} s, thermal energy = {energy:.3}, peak |tau|/tau_max = ({:.3}, {:.3})",
                    peak[0], peak[1]
                );
                Ok(())
            };

            // Step 4: time-optimal trajectory with TOPP2-RA
            let problem = Topp2ProblemBuilder::new(&robot, (0, N - 1), (0.0, 0.0)).build()?;
            let a_ra = topp2_ra(&problem, &ReachSet2OptionsBuilder::new().build()?)?;
            print_report("TOPP2-RA", &a_ra)?;

            // Step 5: time + w * thermal energy, then the thermal energy alone
            let normalize = TAU_MAX.map(|t| 1.0 / t);
            for w in [1.0, 10.0, 100.0] {
                let a = solve_copp2(&robot, &[CoppObjective::Time(1.0), CoppObjective::ThermalEnergy(w, &normalize)])?;
                print_report(&format!("time + {w} x thermal"), &a)?;
            }
            let a = solve_copp2(&robot, &[CoppObjective::ThermalEnergy(1.0, &normalize)])?;
            print_report("thermal only", &a)?;
            Ok(())
        }
        ```

    === "Python"

        ```python
        import numpy as np
        import copp_py as copp

        # Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
        L1, L2 = 0.4, 0.3  # link lengths (m)
        M1, M2 = 3.0, 2.0  # masses at the end of link 1 and link 2 (kg)
        G = 9.81  # gravity (m/s^2), pointing along -y


        def inverse_dynamics(q, dq, ddq):
            c1, c12 = np.cos(q[0]), np.cos(q[0] + q[1])
            s2, c2 = np.sin(q[1]), np.cos(q[1])
            m11 = (M1 + M2) * L1**2 + M2 * L2**2 + 2.0 * M2 * L1 * L2 * c2  # inertia matrix
            m12 = M2 * L2**2 + M2 * L1 * L2 * c2
            m22 = M2 * L2**2
            h = M2 * L1 * L2 * s2  # Coriolis and centrifugal terms
            g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12  # gravity
            g2 = M2 * G * L2 * c12
            return np.array([
                m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] ** 2) + g1,
                m12 * ddq[0] + m22 * ddq[1] + h * dq[0] ** 2 + g2,
            ])


        # Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
        waypoints_deg = np.array([[-10.0, 110.0], [40.0, 50.0], [100.0, -10.0], [150.0, -70.0]])
        path = copp.Path.from_waypoints_interpolating(np.deg2rad(waypoints_deg))
        dim, n = 2, 1001
        s = np.linspace(0.0, 1.0, n)
        vel_max = np.array([6.0, 8.0])  # rad/s
        tau_max = np.array([60.0, 25.0])  # N m
        robot = copp.Robot(dim, capacity=n, inverse_dynamics=inverse_dynamics)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_torque_limits(tau_max, -tau_max, start_idx_s=0, length=n)


        # Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
        d = path.evaluate_up_to_2nd(s)  # q, q', q'' at the stations


        def print_report(label, a):
            ds = np.diff(s)
            b = np.diff(a) / (2.0 * ds)  # s'' on each interval
            dt = 2.0 * ds / (np.sqrt(a[:-1]) + np.sqrt(a[1:]))  # time spent on each interval
            energy, peak = 0.0, np.zeros(dim)
            for k in range(n - 1):
                tau = inverse_dynamics(d.q[k], d.dq[k] * np.sqrt(a[k]), d.ddq[k] * a[k] + d.dq[k] * b[k])
                energy += dt[k] * np.sum((tau / tau_max) ** 2)
                peak = np.maximum(peak, np.abs(tau) / tau_max)
            print(
                f"{label:<22} t_f = {np.sum(dt):.3f} s, thermal energy = {energy:.3f}, "
                f"peak |tau|/tau_max = ({peak[0]:.3f}, {peak[1]:.3f})"
            )


        # Step 4: time-optimal trajectory with TOPP2-RA
        problem = copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
        print_report("TOPP2-RA", a_ra)


        # Step 5: COPP2-SOCP with time + w * thermal energy, then with the thermal energy alone
        def solve_copp2(objectives):
            problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0))
            return copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options())


        normalize = 1.0 / tau_max
        for w in [1.0, 10.0, 100.0]:
            a = solve_copp2([copp.objective.Time(1.0), copp.objective.ThermalEnergy(w, normalize)])
            print_report(f"time + {w:g} x thermal", a)
        a = solve_copp2([copp.objective.ThermalEnergy(1.0, normalize)])
        print_report("thermal only", a)
        ```

    === "Matlab"

        ```matlab
        % Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
        waypoints_deg = [-10,  40, 100, 150;    % J1
                         110,  50, -10, -70];   % J2
        path = copp.Path.from_waypoints_interpolating(deg2rad(waypoints_deg));
        n = 1001;
        s = linspace(0, 1, n).';
        vel_max = [6; 8];     % rad/s
        tau_max = [60; 25];   % N m
        robot = copp.Robot(2, Capacity=n);
        robot.set_inverse_dynamics(@inverse_dynamics);
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        robot.add_velocity_limits(vel_max, -vel_max);
        robot.add_torque_limits(tau_max, -tau_max);

        [q_s, dq_s, ddq_s] = path.evaluate_up_to_2nd(s);   % q, q', q'' at the stations, one column per station

        % Step 4: time-optimal trajectory with TOPP2-RA
        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
        print_report("TOPP2-RA", a_ra, s, q_s, dq_s, ddq_s, tau_max);

        % Step 5: time + w * thermal energy, then the thermal energy alone
        normalize = 1 ./ tau_max;
        for w = [1, 10, 100]
            a = solve_copp2(robot, n, {copp.objective.time(1.0), copp.objective.thermal_energy(w, normalize)});
            print_report(sprintf("time + %g x thermal", w), a, s, q_s, dq_s, ddq_s, tau_max);
        end
        a = solve_copp2(robot, n, {copp.objective.thermal_energy(1.0, normalize)});
        print_report("thermal only", a, s, q_s, dq_s, ddq_s, tau_max);

        % Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
        function tau = inverse_dynamics(q, dq, ddq)
            L1 = 0.4;  L2 = 0.3;   % link lengths (m)
            M1 = 3.0;  M2 = 2.0;   % masses at the end of link 1 and link 2 (kg)
            G = 9.81;              % gravity (m/s^2), pointing along -y
            c1 = cos(q(1));  c12 = cos(q(1) + q(2));
            s2 = sin(q(2));  c2 = cos(q(2));
            m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2 * M2 * L1 * L2 * c2;   % inertia matrix
            m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
            m22 = M2 * L2 * L2;
            h = M2 * L1 * L2 * s2;   % Coriolis and centrifugal terms
            g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12;   % gravity
            g2 = M2 * G * L2 * c12;
            tau = [m11 * ddq(1) + m12 * ddq(2) - h * (2 * dq(1) * dq(2) + dq(2) * dq(2)) + g1;
                   m12 * ddq(1) + m22 * ddq(2) + h * dq(1) * dq(1) + g2];
        end

        % Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
        function print_report(label, a, s, q_s, dq_s, ddq_s, tau_max)
            a = a(:);
            ds = diff(s);
            b = diff(a) ./ (2 * ds);                                 % s'' on each interval
            dt = 2 * ds ./ (sqrt(a(1:end-1)) + sqrt(a(2:end)));      % time spent on each interval
            energy = 0;
            peak = zeros(2, 1);
            for k = 1:numel(s) - 1
                tau = inverse_dynamics(q_s(:, k), dq_s(:, k) * sqrt(a(k)), ddq_s(:, k) * a(k) + dq_s(:, k) * b(k));
                energy = energy + dt(k) * sum((tau ./ tau_max) .^ 2);
                peak = max(peak, abs(tau) ./ tau_max);
            end
            fprintf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", ...
                label, sum(dt), energy, peak);
        end

        % Step 5: COPP2-SOCP with the given objectives
        function a = solve_copp2(robot, n, objectives)
            problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=[1, n], a_boundary=[0, 0]);
            a = copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options());
        end
        ```

    === "C++"

        ```cpp
        #include <algorithm>
        #include <array>
        #include <cmath>
        #include <cstdio>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr std::size_t dim = 2;
        constexpr std::size_t n = 1001;
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

        // Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends
        constexpr double L1 = 0.4, L2 = 0.3; // link lengths (m)
        constexpr double M1 = 3.0, M2 = 2.0; // masses at the end of link 1 and link 2 (kg)
        constexpr double G = 9.81;           // gravity (m/s^2), pointing along -y

        void inverse_dynamics(copp::Span<const double> q, copp::Span<const double> dq, copp::Span<const double> ddq,
                              copp::Span<double> tau)
        {
            const double c1 = std::cos(q[0]), c12 = std::cos(q[0] + q[1]);
            const double s2 = std::sin(q[1]), c2 = std::cos(q[1]);
            const double m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; // inertia matrix
            const double m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
            const double m22 = M2 * L2 * L2;
            const double h = M2 * L1 * L2 * s2; // Coriolis and centrifugal terms
            const double g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; // gravity
            const double g2 = M2 * G * L2 * c12;
            tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
            tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
        }

        int main()
        {
            // Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics
            std::vector<double> waypoints = {-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0}; // one waypoint per column
            for (double &x : waypoints)
            {
                x *= kDegToRad;
            }
            auto path = copp::Path::from_waypoints_interpolating(copp::MatrixView::column_major(waypoints.data(), dim, 4));
            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            const std::vector<double> vel_max = {6.0, 8.0}, vel_min = {-6.0, -8.0};     // rad/s
            const std::vector<double> tau_max = {60.0, 25.0}, tau_min = {-60.0, -25.0}; // N m
            copp::Robot robot(dim, inverse_dynamics, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            robot.add_velocity_limits(vel_max, vel_min, 0, n).add_torque_limits(tau_max, tau_min, 0, n);

            // Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a
            const auto d = path.evaluate_up_to_2nd(s); // q, q', q'' at the stations, one column per station
            auto print_report = [&](const char *label, const std::vector<double> &a) {
                double t_final = 0.0, energy = 0.0;
                std::array<double, dim> q{}, dq{}, ddq{}, tau{}, peak{};
                for (std::size_t k = 0; k + 1 < n; ++k)
                {
                    const double ds = s[k + 1] - s[k];
                    const double b = (a[k + 1] - a[k]) / (2.0 * ds);                       // s'' on the interval
                    const double dt = 2.0 * ds / (std::sqrt(a[k]) + std::sqrt(a[k + 1])); // time spent on the interval
                    for (std::size_t j = 0; j < dim; ++j)
                    {
                        q[j] = d.q(j, k);
                        dq[j] = (*d.dq)(j, k) * std::sqrt(a[k]);
                        ddq[j] = (*d.ddq)(j, k) * a[k] + (*d.dq)(j, k) * b;
                    }
                    inverse_dynamics(q, dq, ddq, tau);
                    for (std::size_t j = 0; j < dim; ++j)
                    {
                        energy += dt * (tau[j] / tau_max[j]) * (tau[j] / tau_max[j]);
                        peak[j] = std::max(peak[j], std::abs(tau[j]) / tau_max[j]);
                    }
                    t_final += dt;
                }
                std::printf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", label,
                            t_final, energy, peak[0], peak[1]);
            };

            // Step 4: time-optimal trajectory with TOPP2-RA
            copp::solver::topp2_ra::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1},
                                                    copp::Boundary2{0.0, 0.0}};
            const auto a_ra = copp::solver::topp2_ra::solve(problem);
            print_report("TOPP2-RA", a_ra);

            // Step 5: COPP2-SOCP with time + w * thermal energy, then with the thermal energy alone
            auto solve_copp2 = [&](std::vector<copp::Objective> objectives) {
                copp::solver::copp2_socp::Problem copp2_problem{robot, std::move(objectives), copp::IndexInterval{0, n - 1},
                                                                copp::Boundary2{0.0, 0.0}};
                return copp::solver::copp2_socp::solve(copp2_problem);
            };
            const std::vector<double> normalize = {1.0 / tau_max[0], 1.0 / tau_max[1]};
            for (double w : {1.0, 10.0, 100.0})
            {
                const auto a = solve_copp2({copp::objective::Time(1.0), copp::objective::ThermalEnergy(w, normalize)});
                char label[32];
                std::snprintf(label, sizeof(label), "time + %g x thermal", w);
                print_report(label, a);
            }
            print_report("thermal only", solve_copp2({copp::objective::ThermalEnergy(1.0, normalize)}));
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
            DIM = 2,
            NUM_WAYPOINTS = 4,
            NUM_S = 1001
        };

        static const double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

        /* Step 1: inverse dynamics of a two-link arm in a vertical plane, point masses at the link ends */
        static const double L1 = 0.4, L2 = 0.3; /* link lengths (m) */
        static const double M1 = 3.0, M2 = 2.0; /* masses at the end of link 1 and link 2 (kg) */
        static const double G = 9.81;           /* gravity (m/s^2), pointing along -y */

        static enum CoppStatus inverse_dynamics(void *user_data, size_t dim, const double *q, const double *dq,
                                                const double *ddq, double *tau)
        {
            (void)user_data;
            (void)dim;
            const double c1 = cos(q[0]), c12 = cos(q[0] + q[1]);
            const double s2 = sin(q[1]), c2 = cos(q[1]);
            const double m11 = (M1 + M2) * L1 * L1 + M2 * L2 * L2 + 2.0 * M2 * L1 * L2 * c2; /* inertia matrix */
            const double m12 = M2 * L2 * L2 + M2 * L1 * L2 * c2;
            const double m22 = M2 * L2 * L2;
            const double h = M2 * L1 * L2 * s2; /* Coriolis and centrifugal terms */
            const double g1 = (M1 + M2) * G * L1 * c1 + M2 * G * L2 * c12; /* gravity */
            const double g2 = M2 * G * L2 * c12;
            tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] * dq[1]) + g1;
            tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
            return COPP_STATUS_OK;
        }

        static const double TAU_MAX[DIM] = {60.0, 25.0}; /* N m */

        /* Step 3: thermal energy sum_k dt_k sum_j (tau_j / tau_max_j)^2 and peak |tau_j| / tau_max_j of a profile a.
         * q_s, dq_s, ddq_s hold q, q', q'' at the stations, column-major DIM x NUM_S. */
        static void print_report(const char *label, const double *s, const struct CoppMatrixF64 *q_s,
                                 const struct CoppMatrixF64 *dq_s, const struct CoppMatrixF64 *ddq_s, const double *a)
        {
            double t_final = 0.0, energy = 0.0, peak[DIM] = {0.0, 0.0}, dq[DIM], ddq[DIM], tau[DIM];
            for (size_t k = 0; k + 1 < NUM_S; ++k)
            {
                const double ds = s[k + 1] - s[k];
                const double b = (a[k + 1] - a[k]) / (2.0 * ds);             /* s'' on the interval */
                const double dt = 2.0 * ds / (sqrt(a[k]) + sqrt(a[k + 1])); /* time spent on the interval */
                for (size_t j = 0; j < DIM; ++j)
                {
                    dq[j] = dq_s->data[j + k * DIM] * sqrt(a[k]);
                    ddq[j] = ddq_s->data[j + k * DIM] * a[k] + dq_s->data[j + k * DIM] * b;
                }
                inverse_dynamics(NULL, DIM, &q_s->data[k * DIM], dq, ddq, tau);
                for (size_t j = 0; j < DIM; ++j)
                {
                    const double ratio = tau[j] / TAU_MAX[j];
                    energy += dt * ratio * ratio;
                    peak[j] = fmax(peak[j], fabs(ratio));
                }
                t_final += dt;
            }
            printf("%-22s t_f = %.3f s, thermal energy = %.3f, peak |tau|/tau_max = (%.3f, %.3f)\n", label, t_final,
                   energy, peak[0], peak[1]);
        }

        /* Step 5: COPP2-SOCP with the given objectives */
        static enum CoppStatus solve_copp2(struct CoppRobot *robot, const struct CoppObjective *objectives,
                                           size_t num_objectives, struct CoppVecF64 *out_a)
        {
            struct CoppClarabelOptions options;
            enum CoppStatus status = copp_clarabel_default_options(&options);
            if (status != COPP_STATUS_OK)
                return status;
            struct Copp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0, objectives, num_objectives};
            return copp2_socp(problem, options, out_a);
        }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot = NULL;
            struct CoppVecF64 a_ra = {0}, a = {0};
            struct CoppMatrixF64 q_s = {0}, dq_s = {0}, ddq_s = {0};
            double s[NUM_S];

            /* Step 2: path through 4 joint-space waypoints; velocity limits, and torque limits through the inverse dynamics */
            double waypoints[DIM * NUM_WAYPOINTS] = {-10.0, 110.0, 40.0, 50.0, 100.0, -10.0, 150.0, -70.0}; /* (J1, J2) pairs */
            for (size_t i = 0; i < DIM * NUM_WAYPOINTS; ++i)
            {
                waypoints[i] *= DEG_TO_RAD;
            }
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS), path_options, &path));
            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            const double vel_max[DIM] = {6.0, 8.0}, vel_min[DIM] = {-6.0, -8.0}; /* rad/s */
            const double tau_min[DIM] = {-60.0, -25.0};                           /* N m */
            CHECK(copp_robot_create(DIM, NUM_S, &robot));
            CHECK(copp_robot_set_inverse_dynamics(robot, inverse_dynamics, NULL));
            CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
            CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
            CHECK(copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
            CHECK(copp_add_axial_torque_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){TAU_MAX, DIM}, (struct CoppSliceF64){tau_min, DIM}));

            CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s, NUM_S}, &q_s, &dq_s, &ddq_s));

            /* Step 4: time-optimal trajectory with TOPP2-RA */
            struct Topp2RaOptions topp2_options;
            CHECK(topp2_ra_default_options(&topp2_options));
            struct Topp2Problem topp2_problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(topp2_problem, topp2_options, &a_ra));
            print_report("TOPP2-RA", s, &q_s, &dq_s, &ddq_s, a_ra.data);

            /* Step 5: time + w * thermal energy, then the thermal energy alone */
            const double normalize[DIM] = {1.0 / TAU_MAX[0], 1.0 / TAU_MAX[1]};
            const struct CoppSliceF64 empty = {NULL, 0}, nu = {normalize, DIM};
            const double weights[3] = {1.0, 10.0, 100.0};
            for (size_t i = 0; i < 3; ++i)
            {
                const struct CoppObjective objectives[2] = {
                    {COPP_OBJECTIVE_KIND_TIME, 1.0, empty, empty, empty},
                    {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, weights[i], empty, empty, nu},
                };
                CHECK(solve_copp2(robot, objectives, 2, &a));
                char label[32];
                snprintf(label, sizeof(label), "time + %g x thermal", weights[i]);
                print_report(label, s, &q_s, &dq_s, &ddq_s, a.data);
                copp_vec_f64_free(a);
                a = (struct CoppVecF64){0};
            }
            const struct CoppObjective thermal_only = {COPP_OBJECTIVE_KIND_THERMAL_ENERGY, 1.0, empty, empty, nu};
            CHECK(solve_copp2(robot, &thermal_only, 1, &a));
            print_report("thermal only", s, &q_s, &dq_s, &ddq_s, a.data);
            rc = 0;

        cleanup:
            copp_vec_f64_free(a);
            copp_vec_f64_free(a_ra);
            copp_matrix_f64_free(ddq_s);
            copp_matrix_f64_free(dq_s);
            copp_matrix_f64_free(q_s);
            copp_robot_free(robot);
            copp_path_free(path);
            return rc;
        }
        ```

运行后的输出如下，五种语言实测结果相同。

```text
TOPP2-RA               t_f = 0.577 s, thermal energy = 0.304, peak |tau|/tau_max = (1.000, 0.495)
time + 1 x thermal     t_f = 0.584 s, thermal energy = 0.288, peak |tau|/tau_max = (1.000, 0.366)
time + 10 x thermal    t_f = 0.764 s, thermal energy = 0.192, peak |tau|/tau_max = (0.765, 0.253)
time + 100 x thermal   t_f = 0.888 s, thermal energy = 0.163, peak |tau|/tau_max = (0.680, 0.212)
thermal only           t_f = 0.911 s, thermal energy = 0.159, peak |tau|/tau_max = (0.659, 0.203)
```

## 相关页面 { #related }

- [使用指南：力矩约束](../guide/constraints.md#torque)：逆动力学模型要满足的形式，以及粘性摩擦等的处理。
- [目标函数](../formulation/objectives.md#thermal-energy)：热能和其他目标的定义。
- [二阶与三阶对比](second-vs-third.md#step-5)：用 `TotalVariationTorque` 抑制加加速度的来回切换。
- [选择求解器](../guide/choose-solver.md)：各种开源求解器的取舍。
