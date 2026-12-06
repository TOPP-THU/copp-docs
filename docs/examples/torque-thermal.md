# Torque Constraints and the Thermal Objective

This example takes a two-link arm in a vertical plane, gives it a hand-written inverse dynamics model and torque constraints, first computes the time-optimal trajectory, and then adds motor heating (thermal energy) to the objective. This page answers four questions:

- How do you pass your own inverse dynamics model to COPP?
- What does the time-optimal trajectory look like under torque constraints?
- With thermal energy in the objective, how do time and heating trade off against each other?
- How should you choose the weight and the normalization factors for thermal energy?

For the form the inverse dynamics model must take and the points to watch, see [Torque constraints](../guide/constraints.md#torque) in the User Guide; this page does not repeat them. The complete program is in [Full code](#full-code).

## Problem setup { #setup }

The links are $L_1=0.4\ \text{m}$ and $L_2=0.3\ \text{m}$ long, and all mass is concentrated at the link ends: $m_1=3\ \text{kg}$ at the elbow and $m_2=2\ \text{kg}$ at the end effector. The mass of the links themselves is neglected. $q_1$ is the angle of link 1 from the horizontal, $q_2$ is the angle of link 2 relative to link 1, and gravity points along $-y$.

<figure markdown="span">
  ![Poses of the two-link arm at the 4 waypoints, and the end-effector path](../assets/images/examples/torque-thermal/arm.svg)
</figure>

The arm starts at $P_0$ and stops at $P_3$, passing through 4 waypoints in joint space. The path is the quintic spline (the default order) through these points in joint space:

| Waypoint | $q_1$ | $q_2$ |
| -------- | ----: | ----: |
| $P_0$    |  −10° |  110° |
| $P_1$    |   40° |   50° |
| $P_2$    |  100° |  −10° |
| $P_3$    |  150° |  −70° |

The inverse dynamics is

$$
\boldsymbol{\tau}=\boldsymbol{M}(\boldsymbol{q})\,\ddot{\boldsymbol{q}}+\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}+\boldsymbol{g}(\boldsymbol{q}),
$$

where

$$
\begin{aligned}
\boldsymbol{M}(\boldsymbol{q})&=\begin{bmatrix}(m_1+m_2)L_1^2+m_2L_2^2+2m_2L_1L_2\cos q_2 & m_2L_2^2+m_2L_1L_2\cos q_2\\ m_2L_2^2+m_2L_1L_2\cos q_2 & m_2L_2^2\end{bmatrix},\\
\boldsymbol{C}(\boldsymbol{q},\dot{\boldsymbol{q}})\,\dot{\boldsymbol{q}}&=m_2L_1L_2\sin q_2\begin{bmatrix}-2\dot q_1\dot q_2-\dot q_2^2\\ \dot q_1^2\end{bmatrix},\qquad
\boldsymbol{g}(\boldsymbol{q})=g\begin{bmatrix}(m_1+m_2)L_1\cos q_1+m_2L_2\cos(q_1+q_2)\\ m_2L_2\cos(q_1+q_2)\end{bmatrix}.
\end{aligned}
$$

The upper and lower limits of both joints are symmetric:

| Constraint | Joint 1 | Joint 2 |
| ---------- | ------: | ------: |
| Velocity   | 6 rad/s | 8 rad/s |
| Torque     |  60 N·m |  25 N·m |

There is no acceleration limit; the torque constraints limit acceleration and deceleration. Along this path, the gravity torque reaches at most about 32% of the torque limit on joint 1 and 4% on joint 2, and the rest of the torque is available for acceleration and deceleration.

## Step 1: Write the inverse dynamics model { #step-1 }

Write the formulas above as a function that takes $\boldsymbol{q}$, $\dot{\boldsymbol{q}}$ and $\ddot{\boldsymbol{q}}$ and returns $\boldsymbol{\tau}$.

=== "Rust"

    The inverse dynamics model is a type that implements two traits: `RobotBasic` (gives the number of joints) and `RobotTorque` (gives the inverse dynamics). The model parameters in this example are all constants, so `TwoLinkArm` has no fields.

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

    The arguments are three arrays of shape `(2,)`, and the function returns the torque array.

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

    The arguments and the return value are column vectors. The function goes at the end of the script.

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

    The arguments are of type `copp::Span`, and the result is written to `tau`. You can also write it as a lambda.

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

    `user_data` can pass in model parameters; this example does not use it. Return `COPP_STATUS_OK` when the computation succeeds.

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

## Step 2: Build a Robot with inverse dynamics { #step-2 }

Build the path from the waypoints, take 1001 stations, give the inverse dynamics to `Robot`, and then add the velocity and torque constraints. When you add the torque constraints, COPP calls the inverse dynamics at each station and turns the upper and lower torque limits into linear constraints on $a$ and $b$.

=== "Rust"

    Create `Robot` with the model in place of the dimension: `Robot::with_capacity(TwoLinkArm, N)`. `with_axial_torque` adds the torque constraints. `VEL_MAX` and `TAU_MAX` are defined as constants because step 3 uses them too.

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

    Pass the inverse dynamics function with `inverse_dynamics=`.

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

    Set the inverse dynamics with `set_inverse_dynamics` first, then add the torque constraints. Each column of `waypoints_deg` is one waypoint.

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

    The inverse dynamics function is the second argument of the `Robot` constructor.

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

    `copp_robot_set_inverse_dynamics` sets the inverse dynamics, and `copp_add_axial_torque_limits` adds the torque constraints. `TAU_MAX` is defined at the top of the file because step 3 uses it too.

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

## Step 3: Compute thermal energy and peak torques from $a(s)$ { #step-3 }

To compare trajectories, write a function that computes the terminal time, the thermal energy and the peak torque of each joint from the solution $a(s)$. The thermal energy is normalized by the torque limits:

$$
J_\text{th}=\int_0^{t_\text{f}}\sum_j\left(\frac{\tau_j}{\tau_{j,\max}}\right)^2\mathrm{d}t .
$$

The computation is the same as inside COPP2-SOCP, so the thermal energy it gives is exactly the value that the solver in step 5 optimizes. On the $k$-th interval $[s_k,s_{k+1}]$, $\ddot s$ is the constant $b_k=(a_{k+1}-a_k)/(2\Delta s)$ and the time taken is $\Delta t_k=2\Delta s/(\sqrt{a_k}+\sqrt{a_{k+1}})$. At $s_k$, take $\dot{\boldsymbol{q}}=\boldsymbol{q}'\sqrt{a_k}$ and $\ddot{\boldsymbol{q}}=\boldsymbol{q}''a_k+\boldsymbol{q}'b_k$, and compute the torque $\boldsymbol{\tau}_k$ with the inverse dynamics. Then

$$
J_\text{th}\approx\sum_k\Delta t_k\sum_j\left(\frac{\tau_{j,k}}{\tau_{j,\max}}\right)^2 .
$$

A peak torque $\max_k|\tau_{j,k}|/\tau_{j,\max}$ of at most 1 means that the torque stays within its limits at these stations.

=== "Rust"

    `evaluate_up_to_2nd` returns $\boldsymbol{q}$, $\boldsymbol{q}'$ and $\boldsymbol{q}''$ with one station per column; `dq` and `ddq` are of type `Option`.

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

    Each row of `d.q`, `d.dq` and `d.ddq` is one station.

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

    Each column of the matrices returned by `evaluate_up_to_2nd` is one station. `print_report` is at the end of the script, so these matrices are passed to it as arguments.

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

    `d.q(j, k)` is component `j` at station `k`; `d.dq` and `d.ddq` are of type `std::optional`.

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

    The matrices returned by `copp_path_evaluate_up_to_2nd` are stored by column: component `j` at station `k` is `data[j + k * DIM]`. Free them with `copp_matrix_f64_free` when you are done.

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

## Step 4: Time-optimal trajectory { #step-4 }

First compute the time-optimal trajectory with TOPP2-RA as the baseline for comparison.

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

The terminal time is $t_\text{f}=0.577\ \text{s}$ and the thermal energy is $J_\text{th}=0.304\ \text{s}$. The torque of joint 1 reaches its limit, while joint 2 uses only half of its limit.

## Step 5: Add thermal energy to the objective { #step-5 }

Switch to COPP2-SOCP, with the terminal time plus thermal energy as the objective:

$$
\min\quad t_\text{f}+w\,J_\text{th},\qquad J_\text{th}=\int_0^{t_\text{f}}\sum_j\bigl(\nu_j\tau_j\bigr)^2\mathrm{d}t,\qquad \nu_j=\frac{1}{\tau_{j,\max}} .
$$

In the code these are the two objectives `Time(1.0)` and `ThermalEnergy(w, ν)`, and $\nu_j$ is `normalize`. The weight $w$ takes the values 1, 10 and 100; finally `Time` is dropped and only thermal energy is optimized.

=== "Rust"

    The objectives are an array of `CoppObjective`. `solve_copp2` takes the `Robot` itself, because the thermal energy objective needs its inverse dynamics.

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

    The objectives go in a cell array. `solve_copp2` is at the end of the script.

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

    The objectives are an array of `struct CoppObjective`; fill the unused fields with empty slices.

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

| Objective                     | $t_\text{f}$ | $J_\text{th}$ | Joint 1 peak torque | Joint 2 peak torque |
| ----------------------------- | -----------: | ------------: | ------------------: | ------------------: |
| Time only (TOPP2-RA)          |      0.577 s |       0.304 s |               1.000 |               0.495 |
| $t_\text{f}+1\,J_\text{th}$   |      0.584 s |       0.288 s |               1.000 |               0.366 |
| $t_\text{f}+10\,J_\text{th}$  |      0.764 s |       0.192 s |               0.765 |               0.253 |
| $t_\text{f}+100\,J_\text{th}$ |      0.888 s |       0.163 s |               0.680 |               0.212 |
| Thermal energy only           |      0.911 s |       0.159 s |               0.659 |               0.203 |

Peak torques are given as fractions of the torque limits.

## Results { #results }

The figure below shows the joint torques of three of these trajectories; the dashed lines are the torque limits.

<figure markdown="span">
  ![Torques of the two joints: TOPP2-RA, time + 10 × thermal energy, and thermal energy only](../assets/images/examples/torque-thermal/torque.svg)
</figure>

- **The time-optimal trajectory has three phases.** For the first 0.11 s, joint 1 accelerates with its torque at the upper limit of +60 N·m; from 0.11 to 0.46 s, joint 1 moves at its velocity limit of 6 rad/s; in the last 0.12 s, joint 1 decelerates with its torque close to the lower limit of −60 N·m. Where one phase meets the next, the active constraint switches and the torque of joint 2 jumps; the jump at 0.46 s takes it to its maximum over the whole motion.
- **With thermal energy added, the torques become gentler** and no longer stay at the limits. With thermal energy only, the peak torques of the two joints drop to 66% and 20% of their limits.

Solving once for each of 17 values of the weight $w$ from 0.1 to 1000 gives the trade-off curve between terminal time and thermal energy:

<figure markdown="span">
  ![Time versus heat: weights from 0.1 to 1000](../assets/images/examples/torque-thermal/tradeoff.svg)
</figure>

- **A small weight adds almost no time.** With $w=1$, the motion takes only 1.2% longer and uses 5% less thermal energy, and the peak torque of joint 2 drops from 50% to 37% of its limit: the torque jump of joint 2 at 0.46 s in the time-optimal trajectory is smoothed out.
- **The trade-off is most pronounced for $w$ between 1 and 10.** With $w=10$, the motion takes 32% longer and uses 37% less thermal energy.
- **At $w\ge100$ the result is already close to optimizing thermal energy alone**, and increasing the weight further changes almost nothing.

### Why optimizing thermal energy alone is not infinitely slow { #gravity }

The thermal energy objective does not penalize time directly. Without gravity, the slower the motion, the smaller the torque it needs and the smaller the thermal energy, so optimizing thermal energy alone would give an infinitely slow trajectory. In this example, joint 1 has to hold up both links the whole time: the slower the motion, the longer it works against gravity and the more thermal energy it produces. So the trajectory that optimizes thermal energy alone still has a definite terminal time (0.911 s). On this trajectory, the thermal energy produced by the gravity torque alone, $\int\sum_j(g_j/\tau_{j,\max})^2\,\mathrm{d}t$, makes up 31% of the total thermal energy.

With the gravitational acceleration set to 0 and everything else unchanged, optimizing thermal energy alone gives a terminal time of 294.6 s and almost zero thermal energy. An arm moving in a horizontal plane, or a joint whose gravity load is already balanced, is in the same situation. The thermal energy objective is therefore normally combined with time; see [Objectives: Combining objectives](../formulation/objectives.md#combination).

## How to choose the weights and normalization factors { #weights }

**Normalization factors $\nu_j$.** This example takes $\nu_j=1/\tau_{j,\max}$, so $(\nu_j\tau_j)^2$ is the square of the torque as a fraction of its limit, and $J_\text{th}$ is measured in seconds: $J_\text{th}=0.159\ \text{s}$ equals the heat that one joint produces when it delivers its maximum torque for 0.159 s. This way the heating of each joint is scaled by that joint's own capacity, and large joints do not dominate the objective just because their torque values are large.

To get the copper loss in joules, choose $\nu_j$ from the motor parameters. Suppose joint $j$ is driven by a motor through a gear ratio $n_j$, the motor has torque constant $k_{t,j}$ and winding resistance $R_j$, and the gearbox efficiency is neglected. Then the current is $i_j=\tau_j/(n_jk_{t,j})$ and the copper loss power is $R_ji_j^2=(\nu_j\tau_j)^2$, where

$$
\nu_j=\frac{\sqrt{R_j}}{n_j\,k_{t,j}} .
$$

$J_\text{th}$ is then the copper loss of the whole motion (in J), and $w$ is in s/J.

**Weight $w$.** The magnitudes of the terminal time and the thermal energy both depend on the path and the machine model, so there is no universal value. As in the figure above, solve once for each of a few logarithmically spaced values of $w$ (for example 0.1, 1, 10 and 100), check how much the time grows and how much the thermal energy drops, and pick the one that suits your needs. In this example one COPP2-SOCP solve takes about 0.1 s (Python, ordinary desktop computer), much slower than the 0.2 ms of TOPP2-RA, but sweeping a few weights is still cheap.

## Parameters you can adjust { #parameters }

| Parameter                     | Value in this example | Notes                                                                                                                        |
| ----------------------------- | --------------------- | ---------------------------------------------------------------------------------------------------------------------------- |
| Link lengths, masses          | 0.4, 0.3 m; 3, 2 kg   | Step 1; for your own machine, rewrite the whole inverse dynamics function                                                    |
| Velocity limits               | 6, 8 rad/s            | Step 2                                                                                                                       |
| Torque limits                 | 60, 25 N·m            | Step 2; must contain the gravity torque along the whole path, see [Torque constraints](../guide/constraints.md#torque-model) |
| Thermal energy weight $w$     | 1, 10, 100            | Step 5; the larger it is, the gentler the trajectory and the longer the time                                                 |
| Normalization factors $\nu_j$ | $1/\tau_{j,\max}$     | Step 5; for how to choose them, see [How to choose the weights and normalization factors](#weights)                          |
| Number of stations $N+1$      | 1001                  | More stations give a finer result but take longer to compute                                                                 |

## Full code { #full-code }

??? example "Full code"

    === "Rust"

        `Cargo.toml` needs:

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

The output is shown below; all five languages were run and give the same results.

```text
TOPP2-RA               t_f = 0.577 s, thermal energy = 0.304, peak |tau|/tau_max = (1.000, 0.495)
time + 1 x thermal     t_f = 0.584 s, thermal energy = 0.288, peak |tau|/tau_max = (1.000, 0.366)
time + 10 x thermal    t_f = 0.764 s, thermal energy = 0.192, peak |tau|/tau_max = (0.765, 0.253)
time + 100 x thermal   t_f = 0.888 s, thermal energy = 0.163, peak |tau|/tau_max = (0.680, 0.212)
thermal only           t_f = 0.911 s, thermal energy = 0.159, peak |tau|/tau_max = (0.659, 0.203)
```

## Related pages { #related }

- [User Guide: Torque constraints](../guide/constraints.md#torque): the form the inverse dynamics model must take, and how to handle viscous friction and similar effects.
- [Objectives](../formulation/objectives.md#thermal-energy): definitions of thermal energy and the other objectives.
- [Second Order vs. Third Order](second-vs-third.md#step-5): using `TotalVariationTorque` to suppress the back-and-forth switching of jerk.
- [Choose a Solver](../guide/choose-solver.md): the trade-offs between the open-source solvers.
