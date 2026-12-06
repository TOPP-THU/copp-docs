# Quickstart

This page walks through the whole COPP workflow with a two-axis platform. First, TOPP2-RA generates a trajectory that satisfies velocity and acceleration limits. Then a jerk limit is added, and TOPP3-SOCP generates a third-order trajectory. Every step is shown in five languages: Rust, Python, Matlab, C++ and C. Once you select a language, every code block on the site switches to that language.

Haven't installed COPP yet? See the [installation guide](install.md) first.

## What COPP solves { #problem }

<figure markdown="span">
  ![From discrete waypoints to setpoints: smoothing, applying constraints, time parameterization, sampled output](../assets/images/quickstart/pipeline.svg)
</figure>

The motion of a robot, a machine tool or a motion platform usually starts from a set of discrete waypoints and must end up as a stream of commands that the controller executes once per interpolation period. COPP does everything in between:

1. **Smoothing**: smooth the discrete waypoints into a $\mathcal{C}^3$ continuous geometric path $\boldsymbol{q}=\boldsymbol{q}(s)$, where $s$ is the path parameter. At this stage the path only says where to go, not when to be where.
2. **Applying constraints**: give the limits on each axis's velocity, acceleration, torque, jerk and so on.
3. **Time parameterization**: find $s=s(t)$, which gives the trajectory $\boldsymbol{q}=\boldsymbol{q}(s(t))$, $t\in[0,t_\text{f}]$.
4. **Sampled output**: evaluate $\boldsymbol{q}(t_i)$ at the interpolation instants $\{t_i\}_{i=0}^M$. The interpolation period (the control period) is usually 1 ms, that is, $t_i=iT_\text{s}$ with $T_\text{s}=1\ \text{ms}$.

COPP optimizes a chosen objective while strictly satisfying the velocity, acceleration, torque, jerk and other constraints. The most common objective is minimum time, which is time-optimal path parameterization (TOPP). The objective can also be a general convex one, such as thermal energy dissipation or torque total variation, which is convex-objective path parameterization (COPP). For the precise problem definition, see [The path parameterization problem](../formulation/problem.md).

By the order of their constraints, problems are second-order or third-order:

|                                | Second order: TOPP2, COPP2                 | Third order: TOPP3, COPP3          |
| ------------------------------ | ------------------------------------------ | ---------------------------------- |
| Constraints you can add        | Velocity, acceleration, torque and similar | Also jerk, torque rate and similar |
| Acceleration of the trajectory | Can jump                                   | Continuous                         |
| Algorithm used on this page    | TOPP2-RA                                   | TOPP3-SOCP                         |
| Computational cost             | Very low: under 1 ms in this example       | Higher: solved iteratively         |

!!! tip "Notation"
    The stations of the path parameter are written $s_0<s_1<\dots<s_N$, $N+1$ in all. $\boldsymbol{q}'$ and $\boldsymbol{q}''$ denote derivatives with respect to $s$; $\dot{\boldsymbol{q}}$ and $\ddot{\boldsymbol{q}}$ denote derivatives with respect to time $t$. COPP describes how fast the motion along the path is with $a=\dot{s}^2$ and $b=\ddot{s}$. For the full notation, see [Notation and conventions](../formulation/notation.md).

## Example problem { #example }

A two-axis (X, Y) platform starts at rest, passes through 5 waypoints in order and then stops. On each axis, the velocity must not exceed 1 m/s and the acceleration must not exceed 2 m/s². The motion must take as little time as possible.

| Waypoint | $P_0$ | $P_1$ | $P_2$ | $P_3$ | $P_4$ |
| -------- | ----: | ----: | ----: | ----: | ----: |
| X (m)    |     0 |   0.2 |   0.5 |   0.7 |   1.0 |
| Y (m)    |     0 |   0.3 |  0.35 |   0.1 |   0.2 |

## Second-order trajectory: TOPP2-RA { #topp2 }

### Step 1: Build the path from the waypoints { #topp2-step-1 }

`from_waypoints_interpolating` builds a spline $\boldsymbol{q}(s)$ that passes through all waypoints in order. By default it is a quintic spline with parameter range $s\in[0,1]$, smooth enough for third-order problems.

=== "Rust"

    Pass the waypoints as a `nalgebra::DMatrix`, one waypoint per column. Add `nalgebra = "0.35"` to `Cargo.toml`, the same version that `copp` uses.

    ```rust
    let waypoints = DMatrix::from_row_slice(
        2,
        5,
        &[
            0.0, 0.2, 0.5, 0.7, 1.0, // axis 1
            0.0, 0.3, 0.35, 0.1, 0.2, // axis 2
        ],
    );
    let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;
    ```

=== "Python"

    By default, each row of `waypoints` is one waypoint; pass `layout="dim_major"` to use one waypoint per column instead.

    ```python
    import numpy as np
    import copp_py as copp

    waypoints = np.array([
        [0.0, 0.0],
        [0.2, 0.3],
        [0.5, 0.35],
        [0.7, 0.1],
        [1.0, 0.2],
    ])
    path = copp.Path.from_waypoints_interpolating(waypoints)
    ```

=== "Matlab"

    Each column of `waypoints` is one waypoint.

    ```matlab
    waypoints = [0.0, 0.2, 0.5,  0.7, 1.0;    % axis 1
                 0.0, 0.3, 0.35, 0.1, 0.2];   % axis 2
    path = copp.Path.from_waypoints_interpolating(waypoints);
    ```

=== "C++"

    Each inner list of the initializer list is one waypoint.

    ```cpp
    auto path = copp::Path::from_waypoints_interpolating({
        {0.0, 0.0},
        {0.2, 0.3},
        {0.5, 0.35},
        {0.7, 0.1},
        {1.0, 0.2},
    });
    ```

=== "C"

    The waypoints are stored column-major as a `DIM`×`NUM_WAYPOINTS` matrix, one waypoint per column.

    The C examples handle errors with a `CHECK` macro: when a call fails, it prints the reason and jumps to `cleanup`, which releases every object created so far. The macro definition, constants, variable declarations and cleanup code are in the [full code](#full-code).

    ```c
    /* Column-major DIM x NUM_WAYPOINTS: one waypoint per column. */
    double waypoints[DIM * NUM_WAYPOINTS] = {
        0.0, 0.0,
        0.2, 0.3,
        0.5, 0.35,
        0.7, 0.1,
        1.0, 0.2,
    };
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 1.0, &path_options));
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS),
        path_options,
        &path));
    ```

### Step 2: Discretize the path parameter { #topp2-step-2 }

COPP sets up the constraints and solves the problem at stations. Here we take 1001 evenly spaced stations on $[0,1]$ ($N=1000$) and store the path derivatives $\boldsymbol{q}'$, $\boldsymbol{q}''$ and $\boldsymbol{q}'''$ at these stations in `Robot`. The third-order problem later needs $\boldsymbol{q}'''$, so we sample up to third order right away. If you only solve second-order problems, the `*_2nd` versions are enough.

=== "Rust"

    ```rust
    const DIM: usize = 2;
    let n = 1001;
    let s: Vec<f64> = (0..n).map(|k| k as f64 / (n - 1) as f64).collect();
    let mut robot = Robot::with_capacity(DIM, n);
    robot.with_s(s.as_slice())?.with_q_from_path_3rd(&path, 0, n)?;
    ```

=== "Python"

    ```python
    dim, n = 2, 1001
    s = np.linspace(0.0, 1.0, n)
    robot = copp.Robot(dim, capacity=n)
    robot.append_s(s)
    robot.set_q_from_path_3rd(path, 0, n)
    ```

=== "Matlab"

    ```matlab
    dim = 2;
    n = 1001;
    s = linspace(0, 1, n).';
    robot = copp.Robot(dim, Capacity=n);
    robot.append_s(s);
    robot.set_q_from_path_3rd(path);
    ```

=== "C++"

    ```cpp
    constexpr std::size_t dim = 2;
    constexpr std::size_t n = 1001;
    std::vector<double> s(n);
    for (std::size_t k = 0; k < n; ++k)
    {
        s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
    }
    copp::Robot robot(dim, n);
    robot.append_s(s).set_q_from_path_3rd(path, 0, n);
    ```

=== "C"

    ```c
    for (size_t k = 0; k < NUM_S; ++k)
    {
        s[k] = (double)k / (double)(NUM_S - 1);
    }
    CHECK(copp_robot_create(DIM, NUM_S, &robot));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
    CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
    ```

### Step 3: Set velocity and acceleration limits { #topp2-step-3 }

Each axis must satisfy $-1\le\dot{q}_j\le 1$ (m/s) and $-2\le\ddot{q}_j\le 2$ (m/s²). Upper and lower limits are given separately, so they can be asymmetric. Limits can also vary from station to station; see [Set constraints](../guide/constraints.md).

=== "Rust"

    ```rust
    let vel_max = vec![1.0; DIM];
    let vel_min = vec![-1.0; DIM];
    let acc_max = vec![2.0; DIM];
    let acc_min = vec![-2.0; DIM];
    robot
        .with_axial_velocity((vel_max.as_slice(), n), (vel_min.as_slice(), n), 0)?
        .with_axial_acceleration((acc_max.as_slice(), n), (acc_min.as_slice(), n), 0)?;
    ```

    `(vel_max.as_slice(), n)` applies the limit values, a vector of length `DIM`, to the `n` stations starting at station 0.

=== "Python"

    ```python
    vel_max = np.array([1.0, 1.0])
    acc_max = np.array([2.0, 2.0])
    robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
    robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)
    ```

=== "Matlab"

    ```matlab
    vel_max = [1; 1];
    acc_max = [2; 2];
    robot.add_velocity_limits(vel_max, -vel_max);
    robot.add_acceleration_limits(acc_max, -acc_max);
    ```

=== "C++"

    ```cpp
    const std::vector<double> vel_max(dim, 1.0), vel_min(dim, -1.0);
    const std::vector<double> acc_max(dim, 2.0), acc_min(dim, -2.0);
    robot.add_velocity_limits(vel_max, vel_min, 0, n)
        .add_acceleration_limits(acc_max, acc_min, 0, n);
    ```

=== "C"

    ```c
    const double vel_max[DIM] = {1.0, 1.0}, vel_min[DIM] = {-1.0, -1.0};
    const double acc_max[DIM] = {2.0, 2.0}, acc_min[DIM] = {-2.0, -2.0};
    CHECK(copp_add_axial_velocity_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
    CHECK(copp_add_axial_acceleration_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){acc_max, DIM}, (struct CoppSliceF64){acc_min, DIM}));
    ```

### Step 4: Solve with TOPP2-RA { #topp2-step-4 }

The motion starts and ends at rest, $\dot{s}=0$, so the boundary condition is $a=\dot{s}^2=0$. The solver returns $a_k=\dot{s}^2(s_k)$ at each station. TOPP2-RA is based on reachability analysis and is very cheap: this example takes under 1 ms on an ordinary desktop computer.

=== "Rust"

    ```rust
    let a_ra = {
        let problem = Topp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0)).build()?;
        let options = ReachSet2OptionsBuilder::new().build()?;
        topp2_ra(&problem, &options)?
    };
    ```

=== "Python"

    ```python
    problem = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
    )
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    ```

=== "Matlab"

    In Matlab, station indices start at 1.

    ```matlab
    problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
    ```

=== "C++"

    ```cpp
    namespace topp2 = copp::solver::topp2_ra;
    topp2::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{0.0, 0.0}};
    auto a_ra = topp2::solve(problem);
    ```

=== "C"

    ```c
    struct Topp2RaOptions ra_options;
    CHECK(topp2_ra_default_options(&ra_options));
    struct Topp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
    CHECK(topp2_ra(problem, ra_options, &a_ra));
    ```

### Step 5: Compute the time at each station { #topp2-step-5 }

From $a(s)$, compute the time $t(s_k)$ at which each station is reached, and the terminal time $t_\text{f}$. In this example, $t_\text{f}\approx 2.337\ \text{s}$.

=== "Rust"

    ```rust
    let (t_final, t_s) = s_to_t_topp2(&s, &a_ra, 0.0)?;
    ```

=== "Python"

    ```python
    t_final, t_s = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    ```

=== "Matlab"

    ```matlab
    [t_final, t_s] = copp.interpolation.s_to_t_topp2(s, a_ra);
    ```

=== "C++"

    ```cpp
    auto time = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0); // time.t_final, time.t_s
    ```

=== "C"

    ```c
    double t_final = 0.0;
    CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){a_ra.data, a_ra.len},
                          0.0,
                          &t_final,
                          &t_s));
    ```

### Step 6: Output at the interpolation period { #topp2-step-6 }

On the uniform time grid $t_i=iT_\text{s}$ ($T_\text{s}=1\ \text{ms}$), invert the timing relation to get $s(t_i)$, then compute $\boldsymbol{q}(t_i)=\boldsymbol{q}(s(t_i))$. You can append the point at $t=t_\text{f}$ to the end of the grid. This example turns that option on and gets 2337 samples. This is the position sequence you can send to the controller.

=== "Rust"

    The three arguments of `UniformTimeGrid` are, in order, the start time, the interpolation period and whether to append the final point.

    ```rust
    let dt = 1e-3;
    let s_t = t_to_s_topp2(&s, &a_ra, &t_s, InterpolationMode::UniformTimeGrid(0.0, dt, true))?;
    let q_t = path.evaluate_q(&s_t)?.q; // shape (DIM, s_t.len())
    ```

=== "Python"

    ```python
    dt = 1.0e-3
    s_t = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s, dt, t0=0.0, include_final=True)
    q_t = path.evaluate_q(s_t).q  # shape (len(s_t), dim)
    ```

=== "Matlab"

    ```matlab
    dt = 1e-3;
    s_t = copp.interpolation.t_to_s_topp2(s, a_ra, t_s, dt=dt, include_final=true);
    q_t = path.evaluate_q(s_t);   % dim x numel(s_t)
    ```

=== "C++"

    The omitted last argument, `TimeGridOptions`, by default starts at $t=0$ and appends the final point.

    ```cpp
    const double dt = 1.0e-3;
    auto s_t = copp::interpolation::t_to_s_topp2_uniform(s, a_ra, time.t_s, dt);
    auto q_t = path.evaluate_q(s_t).q; // dim x s_t.size()
    ```

=== "C"

    In `copp_t_to_s_uniform_2nd`, the arguments `0.0, dt, true` are, in order, the start time, the interpolation period and whether to append the final point. The C interface gets the positions from `copp_path_evaluate_up_to_2nd`; the other two matrices it returns are derivatives with respect to $s$ and are not needed here.

    ```c
    const double dt = 1.0e-3;
    CHECK(copp_t_to_s_uniform_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  (struct CoppSliceF64){t_s.data, t_s.len},
                                  0.0,
                                  dt,
                                  true,
                                  &s_t));
    /* q_t is column-major DIM x s_t.len: axis j of sample i is q_t.data[j + i * q_t.rows]. */
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_t.data, s_t.len}, &q_t, &dq_ds, &d2q_ds2));
    ```

!!! warning "How to compute velocity and acceleration feedforward"
    `evaluate_q` returns positions only. The `dq` and `ddq` returned by `evaluate_up_to_2nd` and similar functions of the path object are the derivatives with respect to $s$, $\boldsymbol{q}'$ and $\boldsymbol{q}''$. They are **not** velocity and acceleration. When you need velocity and acceleration feedforward, convert with the chain rule:

    $$
    \dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s},\qquad
    \ddot{\boldsymbol{q}}=\boldsymbol{q}''\dot{s}^2+\boldsymbol{q}'\ddot{s}.
    $$

    For details, see [Output at the control period](../guide/output-sampling.md).

### Step 7: Check the constraints { #topp2-step-7 }

`exceed_topp2` returns the largest violation of the first-order and second-order constraints over all stations; a value no greater than 0 means the constraints are satisfied. This example returns $(0,\ 2\times10^{-8})$. A positive value this small comes from floating-point rounding and can be treated as satisfied.

=== "Rust"

    ```rust
    let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
    ```

=== "Python"

    ```python
    e1, e2 = robot.constraints.exceed_topp2(a_ra)
    ```

=== "Matlab"

    ```matlab
    [e1, e2] = robot.exceed_topp2(a_ra);
    ```

=== "C++"

    ```cpp
    auto exceed = robot.constraints().exceed_topp2(a_ra); // std::array<double, 2>
    ```

=== "C"

    ```c
    double e1 = 0.0, e2 = 0.0, e3 = 0.0;
    CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
    ```

The figure below shows the velocity and acceleration of each axis, obtained by differencing the samples at 1 ms. At every instant of a time-optimal trajectory, some constraint is at its bound, and the acceleration jumps straight between $\pm 2$.

<figure markdown="span">
  ![Velocity and acceleration of each axis on the TOPP2-RA trajectory](../assets/images/quickstart/topp2-result.svg)
</figure>

## Third-order trajectory: TOPP3-SOCP { #third-order }

The acceleration of a second-order trajectory can jump, and its jerk is not limited. Estimated by differencing at 1 ms, the peak jerk of the second-order trajectory in this example is about 1700 m/s³, which can easily excite mechanical vibration. Adding the limit $|\dddot{q}_j|\le 10\ \text{m/s}^3$ on each axis gives a third-order problem.

!!! note "Why the third-order problem is solved iteratively"
    In the COPP variables, the jerk constraint reads

    $$
    \sqrt{a}\,\bigl(g_a a+g_b b+g_c c+g_d\bigr)\le g_\text{max},\qquad c=\frac{\dddot{s}}{\dot{s}},
    $$

    where $\sqrt{a}$ multiplies the other variables. This makes the constraint **nonconvex**, so the problem cannot be solved in one pass as the second-order problem can. COPP solves it by sequential linearization: first linearize the constraint around a reference profile $a_\text{lin}(s)$, which gives a convex problem, and solve that; then use its solution as the new reference profile, linearize again, solve again, and so on.

    - The linearized constraint is more conservative than the original one, so the trajectory from **every** iteration strictly satisfies the original constraints and can be used directly.
    - Each extra iteration means solving one more convex optimization problem, so the computation grows. In general, the terminal time keeps decreasing as the iterations continue, and it converges quickly.

???+ info "Why the linearized constraint is more conservative"
    Rewrite the constraint as $g_a a+g_b b+g_c c+g_d\le g_\text{max}/\sqrt{a}$. The right-hand side $1/\sqrt{a}$ is a convex function, so its tangent line at $a_\text{lin}$ lies nowhere above it. Replacing the right-hand side with the tangent line can only shrink the feasible set, that is, it makes the constraint more conservative, so the solution of the linearized problem always satisfies the original constraint. The closer the reference profile is to the optimal solution, the more closely the tangent line follows the original function, and the less conservative the result. This is why iterating improves the result.

### Step 1: Add the jerk limits { #topp3-step-1 }

Keep adding to the `Robot` from the second-order part. The velocity and acceleration limits set earlier all stay in place.

=== "Rust"

    ```rust
    let jerk_max = vec![10.0; DIM];
    let jerk_min = vec![-10.0; DIM];
    robot.with_axial_jerk((jerk_max.as_slice(), n), (jerk_min.as_slice(), n), 0)?;
    ```

=== "Python"

    ```python
    jerk_max = np.array([10.0, 10.0])
    robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)
    ```

=== "Matlab"

    ```matlab
    jerk_max = [10; 10];
    robot.add_jerk_limits(jerk_max, -jerk_max);
    ```

=== "C++"

    ```cpp
    const std::vector<double> jerk_max(dim, 10.0), jerk_min(dim, -10.0);
    robot.add_jerk_limits(jerk_max, jerk_min, 0, n);
    ```

=== "C"

    ```c
    const double jerk_max[DIM] = {10.0, 10.0}, jerk_min[DIM] = {-10.0, -10.0};
    CHECK(copp_add_axial_jerk_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){jerk_max, DIM}, (struct CoppSliceF64){jerk_min, DIM}));
    ```

### Step 2: Narrow the search range with the TOPP2-RA result (optional) { #topp3-step-2 }

With the extra jerk limit, the $\dot{s}$ of the third-order trajectory generally does not exceed the TOPP2-RA result. `amax_substitute` replaces the original upper bound on $a$ with the TOPP2-RA $a(s)$, which narrows the search range. You can skip this step; in this example the result barely changes without it.

=== "Rust"

    ```rust
    robot.constraints.amax_substitute(&a_ra, 0)?;
    ```

=== "Python"

    ```python
    robot.constraints.amax_substitute(a_ra, 0)
    ```

=== "Matlab"

    The Matlab interface does not have `amax_substitute` yet; just skip this step.

=== "C++"

    ```cpp
    robot.constraints().amax_substitute(a_ra, 0);
    ```

=== "C"

    ```c
    CHECK(copp_robot_amax_substitute(robot, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0));
    ```

### Step 3: First linearization and solve { #topp3-step-3 }

Linearize with the TOPP2-RA $a(s)$ as the reference profile, then solve TOPP3-SOCP, which uses the conic solver Clarabel under the hood. Besides the start and end values of $a$, a third-order problem also needs the start and end values of $b=\ddot{s}$; here they are all 0. `allow_almost_solved` accepts Clarabel's `AlmostSolved` status, which means a slightly lower accuracy. The solution is called a profile; it holds $a_k$ and $b_k$ at each station.

=== "Rust"

    `build_with_linearization` writes the linearized constraints into the constraint storage of `robot`, so it needs `&mut robot`. Each time the reference profile changes, build the problem again.

    ```rust
    let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
    let mut profile = {
        let problem = Topp3ProblemBuilder::new(&mut robot, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        topp3_socp(&problem, &options)?
    };
    ```

=== "Python"

    ```python
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    problem = copp.solver.topp3_socp.Problem(
        robot.constraints, a_ra, idx_s_start=0, a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0)
    )
    profile = copp.solver.topp3_socp.solve(problem, options)
    ```

=== "Matlab"

    In Matlab, `allow_almost_solved` defaults to `true`.

    ```matlab
    options = copp.solver.topp3_socp.Options();
    problem = copp.solver.topp3_socp.Problem(robot, a_ra, ...
        idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0]);
    profile = copp.solver.topp3_socp.solve(problem, options);
    ```

=== "C++"

    ```cpp
    copp::clarabel::Options options;
    options.allow_almost_solved = true;
    const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0}; // a_start, a_final, b_start, b_final
    copp::solver::topp3::Problem problem3{robot.constraints(), a_ra, 0, boundary};
    auto profile = copp::solver::topp3_socp::solve(problem3, options);
    ```

=== "C"

    ```c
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
    ```

### Step 4: Re-linearize and solve again (optional) { #topp3-step-4 }

Use the previous solution as the new reference profile and repeat Step 3. From the second iteration on, also pass the previous $b$. Each constraint row then picks its own, better linearization point (adaptive linearization), which is much less conservative near the start and end, where $a$ is close to 0. In this example, the second iteration gives 2.669 s with adaptive linearization and 2.719 s when only $a$ is passed. `num_iterations` is the total number of linearizations; 1 means Step 3 only.

=== "Rust"

    ```rust
    let num_iterations = 2;
    for _ in 1..num_iterations {
        profile = {
            let problem =
                Topp3ProblemBuilder::new(&mut robot, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                    .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(
                        &profile.b,
                    ))
                    .build_with_linearization()?;
            topp3_socp(&problem, &options)?
        };
    }
    ```

=== "Python"

    ```python
    num_iterations = 2
    for _ in range(num_iterations - 1):
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints,
            profile.a,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=profile.b,
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
    ```

=== "Matlab"

    ```matlab
    num_iterations = 2;
    for k = 2:num_iterations
        problem = copp.solver.topp3_socp.Problem(robot, profile.a, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], ...
            b_linearization=profile.b);
        profile = copp.solver.topp3_socp.solve(problem, options);
    end
    ```

=== "C++"

    The constructor arguments are, in order: the constraints, the reference profile for $a$, the start station, the boundary values, the maximum number of intervals in the stationary segments at the start and end, the safeguard floor for $a$, and the reference profile for $b$.

    ```cpp
    const int num_iterations = 2;
    for (int k = 1; k < num_iterations; ++k)
    {
        copp::solver::topp3::Problem refined{
            robot.constraints(), profile.a, 0, boundary, 1, 1.0e-10, profile.b};
        profile = copp::solver::topp3_socp::solve(refined, options);
    }
    ```

=== "C"

    ```c
    const int num_iterations = 2;
    for (int k = 1; k < num_iterations; ++k)
    {
        problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
        problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        CHECK(topp3_socp(problem3, options, &next));
        copp_profile_3rd_free(profile);
        profile = next;
        next = (struct CoppProfile3rd){0};
    }
    ```

The terminal time depends on the number of linearizations as follows:

<figure markdown="span">
  ![Terminal time vs. number of linearizations](../assets/images/quickstart/topp3-iterations.svg)
</figure>

| Number of linearizations       | 1     | 2     | 3     | 4      | 5        |
| ------------------------------ | ----- | ----- | ----- | ------ | -------- |
| Terminal time $t_\text{f}$ (s) | 2.907 | 2.669 | 2.643 | 2.638  | 2.637    |
| Gap to the converged value     | 10.2% | 1.2%  | 0.23% | 0.015% | < 0.001% |

In this example each solve takes about 0.1 s (Python, 1001 stations, ordinary desktop computer), and the total computation time is roughly proportional to the number of linearizations. With 2 iterations, the terminal time is only about 1% from the converged value. Whether to keep iterating depends on how you trade computation time against optimality.

### Step 5: Output the third-order trajectory { #topp3-step-5 }

This works as in the second-order case, except that you use the third-order versions of the functions and pass the whole profile: it also records the stationary segments at the start and end, which time reconstruction needs. After 2 iterations in this example, $t_\text{f}\approx 2.669\ \text{s}$, with 2669 samples.

=== "Rust"

    ```rust
    let (t_final3, t_s3) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
    let s_t3 = t_to_s_topp3(
        &s,
        profile.as_parts(),
        &t_s3,
        InterpolationMode::UniformTimeGrid(0.0, dt, true),
    )?;
    let q_t3 = path.evaluate_q(&s_t3)?.q;
    ```

=== "Python"

    ```python
    t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
    s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, dt, t0=0.0, include_final=True)
    q_t3 = path.evaluate_q(s_t3).q
    ```

=== "Matlab"

    ```matlab
    [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
    s_t3 = copp.interpolation.t_to_s_topp3(s, profile, t_s3, dt=dt, include_final=true);
    q_t3 = path.evaluate_q(s_t3);
    ```

=== "C++"

    ```cpp
    auto time3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0);
    auto s_t3 = copp::interpolation::t_to_s_topp3_uniform(s, profile, time3.t_s, dt);
    auto q_t3 = path.evaluate_q(s_t3).q;
    ```

=== "C"

    ```c
    double t_final3 = 0.0;
    CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                          profile.num_stationary_start,
                          profile.num_stationary_end,
                          0.0,
                          &t_final3,
                          &t_s3));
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
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q_t3, &dq_ds3, &d2q_ds23));
    ```

### Step 6: Check the constraints { #topp3-step-6 }

`exceed_topp3` checks the **original** nonlinear jerk constraints, not the linearized ones. In this example all three values are 0.

=== "Rust"

    ```rust
    let (e1, e2, e3) =
        robot.constraints.exceed_topp3(0, &profile.a, &profile.b, profile.num_stationary);
    ```

=== "Python"

    ```python
    e1, e2, e3 = robot.constraints.exceed_topp3(profile)
    ```

=== "Matlab"

    ```matlab
    [e1, e2, e3] = robot.exceed_topp3(profile);
    ```

=== "C++"

    ```cpp
    auto exceed3 = robot.constraints().exceed_topp3(profile); // std::array<double, 3>
    ```

=== "C"

    ```c
    CHECK(copp_robot_exceed_topp3(robot,
                                  0,
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  &e1,
                                  &e2,
                                  &e3));
    ```

The figure below compares the second-order and third-order trajectories. The acceleration of the third-order trajectory is continuous and its jerk stays within $\pm 10$; the price is that the time grows from 2.337 s to 2.669 s. You can also see that the jerk oscillates back and forth on some segments. This is common in time-optimal solutions; if you want to avoid it, see "Next steps" below.

<figure markdown="span">
  ![Acceleration and jerk of axis 1: second order vs. third order](../assets/images/quickstart/topp3-compare.svg)
</figure>

## Full code { #full-code }

Below is the full program that puts the steps above together. It covers both the second-order and the third-order parts.

??? example "Full code"

    === "Rust"

        `Cargo.toml` needs:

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
        use copp::solver::topp2_ra::{
            ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, t_to_s_topp2, topp2_ra,
        };
        use copp::solver::topp3_socp::{
            ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3ProblemBuilder, s_to_t_topp3,
            t_to_s_topp3, topp3_socp,
        };
        use nalgebra::DMatrix;

        fn main() -> Result<(), CoppError> {
            // ===== TOPP2-RA =====
            // Step 1
            let waypoints = DMatrix::from_row_slice(
                2,
                5,
                &[
                    0.0, 0.2, 0.5, 0.7, 1.0, // axis 1
                    0.0, 0.3, 0.35, 0.1, 0.2, // axis 2
                ],
            );
            let path = Path::from_waypoints_interpolating(&waypoints, SplineConfig::default())?;

            // Step 2
            const DIM: usize = 2;
            let n = 1001;
            let s: Vec<f64> = (0..n).map(|k| k as f64 / (n - 1) as f64).collect();
            let mut robot = Robot::with_capacity(DIM, n);
            robot.with_s(s.as_slice())?.with_q_from_path_3rd(&path, 0, n)?;

            // Step 3
            let vel_max = vec![1.0; DIM];
            let vel_min = vec![-1.0; DIM];
            let acc_max = vec![2.0; DIM];
            let acc_min = vec![-2.0; DIM];
            robot
                .with_axial_velocity((vel_max.as_slice(), n), (vel_min.as_slice(), n), 0)?
                .with_axial_acceleration((acc_max.as_slice(), n), (acc_min.as_slice(), n), 0)?;

            // Step 4
            let a_ra = {
                let problem = Topp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0)).build()?;
                let options = ReachSet2OptionsBuilder::new().build()?;
                topp2_ra(&problem, &options)?
            };

            // Step 5
            let (t_final, t_s) = s_to_t_topp2(&s, &a_ra, 0.0)?;

            // Step 6
            let dt = 1e-3;
            let s_t = t_to_s_topp2(&s, &a_ra, &t_s, InterpolationMode::UniformTimeGrid(0.0, dt, true))?;
            let q_t = path.evaluate_q(&s_t)?.q; // shape (DIM, s_t.len())

            // Step 7
            let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
            println!(
                "TOPP2-RA: t_f = {t_final:.4} s, {} samples, exceed = ({e1:.1e}, {e2:.1e})",
                q_t.ncols()
            );

            // ===== TOPP3-SOCP =====
            // Step 1
            let jerk_max = vec![10.0; DIM];
            let jerk_min = vec![-10.0; DIM];
            robot.with_axial_jerk((jerk_max.as_slice(), n), (jerk_min.as_slice(), n), 0)?;

            // Step 2
            robot.constraints.amax_substitute(&a_ra, 0)?;

            // Step 3
            let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
            let mut profile = {
                let problem = Topp3ProblemBuilder::new(&mut robot, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
                    .build_with_linearization()?;
                topp3_socp(&problem, &options)?
            };

            // Step 4
            let num_iterations = 2;
            for _ in 1..num_iterations {
                profile = {
                    let problem =
                        Topp3ProblemBuilder::new(&mut robot, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                            .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(
                                &profile.b,
                            ))
                            .build_with_linearization()?;
                    topp3_socp(&problem, &options)?
                };
            }

            // Step 5
            let (t_final3, t_s3) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
            let s_t3 = t_to_s_topp3(
                &s,
                profile.as_parts(),
                &t_s3,
                InterpolationMode::UniformTimeGrid(0.0, dt, true),
            )?;
            let q_t3 = path.evaluate_q(&s_t3)?.q;

            // Step 6
            let (e1, e2, e3) =
                robot.constraints.exceed_topp3(0, &profile.a, &profile.b, profile.num_stationary);
            println!(
                "TOPP3-SOCP: t_f = {t_final3:.4} s, {} samples, exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})",
                q_t3.ncols()
            );
            Ok(())
        }
        ```

    === "Python"

        ```python
        import numpy as np
        import copp_py as copp

        # ===== TOPP2-RA =====
        # Step 1: waypoints -> path (one waypoint per row)
        waypoints = np.array([
            [0.0, 0.0],
            [0.2, 0.3],
            [0.5, 0.35],
            [0.7, 0.1],
            [1.0, 0.2],
        ])
        path = copp.Path.from_waypoints_interpolating(waypoints)

        # Step 2: station grid and path derivatives
        dim, n = 2, 1001
        s = np.linspace(0.0, 1.0, n)
        robot = copp.Robot(dim, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)

        # Step 3: velocity and acceleration limits
        vel_max = np.array([1.0, 1.0])
        acc_max = np.array([2.0, 2.0])
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)

        # Step 4: solve TOPP2-RA, at rest at both ends
        problem = copp.solver.topp2_ra.Problem(
            robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
        )
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())

        # Step 5: time stamps of the stations
        t_final, t_s = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)

        # Step 6: q(t_i) on a 1 ms grid
        dt = 1.0e-3
        s_t = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s, dt, t0=0.0, include_final=True)
        q_t = path.evaluate_q(s_t).q  # shape (len(s_t), dim)

        # Step 7: check the constraints
        e1, e2 = robot.constraints.exceed_topp2(a_ra)
        print(f"TOPP2-RA: t_f = {t_final:.4f} s, {len(s_t)} samples, exceed = ({e1:.1e}, {e2:.1e})")

        # ===== TOPP3-SOCP =====
        # Step 1: add jerk limits
        jerk_max = np.array([10.0, 10.0])
        robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=n)

        # Step 2 (optional): tighten the upper bound of a with the TOPP2-RA result
        robot.constraints.amax_substitute(a_ra, 0)

        # Step 3: first linearization around a_ra, then solve
        options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints, a_ra, idx_s_start=0, a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0)
        )
        profile = copp.solver.topp3_socp.solve(problem, options)

        # Step 4 (optional): re-linearize around the last solution and solve again
        num_iterations = 2
        for _ in range(num_iterations - 1):
            problem = copp.solver.topp3_socp.Problem(
                robot.constraints,
                profile.a,
                idx_s_start=0,
                a_boundary=(0.0, 0.0),
                b_boundary=(0.0, 0.0),
                b_linearization=profile.b,
            )
            profile = copp.solver.topp3_socp.solve(problem, options)

        # Step 5: q(t_i) of the third-order trajectory
        t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, dt, t0=0.0, include_final=True)
        q_t3 = path.evaluate_q(s_t3).q

        # Step 6: check the constraints (original nonlinear jerk rows)
        e1, e2, e3 = robot.constraints.exceed_topp3(profile)
        print(f"TOPP3-SOCP: t_f = {t_final3:.4f} s, {len(s_t3)} samples, "
              f"exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})")
        ```

    === "Matlab"

        ```matlab
        % ===== TOPP2-RA =====
        % Step 1: waypoints -> path (one waypoint per column)
        waypoints = [0.0, 0.2, 0.5,  0.7, 1.0;    % axis 1
                     0.0, 0.3, 0.35, 0.1, 0.2];   % axis 2
        path = copp.Path.from_waypoints_interpolating(waypoints);

        % Step 2: station grid and path derivatives
        dim = 2;
        n = 1001;
        s = linspace(0, 1, n).';
        robot = copp.Robot(dim, Capacity=n);
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);

        % Step 3: velocity and acceleration limits
        vel_max = [1; 1];
        acc_max = [2; 2];
        robot.add_velocity_limits(vel_max, -vel_max);
        robot.add_acceleration_limits(acc_max, -acc_max);

        % Step 4: solve TOPP2-RA, at rest at both ends (indices are 1-based)
        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());

        % Step 5: time stamps of the stations
        [t_final, t_s] = copp.interpolation.s_to_t_topp2(s, a_ra);

        % Step 6: q(t_i) on a 1 ms grid
        dt = 1e-3;
        s_t = copp.interpolation.t_to_s_topp2(s, a_ra, t_s, dt=dt, include_final=true);
        q_t = path.evaluate_q(s_t);   % dim x numel(s_t)

        % Step 7: check the constraints
        [e1, e2] = robot.exceed_topp2(a_ra);
        fprintf("TOPP2-RA: t_f = %.4f s, %d samples, exceed = (%.1e, %.1e)\n", ...
            t_final, numel(s_t), e1, e2);

        % ===== TOPP3-SOCP =====
        % Step 1: add jerk limits
        jerk_max = [10; 10];
        robot.add_jerk_limits(jerk_max, -jerk_max);

        % Step 2 (optional): amax_substitute is not available in MATLAB yet; skip it

        % Step 3: first linearization around a_ra, then solve
        options = copp.solver.topp3_socp.Options();   % allow_almost_solved defaults to true
        problem = copp.solver.topp3_socp.Problem(robot, a_ra, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0]);
        profile = copp.solver.topp3_socp.solve(problem, options);

        % Step 4 (optional): re-linearize around the last solution and solve again
        num_iterations = 2;
        for k = 2:num_iterations
            problem = copp.solver.topp3_socp.Problem(robot, profile.a, ...
                idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], ...
                b_linearization=profile.b);
            profile = copp.solver.topp3_socp.solve(problem, options);
        end

        % Step 5: q(t_i) of the third-order trajectory
        [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
        s_t3 = copp.interpolation.t_to_s_topp3(s, profile, t_s3, dt=dt, include_final=true);
        q_t3 = path.evaluate_q(s_t3);

        % Step 6: check the constraints (original nonlinear jerk rows)
        [e1, e2, e3] = robot.exceed_topp3(profile);
        fprintf("TOPP3-SOCP: t_f = %.4f s, %d samples, exceed = (%.1e, %.1e, %.1e)\n", ...
            t_final3, numel(s_t3), e1, e2, e3);
        ```

    === "C++"

        ```cpp
        #include <cstdio>
        #include <vector>

        #include <copp/copp.hpp>

        int main()
        {
            // ===== TOPP2-RA =====
            // Step 1: each inner list is one waypoint
            auto path = copp::Path::from_waypoints_interpolating({
                {0.0, 0.0},
                {0.2, 0.3},
                {0.5, 0.35},
                {0.7, 0.1},
                {1.0, 0.2},
            });

            // Step 2
            constexpr std::size_t dim = 2;
            constexpr std::size_t n = 1001;
            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            copp::Robot robot(dim, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);

            // Step 3
            const std::vector<double> vel_max(dim, 1.0), vel_min(dim, -1.0);
            const std::vector<double> acc_max(dim, 2.0), acc_min(dim, -2.0);
            robot.add_velocity_limits(vel_max, vel_min, 0, n)
                .add_acceleration_limits(acc_max, acc_min, 0, n);

            // Step 4
            namespace topp2 = copp::solver::topp2_ra;
            topp2::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{0.0, 0.0}};
            auto a_ra = topp2::solve(problem);

            // Step 5
            auto time = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0);

            // Step 6
            const double dt = 1.0e-3;
            auto s_t = copp::interpolation::t_to_s_topp2_uniform(s, a_ra, time.t_s, dt);
            auto q_t = path.evaluate_q(s_t).q; // dim x s_t.size()

            // Step 7
            auto exceed = robot.constraints().exceed_topp2(a_ra);
            std::printf("TOPP2-RA: t_f = %.4f s, %zu samples, exceed = (%.1e, %.1e)\n",
                        time.t_final, s_t.size(), exceed[0], exceed[1]);

            // ===== TOPP3-SOCP =====
            // Step 1
            const std::vector<double> jerk_max(dim, 10.0), jerk_min(dim, -10.0);
            robot.add_jerk_limits(jerk_max, jerk_min, 0, n);

            // Step 2
            robot.constraints().amax_substitute(a_ra, 0);

            // Step 3
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            copp::solver::topp3::Problem problem3{robot.constraints(), a_ra, 0, boundary};
            auto profile = copp::solver::topp3_socp::solve(problem3, options);

            // Step 4
            const int num_iterations = 2;
            for (int k = 1; k < num_iterations; ++k)
            {
                copp::solver::topp3::Problem refined{
                    robot.constraints(), profile.a, 0, boundary, 1, 1.0e-10, profile.b};
                profile = copp::solver::topp3_socp::solve(refined, options);
            }

            // Step 5
            auto time3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0);
            auto s_t3 = copp::interpolation::t_to_s_topp3_uniform(s, profile, time3.t_s, dt);
            auto q_t3 = path.evaluate_q(s_t3).q;

            // Step 6
            auto exceed3 = robot.constraints().exceed_topp3(profile);
            std::printf("TOPP3-SOCP: t_f = %.4f s, %zu samples, exceed = (%.1e, %.1e, %.1e)\n",
                        time3.t_final, s_t3.size(), exceed3[0], exceed3[1], exceed3[2]);
            (void)q_t;
            (void)q_t3;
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
            DIM = 2,
            NUM_WAYPOINTS = 5,
            NUM_S = 1001
        };

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot = NULL;
            struct CoppVecF64 a_ra = {0}, t_s = {0}, s_t = {0};
            struct CoppMatrixF64 q_t = {0}, dq_ds = {0}, d2q_ds2 = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            struct CoppVecF64 t_s3 = {0}, s_t3 = {0};
            struct CoppMatrixF64 q_t3 = {0}, dq_ds3 = {0}, d2q_ds23 = {0};
            double s[NUM_S];

            /* ===== TOPP2-RA ===== */
            /* Step 1: column-major DIM x NUM_WAYPOINTS, one waypoint per column */
            double waypoints[DIM * NUM_WAYPOINTS] = {
                0.0, 0.0,
                0.2, 0.3,
                0.5, 0.35,
                0.7, 0.1,
                1.0, 0.2,
            };
            struct CoppPathOptions path_options;
            CHECK(copp_path_default_options(0.0, 1.0, &path_options));
            CHECK(copp_path_from_waypoints_interpolating(
                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS),
                path_options,
                &path));

            /* Step 2 */
            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            CHECK(copp_robot_create(DIM, NUM_S, &robot));
            CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
            CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));

            /* Step 3 */
            const double vel_max[DIM] = {1.0, 1.0}, vel_min[DIM] = {-1.0, -1.0};
            const double acc_max[DIM] = {2.0, 2.0}, acc_min[DIM] = {-2.0, -2.0};
            CHECK(copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
            CHECK(copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){acc_max, DIM}, (struct CoppSliceF64){acc_min, DIM}));

            /* Step 4 */
            struct Topp2RaOptions ra_options;
            CHECK(topp2_ra_default_options(&ra_options));
            struct Topp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(problem, ra_options, &a_ra));

            /* Step 5 */
            double t_final = 0.0;
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  0.0,
                                  &t_final,
                                  &t_s));

            /* Step 6 */
            const double dt = 1.0e-3;
            CHECK(copp_t_to_s_uniform_2nd((struct CoppSliceF64){s, NUM_S},
                                          (struct CoppSliceF64){a_ra.data, a_ra.len},
                                          (struct CoppSliceF64){t_s.data, t_s.len},
                                          0.0,
                                          dt,
                                          true,
                                          &s_t));
            CHECK(copp_path_evaluate_up_to_2nd(
                path, (struct CoppSliceF64){s_t.data, s_t.len}, &q_t, &dq_ds, &d2q_ds2));

            /* Step 7 */
            double e1 = 0.0, e2 = 0.0, e3 = 0.0;
            CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
            printf("TOPP2-RA: t_f = %.4f s, %zu samples, exceed = (%.1e, %.1e)\n", t_final, s_t.len, e1, e2);

            /* ===== TOPP3-SOCP ===== */
            /* Step 1 */
            const double jerk_max[DIM] = {10.0, 10.0}, jerk_min[DIM] = {-10.0, -10.0};
            CHECK(copp_add_axial_jerk_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){jerk_max, DIM}, (struct CoppSliceF64){jerk_min, DIM}));

            /* Step 2 */
            CHECK(copp_robot_amax_substitute(robot, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0));

            /* Step 3 */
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

            /* Step 4 */
            const int num_iterations = 2;
            for (int k = 1; k < num_iterations; ++k)
            {
                problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
                problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
                CHECK(topp3_socp(problem3, options, &next));
                copp_profile_3rd_free(profile);
                profile = next;
                next = (struct CoppProfile3rd){0};
            }

            /* Step 5 */
            double t_final3 = 0.0;
            CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){profile.a.data, profile.a.len},
                                  (struct CoppSliceF64){profile.b.data, profile.b.len},
                                  profile.num_stationary_start,
                                  profile.num_stationary_end,
                                  0.0,
                                  &t_final3,
                                  &t_s3));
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
            CHECK(copp_path_evaluate_up_to_2nd(
                path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q_t3, &dq_ds3, &d2q_ds23));

            /* Step 6 */
            CHECK(copp_robot_exceed_topp3(robot,
                                          0,
                                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                                          profile.num_stationary_start,
                                          profile.num_stationary_end,
                                          &e1,
                                          &e2,
                                          &e3));
            printf("TOPP3-SOCP: t_f = %.4f s, %zu samples, exceed = (%.1e, %.1e, %.1e)\n",
                   t_final3, s_t3.len, e1, e2, e3);
            rc = 0;

        cleanup:
            copp_matrix_f64_free(d2q_ds23);
            copp_matrix_f64_free(dq_ds3);
            copp_matrix_f64_free(q_t3);
            copp_vec_f64_free(s_t3);
            copp_vec_f64_free(t_s3);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_matrix_f64_free(d2q_ds2);
            copp_matrix_f64_free(dq_ds);
            copp_matrix_f64_free(q_t);
            copp_vec_f64_free(s_t);
            copp_vec_f64_free(t_s);
            copp_vec_f64_free(a_ra);
            copp_robot_free(robot);
            copp_path_free(path);
            return rc;
        }
        ```

Output of a run (measured with Python; the other languages give the same values, though the print format may differ slightly):

```text
TOPP2-RA: t_f = 2.3369 s, 2337 samples, exceed = (-0.0e+00, 2.0e-08)
TOPP3-SOCP: t_f = 2.6688 s, 2669 samples, exceed = (0.0e+00, 0.0e+00, 0.0e+00)
```

## Next steps { #next }

<div class="grid cards" markdown>

-   **Third order too slow?**

    COPP3-RDDP and TOPP3-RA in the PRO edition are much faster than the open-source third-order algorithms. See [Open source vs. PRO](../reference/oss-vs-pro.md).

-   **Need torque constraints?**

    Give `Robot` the inverse dynamics and you can add torque constraints. See [Set constraints](../guide/constraints.md) and [Torque constraints and the thermal objective](../examples/torque-thermal.md).

-   **Control input of the time-optimal solution oscillates a lot?**

    Switch to a general convex objective, for example the terminal time plus thermal energy dissipation. See [General convex objectives](../guide/convex-objective.md).

-   **Need to send velocity and acceleration feedforward to the servo?**

    See [Output at the control period](../guide/output-sampling.md).

-   **Waypoints dense and noisy?**

    An interpolating spline follows the noise as well. Try [tolerance fitting](../guide/path.md#fitting).

-   **Start or end not at rest?**

    See [Boundary conditions](../guide/boundary.md).

-   **Solver reports an error or finds no solution?**

    A troubleshooting guide is coming soon; for now, [contact us](../troubleshooting/index.md#help).

-   **Want to understand the math behind it?**

    Start with [The path parameterization problem](../formulation/problem.md).

</div>
