# Discrete Grid

COPP applies constraints and solves only at the stations $s_0<s_1<\dots<s_N$, and connects neighboring stations according to the assumptions in [Discretization](../formulation/discretization.md). How you choose the stations decides three things: how accurate the computed terminal time is, whether the constraints hold between stations, and how long the computation takes. This page covers, in turn, the number of stations, their distribution, and how to solve a long path in segments.

As in the [Quickstart](../get-started/quickstart.md#topp2-step-2), $N$ is the number of intervals, so there are $N+1$ stations. The stations must be strictly increasing, and they must all lie within the parameter range of the path (see [Parameter range and out-of-range values](path.md#range)).

## Number of stations { #count }

### Terminal time and computation time { #count-time }

The table below shows the results of the quickstart example for different numbers of stations, with the stations evenly spaced on $[0,1]$. TOPP3-SOCP uses 2 linearizations, and its time is per linearization (building the problem plus solving it). All times were measured in Python on an ordinary desktop computer.

| Stations    | TOPP2-RA $t_\text{f}$ (s) | TOPP2-RA time | TOPP3-SOCP $t_\text{f}$ (s) | TOPP3-SOCP time per linearization |
| ----------: | ------------------------: | ------------: | --------------------------: | --------------------------------: |
|         101 |                    2.4032 |       0.02 ms |                      2.9017 |                              7 ms |
|         201 |                    2.3631 |       0.04 ms |                      2.7836 |                             17 ms |
|         501 |                    2.3428 |       0.10 ms |                      2.7020 |                             54 ms |
|        1001 |                    2.3369 |       0.19 ms |                      2.6688 |                            0.12 s |
|        2001 |                    2.3342 |       0.38 ms |                      2.6483 |                            0.30 s |
|        5001 |                    2.3326 |       0.95 ms |                      2.6325 |                             1.0 s |
|       10001 |                    2.3321 |        1.9 ms |                      2.6257 |                             2.6 s |
|      100001 |                    2.3317 |         22 ms |                           — |                                 — |

The table shows the following:

- The more stations, the shorter the terminal time, and it gradually converges. With 1001 points, the TOPP2-RA terminal time is 0.22% longer than with 100001 points. The third-order problem converges more slowly: refining TOPP3-SOCP from 1001 to 10001 points shortens the terminal time by another 1.6%.
- The computation time of TOPP2-RA is proportional to the number of stations, at about 0.2 µs per station. Even 100,000 stations take only about 22 ms.
- The time per linearization of TOPP3-SOCP grows faster: with 10 times as many stations, it takes about 22 times as long. The total time is this multiplied by the number of linearizations; see [Third-Order Workflow](third-order.md).

The terminal time does not always converge from above. When the stations are too sparse and miss a sharp corner on the path, the computed terminal time comes out too short instead; see the next section.

### Constraints between stations { #between-stations }

Constraints are applied only at stations. On each interval $[s_k,s_{k+1}]$, TOPP2 takes $b$ to be the constant $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$, so $a$ varies linearly with $s$; time reconstruction rests on the same assumption. The TOPP2-RA solution satisfies the constraints at both ends of every interval. Inside an interval, however, $\boldsymbol{q}'(s)$ and $\boldsymbol{q}''(s)$ still vary with $s$, and the joint acceleration

$$
\ddot{\boldsymbol{q}}=\boldsymbol{q}''(s)\,a+\boldsymbol{q}'(s)\,b
$$

may exceed its limit in the middle of the interval. The following rounded corner shows how the spacing of the stations matters:

$$
\boldsymbol{q}(s)=\begin{bmatrix}s\\ \sqrt{s^2+\varepsilon^2}\end{bmatrix},\qquad s\in[-1,1],\quad \varepsilon=0.02.
$$

This path turns by about 90° near $s=0$, and the radius of curvature at the corner is $\varepsilon$. The constraints are the same as in the quickstart (velocity limit 1 and acceleration limit 2 on each axis). The problem is solved with TOPP2-RA, and the reference value is $t_\text{f}=2.9616\ \text{s}$, obtained with 40001 stations. The last column is the largest relative amount by which the joint acceleration exceeds its limit between stations, that is, $\max_{t,i}\,|\ddot q_i(t)|/\ddot q_{i,\max}-1$.

| Stations    | Spacing $\Delta s$ | $t_\text{f}$ relative to reference | Maximum acceleration excess |
| ----------: | -----------------: | ---------------------------------: | --------------------------: |
|          51 |               0.04 |                             −1.94% |                         56% |
|         101 |               0.02 |                             −0.09% |                         26% |
|         201 |               0.01 |                             +0.41% |                        8.5% |
|         401 |              0.005 |                             +0.23% |                        2.3% |
|        1001 |              0.002 |                             +0.10% |                       0.37% |
|        2001 |              0.001 |                             +0.05% |                      0.094% |
|        4001 |             0.0005 |                             +0.02% |                      0.023% |

- When the stations at the corner are too sparse, the solver "sees" the corner at only a few points. The terminal time then comes out too short instead, and the constraints are badly exceeded between stations.
- A converged terminal time does not mean the constraints are satisfied. With 101 points, $t_\text{f}$ is off by only 0.09%, yet the acceleration exceeds its limit by 26%. So do not choose the number of stations by comparing $t_\text{f}$ alone; also check the results as described in [Verify Results](verify.md).
- Once the stations inside the corner are dense enough, the excess is roughly proportional to $\Delta s^2$: halving the spacing cuts the excess to about 1/4.

Something similar happens at the two ends of the path. By default, a [waypoint interpolating spline](path.md#endpoint-derivatives) has zero derivatives at both ends, so $\boldsymbol{q}'$ and $\boldsymbol{q}''$ both tend to 0 near the ends, and the excess between stations there does not shrink as the grid is refined. In the quickstart example, the excess near the ends is about 2%, but its duration shrinks as the grid is refined: about 54 ms with 101 points, about 0.7 ms with 1001 points, and about 0.01 ms with 10001 points. Leaving out the 5 intervals at each end, the excess on the rest of the path is only $2.3\times10^{-3}$, $2.2\times10^{-5}$ and $2.1\times10^{-7}$, respectively.

### How to choose the number of stations { #count-choose }

1. **Start with the sharpest corner.** The corner needs enough stations inside it. In the example above, with a grid spacing of about 1/10 of the corner radius ($\Delta s=0.002$), the excess is already below 0.4%.
2. **Then consider computation time.** TOPP2-RA is fast, so the grid can be very dense. For TOPP3-SOCP and other algorithms based on convex optimization, the time grows quickly with the number of stations, and the number of stations is often decided by the computation time.
3. **Finally, verify.** Double the density of the grid, solve again and compare the terminal times. Then check the constraints in the time domain at the control period; see [Verify Results](verify.md). Wherever the excess is large, refine the grid locally there (see the next section).

## Uniform and nonuniform grids { #nonuniform }

The solver places no requirement on how the stations are distributed, as long as they are strictly increasing. A uniform grid is the simplest, and it is what the quickstart uses. When only a few places on the path need a finer grid, you can refine the grid just there.

Take the rounded-corner path above again. Use $\Delta s=0.002$ for $|s|\le0.1$ and $\Delta s=0.02$ elsewhere, 191 stations in all. The result is comparable to 1001 uniformly spaced points: $t_\text{f}$ is +0.12% relative to the reference, and the maximum acceleration excess is 0.37%.

You can append stations in several calls. The first point of each call must be greater than the last point already stored, so the last two segments drop their first point, which coincides with the end of the previous segment.

=== "Rust"

    ```rust
    use copp::path::{Jet3, Path, sqrt};
    use copp::robot::Robot;

    let r = 0.02; // corner radius
    let path = Path::from_parametric(move |s: Jet3| vec![s, sqrt(s * s + r * r)], -1.0, 1.0)?;

    let linspace = |a: f64, b: f64, n: usize| -> Vec<f64> {
        (0..n).map(|k| a + (b - a) * k as f64 / (n - 1) as f64).collect()
    };
    let mut robot = Robot::with_capacity(2, 191);
    robot
        .with_s(linspace(-1.0, -0.1, 46).as_slice())? // ds = 0.02
        .with_s(&linspace(-0.1, 0.1, 101)[1..])? // ds = 0.002 around the corner
        .with_s(&linspace(0.1, 1.0, 46)[1..])?; // ds = 0.02
    let n = robot.constraints.len(); // 191
    robot.with_q_from_path_3rd(&path, 0, n)?;
    ```

=== "Python"

    ```python
    import sympy as sp

    r = 0.02  # corner radius
    s = sp.symbols("s")
    path = copp.Path.from_sympy([s, sp.sqrt(s**2 + r**2)], symbol=s, s_min=-1.0, s_max=1.0)

    robot = copp.Robot(2, capacity=191)
    robot.append_s(np.linspace(-1.0, -0.1, 46))      # ds = 0.02
    robot.append_s(np.linspace(-0.1, 0.1, 101)[1:])  # ds = 0.002 around the corner
    robot.append_s(np.linspace(0.1, 1.0, 46)[1:])    # ds = 0.02
    robot.set_q_from_path_3rd(path, 0, robot.len)    # robot.len == 191
    ```

=== "Matlab"

    ```matlab
    r = 0.02;  % corner radius
    path = copp.Path.from_parametric(@(s) [s; sqrt(s.^2 + r^2)], s_range=[-1, 1]);

    s_left = linspace(-1, -0.1, 46);    % ds = 0.02
    s_mid = linspace(-0.1, 0.1, 101);   % ds = 0.002 around the corner
    s_right = linspace(0.1, 1, 46);     % ds = 0.02
    robot = copp.Robot(2, Capacity=191);
    robot.append_s(s_left);
    robot.append_s(s_mid(2:end));
    robot.append_s(s_right(2:end));
    robot.set_q_from_path_3rd(path);
    ```

=== "C++"

    ```cpp
    const double r = 0.02;  // corner radius
    auto path = copp::Path::from_parametric(
        [r](copp::Jet3 s) { return std::vector<copp::Jet3>{s, copp::sqrt(s * s + r * r)}; }, -1.0, 1.0);

    auto linspace = [](double a, double b, std::size_t n) {
        std::vector<double> v(n);
        for (std::size_t k = 0; k < n; ++k)
        {
            v[k] = a + (b - a) * static_cast<double>(k) / static_cast<double>(n - 1);
        }
        return v;
    };
    const auto s_left = linspace(-1.0, -0.1, 46);  // ds = 0.02
    const auto s_mid = linspace(-0.1, 0.1, 101);   // ds = 0.002 around the corner
    const auto s_right = linspace(0.1, 1.0, 46);   // ds = 0.02
    copp::Robot robot(2, 191);
    robot.append_s(s_left)
        .append_s(copp::Span<const double>(s_mid.data() + 1, s_mid.size() - 1))
        .append_s(copp::Span<const double>(s_right.data() + 1, s_right.size() - 1));
    robot.set_q_from_path_3rd(path, 0, robot.len());
    ```

=== "C"

    The radius that `user_data` points to must stay valid for as long as the path is in use.

    ```c
    static enum CoppStatus rounded_corner(void *user_data, size_t dim, struct CoppJet3 s, struct CoppJet3 *q)
    {
        const double r = *(const double *)user_data; /* corner radius */
        if (dim != 2 || q == NULL)
        {
            return COPP_STATUS_INVALID_ARGUMENT;
        }
        q[0] = s;
        q[1] = copp_sqrt(copp_add_f64(copp_mul(s, s), r * r));
        return COPP_STATUS_OK;
    }

    static void linspace(double *out, double a, double b, size_t n)
    {
        for (size_t k = 0; k < n; ++k)
        {
            out[k] = a + (b - a) * (double)k / (double)(n - 1);
        }
    }

    /* ... */
    double radius = 0.02;
    double s_left[46], s_mid[101], s_right[46];
    linspace(s_left, -1.0, -0.1, 46);  /* ds = 0.02 */
    linspace(s_mid, -0.1, 0.1, 101);   /* ds = 0.002 around the corner */
    linspace(s_right, 0.1, 1.0, 46);   /* ds = 0.02 */
    CHECK(copp_path_from_parametric(2, -1.0, 1.0, rounded_corner, &radius, &path));
    CHECK(copp_robot_create(2, 191, &robot));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s_left, 46}));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s_mid + 1, 100}));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s_right + 1, 45}));
    CHECK(copp_robot_sample_path_3rd(robot, path, 0, 191));
    ```

Refine where $a(s)$ changes rapidly, which is not necessarily where the path looks curved. On the quickstart path, $\boldsymbol{q}'$ tends to 0 near both ends: a stretch of $s$ of a given length covers only a short piece of the path, yet $a(s)$ changes rapidly there, falling from 4.2 to 0.19 over $s\in[0.001,0.05]$. If you take 1001 points evenly spaced in path length, only 6 stations fall in $s<0.05$ (compared with 50 when the points are evenly spaced in $s$), and $t_\text{f}=2.542\ \text{s}$. That is 8.8% longer than the 2.337 s obtained with points evenly spaced in $s$.

## Solving long paths in segments { #long-path }

The time TOPP2-RA takes is proportional to the number of stations, so for offline planning you can usually solve the whole path at once: the path in the example below has 4001 stations, and solving it as a whole takes only 0.8 ms. Segments are needed mainly in two cases: the path arrives piece by piece during the motion, and you need to plan while you receive it; or there are so many stations that the time or memory of a single solve is unacceptable. This section describes how `Robot` stores stations, and how to solve in windows with TOPP2-RA.

### Station buffer { #station-buffer }

`Robot` stores the stations, along with the path derivatives and constraints at them, in a ring buffer. Each station has a global index: the first station appended has index 0 (1 in Matlab), and each later one adds 1. `append_s` appends stations at the back, and `pop_front_*` removes stations from the front; after a removal, the remaining stations keep their indices. Every parameter that takes station indices uses global indices. These include the index interval of `set_q_from_path_*`, the start index of constraints, `idx_s_interval` and `idx_s_start` of the solvers, and the start index of `exceed_topp2` / `exceed_topp3`. So nothing needs to be renumbered as the window moves along the path.

=== "Rust"

    ```rust
    use copp::constraints::ModePopConstraints;

    robot.with_s(s_new.as_slice())?; // append stations at the back
    robot.constraints.pop_front(ModePopConstraints::CutAtIdxS(k)); // remove the stations with id < k
    robot.constraints.pop_front(ModePopConstraints::PopNCols(n)); // remove the first n stations
    let first = robot.constraints.idx_s_start();
    let end = robot.constraints.idx_s_end(); // stored ids: first, ..., end - 1
    ```

=== "Python"

    ```python
    robot.append_s(s_new)                 # append stations at the back
    robot.constraints.pop_front_until(k)  # remove the stations with id < k
    robot.constraints.pop_front_n(n)      # remove the first n stations
    first, end = robot.idx_s_range        # stored ids: first, ..., end - 1
    ```

=== "Matlab"

    In Matlab, `pop_front_n` is the only way for `Robot` to remove stations from the front, and there is no method to query the index range. In addition, `set_q_from_path_2nd` / `set_q_from_path_3rd` and the `Problem` of each solver currently check station indices against `robot.len` on the Matlab side. After a call to `pop_front_n`, stations with indices greater than `robot.len` are wrongly treated as out of range. So for now, do not remove stations from the front when you solve in windows in Matlab.

    ```matlab
    robot.append_s(s_new);  % append stations at the back
    robot.pop_front_n(n);   % remove the first n stations
    num = robot.len;        % number of stored stations
    ```

=== "C++"

    ```cpp
    robot.append_s(s_new);                          // append stations at the back
    robot.constraints().pop_front_until(k);         // remove the stations with id < k
    robot.constraints().pop_front_n(n);             // remove the first n stations
    const auto [first, end] = robot.idx_s_range();  // stored ids: first, ..., end - 1
    ```

=== "C"

    ```c
    size_t first = 0, end = 0;
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s_new, num_new})); /* append at the back */
    CHECK(copp_robot_pop_front_until(robot, k));  /* remove the stations with id < k */
    CHECK(copp_robot_pop_front_n(robot, n));      /* remove the first n stations */
    CHECK(copp_robot_idx_s_start(robot, &first));
    CHECK(copp_robot_idx_s_end(robot, &end));     /* stored ids: first, ..., end - 1 */
    ```

### Receding window { #receding-window }

A receding window solves only one segment of the path at a time:

1. Take $W$ intervals ($W+1$ stations) as the window. The $a$ at the start of the window is the current state; the end of the window is set to rest, that is, $a=0$.
2. After solving, commit only the first $C$ intervals ($C<W$).
3. Remove the committed stations, append $C$ new stations at the back, take the $a$ at the end of the committed part as the start of the next window, and repeat steps 2 and 3. The last window, which contains the end of the path, is committed in full.

The end of the window is set to rest so that every window has a solution. After the commit point, the solution of the previous window comes to a stop within that window. Decelerating to rest along it and then starting again is therefore a feasible solution for the next window. If the end of the window were not required to be at rest, the speed at the commit point could be too high to slow down in time for a sharp corner further on.

The code below continues with the variables from the quickstart (such as `vel_max` and `acc_max`). `s_all` holds the stations of the whole path (`n_all` in all), and `a_all` stores the committed result.

=== "Rust"

    ```rust
    use copp::constraints::ModePopConstraints;
    use copp::robot::Robot;
    use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, topp2_ra};

    let (w, c) = (400, 200); // window and committed length, in intervals
    let n_all = s_all.len();
    let options = ReachSet2OptionsBuilder::new().build()?;
    let mut robot = Robot::with_capacity(DIM, w + 1);
    let mut a_all = vec![0.0; n_all]; // committed a of the whole path
    let (mut start, mut appended, mut a_start) = (0, 0, 0.0);
    loop {
        let end = (start + w).min(n_all - 1); // window: stations start..=end (global ids)
        let count = end + 1 - appended; // stations not yet in the robot
        robot
            .with_s(&s_all[appended..=end])?
            .with_q_from_path_2nd(&path, appended, end + 1)?
            .with_axial_velocity((vel_max.as_slice(), count), (vel_min.as_slice(), count), appended)?
            .with_axial_acceleration((acc_max.as_slice(), count), (acc_min.as_slice(), count), appended)?;
        appended = end + 1;

        let a = {
            let problem = Topp2ProblemBuilder::new(&robot, (start, end), (a_start, 0.0)).build()?;
            topp2_ra(&problem, &options)?
        };
        if end == n_all - 1 {
            a_all[start..].copy_from_slice(&a); // last window: commit all of it
            break;
        }
        a_all[start..start + c].copy_from_slice(&a[..c]); // commit the first c intervals
        a_start = a[c];
        start += c;
        robot.constraints.pop_front(ModePopConstraints::CutAtIdxS(start));
    }
    ```

=== "Python"

    ```python
    ra = copp.solver.topp2_ra
    W, C = 400, 200                      # window and committed length, in intervals
    n_all = len(s_all)
    robot = copp.Robot(dim, capacity=W + 1)
    a_all = np.empty(n_all)              # committed a of the whole path
    start, appended, a_start = 0, 0, 0.0
    while True:
        end = min(start + W, n_all - 1)  # window: stations start..end (global ids)
        count = end + 1 - appended       # stations not yet in the robot
        robot.append_s(s_all[appended:end + 1])
        robot.set_q_from_path_2nd(path, appended, end + 1)
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=appended, length=count)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=appended, length=count)
        appended = end + 1

        problem = ra.Problem(robot.constraints, idx_s_interval=(start, end), a_boundary=(a_start, 0.0))
        a = ra.solve(problem, ra.Options())
        if end == n_all - 1:             # last window: commit all of it
            a_all[start:] = a
            break
        a_all[start:start + C] = a[:C]   # commit the first C intervals
        start, a_start = start + C, a[C]
        robot.constraints.pop_front_until(start)
    ```

=== "Matlab"

    For the reason given in the previous section, the committed stations are not removed here, and the capacity of `Robot` is allocated for the whole path. Each solve still uses only the stations inside the window.

    ```matlab
    W = 400; C = 200;                  % window and committed length, in intervals
    n_all = numel(s_all);
    robot = copp.Robot(2, Capacity=n_all);
    a_all = zeros(n_all, 1);           % committed a of the whole path
    first = 1; appended = 0; a_start = 0;
    while true
        last = min(first + W, n_all);  % window: stations first..last (1-based global ids)
        ids = appended + 1 : last;     % stations not yet in the robot
        robot.append_s(s_all(ids));
        robot.set_q_from_path_2nd(path, idx_s_from=ids(1), idx_s_to=last);
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=ids(1), length=numel(ids));
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=ids(1), length=numel(ids));
        appended = last;

        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[first, last], a_boundary=[a_start, 0]);
        a = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
        if last == n_all               % last window: commit all of it
            a_all(first:end) = a;
            break
        end
        a_all(first:first + C - 1) = a(1:C);  % commit the first C intervals
        a_start = a(C + 1);
        first = first + C;
    end
    ```

=== "C++"

    ```cpp
    namespace topp2 = copp::solver::topp2_ra;
    const std::size_t W = 400, C = 200;  // window and committed length, in intervals
    const std::size_t n_all = s_all.size();
    copp::Robot robot(dim, W + 1);
    std::vector<double> a_all(n_all);    // committed a of the whole path
    std::size_t start = 0, appended = 0;
    double a_start = 0.0;
    while (true)
    {
        const std::size_t end = std::min(start + W, n_all - 1);  // window: stations start..end (global ids)
        const std::size_t count = end + 1 - appended;            // stations not yet in the robot
        robot.append_s(copp::Span<const double>(s_all.data() + appended, count))
            .set_q_from_path_2nd(path, appended, end + 1)
            .add_velocity_limits(vel_max, vel_min, appended, count)
            .add_acceleration_limits(acc_max, acc_min, appended, count);
        appended = end + 1;

        topp2::Problem problem{robot.constraints(), copp::IndexInterval{start, end}, copp::Boundary2{a_start, 0.0}};
        const std::vector<double> a = topp2::solve(problem);
        if (end == n_all - 1)
        {
            std::copy_n(a.data(), a.size(), a_all.data() + start);  // last window: commit all of it
            break;
        }
        std::copy_n(a.data(), C, a_all.data() + start);  // commit the first C intervals
        a_start = a[C];
        start += C;
        robot.constraints().pop_front_until(start);
    }
    ```

=== "C"

    ```c
    enum { W = 400, C = 200 }; /* window and committed length, in intervals */
    struct Topp2RaOptions ra_options;
    size_t start = 0, appended = 0;
    double a_start = 0.0;
    CHECK(topp2_ra_default_options(&ra_options));
    CHECK(copp_robot_create(DIM, W + 1, &robot));
    for (;;)
    {
        const size_t end = start + W < n_all - 1 ? start + W : n_all - 1; /* window: stations start..end */
        const size_t count = end + 1 - appended; /* stations not yet in the robot */
        CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s_all + appended, count}));
        CHECK(copp_robot_sample_path_2nd(robot, path, appended, end + 1));
        CHECK(copp_add_axial_velocity_limits(
            robot, appended, count, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
        CHECK(copp_add_axial_acceleration_limits(
            robot, appended, count, (struct CoppSliceF64){acc_max, DIM}, (struct CoppSliceF64){acc_min, DIM}));
        appended = end + 1;

        struct Topp2Problem problem = {robot, start, end, a_start, 0.0};
        struct CoppVecF64 a = {0};
        CHECK(topp2_ra(problem, ra_options, &a));
        const bool last = end == n_all - 1;
        memcpy(a_all + start, a.data, (last ? a.len : C) * sizeof(double)); /* commit */
        if (!last)
        {
            a_start = a.data[C];
        }
        copp_vec_f64_free(a);
        if (last)
        {
            break;
        }
        start += C;
        CHECK(copp_robot_pop_front_until(robot, start));
    }
    ```

Once everything is committed, use `a_all` the same way as the $a$ from solving the whole path at once. For time reconstruction and output, see the [Quickstart](../get-started/quickstart.md#topp2-step-5).

The following longer path compares the effect of the window length. The path passes through 41 waypoints

$$
P_k=\big(0.1k,\ 0.3\sin 0.9k+0.1\cos 2.3k\big),\qquad k=0,1,\dots,40,
$$

with parameter range $[0,40]$, so that $P_k$ sits at $s=k$. There are 100 intervals between each pair of neighboring waypoints, 4001 stations in all, and the constraints are the same as in the quickstart. Solving the whole path at once gives $t_\text{f}=17.338\ \text{s}$.

| Window $W$ | Committed $C$ | Number of solves | $t_\text{f}$ (s) | Relative to whole-path solve |
| ---------: | ------------: | ---------------: | ---------------: | ---------------------------: |
|         50 |            25 |              159 |           19.148 |                       +10.4% |
|        100 |            50 |               79 |           17.513 |                        +1.0% |
|        200 |           100 |               39 |           17.342 |                       +0.02% |
|        400 |           200 |               19 |           17.338 |                         Same |
|        800 |           400 |                9 |           17.338 |                         Same |

With every window length, the result satisfies the constraints at the stations. After the committed part, $W-C$ intervals remain in the window, and they act as a look-ahead distance. As long as it is no shorter than the distance needed to stop from the speed at that point (the braking distance), requiring rest at the end of the window does not affect the committed part, and the result is exactly the same as solving the whole path at once. In this example, along the speed profile of the whole-path solve, the braking distance is at most 166 intervals. So the result is the same with $W-C=200$, and only 0.02% slower with $W-C=100$. For a fixed $W$, a smaller $C$ gives a longer look-ahead but more solves.

- In online planning, each time you commit a segment, you can convert that segment to the time domain and output it. For how the segments join in time, see [Output at the Control Period](output-sampling.md).
- When a third-order problem (TOPP3, COPP3) is solved in windows, you must give $b$ as well as $a$ at each junction; see [Boundary Conditions](boundary.md).
