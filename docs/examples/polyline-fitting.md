# Tolerance Fitting of a Dense Polyline

Paths from CAM software, teach-in or measurement are often a long sequence of densely spaced points, with the coordinates rounded to a fixed number of decimal places. This page takes a dense point sequence on a cam contour and compares two ways to build a path from it: an interpolating spline through every point, and tolerance fitting with `from_waypoints_fitting` from the open-source edition. It then solves for the second-order and third-order time-optimal trajectories on each path. The page answers four questions:

- How much does rounding the coordinates affect planning?
- How much time can tolerance fitting win back?
- How should you choose the tolerance?
- What should you check after fitting?

For the options of tolerance fitting, see [Tolerance fitting](../guide/path.md#fitting) in the User Guide; this page does not repeat them. The complete program is in [Full code](#full-code).

## Problem setup { #setup }

An XY stage travels once around a five-lobe cam contour. It starts and ends at $(23,0)$, with velocity 0 at both ends. In polar coordinates, the contour is

$$
r(\theta)=20+3\cos 5\theta\ \ \text{(mm)},\qquad \theta\in[0,2\pi],
$$

Its perimeter is about 141.9 mm. Taking 701 points at equal steps in $\theta$ puts adjacent points 0.15 to 0.23 mm apart. The coordinates are rounded to 0.001 mm, the same as keeping three decimal places in G-code, so the rounding error of each coordinate is at most 0.5 µm. The contour has 5 valleys (V1 to V5 in the figure), where the radius of curvature is smallest, about 5 mm.

<figure markdown="span">
  ![The 701 points of the five-lobe cam contour, with the start point and the 5 valleys marked](../assets/images/examples/polyline-fitting/contour.svg)
</figure>

Both axes have the same constraints, with symmetric upper and lower limits:

| Constraint   | Upper limit  |
| ------------ | ------------ |
| Velocity     | 150 mm/s     |
| Acceleration | 3000 mm/s²   |
| Jerk         | $10^5$ mm/s³ |

A rounding error of 0.5 µm is far smaller than the contour itself, but differentiation amplifies it. The points are only about 0.2 mm apart and the error changes back and forth from one point to the next, so each derivative divides it by the point spacing roughly once more. Third-order problems use $\boldsymbol{q}'''$, so they are affected the most.

## Step 1: Generate the polyline data { #step-1 }

In practice, the points are read from a CAM file or a similar source. Here they are generated from the formula, so that all five languages get the same data. The code also computes the cumulative chord length along the polyline at each point; Step 4 uses it as the path parameter for tolerance fitting.

=== "Rust"

    `DMatrix::from_fn` fills in the entries one by one, indexed by (axis, point), so each column is one point; `map` then does the rounding. Add `nalgebra = "0.35"` to `Cargo.toml`.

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

    Each row of `points` is one point.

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

    Each column of `points` is one point.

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

    `points` is stored in column-major order, one point per column.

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

    `points` is stored in column-major order, one point per column.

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

## Step 2: Write the planning as a function { #step-2 }

The same planning is applied to several paths later, so it goes into a function. The function adds velocity, acceleration and jerk constraints, solves TOPP2-RA first, then uses its result as the reference profile to solve TOPP3-SOCP with 2 linearizations, and returns the terminal times of the second-order and third-order trajectories. For the linearization and iteration of third-order problems, see [Second Order vs. Third Order](second-vs-third.md#step-3).

The grid has 2801 stations, about 0.05 mm apart, so each polyline segment holds about 4 stations. The stations must be denser than the data points to capture how the path changes between adjacent data points. In this example, with 701 stations for the interpolating spline (as many as the data points), the third-order terminal time exceeds 70 s; with 1401 or more, it settles at about 2.7 s.

=== "Rust"

    The 1st solve uses direct linearization (`Direct`); the 2nd takes the previous solution as the reference and uses adaptive linearization (`GivenFeasibleAdaptive`).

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

    `b_linearization=None` means direct linearization.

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

    `plan` is defined at the end of the script. `b_linearization=[]` means direct linearization.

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

    An empty `b_lin` means direct linearization.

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

    `NUM_S` is defined as 2801 at the top of the file. An empty `b_linearization` means direct linearization. `plan` returns 0 on success; if an error occurs along the way, it frees the resources allocated so far and returns 1.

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

## Step 3: Interpolating spline { #step-3 }

First, build an interpolating spline through all 701 points as the baseline for comparison. The interpolating spline spreads the waypoints evenly over $[0,1]$. The point spacing in this example varies little, so this works; when the spacing varies widely, see [When waypoints are unevenly spaced](../guide/path.md#uneven-spacing).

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

The second-order trajectory takes 1.046 s and the third-order trajectory 2.697 s. For reference, planning the same points without rounding in the same way gives 1.010 s for second order and 1.265 s for third order. Rounding slows the second-order trajectory by only 3.6%, but more than doubles the time of the third-order trajectory.

## Step 4: Tolerance fitting { #step-4 }

Now switch to tolerance fitting, with tolerances of 1, 5, 20 and 50 µm. The path parameter of each point is its cumulative chord length, normalized to $[0,1]$. After fitting, read the number of spans used and the upper bound on the error of each axis from the construction report, then plan with the function from Step 2.

=== "Rust"

    `SmoothingTolerance::Uniform` uses the same tolerance for both axes. `smoothing_report()` returns an `Option`: only paths built by tolerance fitting have a report.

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

    `smoothing_report` is a property. `max_errors` gives the upper bound on the error of each axis, in axis order and in the same unit as the data.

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

    `smoothing_report()` returns a struct. `max_errors` is a column vector that gives the upper bound on the error of each axis, in axis order.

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

    `smoothing_report()` returns a `std::optional`: only paths built by tolerance fitting have a report.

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

    The arrays in the construction report are allocated by the library; free them with `copp_smoothing_report_free` when you are done.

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

| Path                     | Spans | Error bound x / y (µm) | TOPP2-RA $t_\text{f}$ | TOPP3-SOCP $t_\text{f}$ |
| ------------------------ | ----: | ---------------------: | --------------------: | ----------------------: |
| Interpolating spline     |     — |    through every point |               1.046 s |                 2.697 s |
| Tolerance fitting, 1 µm  |  1846 |            0.38 / 0.31 |               1.280 s |                 4.794 s |
| Tolerance fitting, 5 µm  |   922 |            1.93 / 2.00 |               1.053 s |                 2.863 s |
| Tolerance fitting, 20 µm |   412 |            7.83 / 5.38 |               0.993 s |                 1.645 s |
| Tolerance fitting, 50 µm |   250 |           8.38 / 12.86 |               0.996 s |                 1.456 s |

The polyline itself has 700 segments. One fit takes only a few milliseconds (Python on an ordinary desktop computer, under 3 ms for each of the four tolerances in the table), which is negligible compared with the planning time.

## Results { #results }

The figure below compares the interpolating spline with the path fitted at a tolerance of 20 µm. The top panel shows the third derivative of the path with respect to arc length; the bottom panel shows the speed of the third-order time-optimal trajectory along the contour. The gray dashed line is the reference without rounding.

<figure markdown="span">
  ![Third derivative and third-order trajectory speed of the interpolating spline and of the path fitted at a tolerance of 20 µm](../assets/images/examples/polyline-fitting/derivative.svg)
</figure>

- **The interpolating spline carries the rounding error into the path unchanged.** Its third derivative ripples up and down along the entire contour, with a median 13 times that without rounding. The speed of the third-order trajectory is therefore limited everywhere, mostly to the range 42 to 68 mm/s.
- **Tolerance fitting smooths out most of the rounding error.** The median third derivative of the fitted path is an order of magnitude lower than that of the interpolating spline, the speed is mostly in the range 56 to 130 mm/s, and the terminal time drops from 2.697 s to 1.645 s, 39% less.
- **The fitted path still has large third derivatives at the valleys.** Near V1 to V5, where the contour bends most sharply, the third derivative of the fitted path rises locally to about the level of the interpolating spline, and the speed drops markedly there, to a minimum of about 35 mm/s. As a result, the fitted path is still 30% slower than the reference without rounding (1.265 s).

The figure below sweeps the tolerance from 0.5 µm to 100 µm:

<figure markdown="span">
  ![Left: terminal time versus tolerance; right: number of spans used by the fit versus tolerance](../assets/images/examples/polyline-fitting/tolerance.svg)
</figure>

- **With too small a tolerance, fitting is even slower than interpolation.** Tolerance fitting approximates the polyline, that is, the straight segments between adjacent points, not the original smooth curve. The polyline has a small corner at every point and deviates from the original curve between points; the deviation (the chord height) is about $c^2/(8R)$. In this example, the point spacing is $c\approx0.2\ \text{mm}$ and the radius of curvature is $R\approx5\ \text{mm}$, so the chord height is about 1 µm. With a tolerance of 2 µm or less, the fitted path can only hug the polyline and turns sharply at every corner. It uses more spans (1612 to 2030) than the polyline has segments (700), and the third-order trajectory takes 4.3 to 5.5 s, slower than with the interpolating spline.
- **At 5 µm, fitting is on par with the interpolating spline; from 10 µm up, it is clearly faster**: 39% less time at 20 µm and 46% less at 50 µm. Raising the tolerance further to 100 µm only lowers the time from 1.456 s to 1.446 s.
- **The second-order trajectory is hardly affected.** With a tolerance of 5 µm or more, the second-order trajectory takes 0.99 to 1.05 s, close to the 1.046 s of the interpolating spline. Rounding error mainly affects third-order problems.

## Choosing the tolerance { #tolerance }

**Lower bound: clearly larger than the error in the data.** This error includes the rounding error of the coordinates (0.5 µm in this example) and the chord height of the polyline itself (about 1 µm in this example). In this example, the tolerance has to reach about 10 µm before fitting clearly beats the interpolating spline. CAM software usually applies its own chord height tolerance when it outputs the points; count that in as well.

**Upper bound: the path deviation the process allows.** The tolerance bounds the per-axis deviation between the fitted path and the polyline at the same parameter, not the distance to the original curve, and not a distance in Cartesian space. The polyline itself already deviates from the original curve, so the fitted path can be farther from the original curve than the error bound in the construction report. In this example, at a tolerance of 20 µm the reported error bounds are 7.83 / 5.38 µm, while the fitted path deviates radially from the original contour by up to 9.1 µm; at tolerances of 5 µm and 50 µm, this deviation is 2.3 µm and 16.2 µm respectively.

Between these two bounds, a larger tolerance gives a smoother path and a shorter time, but with diminishing returns. In this example, 20 to 50 µm is a good choice.

**What to check after fitting:**

- The error bounds in the construction report are within the tolerance. If the tolerance cannot be met, construction fails with an error; it never returns a path that violates the tolerance.
- If the fit uses more spans than the polyline has segments, the tolerance is too small and the fitted path is following the corners.
- Compare the third-order terminal time with that of the interpolating spline, to confirm that fitting actually brings an improvement.

## Parameters you can adjust { #parameters }

| Parameter                              | Value in this example                          | Notes                                                                                                                                                                    |
| -------------------------------------- | ---------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Tolerance                              | 1, 5, 20, 50 µm                                | Step 4; can also be given per axis, see [Tolerance fitting](../guide/path.md#fitting)                                                                                    |
| Path parameter                         | Cumulative chord length, normalized to $[0,1]$ | Step 4; give it by chord length especially when the point spacing is uneven                                                                                              |
| Velocity, acceleration and jerk limits | 150 mm/s, 3000 mm/s², $10^5$ mm/s³             | Step 2                                                                                                                                                                   |
| Number of stations $N+1$               | 2801                                           | Step 2; must be denser than the data points. With more stations, the third-order terminal time rises slightly: the path fitted at 20 µm gives 1.696 s with 4201 stations |
| Number of linearizations               | 2                                              | Step 2; one or two more iterations change the results of this example by less than 2.5%                                                                                  |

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

The output is shown below. The results measured in all five languages are the same.

```text
701 points, polyline length 141.876 mm
interpolating:                                         TOPP2-RA t_f = 1.046 s, TOPP3-SOCP t_f = 2.697 s
fitting  1 um: 1846 spans, max error  0.38 /  0.31 um, TOPP2-RA t_f = 1.280 s, TOPP3-SOCP t_f = 4.794 s
fitting  5 um:  922 spans, max error  1.93 /  2.00 um, TOPP2-RA t_f = 1.053 s, TOPP3-SOCP t_f = 2.863 s
fitting 20 um:  412 spans, max error  7.83 /  5.38 um, TOPP2-RA t_f = 0.993 s, TOPP3-SOCP t_f = 1.645 s
fitting 50 um:  250 spans, max error  8.38 / 12.86 um, TOPP2-RA t_f = 0.996 s, TOPP3-SOCP t_f = 1.456 s
```

## Related pages { #related }

- [User Guide: Tolerance fitting](../guide/path.md#fitting): all the options of tolerance fitting.
- [Second Order vs. Third Order](second-vs-third.md): the number of linearizations for third-order problems, and the choice between TOPP3-SOCP and TOPP3-LP.
- [Planar Contour: Feedrate and Speed-Limit Zones](planar-contour.md): composite velocity constraints and speed-limit zones on an XY contour.
- [Third-Order Workflow](../guide/third-order.md): the complete steps for third-order problems.
