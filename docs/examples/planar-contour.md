# Planar Contour: Feedrate and Speed-Limit Zones

An XY stage travels once around a five-lobe contour. Besides the axis velocity, acceleration and jerk constraints, the feedrate (the magnitude of the combined XY velocity) must not exceed 150 mm/s, and one stretch of the contour has a speed limit of 50 mm/s. The axis constraints are set through the standard interface. There is no dedicated interface for the feedrate constraint, so this example writes it as an upper bound on $a=\dot{s}^2$ and adds it through the low-level first-order constraint interface.

Solving, time reconstruction and interpolation output are written as in the [Quickstart](../get-started/quickstart.md), so the steps below only touch on them briefly; the complete program is in [Full code](#full-code).

## Problem setup { #setup }

The contour is given in polar coordinates, in mm:

$$
r(\theta)=R\,(1+\varepsilon\cos 5\theta),\qquad \theta=2\pi s,\qquad
\boldsymbol{q}(s)=\begin{bmatrix}r\cos\theta\\ r\sin\theta\end{bmatrix},\qquad s\in[0,1],
$$

where $R=40\ \text{mm}$ and $\varepsilon=0.25$; the contour is about 332 mm long. The stage starts at rest at $(50,0)$, travels once counterclockwise and stops back at the starting point.

<figure markdown="span">
  ![Five-lobe contour; the stretch with s between 0.55 and 0.70 is the speed-limit zone](../assets/images/examples/planar-contour/contour.svg)
</figure>

| Constraint              | Value                                                                                                                       |
| ----------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| Axis velocity           | $\lvert\dot{q}_j\rvert\le 120\ \text{mm/s}$                                                                                 |
| Axis acceleration       | $\lvert\ddot{q}_j\rvert\le 1500\ \text{mm/s}^2$                                                                             |
| Axis jerk (third order) | $\lvert\dddot{q}_j\rvert\le 30000\ \text{mm/s}^3$                                                                           |
| Feedrate                | $\lVert\dot{\boldsymbol{q}}\rVert\le F(s)$: $F=50$ mm/s in the speed-limit zone $s\in[0.55,\,0.70]$, $F=150$ mm/s elsewhere |

The axis velocity limit of 120 mm/s is lower than the feedrate limit of 150 mm/s: where the contour runs along a coordinate axis, that axis reaches its velocity limit first; where it runs diagonally, the feedrate reaches its limit first. COPP does not prescribe units; it only requires all quantities to use consistent units. This example uses mm and s throughout.

## Writing the feedrate constraint { #feed-limit }

Since $\dot{\boldsymbol{q}}=\boldsymbol{q}'(s)\,\dot{s}$, the feedrate is $\lVert\dot{\boldsymbol{q}}\rVert=\lVert\boldsymbol{q}'(s)\rVert\,\dot{s}$, so

$$
\lVert\boldsymbol{q}'(s)\rVert\,\dot{s}\le F(s)
\quad\Longleftrightarrow\quad
a=\dot{s}^2\le \frac{F(s)^2}{\lVert\boldsymbol{q}'(s)\rVert^2}.
$$

The right-hand side depends only on the path and can be computed in advance at every station, so this is an upper bound on $a$, that is, a **first-order constraint**. The first-order constraint function of the low-level interface (see [Step 3](#step-3) for each language) accepts such an upper bound at every station and keeps the smaller of it and the existing bound. The speed-limit zone needs no special treatment: $F(s)$ simply equals 50 on a run of stations.

!!! tip "Other constraints of this kind"
    Any constraint that involves only $\dot{s}$ can be written as a first-order constraint in the same way. A constraint that involves $\ddot{s}$ must be written as a linear inequality in $a$ and $b$ and added through the second-order interface `add_constraint_2nd`. An example is the tangential acceleration

    $$
    \frac{\mathrm{d}}{\mathrm{d}t}\lVert\dot{\boldsymbol{q}}\rVert
    =\frac{\boldsymbol{q}'\cdot\boldsymbol{q}''}{\lVert\boldsymbol{q}'\rVert}\,a+\lVert\boldsymbol{q}'\rVert\,b .
    $$

    For the interfaces of each kind of constraint, see [Set Constraints](../guide/constraints.md).

## Step 1: Build the path from a parametric equation { #step-1 }

`from_parametric` takes a function of $s$. The argument $s$ is passed in as a `Jet3`, which carries the value together with the first three derivatives with respect to $s$. You therefore only write $\boldsymbol{q}(s)$ with ordinary formulas, and COPP obtains $\boldsymbol{q}'$, $\boldsymbol{q}''$ and $\boldsymbol{q}'''$ without any derivatives worked out by hand.

=== "Rust"

    Use the `Jet3` versions of `sin` and `cos` from `copp::path`: `use copp::path::{Jet3, Path, cos, sin};`.

    ```rust
    const RADIUS: f64 = 40.0;
    const EPS: f64 = 0.25;
    const LOBES: f64 = 5.0;
    let path = Path::from_parametric(
        |s: Jet3| {
            let theta = 2.0 * PI * s;
            let r = RADIUS * (1.0 + EPS * cos(LOBES * theta));
            vec![r * cos(theta), r * sin(theta)]
        },
        0.0,
        1.0,
    )?;
    ```

=== "Python"

    The Python interface has no `Jet3`. Write the expressions with SymPy, and `from_sympy` differentiates them symbolically. This requires SymPy: `python -m pip install "copp-py[sympy]"`.

    ```python
    radius, eps, lobes = 40.0, 0.25, 5
    u = sp.symbols("s")
    theta = 2 * sp.pi * u
    r = radius * (1 + eps * sp.cos(lobes * theta))
    path = copp.Path.from_sympy([r * sp.cos(theta), r * sp.sin(theta)], symbol=u)
    ```

=== "Matlab"

    The function passed to `from_parametric` receives `s` as a `copp.Jet3` object, for which `sin`, `cos` and the four arithmetic operations are overloaded. Put the function at the end of the script.

    ```matlab
    path = copp.Path.from_parametric(@contour, s_range=[0, 1]);

    function q = contour(s)
        % s is a copp.Jet3: ordinary formulas also give dq/ds, d2q/ds2 and d3q/ds3.
        radius = 40;   % mm
        theta = 2 * pi * s;
        r = radius * (1 + 0.25 * cos(5 * theta));
        q = [r * cos(theta); r * sin(theta)];
    end
    ```

=== "C++"

    ```cpp
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kRadius = 40.0; // mm
    constexpr double kEps = 0.25;
    constexpr double kLobes = 5.0;

    auto path = copp::Path::from_parametric(
        [](copp::Jet3 s) {
            const copp::Jet3 theta = 2.0 * kPi * s;
            const copp::Jet3 r = kRadius * (1.0 + kEps * copp::cos(kLobes * theta));
            return std::vector<copp::Jet3>{r * copp::cos(theta), r * copp::sin(theta)};
        },
        0.0,
        1.0);
    ```

=== "C"

    The callback computes the `CoppJet3` values with the inline functions of `copp/path.h`, such as `copp_mul` and `copp_cos`.

    ```c
    static const double PI = 3.14159265358979323846;
    static const double RADIUS = 40.0; /* mm */
    static const double EPS = 0.25;
    static const double LOBES = 5.0;

    /* q(s) of the five-lobe contour, written with the Jet3 helpers of copp/path.h. */
    static enum CoppStatus contour(void *user_data, size_t dim, struct CoppJet3 s, struct CoppJet3 *q)
    {
        (void)user_data;
        if (dim != DIM || q == NULL)
        {
            return COPP_STATUS_INVALID_ARGUMENT;
        }
        struct CoppJet3 theta = copp_mul_f64(s, 2.0 * PI);
        struct CoppJet3 r = copp_mul_f64(
            copp_add_f64(copp_mul_f64(copp_cos(copp_mul_f64(theta, LOBES)), EPS), 1.0), RADIUS);
        q[0] = copp_mul(r, copp_cos(theta));
        q[1] = copp_mul(r, copp_sin(theta));
        return COPP_STATUS_OK;
    }

    CHECK(copp_path_from_parametric(DIM, 0.0, 1.0, contour, NULL, &path));
    ```

## Step 2: Discretize and set the axis constraints { #step-2 }

This is the same as [Step 2](../get-started/quickstart.md#topp2-step-2) and [Step 3](../get-started/quickstart.md#topp2-step-3) of the Quickstart: take 1001 evenly spaced stations on $[0,1]$, store the path derivatives at the stations in `Robot`, then set the axis velocity and acceleration constraints.

The stations are computed as $s_k=k/N$ rather than with `linspace`. The next step decides whether a station is in the speed-limit zone by checking whether $s_k$ lies in $[0.55,\,0.70]$. Computed this way, $s_{550}$ and $s_{700}$ are exactly 0.55 and 0.70, so every language marks out exactly the same speed-limit zone.

## Step 3: Add the feedrate constraint { #step-3 }

First compute $\boldsymbol{q}'(s_k)$ at each station, then use the formula above to compute the upper bound on $a$ at each station, and add these bounds as one first-order constraint row.

=== "Rust"

    ```rust
    let in_slow_zone = |sk: f64| (0.55..=0.70).contains(&sk);
    let dq = path.evaluate_up_to_2nd(&s)?.dq.unwrap(); // shape (DIM, n)
    let dq_norm2: Vec<f64> = (0..n).map(|k| dq.column(k).norm_squared()).collect();
    let amax_feed: Vec<f64> = (0..n)
        .map(|k| {
            let feed_max: f64 = if in_slow_zone(s[k]) { 50.0 } else { 150.0 }; // mm/s
            feed_max.powi(2) / dq_norm2[k]
        })
        .collect();
    robot.constraints.with_constraint_1order(amax_feed.as_slice(), 0)?;
    ```

=== "Python"

    The argument of `add_constraint_1st` is a two-dimensional array with one row per station and one column per constraint row. Here there is only one constraint row, so the shape is `(n, 1)`.

    ```python
    slow = (s >= 0.55) & (s <= 0.70)
    feed_max = np.where(slow, 50.0, 150.0)  # mm/s
    dq = path.evaluate_up_to_2nd(s).dq  # shape (n, dim)
    dq_norm2 = np.sum(dq**2, axis=1)
    robot.constraints.add_constraint_1st((feed_max**2 / dq_norm2)[:, None], 0)
    ```

=== "Matlab"

    Pass the bounds as a **row vector**, one column per station. A column vector would be read as 1001 constraint rows at a single station.

    ```matlab
    slow = s >= 0.55 & s <= 0.70;
    feed_max = 150 * ones(n, 1);   % mm/s
    feed_max(slow) = 50;
    [~, dq] = path.evaluate_up_to_2nd(s);   % dim x n
    dq_norm2 = sum(dq.^2, 1).';
    % A row vector: one column per station (a column vector would be read as n rows at one station).
    robot.add_raw_constraint_1st((feed_max.^2 ./ dq_norm2).');
    ```

=== "C++"

    ```cpp
    bool in_slow_zone(double s) { return s >= 0.55 && s <= 0.70; }

    const copp::Matrix dq = path.evaluate_up_to_2nd(s).dq.value(); // dim x n
    std::vector<double> dq_norm2(n), amax_feed(n);
    for (std::size_t k = 0; k < n; ++k)
    {
        dq_norm2[k] = dq(0, k) * dq(0, k) + dq(1, k) * dq(1, k);
        const double feed_max = in_slow_zone(s[k]) ? 50.0 : 150.0; // mm/s
        amax_feed[k] = feed_max * feed_max / dq_norm2[k];
    }
    robot.constraints().add_constraint_1st(amax_feed, 0);
    ```

=== "C"

    `COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(amax_feed, 1, NUM_S)` views the array as a matrix with 1 row and `NUM_S` columns: one column per station.

    ```c
    static bool in_slow_zone(double s) { return s >= 0.55 && s <= 0.70; }

    CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s, NUM_S}, &q_s, &dq_s, &ddq_s));
    for (size_t k = 0; k < NUM_S; ++k)
    {
        /* dq_s is column-major DIM x NUM_S: axis j of station k is dq_s.data[j + k * DIM]. */
        const double dx = dq_s.data[0 + k * DIM], dy = dq_s.data[1 + k * DIM];
        dq_norm2[k] = dx * dx + dy * dy;
        const double feed_max = in_slow_zone(s[k]) ? 50.0 : 150.0; /* mm/s */
        amax_feed[k] = feed_max * feed_max / dq_norm2[k];
    }
    CHECK(copp_add_raw_constraint_1st(robot, 0, COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(amax_feed, 1, NUM_S)));
    ```

## Step 4: Solve for the second- and third-order trajectories { #step-4 }

First, TOPP2-RA gives the second-order trajectory, which takes $t_\text{f}=3.387\ \text{s}$. Then add the axis jerk constraints, linearize around the TOPP2-RA result as the reference profile and solve TOPP3-SOCP; linearize once more around the first solution as the reference profile and solve again. This gives the third-order trajectory, which takes $t_\text{f}=3.485\ \text{s}$ (3.490 s after the first solve; further iterations leave the result unchanged). The code is written as in [Second-order trajectory: TOPP2-RA](../get-started/quickstart.md#topp2) and [Third-order trajectory: TOPP3-SOCP](../get-started/quickstart.md#third-order) in the Quickstart.

## Step 5: Check the constraints { #step-5 }

`exceed_topp2` and `exceed_topp3` check all constraints stored in `Robot`, including the feedrate constraint added in Step 3. All three results for the third-order trajectory are 0. For the second-order trajectory, the violation of the second-order constraints is $1.5\times10^{-5}\ \text{mm/s}^2$, which, against the 1500 mm/s² limit, is only floating-point rounding.

At the end, the full code also computes the feedrate $\lVert\boldsymbol{q}'(s_k)\rVert\sqrt{a_k}$ directly at the stations: the maximum is 150.00 mm/s, and the maximum inside the speed-limit zone is 50.00 mm/s.

## Results { #results }

The upper plot shows the feedrate obtained by differencing the 1 ms interpolation sequence. The lower plot marks which constraints are active at each point of the third-order trajectory (above 98% of the limit).

<figure markdown="span">
  ![Feedrate versus the path parameter, and the active constraints on the third-order trajectory](../assets/images/examples/planar-contour/feed.svg)
</figure>

- **Outside the speed-limit zone, the feedrate reaches 150 mm/s only on a few stretches**; in most places the axis constraints are active. Where the contour tangent is close to a coordinate axis, that axis reaches its velocity limit of 120 mm/s first. At the five indentations the curvature is high, and the axis acceleration and jerk constraints hold the feedrate down to 80 to 90 mm/s. On the third-order trajectory, at least one constraint is active at about 89% of the interpolation instants, which is characteristic of a time-optimal solution.
- **The third-order trajectory starts to slow down before it enters the speed-limit zone**, reaching exactly 50 mm/s at $s=0.55$, and speeds up again after it leaves the zone. It takes 0.098 s (about 2.9%) longer than the second-order trajectory, and in return its acceleration is continuous.
- **Inside the speed-limit zone the feedrate stays at 50 mm/s**, but the $\ddot{s}$ of the third-order trajectory oscillates between adjacent stations, and the axis jerks oscillate with it, with an amplitude below 60% of the limit. This is common in time-optimal solutions when a first-order constraint is active. If you do not want it, use a general convex objective instead; see [General Convex Objectives](../guide/convex-objective.md).

!!! note "Feedrate between stations"
    Constraints are imposed only at the stations. Estimated by differencing the 1 ms interpolation sequence, the maximum feedrate inside the speed-limit zone is 50.13 mm/s, 0.26% above 50 mm/s, and it occurs between stations. With the stations refined to 2001, this excess drops to 0.035%, and the third-order trajectory takes 3.496 s. If the limit must never be exceeded, use more stations or leave a little margin on the speed limit; for the reason, see [Constraints between stations](../formulation/discretization.md#between-grid).

## Parameters you can adjust { #parameters }

| Parameter                            | Value in this example                  | Notes                                                                                                                                                          |
| ------------------------------------ | -------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Feedrate limit                       | 150 mm/s                               | Change `feed_max`                                                                                                                                              |
| Speed-limit zone                     | 50 mm/s for $s\in[0.55,\,0.70]$        | There can be several zones with different values, as long as $F(s_k)$ is given at every station; $F(s)$ can also change gradually to avoid abrupt deceleration |
| Number of stations $N+1$             | 1001                                   | More stations give a smaller excess between stations but take longer to compute; see the note above                                                            |
| Number of third-order linearizations | 2                                      | Converged after the 2nd in this example                                                                                                                        |
| Contour shape                        | $R=40$ mm, $\varepsilon=0.25$, 5 lobes | Change the formula in Step 1                                                                                                                                   |

The path parameter $s$ is not arc length: how long the stretch $s\in[0.55,\,0.70]$ is on the contour depends on $\lVert\boldsymbol{q}'\rVert$. If the speed-limit zone is defined by position, for example "the part with $y<-20$ mm", check at each station whether $\boldsymbol{q}(s_k)$ lies inside the region, and set $F(s_k)$ accordingly.

## Full code { #full-code }

??? example "Full code"

    === "Rust"

        `Cargo.toml` needs:

        ```toml
        [dependencies]
        copp = "0.2.3"
        ```

        ```rust
        use std::f64::consts::PI;

        use copp::InterpolationMode;
        use copp::diag::CoppError;
        use copp::path::{Jet3, Path, cos, sin};
        use copp::robot::Robot;
        use copp::solver::topp2_ra::{ReachSet2OptionsBuilder, Topp2ProblemBuilder, s_to_t_topp2, topp2_ra};
        use copp::solver::topp3_socp::{
            ClarabelOptionsBuilder, LinearizationModeTopp3, Topp3ProblemBuilder, s_to_t_topp3,
            t_to_s_topp3, topp3_socp,
        };

        fn main() -> Result<(), CoppError> {
            // Step 1: five-lobe contour r = R (1 + eps cos(5 theta)), theta = 2 pi s (mm)
            const RADIUS: f64 = 40.0;
            const EPS: f64 = 0.25;
            const LOBES: f64 = 5.0;
            let path = Path::from_parametric(
                |s: Jet3| {
                    let theta = 2.0 * PI * s;
                    let r = RADIUS * (1.0 + EPS * cos(LOBES * theta));
                    vec![r * cos(theta), r * sin(theta)]
                },
                0.0,
                1.0,
            )?;

            // Step 2: stations, path derivatives, axis velocity and acceleration limits
            const DIM: usize = 2;
            let n = 1001;
            let s: Vec<f64> = (0..n).map(|k| k as f64 / (n - 1) as f64).collect();
            let mut robot = Robot::with_capacity(DIM, n);
            robot.with_s(s.as_slice())?.with_q_from_path_3rd(&path, 0, n)?;
            let vel_max = vec![120.0; DIM]; // mm/s
            let vel_min = vec![-120.0; DIM];
            let acc_max = vec![1500.0; DIM]; // mm/s^2
            let acc_min = vec![-1500.0; DIM];
            robot
                .with_axial_velocity((vel_max.as_slice(), n), (vel_min.as_slice(), n), 0)?
                .with_axial_acceleration((acc_max.as_slice(), n), (acc_min.as_slice(), n), 0)?;

            // Step 3: feed limit |q'(s)| * sdot <= F(s), i.e. a <= F(s)^2 / |q'(s)|^2
            let in_slow_zone = |sk: f64| (0.55..=0.70).contains(&sk);
            let dq = path.evaluate_up_to_2nd(&s)?.dq.unwrap(); // shape (DIM, n)
            let dq_norm2: Vec<f64> = (0..n).map(|k| dq.column(k).norm_squared()).collect();
            let amax_feed: Vec<f64> = (0..n)
                .map(|k| {
                    let feed_max: f64 = if in_slow_zone(s[k]) { 50.0 } else { 150.0 }; // mm/s
                    feed_max.powi(2) / dq_norm2[k]
                })
                .collect();
            robot.constraints.with_constraint_1order(amax_feed.as_slice(), 0)?;

            // Step 4: TOPP2-RA, at rest at both ends
            let a_ra = {
                let problem = Topp2ProblemBuilder::new(&robot, (0, n - 1), (0.0, 0.0)).build()?;
                let options = ReachSet2OptionsBuilder::new().build()?;
                topp2_ra(&problem, &options)?
            };
            let (t_final, _t_s) = s_to_t_topp2(&s, &a_ra, 0.0)?;
            let (e1, e2) = robot.constraints.exceed_topp2(0, &a_ra);
            println!("TOPP2-RA: t_f = {t_final:.3} s, exceed = ({e1:.1e}, {e2:.1e})");

            // Step 5: add jerk limits, then TOPP3-SOCP with two linearizations
            let jerk_max = vec![30000.0; DIM]; // mm/s^3
            let jerk_min = vec![-30000.0; DIM];
            robot.with_axial_jerk((jerk_max.as_slice(), n), (jerk_min.as_slice(), n), 0)?;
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

            // Step 6: 1 ms samples q(t_i) and checks
            let dt = 1e-3;
            let (t_final3, t_s3) = s_to_t_topp3(&s, profile.as_parts(), 0.0)?;
            let s_t3 = t_to_s_topp3(
                &s,
                profile.as_parts(),
                &t_s3,
                InterpolationMode::UniformTimeGrid(0.0, dt, true),
            )?;
            let q_t3 = path.evaluate_q(&s_t3)?.q; // shape (DIM, s_t3.len())
            let (e1, e2, e3) =
                robot.constraints.exceed_topp3(0, &profile.a, &profile.b, profile.num_stationary);
            println!(
                "TOPP3-SOCP: t_f = {t_final3:.3} s, {} samples, exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})",
                q_t3.ncols()
            );
            let (mut feed_peak, mut feed_peak_slow) = (0.0_f64, 0.0_f64);
            for k in 0..n {
                let feed = (dq_norm2[k] * profile.a[k].max(0.0)).sqrt(); // |q'(s_k)| * sdot(s_k)
                feed_peak = feed_peak.max(feed);
                if in_slow_zone(s[k]) {
                    feed_peak_slow = feed_peak_slow.max(feed);
                }
            }
            println!("feed: max {feed_peak:.2} mm/s, max in slow zone {feed_peak_slow:.2} mm/s");
            Ok(())
        }
        ```

    === "Python"

        Besides `copp-py`, you also need SymPy: `python -m pip install "copp-py[sympy]"`.

        ```python
        import numpy as np
        import sympy as sp
        import copp_py as copp

        # Step 1: five-lobe contour r = R (1 + eps cos(5 theta)), theta = 2 pi s (mm)
        radius, eps, lobes = 40.0, 0.25, 5
        u = sp.symbols("s")
        theta = 2 * sp.pi * u
        r = radius * (1 + eps * sp.cos(lobes * theta))
        path = copp.Path.from_sympy([r * sp.cos(theta), r * sp.sin(theta)], symbol=u)

        # Step 2: stations, path derivatives, axis velocity and acceleration limits
        dim, n = 2, 1001
        s = np.arange(n) / (n - 1)
        robot = copp.Robot(dim, capacity=n)
        robot.append_s(s)
        robot.set_q_from_path_3rd(path, 0, n)
        vel_max = np.array([120.0, 120.0])  # mm/s
        acc_max = np.array([1500.0, 1500.0])  # mm/s^2
        robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
        robot.add_acceleration_limits(acc_max, -acc_max, start_idx_s=0, length=n)

        # Step 3: feed limit |q'(s)| * sdot <= F(s), i.e. a <= F(s)^2 / |q'(s)|^2
        slow = (s >= 0.55) & (s <= 0.70)
        feed_max = np.where(slow, 50.0, 150.0)  # mm/s
        dq = path.evaluate_up_to_2nd(s).dq  # shape (n, dim)
        dq_norm2 = np.sum(dq**2, axis=1)
        robot.constraints.add_constraint_1st((feed_max**2 / dq_norm2)[:, None], 0)

        # Step 4: TOPP2-RA, at rest at both ends
        problem = copp.solver.topp2_ra.Problem(
            robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(0.0, 0.0)
        )
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
        t_final, t_s = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
        e1, e2 = robot.constraints.exceed_topp2(a_ra)
        print(f"TOPP2-RA: t_f = {t_final:.3f} s, exceed = ({e1:.1e}, {e2:.1e})")

        # Step 5: add jerk limits, then TOPP3-SOCP with two linearizations
        jerk_max = np.array([30000.0, 30000.0])  # mm/s^3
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

        # Step 6: 1 ms samples q(t_i) and checks
        dt = 1.0e-3
        t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, dt, t0=0.0, include_final=True)
        q_t3 = path.evaluate_q(s_t3).q
        e1, e2, e3 = robot.constraints.exceed_topp3(profile)
        print(f"TOPP3-SOCP: t_f = {t_final3:.3f} s, {len(s_t3)} samples, "
              f"exceed = ({e1:.1e}, {e2:.1e}, {e3:.1e})")
        feed = np.sqrt(dq_norm2 * np.maximum(profile.a, 0.0))  # |q'(s_k)| * sdot(s_k)
        print(f"feed: max {feed.max():.2f} mm/s, max in slow zone {feed[slow].max():.2f} mm/s")
        ```

    === "Matlab"

        ```matlab
        % Step 1: five-lobe contour r = R (1 + eps cos(5 theta)), theta = 2 pi s (mm)
        path = copp.Path.from_parametric(@contour, s_range=[0, 1]);

        % Step 2: stations, path derivatives, axis velocity and acceleration limits
        dim = 2;
        n = 1001;
        s = (0:n-1).' / (n - 1);
        robot = copp.Robot(dim, Capacity=n);
        robot.append_s(s);
        robot.set_q_from_path_3rd(path);
        vel_max = [120; 120];     % mm/s
        acc_max = [1500; 1500];   % mm/s^2
        robot.add_velocity_limits(vel_max, -vel_max);
        robot.add_acceleration_limits(acc_max, -acc_max);

        % Step 3: feed limit |q'(s)| * sdot <= F(s), i.e. a <= F(s)^2 / |q'(s)|^2
        slow = s >= 0.55 & s <= 0.70;
        feed_max = 150 * ones(n, 1);   % mm/s
        feed_max(slow) = 50;
        [~, dq] = path.evaluate_up_to_2nd(s);   % dim x n
        dq_norm2 = sum(dq.^2, 1).';
        % A row vector: one column per station (a column vector would be read as n rows at one station).
        robot.add_raw_constraint_1st((feed_max.^2 ./ dq_norm2).');

        % Step 4: TOPP2-RA, at rest at both ends (indices are 1-based)
        problem = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[0, 0]);
        a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options());
        [t_final, t_s] = copp.interpolation.s_to_t_topp2(s, a_ra);
        [e1, e2] = robot.exceed_topp2(a_ra);
        fprintf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", t_final, e1, e2);

        % Step 5: add jerk limits, then TOPP3-SOCP with two linearizations
        jerk_max = [30000; 30000];   % mm/s^3
        robot.add_jerk_limits(jerk_max, -jerk_max);
        options = copp.solver.topp3_socp.Options();   % allow_almost_solved defaults to true
        problem = copp.solver.topp3_socp.Problem(robot, a_ra, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0]);
        profile = copp.solver.topp3_socp.solve(problem, options);
        problem = copp.solver.topp3_socp.Problem(robot, profile.a, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], ...
            b_linearization=profile.b);
        profile = copp.solver.topp3_socp.solve(problem, options);

        % Step 6: 1 ms samples q(t_i) and checks
        dt = 1e-3;
        [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
        s_t3 = copp.interpolation.t_to_s_topp3(s, profile, t_s3, dt=dt, include_final=true);
        q_t3 = path.evaluate_q(s_t3);   % dim x numel(s_t3)
        [e1, e2, e3] = robot.exceed_topp3(profile);
        fprintf("TOPP3-SOCP: t_f = %.3f s, %d samples, exceed = (%.1e, %.1e, %.1e)\n", ...
            t_final3, numel(s_t3), e1, e2, e3);
        feed = sqrt(dq_norm2 .* max(profile.a(:), 0));   % |q'(s_k)| * sdot(s_k)
        fprintf("feed: max %.2f mm/s, max in slow zone %.2f mm/s\n", max(feed), max(feed(slow)));

        function q = contour(s)
            % s is a copp.Jet3: ordinary formulas also give dq/ds, d2q/ds2 and d3q/ds3.
            radius = 40;   % mm
            theta = 2 * pi * s;
            r = radius * (1 + 0.25 * cos(5 * theta));
            q = [r * cos(theta); r * sin(theta)];
        end
        ```

    === "C++"

        ```cpp
        #include <algorithm>
        #include <cmath>
        #include <cstdio>
        #include <vector>

        #include <copp/copp.hpp>

        constexpr double kPi = 3.14159265358979323846;
        constexpr double kRadius = 40.0; // mm
        constexpr double kEps = 0.25;
        constexpr double kLobes = 5.0;

        bool in_slow_zone(double s) { return s >= 0.55 && s <= 0.70; }

        int main()
        {
            // Step 1: five-lobe contour r = R (1 + eps cos(5 theta)), theta = 2 pi s (mm)
            auto path = copp::Path::from_parametric(
                [](copp::Jet3 s) {
                    const copp::Jet3 theta = 2.0 * kPi * s;
                    const copp::Jet3 r = kRadius * (1.0 + kEps * copp::cos(kLobes * theta));
                    return std::vector<copp::Jet3>{r * copp::cos(theta), r * copp::sin(theta)};
                },
                0.0,
                1.0);

            // Step 2: stations, path derivatives, axis velocity and acceleration limits
            constexpr std::size_t dim = 2;
            constexpr std::size_t n = 1001;
            std::vector<double> s(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                s[k] = static_cast<double>(k) / static_cast<double>(n - 1);
            }
            copp::Robot robot(dim, n);
            robot.append_s(s).set_q_from_path_3rd(path, 0, n);
            const std::vector<double> vel_max(dim, 120.0), vel_min(dim, -120.0);     // mm/s
            const std::vector<double> acc_max(dim, 1500.0), acc_min(dim, -1500.0);   // mm/s^2
            robot.add_velocity_limits(vel_max, vel_min, 0, n)
                .add_acceleration_limits(acc_max, acc_min, 0, n);

            // Step 3: feed limit |q'(s)| * sdot <= F(s), i.e. a <= F(s)^2 / |q'(s)|^2
            const copp::Matrix dq = path.evaluate_up_to_2nd(s).dq.value(); // dim x n
            std::vector<double> dq_norm2(n), amax_feed(n);
            for (std::size_t k = 0; k < n; ++k)
            {
                dq_norm2[k] = dq(0, k) * dq(0, k) + dq(1, k) * dq(1, k);
                const double feed_max = in_slow_zone(s[k]) ? 50.0 : 150.0; // mm/s
                amax_feed[k] = feed_max * feed_max / dq_norm2[k];
            }
            robot.constraints().add_constraint_1st(amax_feed, 0);

            // Step 4: TOPP2-RA, at rest at both ends
            namespace topp2 = copp::solver::topp2_ra;
            topp2::Problem problem{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{0.0, 0.0}};
            auto a_ra = topp2::solve(problem);
            auto time = copp::interpolation::s_to_t_topp2(s, a_ra, 0.0);
            auto exceed = robot.constraints().exceed_topp2(a_ra);
            std::printf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", time.t_final, exceed[0], exceed[1]);

            // Step 5: add jerk limits, then TOPP3-SOCP with two linearizations
            const std::vector<double> jerk_max(dim, 30000.0), jerk_min(dim, -30000.0); // mm/s^3
            robot.add_jerk_limits(jerk_max, jerk_min, 0, n);
            copp::clarabel::Options options;
            options.allow_almost_solved = true;
            const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
            copp::solver::topp3::Problem problem3{robot.constraints(), a_ra, 0, boundary};
            auto profile = copp::solver::topp3_socp::solve(problem3, options);
            copp::solver::topp3::Problem refined{robot.constraints(), profile.a, 0, boundary, 1, 1.0e-10, profile.b};
            profile = copp::solver::topp3_socp::solve(refined, options);

            // Step 6: 1 ms samples q(t_i) and checks
            const double dt = 1.0e-3;
            auto time3 = copp::interpolation::s_to_t_topp3(s, profile, 0.0);
            auto s_t3 = copp::interpolation::t_to_s_topp3_uniform(s, profile, time3.t_s, dt);
            auto q_t3 = path.evaluate_q(s_t3).q; // dim x s_t3.size()
            auto exceed3 = robot.constraints().exceed_topp3(profile);
            std::printf("TOPP3-SOCP: t_f = %.3f s, %zu samples, exceed = (%.1e, %.1e, %.1e)\n",
                        time3.t_final, s_t3.size(), exceed3[0], exceed3[1], exceed3[2]);
            double feed_peak = 0.0, feed_peak_slow = 0.0;
            for (std::size_t k = 0; k < n; ++k)
            {
                const double feed = std::sqrt(dq_norm2[k] * std::max(profile.a[k], 0.0)); // |q'(s_k)| * sdot(s_k)
                feed_peak = std::max(feed_peak, feed);
                if (in_slow_zone(s[k]))
                {
                    feed_peak_slow = std::max(feed_peak_slow, feed);
                }
            }
            std::printf("feed: max %.2f mm/s, max in slow zone %.2f mm/s\n", feed_peak, feed_peak_slow);
            (void)q_t3;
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
            NUM_S = 1001
        };

        static const double PI = 3.14159265358979323846;
        static const double RADIUS = 40.0; /* mm */
        static const double EPS = 0.25;
        static const double LOBES = 5.0;

        /* q(s) of the five-lobe contour, written with the Jet3 helpers of copp/path.h. */
        static enum CoppStatus contour(void *user_data, size_t dim, struct CoppJet3 s, struct CoppJet3 *q)
        {
            (void)user_data;
            if (dim != DIM || q == NULL)
            {
                return COPP_STATUS_INVALID_ARGUMENT;
            }
            struct CoppJet3 theta = copp_mul_f64(s, 2.0 * PI);
            struct CoppJet3 r = copp_mul_f64(
                copp_add_f64(copp_mul_f64(copp_cos(copp_mul_f64(theta, LOBES)), EPS), 1.0), RADIUS);
            q[0] = copp_mul(r, copp_cos(theta));
            q[1] = copp_mul(r, copp_sin(theta));
            return COPP_STATUS_OK;
        }

        static bool in_slow_zone(double s) { return s >= 0.55 && s <= 0.70; }

        int main(void)
        {
            int rc = 1;
            struct CoppPath *path = NULL;
            struct CoppRobot *robot = NULL;
            struct CoppVecF64 a_ra = {0}, t_s = {0}, t_s3 = {0}, s_t3 = {0};
            struct CoppMatrixF64 q_s = {0}, dq_s = {0}, ddq_s = {0};
            struct CoppMatrixF64 q_t3 = {0}, dq_t3 = {0}, ddq_t3 = {0};
            struct CoppProfile3rd profile = {0}, next = {0};
            double s[NUM_S], dq_norm2[NUM_S], amax_feed[NUM_S];

            /* Step 1: five-lobe contour r = R (1 + eps cos(5 theta)), theta = 2 pi s (mm) */
            CHECK(copp_path_from_parametric(DIM, 0.0, 1.0, contour, NULL, &path));

            /* Step 2: stations, path derivatives, axis velocity and acceleration limits */
            for (size_t k = 0; k < NUM_S; ++k)
            {
                s[k] = (double)k / (double)(NUM_S - 1);
            }
            CHECK(copp_robot_create(DIM, NUM_S, &robot));
            CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
            CHECK(copp_robot_sample_path_3rd(robot, path, 0, NUM_S));
            const double vel_max[DIM] = {120.0, 120.0}, vel_min[DIM] = {-120.0, -120.0};     /* mm/s */
            const double acc_max[DIM] = {1500.0, 1500.0}, acc_min[DIM] = {-1500.0, -1500.0}; /* mm/s^2 */
            CHECK(copp_add_axial_velocity_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
            CHECK(copp_add_axial_acceleration_limits(
                robot, 0, NUM_S, (struct CoppSliceF64){acc_max, DIM}, (struct CoppSliceF64){acc_min, DIM}));

            /* Step 3: feed limit |q'(s)| * sdot <= F(s), i.e. a <= F(s)^2 / |q'(s)|^2 */
            CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s, NUM_S}, &q_s, &dq_s, &ddq_s));
            for (size_t k = 0; k < NUM_S; ++k)
            {
                /* dq_s is column-major DIM x NUM_S: axis j of station k is dq_s.data[j + k * DIM]. */
                const double dx = dq_s.data[0 + k * DIM], dy = dq_s.data[1 + k * DIM];
                dq_norm2[k] = dx * dx + dy * dy;
                const double feed_max = in_slow_zone(s[k]) ? 50.0 : 150.0; /* mm/s */
                amax_feed[k] = feed_max * feed_max / dq_norm2[k];
            }
            CHECK(copp_add_raw_constraint_1st(robot, 0, COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(amax_feed, 1, NUM_S)));

            /* Step 4: TOPP2-RA, at rest at both ends */
            struct Topp2RaOptions ra_options;
            CHECK(topp2_ra_default_options(&ra_options));
            struct Topp2Problem problem = {robot, 0, NUM_S - 1, 0.0, 0.0};
            CHECK(topp2_ra(problem, ra_options, &a_ra));
            double t_final = 0.0, e1 = 0.0, e2 = 0.0, e3 = 0.0;
            CHECK(copp_s_to_t_2nd((struct CoppSliceF64){s, NUM_S},
                                  (struct CoppSliceF64){a_ra.data, a_ra.len},
                                  0.0,
                                  &t_final,
                                  &t_s));
            CHECK(copp_robot_exceed_topp2(robot, 0, (struct CoppSliceF64){a_ra.data, a_ra.len}, &e1, &e2));
            printf("TOPP2-RA: t_f = %.3f s, exceed = (%.1e, %.1e)\n", t_final, e1, e2);

            /* Step 5: add jerk limits, then TOPP3-SOCP with two linearizations */
            const double jerk_max[DIM] = {30000.0, 30000.0}, jerk_min[DIM] = {-30000.0, -30000.0}; /* mm/s^3 */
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

            /* Step 6: 1 ms samples q(t_i) and checks */
            const double dt = 1.0e-3;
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
                path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q_t3, &dq_t3, &ddq_t3));
            CHECK(copp_robot_exceed_topp3(robot,
                                          0,
                                          (struct CoppSliceF64){profile.a.data, profile.a.len},
                                          (struct CoppSliceF64){profile.b.data, profile.b.len},
                                          profile.num_stationary_start,
                                          profile.num_stationary_end,
                                          &e1,
                                          &e2,
                                          &e3));
            printf("TOPP3-SOCP: t_f = %.3f s, %zu samples, exceed = (%.1e, %.1e, %.1e)\n",
                   t_final3, s_t3.len, e1, e2, e3);
            double feed_peak = 0.0, feed_peak_slow = 0.0;
            for (size_t k = 0; k < NUM_S; ++k)
            {
                const double a_k = profile.a.data[k] > 0.0 ? profile.a.data[k] : 0.0;
                const double feed = sqrt(dq_norm2[k] * a_k); /* |q'(s_k)| * sdot(s_k) */
                feed_peak = feed > feed_peak ? feed : feed_peak;
                if (in_slow_zone(s[k]) && feed > feed_peak_slow)
                {
                    feed_peak_slow = feed;
                }
            }
            printf("feed: max %.2f mm/s, max in slow zone %.2f mm/s\n", feed_peak, feed_peak_slow);
            rc = 0;

        cleanup:
            copp_matrix_f64_free(ddq_t3);
            copp_matrix_f64_free(dq_t3);
            copp_matrix_f64_free(q_t3);
            copp_vec_f64_free(s_t3);
            copp_vec_f64_free(t_s3);
            copp_profile_3rd_free(next);
            copp_profile_3rd_free(profile);
            copp_vec_f64_free(t_s);
            copp_vec_f64_free(a_ra);
            copp_matrix_f64_free(ddq_s);
            copp_matrix_f64_free(dq_s);
            copp_matrix_f64_free(q_s);
            copp_robot_free(robot);
            copp_path_free(path);
            return rc;
        }
        ```

Running it prints the following (measured in all five languages; the values are identical, the print format may differ slightly):

```text
TOPP2-RA: t_f = 3.387 s, exceed = (0.0e+00, 1.5e-05)
TOPP3-SOCP: t_f = 3.485 s, 3486 samples, exceed = (-0.0e+00, 0.0e+00, 0.0e+00)
feed: max 150.00 mm/s, max in slow zone 50.00 mm/s
```

## Related pages { #related }

- [Set Constraints](../guide/constraints.md): the interfaces for each kind of constraint, including the low-level first-, second- and third-order constraints.
- [Third-Order Workflow](../guide/third-order.md): linearization, the number of iterations and the choice of reference profile.
- [Verify Results](../guide/verify.md): `exceed_topp2`, `exceed_topp3` and checks between stations.
- [Output at the Control Period](../guide/output-sampling.md): position, velocity and acceleration output at the interpolation period.
