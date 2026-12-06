# Build a Path

COPP solves for "how fast to move along a given path", so you need to build the path $\boldsymbol{q}(s)$ beforehand. This page covers the four ways to build a path, their options, and the range of the path parameter $s$.

The solvers use only the derivatives of the path with respect to $s$ at the stations. Second-order problems (TOPP2, COPP2) use $\boldsymbol{q}'$ and $\boldsymbol{q}''$; third-order problems (TOPP3, COPP3) also need $\boldsymbol{q}'''$. All of the construction methods below can provide third derivatives, except for the one that provides derivatives only up to second order.

## Choose a construction method { #choose }

| What you have                                                    | Construction method                                      | Passes through every waypoint              |
| ---------------------------------------------------------------- | -------------------------------------------------------- | ------------------------------------------ |
| A few waypoints, each of which must be passed through            | [Interpolating spline through waypoints](#interpolating) | Yes                                        |
| A dense sequence of points, such as CAM output, teach-in or measurement data | [Tolerance fitting](#fitting)                | No, approximates them within the tolerance |
| An analytic expression $\boldsymbol{q}(s)$                       | [Automatic differentiation](#parametric)                 | —                                          |
| Code that directly computes $\boldsymbol{q}$ and its derivatives | [Provide the derivatives directly](#evaluator)           | —                                          |

!!! note "Interface stability"
    The interpolating spline through waypoints and tolerance fitting are currently unstable interfaces. When new algorithms are added later, their function names, parameters and options may change.

## Interpolating spline through waypoints { #interpolating }

`from_waypoints_interpolating` builds a spline that passes through all waypoints in order. The [Quickstart](../get-started/quickstart.md#topp2-step-1) uses it with its default settings. The waypoints are spread evenly over the parameter range: of $n$ waypoints, waypoint $k$ (counting from 0) sits at

$$
s=s_\text{min}+\frac{k}{n-1}\,(s_\text{max}-s_\text{min}).
$$

| Option                            | Default | Description                                                                                                                                    |
| --------------------------------- | ------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| Spline order                      | 5       | An odd number, at least 3: 3 gives a cubic spline ($\mathcal{C}^2$), 5 a quintic spline ($\mathcal{C}^4$) and 7 a seventh-degree spline ($\mathcal{C}^6$) |
| Parameter range                   | $[0,1]$ | Changes only the scale of $s$, not the shape of the path                                                                                       |
| Out-of-range behavior             | Error   | See [Parameter range and out-of-range values](#range)                                                                                          |
| Derivatives at the start and end  | All 0   | See [Derivatives at the endpoints](#endpoint-derivatives)                                                                                      |

The $\boldsymbol{q}'''$ of a cubic spline jumps at the waypoints, and so do the coefficients of the jerk constraints. For third-order problems, a quintic or seventh-degree spline is therefore recommended.

The example below reuses the 5 waypoints from the Quickstart and sets the parameter range to $[0,4]$, so that waypoint $P_k$ sits exactly at $s=k$. The other options keep their default values; they are written out to show the option names.

=== "Rust"

    ```rust
    use copp::path::{OutOfRangeMode, Path, SplineConfig};

    let config = SplineConfig {
        order: 5,
        s_min: 0.0,
        s_max: 4.0, // waypoint P_k sits at s = k
        out_of_range_mode: OutOfRangeMode::Error,
        start_state: None, // None: zero derivatives at s_min
        end_state: None,
        ..SplineConfig::default()
    };
    let path = Path::from_waypoints_interpolating(&waypoints, config)?;
    ```

=== "Python"

    ```python
    path = copp.Path.from_waypoints_interpolating(
        waypoints,
        order=5,
        s_min=0.0,
        s_max=4.0,             # waypoint P_k sits at s = k
        out_of_range="error",
        start_state=None,      # None: zero derivatives at s_min
        end_state=None,
    )
    ```

=== "Matlab"

    Matlab gives the parameter range in a single argument, `s_range`. Following the Matlab convention, waypoints are counted from 1, and waypoint $k$ sits at $s=k-1$.

    ```matlab
    path = copp.Path.from_waypoints_interpolating(waypoints, ...
        order=5, ...
        s_range=[0, 4], ...            % waypoint k sits at s = k - 1
        out_of_range_mode="error", ...
        start_state=[], ...            % []: zero derivatives at s_min
        end_state=[]);
    ```

=== "C++"

    `start_state` and `end_state` are `std::optional<copp::Matrix>`. The default, `std::nullopt`, means zero derivatives at both ends.

    ```cpp
    copp::SplineConfig config;
    config.order = 5;
    config.s_min = 0.0;
    config.s_max = 4.0; // waypoint P_k sits at s = k
    config.out_of_range = copp::OutOfRangeMode::Error;
    auto path = copp::Path::from_waypoints_interpolating(
        {{0.0, 0.0}, {0.2, 0.3}, {0.5, 0.35}, {0.7, 0.1}, {1.0, 0.2}}, config);
    ```

=== "C"

    The C example reuses the `CHECK` macro, constants such as `DIM` and `NUM_WAYPOINTS`, and the `waypoints` array from the [Quickstart](../get-started/quickstart.md#full-code). The first two arguments of `copp_path_default_options` are the parameter range. When `start_state` and `end_state` are left as empty matrices, the derivatives at both ends are 0.

    ```c
    struct CoppPathOptions path_options;
    CHECK(copp_path_default_options(0.0, 4.0, &path_options)); /* waypoint P_k sits at s = k */
    path_options.order = 5;
    path_options.out_of_range_mode = COPP_PATH_OUT_OF_RANGE_MODE_ERROR;
    CHECK(copp_path_from_waypoints_interpolating(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(waypoints, DIM, NUM_WAYPOINTS),
        path_options,
        &path));
    ```

Stretching the parameter range by a factor of 4 leaves the shape of the path unchanged and scales down the derivatives with respect to $s$ accordingly: in this example, $\boldsymbol{q}'$ becomes $1/4$ of what it was, and $\boldsymbol{q}''$ becomes $1/16$.

### Derivatives at the endpoints { #endpoint-derivatives }

By default, the derivatives of the spline with respect to $s$ are 0 at both ends ($\boldsymbol{q}'$ and $\boldsymbol{q}''$ for a quintic spline). Since $\dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s}$, the velocity of every axis at both ends is 0, however large $\dot{s}$ is. This is exactly the kind of path that a motion starting and ending at rest needs.

It also means that a path built with the default settings cannot pass through its endpoints with nonzero velocity.

### When waypoints are unevenly spaced { #uneven-spacing }

The interpolating spline currently supports only uniform parameterization: however far apart two adjacent waypoints are, the parameter interval between them is the same. When the spacing between waypoints varies widely, the spline tends to overshoot on the long segments. Take the default spline through $(0,0)$, $(0.02,0)$, $(1,0)$ and $(1,1)$ in order: its $x$ coordinate first backs up to about $-0.06$, then goes past 1 to about $1.07$, and its $y$ coordinate also dips to about $-0.22$, while the $x$ and $y$ of every waypoint lie within $[0,1]$.

In this case, you can first resample the waypoints so that they are roughly evenly spaced. Or switch to [tolerance fitting](#fitting), which lets you assign each waypoint a parameter by chord length.

## Tolerance fitting { #fitting }

`from_waypoints_fitting` joins adjacent waypoints into a polyline, then approximates the polyline within a given tolerance with a $\mathcal{C}^4$ continuous quintic B-spline. The fitted curve does not necessarily pass through the intermediate waypoints, but the start and end points stay unchanged.

Point sequences from CAM output, teach-in or measurement are often dense, and they carry noise and small sharp corners. An interpolating spline follows these details exactly, which makes $\boldsymbol{q}''$ and $\boldsymbol{q}'''$ large and the trajectory slow. Tolerance fitting smooths them out within the tolerance. For example, take 401 points on a semicircle of radius 0.2 m, add uniform noise of $\pm 0.2\ \text{mm}$ to each axis, limit each axis to $|\dot{q}_j|\le 0.5\ \text{m/s}$ and $|\ddot{q}_j|\le 2\ \text{m/s}^2$, and solve with TOPP2-RA on 2001 stations:

| Path                                | Terminal time $t_\text{f}$ |
| ----------------------------------- | -------------------------: |
| Interpolating spline                |                     6.53 s |
| Tolerance fitting, tolerance 1 mm   |                     1.39 s |
| Tolerance fitting, tolerance 0.1 mm |                     6.12 s |

The tolerance should be clearly larger than the noise in the data. When the tolerance is smaller than the noise, the fitted curve has to follow the noise as well, and there is almost no improvement.

| Option                 | Default                  | Description                                                                                                                                                                                                         |
| ---------------------- | ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Tolerance              | 0.001                    | The maximum absolute deviation of each axis from the polyline at the same parameter, in the same unit as that axis's data. You can give one value for all axes or one value per axis, in the same order as "Axes to fit" |
| Axes to fit            | All                      | Axes that are not selected are still interpolated with a quintic spline and pass through every waypoint                                                                                                            |
| Waypoint parameters    | Spread evenly on $[0,1]$ | Strictly increasing, one value per waypoint; the first and last values are the parameter range of the path. For unevenly spaced data, giving them by chord length is recommended                                    |
| Maximum subdivisions   | 20                       | The maximum number of rounds of adaptive knot subdivision during fitting                                                                                                                                             |
| Maximum segments       | 20000                    | The upper limit on the number of polynomial segments used by the axes being fitted                                                                                                                                  |
| Out-of-range behavior  | Error                    | See [Parameter range and out-of-range values](#range)                                                                                                                                                                |

The error is checked along the whole polyline, not only at the waypoints. If the tolerance is still not met once the maximum number of subdivisions or segments is used up, construction fails with an error; it never returns a path that violates the tolerance. The construction report gives the final number of segments and an upper bound on the error of each axis.

The example below takes 401 points on a semicircle, assigns each point a parameter by chord length, and fits them within a tolerance of 1 mm.

=== "Rust"

    `SmoothingTolerance::Uniform` uses the same tolerance for all axes; `SmoothingTolerance::PerAxis` gives one per axis. Axes are numbered from 0.

    ```rust
    use copp::path::{Path, SmoothingConfig, SmoothingTolerance};
    use nalgebra::DMatrix;

    let n = 401;
    let points = DMatrix::from_fn(2, n, |axis, k| {
        let theta = std::f64::consts::PI * k as f64 / (n - 1) as f64;
        if axis == 0 { 0.2 * theta.cos() } else { 0.2 * theta.sin() }
    });

    // Chord-length parameters, normalized to [0, 1]
    let mut chord = vec![0.0; n];
    for k in 1..n {
        chord[k] = chord[k - 1] + (points.column(k) - points.column(k - 1)).norm();
    }
    let total = chord[n - 1];
    chord.iter_mut().for_each(|c| *c /= total);

    let config = SmoothingConfig {
        tolerance: SmoothingTolerance::Uniform(1e-3),
        axes: None, // None: fit every axis
        parameters: Some(chord),
        ..SmoothingConfig::default()
    };
    let path = Path::from_waypoints_fitting(&points, config)?;
    if let Some(report) = path.smoothing_report() {
        println!("{} spans, error bounds {:?}", report.segments, report.max_errors);
    }
    ```

=== "Python"

    `tolerance` can be a single number or a per-axis array. Axes in `axes` are numbered from 0.

    ```python
    theta = np.linspace(0.0, np.pi, 401)
    points = np.column_stack([0.2 * np.cos(theta), 0.2 * np.sin(theta)])  # one point per row

    # Chord-length parameters, normalized to [0, 1]
    chord = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))))
    path = copp.Path.from_waypoints_fitting(
        points,
        tolerance=1e-3,
        axes=None,                  # None: fit every axis
        parameters=chord / chord[-1],
    )
    report = path.smoothing_report
    print(report.segments, report.max_errors)
    ```

=== "Matlab"

    `tolerance` can be a scalar or a per-axis vector. Axes in `axes` are numbered from 1.

    ```matlab
    theta = linspace(0, pi, 401);
    points = 0.2 * [cos(theta); sin(theta)];   % one point per column

    % Chord-length parameters, normalized to [0, 1]
    chord = [0, cumsum(vecnorm(diff(points, 1, 2)))];
    path = copp.Path.from_waypoints_fitting(points, ...
        tolerance=1e-3, ...
        axes=[], ...                   % []: fit every axis
        parameters=chord / chord(end));
    report = path.smoothing_report();
    disp(report.max_errors)
    ```

=== "C++"

    When `tolerance_per_axis` is not empty, it replaces `tolerance` and gives the tolerance per axis. Axes in `axes` are numbered from 0.

    ```cpp
    constexpr std::size_t n = 401;
    const double pi = 3.14159265358979323846;
    std::vector<double> data(2 * n); // column-major 2 x n: one point per column
    for (std::size_t k = 0; k < n; ++k)
    {
        const double theta = pi * static_cast<double>(k) / static_cast<double>(n - 1);
        data[2 * k] = 0.2 * std::cos(theta);
        data[2 * k + 1] = 0.2 * std::sin(theta);
    }

    // Chord-length parameters, normalized to [0, 1]
    std::vector<double> chord(n, 0.0);
    for (std::size_t k = 1; k < n; ++k)
    {
        chord[k] = chord[k - 1] + std::hypot(data[2 * k] - data[2 * k - 2], data[2 * k + 1] - data[2 * k - 1]);
    }
    const double total = chord.back();
    for (double &c : chord)
    {
        c /= total;
    }

    copp::Matrix points(2, n, data);
    copp::SmoothingConfig config;
    config.tolerance = 1.0e-3;
    config.parameters = chord;
    auto path = copp::Path::from_waypoints_fitting(points.view(), config);
    if (auto report = path.smoothing_report())
    {
        std::printf("%zu spans, error bounds %.2e %.2e\n",
                    report->segments, report->max_errors[0], report->max_errors[1]);
    }
    ```

=== "C"

    When `tolerance_per_axis` is not empty, it replaces `tolerance` and gives the tolerance per axis. Axes in `axes` are numbered from 0. The arrays in the construction report are allocated by the library; free them with `copp_smoothing_report_free` when you are done.

    ```c
    enum { NUM_POINTS = 401 };
    double points[2 * NUM_POINTS]; /* column-major 2 x NUM_POINTS: one point per column */
    double chord[NUM_POINTS];
    for (size_t k = 0; k < NUM_POINTS; ++k)
    {
        const double theta = 3.14159265358979323846 * (double)k / (double)(NUM_POINTS - 1);
        points[2 * k] = 0.2 * cos(theta);
        points[2 * k + 1] = 0.2 * sin(theta);
    }

    /* Chord-length parameters, normalized to [0, 1] */
    chord[0] = 0.0;
    for (size_t k = 1; k < NUM_POINTS; ++k)
    {
        chord[k] = chord[k - 1] + hypot(points[2 * k] - points[2 * k - 2], points[2 * k + 1] - points[2 * k - 1]);
    }
    const double total = chord[NUM_POINTS - 1];
    for (size_t k = 0; k < NUM_POINTS; ++k)
    {
        chord[k] /= total;
    }

    struct CoppSmoothingOptions fit_options;
    CHECK(copp_smoothing_default_options(&fit_options));
    fit_options.tolerance = 1e-3;
    fit_options.parameters = (struct CoppSliceF64){chord, NUM_POINTS};
    CHECK(copp_path_from_waypoints_fitting(
        COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(points, 2, NUM_POINTS), fit_options, &path));

    bool has_report = false;
    struct CoppSmoothingReport report = {0};
    CHECK(copp_path_smoothing_report(path, &has_report, &report));
    printf("%zu spans, error bounds %.2e %.2e\n",
           report.segments, report.max_errors.data[0], report.max_errors.data[1]);
    copp_smoothing_report_free(report);
    ```

The fitting error is the deviation at the same parameter, computed axis by axis. It is not converted to a distance in Cartesian space, and it does not involve kinematics. When the axes have different units (for example, mm for the first three axes and degrees for the last two), give the tolerance per axis.

## Automatic differentiation { #parametric }

When you have an analytic expression, you only need to write $\boldsymbol{q}(s)$; automatic differentiation computes the derivatives. The example below uses a semicircle of radius 0.2 m:

$$
\boldsymbol{q}(s)=0.2\begin{bmatrix}\cos\pi s\\ \sin\pi s\end{bmatrix},\qquad s\in[0,1].
$$

=== "Rust"

    The closure takes a `Jet3` and returns one `Jet3` per axis. A `Jet3` carries the function value together with the first three derivatives. It supports the four arithmetic operations (including those with `f64`) and `sin`, `cos`, `exp`, `ln`, `sqrt` and `powi`. Evaluation runs in parallel over the stations.

    ```rust
    use copp::path::{Jet3, Path, cos, sin};
    use std::f64::consts::PI;

    let path = Path::from_parametric(|s: Jet3| vec![0.2 * cos(PI * s), 0.2 * sin(PI * s)], 0.0, 1.0)?;
    ```

=== "Python"

    In Python, the derivatives are computed with SymPy, JAX, Autograd or CasADi. The corresponding package must be installed separately, for example with `pip install "copp-py[sympy]"`. The example below uses SymPy:

    ```python
    import sympy as sp

    s = sp.symbols("s")
    path = copp.Path.from_sympy(
        [0.2 * sp.cos(sp.pi * s), 0.2 * sp.sin(sp.pi * s)],
        symbol=s,
        s_min=0.0,
        s_max=1.0,
    )
    ```

    The other options are:

    - `copp.Path.from_jax(q_fn, s_min, s_max)`: `q_fn` is written with `jax.numpy`, and JAX's 64-bit mode must be enabled first;
    - `copp.Path.from_autograd(q_fn, s_min, s_max)`: `q_fn` is written with `autograd.numpy`;
    - `copp.Path.from_casadi(q_expr, symbol=s, s_min=..., s_max=...)`: `q_expr` is a CasADi `SX` or `MX` expression.

=== "Matlab"

    The function handle takes a `copp.Jet3` and returns a column vector. `copp.Jet3` supports the four arithmetic operations, powers, and `sin`, `cos`, `exp`, `log` and `sqrt`.

    ```matlab
    path = copp.Path.from_parametric(@(s) 0.2 * [cos(pi * s); sin(pi * s)], s_range=[0, 1]);
    ```

    You can also use a symbolic expression: `copp.Path.from_symbolic` needs the Symbolic Math Toolbox, and `copp.Path.from_casadi` needs CasADi.

    ```matlab
    syms s
    path = copp.Path.from_symbolic(0.2 * [cos(pi * s); sin(pi * s)], symbol=s, s_range=[0, 1]);
    ```

=== "C++"

    The callback takes a `copp::Jet3` and returns one `copp::Jet3` per axis. The four arithmetic operations are supported, as are `copp::sin`, `copp::cos`, `copp::exp`, `copp::log`, `copp::sqrt` and `copp::powi`.

    ```cpp
    const double pi = 3.14159265358979323846;
    auto path = copp::Path::from_parametric(
        [pi](copp::Jet3 s) {
            return std::vector<copp::Jet3>{0.2 * copp::cos(pi * s), 0.2 * copp::sin(pi * s)};
        },
        0.0,
        1.0);
    ```

=== "C"

    The callback takes a `CoppJet3` and writes one `CoppJet3` for each axis. `copp/path.h` provides functions such as `copp_add`, `copp_mul`, `copp_mul_f64`, `copp_sin` and `copp_cos`; write the formula with them and you get the derivatives. The callback is called serially for any one path.

    ```c
    static enum CoppStatus semicircle(void *user_data, size_t dim, struct CoppJet3 s, struct CoppJet3 *q)
    {
        (void)user_data;
        if (dim != 2 || q == NULL)
        {
            return COPP_STATUS_INVALID_ARGUMENT;
        }
        const struct CoppJet3 angle = copp_mul_f64(s, 3.14159265358979323846);
        q[0] = copp_mul_f64(copp_cos(angle), 0.2);
        q[1] = copp_mul_f64(copp_sin(angle), 0.2);
        return COPP_STATUS_OK;
    }

    /* ... */
    CHECK(copp_path_from_parametric(2, 0.0, 1.0, semicircle, NULL, &path));
    ```

## Provide the derivatives directly { #evaluator }

When you already have code that computes $\boldsymbol{q}$ and its derivatives (for example, a CAD kernel or formulas derived by hand), you can wrap it as a path. This comes in two levels:

- Second order: provide $\boldsymbol{q}$, $\boldsymbol{q}'$ and $\boldsymbol{q}''$. The path can be used only for second-order problems;
- Third order: also provide $\boldsymbol{q}'''$. The path can be used for both second-order and third-order problems.

The callback receives a batch of $s$ values at a time and writes the results for all samples, which reduces the number of cross-language calls. Again taking the semicircle as the example, the derivatives written out by hand are:

$$
\boldsymbol{q}'=0.2\pi\begin{bmatrix}-\sin\pi s\\ \cos\pi s\end{bmatrix},\quad
\boldsymbol{q}''=-0.2\pi^2\begin{bmatrix}\cos\pi s\\ \sin\pi s\end{bmatrix},\quad
\boldsymbol{q}'''=0.2\pi^3\begin{bmatrix}\sin\pi s\\ -\cos\pi s\end{bmatrix}.
$$

=== "Rust"

    Implement `PathEvaluator2nd`, and also `PathEvaluator3rd` when third derivatives are needed. Each output buffer is a column-major `dim`×`s.len()` matrix: axis `i` of sample `j` is at `i + j * dim`. On error, return `PathError::EvaluatorError`.

    ```rust
    use copp::diag::PathError;
    use copp::path::{Path, PathEvaluator2nd, PathEvaluator3rd};
    use std::f64::consts::PI;

    struct Semicircle {
        r: f64,
    }

    impl PathEvaluator2nd for Semicircle {
        fn dim(&self) -> usize {
            2
        }

        fn evaluate_up_to_2nd(
            &self,
            s: &[f64],
            q: &mut [f64],
            dq: &mut [f64],
            ddq: &mut [f64],
        ) -> Result<(), PathError> {
            let r = self.r;
            for (j, &sj) in s.iter().enumerate() {
                let (sn, c) = (PI * sj).sin_cos();
                q[2 * j] = r * c;
                q[2 * j + 1] = r * sn;
                dq[2 * j] = -r * PI * sn;
                dq[2 * j + 1] = r * PI * c;
                ddq[2 * j] = -r * PI * PI * c;
                ddq[2 * j + 1] = -r * PI * PI * sn;
            }
            Ok(())
        }
    }

    impl PathEvaluator3rd for Semicircle {
        fn evaluate_up_to_3rd(
            &self,
            s: &[f64],
            q: &mut [f64],
            dq: &mut [f64],
            ddq: &mut [f64],
            dddq: &mut [f64],
        ) -> Result<(), PathError> {
            self.evaluate_up_to_2nd(s, q, dq, ddq)?;
            let r = self.r;
            for (j, &sj) in s.iter().enumerate() {
                let (sn, c) = (PI * sj).sin_cos();
                dddq[2 * j] = r * PI.powi(3) * sn;
                dddq[2 * j + 1] = -r * PI.powi(3) * c;
            }
            Ok(())
        }
    }

    let path = Path::from_evaluator_3rd(Semicircle { r: 0.2 }, 0.0, 1.0)?;
    ```

=== "Python"

    The object needs a `dim` attribute and an `evaluate_up_to_3rd(s)` method. If you only solve second-order problems, implement `evaluate_up_to_2nd(s)` and use `from_evaluator_2nd` instead. `s` is a 1-D array, and each returned matrix is `(len(s), dim)` by default, that is, one sample per row. Exceptions raised in the callback propagate unchanged.

    ```python
    class Semicircle:
        dim = 2

        def __init__(self, r):
            self.r = r

        def evaluate_up_to_3rd(self, s):
            w = np.pi
            c, sn = np.cos(w * s), np.sin(w * s)
            q = self.r * np.column_stack([c, sn])  # shape (len(s), dim)
            dq = self.r * w * np.column_stack([-sn, c])
            ddq = -self.r * w**2 * np.column_stack([c, sn])
            dddq = self.r * w**3 * np.column_stack([sn, -c])
            return q, dq, ddq, dddq


    path = copp.Path.from_evaluator_3rd(Semicircle(0.2), 0.0, 1.0)
    ```

    If only `evaluate_up_to_3rd` is implemented, second-order evaluation also calls it and discards $\boldsymbol{q}'''$. If performance matters, you can implement `evaluate_up_to_2nd` as well.

=== "Matlab"

    The function handle `[q, dq, ddq, dddq] = f(s)` takes a 1×N row vector, and each output is a `dim`×N matrix. You can also pass an object that implements an `evaluate_up_to_3rd(s)` method. If you only solve second-order problems, use `from_evaluator_2nd`; the function then only needs to return the first three outputs.

    ```matlab
    r = 0.2;
    w = pi;
    f = @(s) deal(r * [cos(w * s); sin(w * s)], ...
                  r * w * [-sin(w * s); cos(w * s)], ...
                  -r * w^2 * [cos(w * s); sin(w * s)], ...
                  r * w^3 * [sin(w * s); -cos(w * s)]);
    path = copp.Path.from_evaluator_3rd(f, dim=2, s_range=[0, 1]);
    ```

=== "C++"

    The output parameters of the callback are `dim`×N `copp::MatrixRef`s, indexed as `(axis, sample)`. If you only solve second-order problems, use `from_evaluator_2nd`; the callback then has no `dddq` parameter. On error, throw `copp::Error` or another `std::exception`.

    ```cpp
    const double r = 0.2;
    const double w = 3.14159265358979323846;
    auto path = copp::Path::from_evaluator_3rd(
        2,
        0.0,
        1.0,
        [r, w](copp::Span<const double> s,
               copp::MatrixRef q,
               copp::MatrixRef dq,
               copp::MatrixRef ddq,
               copp::MatrixRef dddq) {
            for (std::size_t j = 0; j < s.size(); ++j)
            {
                const double c = std::cos(w * s[j]), sn = std::sin(w * s[j]);
                q(0, j) = r * c;
                q(1, j) = r * sn;
                dq(0, j) = -r * w * sn;
                dq(1, j) = r * w * c;
                ddq(0, j) = -r * w * w * c;
                ddq(1, j) = -r * w * w * sn;
                dddq(0, j) = r * w * w * w * sn;
                dddq(1, j) = -r * w * w * w * c;
            }
        });
    ```

=== "C"

    The callback writes column-major `dim`×`n` matrices: axis `i` of sample `j` is at `i + j * dim`. The fourth argument of `copp_path_from_evaluator_3rd` is an optional second-order callback; if you pass `NULL`, second-order evaluation also calls the third-order callback. The callback and `user_data` must stay valid until `copp_path_free` is called. On error, return a status code other than `COPP_STATUS_OK`.

    ```c
    static enum CoppStatus semicircle_3rd(void *user_data,
                                          size_t dim,
                                          size_t n,
                                          const double *s,
                                          double *q,
                                          double *dq,
                                          double *ddq,
                                          double *dddq)
    {
        const double r = *(const double *)user_data;
        const double w = 3.14159265358979323846;
        for (size_t j = 0; j < n; ++j)
        {
            const double c = cos(w * s[j]), sn = sin(w * s[j]);
            q[0 + j * dim] = r * c;
            q[1 + j * dim] = r * sn;
            dq[0 + j * dim] = -r * w * sn;
            dq[1 + j * dim] = r * w * c;
            ddq[0 + j * dim] = -r * w * w * c;
            ddq[1 + j * dim] = -r * w * w * sn;
            dddq[0 + j * dim] = r * w * w * w * sn;
            dddq[1 + j * dim] = -r * w * w * w * c;
        }
        return COPP_STATUS_OK;
    }

    /* ... */
    static double radius = 0.2; /* must outlive the path */
    CHECK(copp_path_from_evaluator_3rd(2, 0.0, 1.0, NULL, semicircle_3rd, &radius, &path));
    ```

A path that provides derivatives only up to second order cannot be used for third-order problems: sampling third derivatives from it reports an "unsupported derivative order" error.

## Evaluate points on the path { #evaluate }

The path object provides three evaluation functions. Each of them takes a set of $s$ values:

| Function             | Returns                                                                          |
| -------------------- | -------------------------------------------------------------------------------- |
| `evaluate_q`         | $\boldsymbol{q}$                                                                 |
| `evaluate_up_to_2nd` | $\boldsymbol{q}$, $\boldsymbol{q}'$, $\boldsymbol{q}''$                          |
| `evaluate_up_to_3rd` | $\boldsymbol{q}$, $\boldsymbol{q}'$, $\boldsymbol{q}''$, $\boldsymbol{q}'''$     |

The derivatives returned are all derivatives with respect to $s$, not velocity and acceleration. For how to convert them to time derivatives, see [Output at the Control Period](output-sampling.md).

=== "Rust"

    The result is a `PathDerivatives`. Each matrix is `dim`×N, one sample per column; derivatives that were not requested are `None`.

    ```rust
    let out = path.evaluate_up_to_2nd(&[0.0, 0.5, 1.0])?;
    let q = out.q; // DIM x 3
    let dq = out.dq.expect("first derivative requested"); // q'(s)
    let ddq = out.ddq.expect("second derivative requested"); // q''(s)
    ```

=== "Python"

    The result is a `PathDerivatives`. The layout of its matrices matches the `layout` used when the path was built, `(N, dim)` by default, that is, one sample per row; derivatives that were not requested are `None`.

    ```python
    out = path.evaluate_up_to_2nd([0.0, 0.5, 1.0])
    q, dq, ddq = out.q, out.dq, out.ddq  # each of shape (3, dim)
    ```

=== "Matlab"

    Each output is a `dim`×N matrix. `evaluate_q` returns $\boldsymbol{q}$ directly. Functions such as `evaluate_up_to_2nd` can return each derivative as a separate output; if you take only one output, you get a struct with fields such as `q`, `dq` and `ddq`.

    ```matlab
    [q, dq, ddq] = path.evaluate_up_to_2nd([0, 0.5, 1]);   % each dim x 3
    ```

=== "C++"

    The result is a `copp::PathDerivatives`: `q` is a `dim`×N `copp::Matrix`, and `dq`, `ddq` and `dddq` are `std::optional<copp::Matrix>`.

    ```cpp
    const std::vector<double> s{0.0, 0.5, 1.0};
    auto out = path.evaluate_up_to_2nd(s);
    double q_axis0_at_mid = out.q(0, 1);
    double dq_axis0_at_mid = out.dq.value()(0, 1);
    ```

=== "C"

    The C interface has no separate `evaluate_q`; use `copp_path_evaluate_up_to_2nd`. The returned matrices are column-major and allocated by the library; free them when you are done.

    ```c
    double s_eval[3] = {0.0, 0.5, 1.0};
    struct CoppMatrixF64 q = {0}, dq = {0}, ddq = {0};
    CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s_eval, 3}, &q, &dq, &ddq));
    /* axis j of sample i: q.data[j + i * q.rows] */
    double dq_axis0_at_mid = dq.data[0 + 1 * dq.rows];
    copp_matrix_f64_free(ddq);
    copp_matrix_f64_free(dq);
    copp_matrix_f64_free(q);
    ```

## Parameter range and out-of-range values { #range }

Every path has a parameter range $[s_\text{min},s_\text{max}]$, and the stations must lie within it. The stations usually cover the whole range. You can also take just part of it, to plan only that portion of the path.

When you evaluate outside the range:

- By default, an error is reported. A value beyond an endpoint by less than $10^{-12}$ is treated as the endpoint, so that floating-point rounding does not cause false errors;
- For the interpolating spline through waypoints and tolerance fitting, you can set the out-of-range behavior to clamp: an out-of-range $s$ is evaluated at the nearest endpoint. Clamping can hide problems such as wrongly written stations, so keeping the default is generally recommended;
- Paths built with automatic differentiation or from directly provided derivatives always report an error.

=== "Rust"

    ```rust
    let (s_min, s_max) = path.s_range();
    ```

    The out-of-range behavior is set by `out_of_range_mode` in `SplineConfig` or `SmoothingConfig`, as `OutOfRangeMode::Error` or `OutOfRangeMode::Clamp`.

=== "Python"

    ```python
    s_min, s_max = path.s_range
    ```

    The out-of-range behavior is set by the `out_of_range` argument of the constructor, as `"error"` or `"clamp"`. You can also use `copp.OutOfRangeMode.ERROR` and `copp.OutOfRangeMode.CLAMP`.

=== "Matlab"

    ```matlab
    range = path.s_range;   % [s_min, s_max]
    ```

    The out-of-range behavior is set by the `out_of_range_mode` argument of the constructor, as `"error"` or `"clamp"`.

=== "C++"

    ```cpp
    auto [s_min, s_max] = path.s_range(); // std::pair<double, double>
    ```

    The out-of-range behavior is set by `out_of_range` in `SplineConfig` or `SmoothingConfig`, as `copp::OutOfRangeMode::Error` or `copp::OutOfRangeMode::Clamp`.

=== "C"

    ```c
    double s_min = 0.0, s_max = 0.0;
    CHECK(copp_path_s_range(path, &s_min, &s_max));
    ```

    The out-of-range behavior is set by `out_of_range_mode` in `CoppPathOptions` or `CoppSmoothingOptions`, as `COPP_PATH_OUT_OF_RANGE_MODE_ERROR` or `COPP_PATH_OUT_OF_RANGE_MODE_CLAMP`.
