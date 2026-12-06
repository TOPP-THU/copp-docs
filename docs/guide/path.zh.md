# 构造路径

COPP 求解的是“沿一条给定的路径走多快”，所以路径 $\boldsymbol{q}(s)$ 要事先构造好。本页介绍构造路径的四种方式、它们的选项，以及路径参数 $s$ 的范围。

求解器只用到路径在离散点上对 $s$ 的导数：二阶问题（TOPP2、COPP2）用到 $\boldsymbol{q}'$、$\boldsymbol{q}''$，三阶问题（TOPP3、COPP3）还要用到 $\boldsymbol{q}'''$。下面的构造方式中，除了只提供到二阶导数的一种，都能给出三阶导数。

## 选择构造方式 { #choose }

| 手上的数据                               | 构造方式                       | 是否经过每个路径点 |
| ---------------------------------------- | ------------------------------ | ------------------ |
| 少量路径点，每个都必须经过               | [路径点插值样条](#interpolating) | 是                 |
| 密集的点列，如 CAM 输出、示教或测量数据 | [容差拟合](#fitting)           | 否，在容差内逼近   |
| 解析表达式 $\boldsymbol{q}(s)$           | [自动微分](#parametric)        | —                  |
| 能直接算出 $\boldsymbol{q}$ 及其各阶导数的代码 | [直接提供导数](#evaluator)     | —                  |

!!! note "接口稳定性"
    路径点插值样条和容差拟合目前是不稳定接口，以后加入新的算法时，函数名、参数和选项可能调整。

## 路径点插值样条 { #interpolating }

`from_waypoints_interpolating` 构造一条依次经过全部路径点的样条，[快速上手](../get-started/quickstart.md#topp2-step-1)用的就是它的默认设置。路径点在参数范围内均匀分布：$n$ 个路径点中的第 $k$ 个（从 0 数起）位于

$$
s=s_\text{min}+\frac{k}{n-1}\,(s_\text{max}-s_\text{min}).
$$

| 选项               | 默认值      | 说明                                                                                     |
| ------------------ | ----------- | ---------------------------------------------------------------------------------------- |
| 样条阶次           | 5           | 不小于 3 的奇数。3 为三次样条（$\mathcal{C}^2$），5 为五次样条（$\mathcal{C}^4$），7 为七次样条（$\mathcal{C}^6$） |
| 参数范围           | $[0,1]$     | 只改变 $s$ 的刻度，不改变路径形状                                                        |
| 越界行为           | 报错        | 见[参数范围与越界](#range)                                                               |
| 起点、终点的导数   | 全为 0      | 见[端点处的导数](#endpoint-derivatives)                                                  |

三次样条的 $\boldsymbol{q}'''$ 在路径点处跳变，加加速度约束的系数也随之跳变，所以三阶问题建议用五次或七次样条。

下面的例子沿用快速上手的 5 个路径点，把参数范围设为 $[0,4]$，使路径点 $P_k$ 恰好位于 $s=k$。其余选项都取默认值，写出来是为了展示选项的名字。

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

    Matlab 用 `s_range` 一次给出参数范围。路径点按 Matlab 习惯从 1 数起，第 $k$ 个路径点位于 $s=k-1$。

    ```matlab
    path = copp.Path.from_waypoints_interpolating(waypoints, ...
        order=5, ...
        s_range=[0, 4], ...            % waypoint k sits at s = k - 1
        out_of_range_mode="error", ...
        start_state=[], ...            % []: zero derivatives at s_min
        end_state=[]);
    ```

=== "C++"

    `start_state`、`end_state` 是 `std::optional<copp::Matrix>`，默认的 `std::nullopt` 表示两端导数为 0。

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

    C 示例沿用[快速上手](../get-started/quickstart.md#full-code)中的 `CHECK` 宏、`DIM`、`NUM_WAYPOINTS` 等常量和 `waypoints` 数组。`copp_path_default_options` 的前两个参数就是参数范围；`start_state`、`end_state` 保持为空矩阵时，两端导数为 0。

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

参数范围放大 4 倍后，路径形状不变，对 $s$ 的导数按比例缩小：本例 $\boldsymbol{q}'$ 变为原来的 $1/4$，$\boldsymbol{q}''$ 变为原来的 $1/16$。

### 端点处的导数 { #endpoint-derivatives }

默认情况下，样条在两端对 $s$ 的导数为 0（五次样条是 $\boldsymbol{q}'$ 和 $\boldsymbol{q}''$）。由于 $\dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s}$，无论 $\dot{s}$ 取多大，各轴在两端的速度都是 0。起止都静止的运动正需要这样的路径。

这也意味着，用默认设置构造的路径不能以非零速度经过端点。

### 路径点间距不均匀时 { #uneven-spacing }

插值样条目前只支持均匀参数化：不论相邻路径点相距多远，它们之间的参数间隔都相同。路径点间距相差悬殊时，样条在长段上容易过冲。例如依次经过 $(0,0)$、$(0.02,0)$、$(1,0)$、$(1,1)$ 的默认样条，$x$ 坐标会先退到约 $-0.06$，再越过 1 到达约 $1.07$；$y$ 坐标也会下探到约 $-0.22$，而所有路径点的 $x$、$y$ 都在 $[0,1]$ 之内。

遇到这种情况，可以先对路径点重新采样，使间距大致均匀；或者改用[容差拟合](#fitting)，它允许按弦长给每个路径点指定参数。

## 容差拟合 { #fitting }

`from_waypoints_fitting` 把相邻路径点连成折线，再用一条 $\mathcal{C}^4$ 连续的五次 B 样条在给定容差内逼近这条折线。拟合曲线不一定经过中间的路径点，但起点和终点保持不变。

CAM 输出、示教或测量得到的点列往往很密，还带有噪声和细小的折角。插值样条会把这些细节原样跟上，使 $\boldsymbol{q}''$、$\boldsymbol{q}'''$ 很大，轨迹也就很慢。容差拟合则在容差范围内把它们抹平。例如在半径 0.2 m 的半圆上取 401 个点，各轴加上 $\pm 0.2\ \text{mm}$ 的均匀噪声，限制各轴 $|\dot{q}_j|\le 0.5\ \text{m/s}$、$|\ddot{q}_j|\le 2\ \text{m/s}^2$，在 2001 个离散点上用 TOPP2-RA 求解：

| 路径                        | 终端时间 $t_\text{f}$ |
| --------------------------- | --------------------: |
| 插值样条                    |                6.53 s |
| 容差拟合，容差 1 mm         |                1.39 s |
| 容差拟合，容差 0.1 mm       |                6.12 s |

容差应当明显大于数据中的噪声。容差小于噪声时，拟合曲线同样要跟着噪声走，几乎得不到改善。

| 选项             | 默认值               | 说明                                                                                                   |
| ---------------- | -------------------- | ------------------------------------------------------------------------------------------------------ |
| 容差             | 0.001                | 各轴在同一参数处偏离折线的最大绝对值，单位与该轴的数据相同。可以对所有轴给一个值，也可以逐轴给出，顺序与“参与拟合的轴”一致 |
| 参与拟合的轴     | 全部                 | 未选中的轴仍用五次样条插值，经过每个路径点                                                             |
| 路径点的参数     | 在 $[0,1]$ 上均匀分布 | 严格递增，每个路径点一个值，首尾两个值就是路径的参数范围。间距不均匀的数据建议按弦长给出               |
| 最大细分次数     | 20                   | 拟合时自适应细分节点的最大轮数                                                                         |
| 最大段数         | 20000                | 参与拟合的轴所用多项式段数的上限                                                                       |
| 越界行为         | 报错                 | 见[参数范围与越界](#range)                                                                             |

误差按整条折线核查，而不只是在路径点处核查。细分次数或段数用完仍达不到容差时，构造失败并报错，不会返回不满足容差的路径。构造报告给出最终的段数和各轴误差的上界。

下面的例子在半圆上取 401 个点，按弦长给出各点的参数，在 1 mm 的容差内拟合。

=== "Rust"

    `SmoothingTolerance::Uniform` 对所有轴用同一个容差，`SmoothingTolerance::PerAxis` 逐轴给出。轴的编号从 0 开始。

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

    `tolerance` 可以是一个数，也可以是逐轴的数组。`axes` 中轴的编号从 0 开始。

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

    `tolerance` 可以是标量，也可以是逐轴的向量。`axes` 中轴的编号从 1 开始。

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

    `tolerance_per_axis` 非空时代替 `tolerance` 逐轴给出容差。`axes` 中轴的编号从 0 开始。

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

    `tolerance_per_axis` 非空时代替 `tolerance` 逐轴给出容差。`axes` 中轴的编号从 0 开始。构造报告中的数组由库分配，用完要用 `copp_smoothing_report_free` 释放。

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

拟合的误差指同一参数处、逐轴计算的偏差，没有换算成笛卡尔空间的距离，也不涉及运动学。各轴单位不同时（例如前三轴是 mm，后两轴是度），请逐轴给出容差。

## 自动微分 { #parametric }

有解析表达式时，只需写出 $\boldsymbol{q}(s)$，各阶导数由自动微分算出。下面用半径 0.2 m 的半圆为例：

$$
\boldsymbol{q}(s)=0.2\begin{bmatrix}\cos\pi s\\ \sin\pi s\end{bmatrix},\qquad s\in[0,1].
$$

=== "Rust"

    闭包接收一个 `Jet3`，返回每个轴的 `Jet3`。`Jet3` 同时记录函数值和前三阶导数，支持四则运算（包括与 `f64` 的运算）以及 `sin`、`cos`、`exp`、`ln`、`sqrt`、`powi`。求值时按离散点并行计算。

    ```rust
    use copp::path::{Jet3, Path, cos, sin};
    use std::f64::consts::PI;

    let path = Path::from_parametric(|s: Jet3| vec![0.2 * cos(PI * s), 0.2 * sin(PI * s)], 0.0, 1.0)?;
    ```

=== "Python"

    Python 借助 SymPy、JAX、Autograd 或 CasADi 求导，相应的包需要另外安装，例如 `pip install "copp-py[sympy]"`。下面用 SymPy：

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

    其他几种写法：

    - `copp.Path.from_jax(q_fn, s_min, s_max)`：`q_fn` 用 `jax.numpy` 写成，需要先打开 JAX 的 64 位模式；
    - `copp.Path.from_autograd(q_fn, s_min, s_max)`：`q_fn` 用 `autograd.numpy` 写成；
    - `copp.Path.from_casadi(q_expr, symbol=s, s_min=..., s_max=...)`：`q_expr` 是 CasADi 的 `SX` 或 `MX` 表达式。

=== "Matlab"

    函数句柄接收一个 `copp.Jet3`，返回列向量。`copp.Jet3` 支持四则运算、乘方和 `sin`、`cos`、`exp`、`log`、`sqrt`。

    ```matlab
    path = copp.Path.from_parametric(@(s) 0.2 * [cos(pi * s); sin(pi * s)], s_range=[0, 1]);
    ```

    也可以用符号表达式：`copp.Path.from_symbolic` 需要 Symbolic Math Toolbox，`copp.Path.from_casadi` 需要 CasADi。

    ```matlab
    syms s
    path = copp.Path.from_symbolic(0.2 * [cos(pi * s); sin(pi * s)], symbol=s, s_range=[0, 1]);
    ```

=== "C++"

    回调接收一个 `copp::Jet3`，返回每个轴的 `copp::Jet3`。支持四则运算以及 `copp::sin`、`copp::cos`、`copp::exp`、`copp::log`、`copp::sqrt`、`copp::powi`。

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

    回调接收一个 `CoppJet3`，为每个轴写入一个 `CoppJet3`。`copp/path.h` 提供 `copp_add`、`copp_mul`、`copp_mul_f64`、`copp_sin`、`copp_cos` 等函数，用它们写公式即可得到导数。对同一条路径的回调调用是串行的。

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

## 直接提供导数 { #evaluator }

已有能算出 $\boldsymbol{q}$ 及其导数的代码时（例如 CAD 内核，或者手工推导的公式），可以把它包装成路径。这种方式分两级：

- 二阶：提供 $\boldsymbol{q}$、$\boldsymbol{q}'$、$\boldsymbol{q}''$，只能用于二阶问题；
- 三阶：再提供 $\boldsymbol{q}'''$，二阶、三阶问题都能用。

回调一次接收一批 $s$，写出所有采样点的结果，以减少跨语言调用的次数。仍以半圆为例，手工写出各阶导数：

$$
\boldsymbol{q}'=0.2\pi\begin{bmatrix}-\sin\pi s\\ \cos\pi s\end{bmatrix},\quad
\boldsymbol{q}''=-0.2\pi^2\begin{bmatrix}\cos\pi s\\ \sin\pi s\end{bmatrix},\quad
\boldsymbol{q}'''=0.2\pi^3\begin{bmatrix}\sin\pi s\\ -\cos\pi s\end{bmatrix}.
$$

=== "Rust"

    实现 `PathEvaluator2nd`，需要三阶导数时再实现 `PathEvaluator3rd`。输出缓冲区是按列存储的 `dim`×`s.len()` 矩阵，第 `j` 个采样点第 `i` 个轴位于 `i + j * dim`。出错时返回 `PathError::EvaluatorError`。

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

    对象需要有 `dim` 属性和 `evaluate_up_to_3rd(s)` 方法；只做二阶问题时，实现 `evaluate_up_to_2nd(s)` 并改用 `from_evaluator_2nd`。`s` 是一维数组，返回的每个矩阵默认是 `(len(s), dim)`，即每行一个采样点。回调中抛出的异常会原样传出。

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

    只实现了 `evaluate_up_to_3rd` 时，二阶求值也会调用它并丢弃 $\boldsymbol{q}'''$；对性能敏感时，可以再实现 `evaluate_up_to_2nd`。

=== "Matlab"

    函数句柄 `[q, dq, ddq, dddq] = f(s)` 接收 1×N 的行向量，每个输出是 `dim`×N 矩阵。也可以传入实现了 `evaluate_up_to_3rd(s)` 方法的对象；只做二阶问题时，用 `from_evaluator_2nd`，函数只需返回前三个输出。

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

    回调的输出参数是 `dim`×N 的 `copp::MatrixRef`，按 `(轴, 采样点)` 访问。只做二阶问题时用 `from_evaluator_2nd`，回调少一个 `dddq` 参数。出错时抛出 `copp::Error` 或其他 `std::exception`。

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

    回调写出按列存储的 `dim`×`n` 矩阵，第 `j` 个采样点第 `i` 个轴位于 `i + j * dim`。`copp_path_from_evaluator_3rd` 的第 4 个参数是可选的二阶回调，传 `NULL` 时二阶求值也调用三阶回调。回调和 `user_data` 在 `copp_path_free` 之前必须一直有效；出错时返回非 `COPP_STATUS_OK` 的状态码。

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

只提供二阶导数的路径不能用于三阶问题：对它采样三阶导数会报“不支持的导数阶次”错误。

## 计算路径上的点 { #evaluate }

路径对象提供三个求值函数，参数都是一组 $s$：

| 函数                 | 返回                                                                 |
| -------------------- | -------------------------------------------------------------------- |
| `evaluate_q`         | $\boldsymbol{q}$                                                     |
| `evaluate_up_to_2nd` | $\boldsymbol{q}$、$\boldsymbol{q}'$、$\boldsymbol{q}''$              |
| `evaluate_up_to_3rd` | $\boldsymbol{q}$、$\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$ |

返回的导数都是对 $s$ 的导数，不是速度和加速度。换算成时间导数的方法见[输出到控制周期](output-sampling.md)。

=== "Rust"

    结果是 `PathDerivatives`，每个矩阵都是 `dim`×N，每列一个采样点；没有求的导数为 `None`。

    ```rust
    let out = path.evaluate_up_to_2nd(&[0.0, 0.5, 1.0])?;
    let q = out.q; // DIM x 3
    let dq = out.dq.expect("first derivative requested"); // q'(s)
    let ddq = out.ddq.expect("second derivative requested"); // q''(s)
    ```

=== "Python"

    结果是 `PathDerivatives`，矩阵的布局与构造路径时的 `layout` 一致，默认为 `(N, dim)`，即每行一个采样点；没有求的导数为 `None`。

    ```python
    out = path.evaluate_up_to_2nd([0.0, 0.5, 1.0])
    q, dq, ddq = out.q, out.dq, out.ddq  # each of shape (3, dim)
    ```

=== "Matlab"

    每个输出都是 `dim`×N 矩阵。`evaluate_q` 直接返回 $\boldsymbol{q}$；`evaluate_up_to_2nd` 等函数可以分别返回各阶导数，也可以只取一个输出，得到包含 `q`、`dq`、`ddq` 等字段的结构体。

    ```matlab
    [q, dq, ddq] = path.evaluate_up_to_2nd([0, 0.5, 1]);   % each dim x 3
    ```

=== "C++"

    结果是 `copp::PathDerivatives`，`q` 是 `dim`×N 的 `copp::Matrix`，`dq`、`ddq`、`dddq` 是 `std::optional<copp::Matrix>`。

    ```cpp
    const std::vector<double> s{0.0, 0.5, 1.0};
    auto out = path.evaluate_up_to_2nd(s);
    double q_axis0_at_mid = out.q(0, 1);
    double dq_axis0_at_mid = out.dq.value()(0, 1);
    ```

=== "C"

    C 接口没有单独的 `evaluate_q`，用 `copp_path_evaluate_up_to_2nd` 即可。返回的矩阵按列存储，由库分配，用完要释放。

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

## 参数范围与越界 { #range }

每条路径都有参数范围 $[s_\text{min},s_\text{max}]$，离散点必须落在这个范围内。离散点通常覆盖整个范围；也可以只取其中一段，只规划这段路径。

在范围外求值时：

- 默认报错。超出端点不到 $10^{-12}$ 的值视为端点，避免浮点舍入引起误报；
- 路径点插值样条和容差拟合可以把越界行为设为截断：越界的 $s$ 按最近的端点求值。截断会掩盖离散点写错之类的问题，一般建议保留默认设置；
- 自动微分和直接提供导数的路径总是报错。

=== "Rust"

    ```rust
    let (s_min, s_max) = path.s_range();
    ```

    越界行为由 `SplineConfig` 或 `SmoothingConfig` 的 `out_of_range_mode` 设置，取 `OutOfRangeMode::Error` 或 `OutOfRangeMode::Clamp`。

=== "Python"

    ```python
    s_min, s_max = path.s_range
    ```

    越界行为由构造函数的 `out_of_range` 参数设置，取 `"error"` 或 `"clamp"`，也可以用 `copp.OutOfRangeMode.ERROR`、`copp.OutOfRangeMode.CLAMP`。

=== "Matlab"

    ```matlab
    range = path.s_range;   % [s_min, s_max]
    ```

    越界行为由构造函数的 `out_of_range_mode` 参数设置，取 `"error"` 或 `"clamp"`。

=== "C++"

    ```cpp
    auto [s_min, s_max] = path.s_range(); // std::pair<double, double>
    ```

    越界行为由 `SplineConfig` 或 `SmoothingConfig` 的 `out_of_range` 设置，取 `copp::OutOfRangeMode::Error` 或 `copp::OutOfRangeMode::Clamp`。

=== "C"

    ```c
    double s_min = 0.0, s_max = 0.0;
    CHECK(copp_path_s_range(path, &s_min, &s_max));
    ```

    越界行为由 `CoppPathOptions` 或 `CoppSmoothingOptions` 的 `out_of_range_mode` 设置，取 `COPP_PATH_OUT_OF_RANGE_MODE_ERROR` 或 `COPP_PATH_OUT_OF_RANGE_MODE_CLAMP`。
