# 平面轮廓：进给速度与限速区

一个 XY 平台沿五瓣轮廓走一圈。除了各轴的速度、加速度、加加速度约束，还要求合成进给速度不超过 150 mm/s，并且轮廓上有一段要限速到 50 mm/s。各轴约束用标准接口设置；进给速度约束没有专门的接口，本例把它写成对 $a=\dot{s}^2$ 的上界，用底层的一阶约束接口加入。

求解、时间重建和插补输出的写法与[快速上手](../get-started/quickstart.md)相同，下文只简要带过，完整程序见[完整代码](#full-code)。

## 问题设置 { #setup }

轮廓用极坐标给出，单位是 mm：

$$
r(\theta)=R\,(1+\varepsilon\cos 5\theta),\qquad \theta=2\pi s,\qquad
\boldsymbol{q}(s)=\begin{bmatrix}r\cos\theta\\ r\sin\theta\end{bmatrix},\qquad s\in[0,1],
$$

其中 $R=40\ \text{mm}$，$\varepsilon=0.25$，轮廓周长约 332 mm。平台从 $(50,0)$ 静止出发，逆时针走一圈，回到起点停下。

<figure markdown="span">
  ![五瓣轮廓，s 在 0.55 到 0.70 之间的一段是限速区](../assets/images/examples/planar-contour/contour.svg)
</figure>

| 约束                 | 数值                                                                                                      |
| -------------------- | --------------------------------------------------------------------------------------------------------- |
| 各轴速度             | $\lvert\dot{q}_j\rvert\le 120\ \text{mm/s}$                                                               |
| 各轴加速度           | $\lvert\ddot{q}_j\rvert\le 1500\ \text{mm/s}^2$                                                           |
| 各轴加加速度（三阶） | $\lvert\dddot{q}_j\rvert\le 30000\ \text{mm/s}^3$                                                         |
| 合成进给速度         | $\lVert\dot{\boldsymbol{q}}\rVert\le F(s)$：限速区 $s\in[0.55,\,0.70]$ 内 $F=50$ mm/s，其余 $F=150$ mm/s |

各轴速度上限 120 mm/s 低于进给速度上限 150 mm/s：轮廓沿某个坐标轴方向走时，这个轴的速度先到上限；斜着走时，合成速度先到上限。COPP 不限定单位，只要求各个量的单位一致，本例全部用 mm 和 s。

## 进给速度约束怎么写 { #feed-limit }

由 $\dot{\boldsymbol{q}}=\boldsymbol{q}'(s)\,\dot{s}$，合成进给速度是 $\lVert\dot{\boldsymbol{q}}\rVert=\lVert\boldsymbol{q}'(s)\rVert\,\dot{s}$，因此

$$
\lVert\boldsymbol{q}'(s)\rVert\,\dot{s}\le F(s)
\quad\Longleftrightarrow\quad
a=\dot{s}^2\le \frac{F(s)^2}{\lVert\boldsymbol{q}'(s)\rVert^2}.
$$

右端只取决于路径，可以在每个离散点上事先算出，所以这是一条对 $a$ 的上界，即**一阶约束**。底层接口的一阶约束函数（各语言的写法见[第 3 步](#step-3)）在每个离散点上接受这样的上界，并与已有的上界取较小值。限速区不需要特殊处理，只是 $F(s)$ 在一段离散点上取 50 而已。

!!! tip "其他类似的约束"
    只与 $\dot{s}$ 有关的约束都可以这样写成一阶约束。含 $\ddot{s}$ 的约束要写成 $a$、$b$ 的线性不等式，用二阶约束接口 `add_constraint_2nd`。例如切向加速度

    $$
    \frac{\mathrm{d}}{\mathrm{d}t}\lVert\dot{\boldsymbol{q}}\rVert
    =\frac{\boldsymbol{q}'\cdot\boldsymbol{q}''}{\lVert\boldsymbol{q}'\rVert}\,a+\lVert\boldsymbol{q}'\rVert\,b .
    $$

    各类约束的接口见[设置约束](../guide/constraints.md)。

## 第 1 步：用参数方程构造路径 { #step-1 }

`from_parametric` 接收一个以 $s$ 为自变量的函数。$s$ 以 `Jet3` 类型传入，它同时带着数值和对 $s$ 的一到三阶导数，因此只要按普通公式写出 $\boldsymbol{q}(s)$，COPP 就能得到 $\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$，不需要手工求导。

=== "Rust"

    `sin`、`cos` 用 `copp::path` 中针对 `Jet3` 的版本：`use copp::path::{Jet3, Path, cos, sin};`。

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

    Python 接口没有 `Jet3`，用 SymPy 写出表达式，`from_sympy` 做符号求导。需要安装 SymPy：`python -m pip install "copp-py[sympy]"`。

    ```python
    radius, eps, lobes = 40.0, 0.25, 5
    u = sp.symbols("s")
    theta = 2 * sp.pi * u
    r = radius * (1 + eps * sp.cos(lobes * theta))
    path = copp.Path.from_sympy([r * sp.cos(theta), r * sp.sin(theta)], symbol=u)
    ```

=== "Matlab"

    传给 `from_parametric` 的函数收到的 `s` 是 `copp.Jet3` 对象，`sin`、`cos` 和四则运算都已对它重载。函数写在脚本末尾。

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

    回调函数用 `copp/path.h` 中的 `copp_mul`、`copp_cos` 等内联函数计算 `CoppJet3`。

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

## 第 2 步：离散并设置各轴约束 { #step-2 }

与快速上手的[第 2 步](../get-started/quickstart.md#topp2-step-2)、[第 3 步](../get-started/quickstart.md#topp2-step-3)相同：在 $[0,1]$ 上均匀取 1001 个离散点，把路径在离散点上的导数存进 `Robot`，再设置各轴的速度、加速度约束。

离散点按 $s_k=k/N$ 计算，而不是用 `linspace`。下一步要按 $s_k$ 是否落在 $[0.55,\,0.70]$ 内来判断限速区，这样算出的 $s_{550}$、$s_{700}$ 恰好等于 0.55、0.70，各种语言划出的限速区完全相同。

## 第 3 步：加入进给速度约束 { #step-3 }

先算出各离散点上的 $\boldsymbol{q}'(s_k)$，再按上面的公式算出每个离散点上 $a$ 的上界，作为一行一阶约束加入。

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

    `add_constraint_1st` 的参数是二维数组，每行对应一个离散点，每列是一行约束；这里只有一行约束，所以形状是 `(n, 1)`。

    ```python
    slow = (s >= 0.55) & (s <= 0.70)
    feed_max = np.where(slow, 50.0, 150.0)  # mm/s
    dq = path.evaluate_up_to_2nd(s).dq  # shape (n, dim)
    dq_norm2 = np.sum(dq**2, axis=1)
    robot.constraints.add_constraint_1st((feed_max**2 / dq_norm2)[:, None], 0)
    ```

=== "Matlab"

    上界要以**行向量**传入，每列对应一个离散点。如果传入列向量，它会被当作同一个离散点上的 1001 行约束。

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

    `COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(amax_feed, 1, NUM_S)` 把数组看作 1 行、`NUM_S` 列的矩阵：每列对应一个离散点。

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

## 第 4 步：求解二阶、三阶轨迹 { #step-4 }

先用 TOPP2-RA 求二阶轨迹，用时 $t_\text{f}=3.387\ \text{s}$。再追加各轴的加加速度约束，以 TOPP2-RA 的结果为参考曲线线性化，求解 TOPP3-SOCP；以第一次的解为参考曲线再线性化、求解一次，得到三阶轨迹，用时 $t_\text{f}=3.485\ \text{s}$（第 1 次为 3.490 s，再迭代结果不变）。写法与快速上手的[二阶轨迹](../get-started/quickstart.md#topp2)、[三阶轨迹](../get-started/quickstart.md#third-order)相同。

## 第 5 步：核验约束 { #step-5 }

`exceed_topp2`、`exceed_topp3` 检查的是 `Robot` 中存储的全部约束，第 3 步加入的进给速度约束也在其中。三阶轨迹的三项结果都是 0；二阶轨迹的二阶约束违反量为 $1.5\times10^{-5}\ \text{mm/s}^2$，相对于 1500 mm/s² 的上限只是浮点舍入。

完整代码最后还直接在离散点上算出进给速度 $\lVert\boldsymbol{q}'(s_k)\rVert\sqrt{a_k}$：最大值 150.00 mm/s，限速区内最大值 50.00 mm/s。

## 结果 { #results }

上图是按 1 ms 插补序列差分得到的进给速度，下图标出三阶轨迹上每一处是哪些约束起作用（达到上限的 98% 以上）。

<figure markdown="span">
  ![进给速度随路径参数的变化，以及三阶轨迹上起作用的约束](../assets/images/examples/planar-contour/feed.svg)
</figure>

- **限速区外，进给速度只在少数几段达到 150 mm/s**，多数地方是各轴约束在起作用：轮廓切线接近坐标轴方向时，那个轴的速度先到 120 mm/s；在五个凹进去的地方曲率大，各轴的加速度、加加速度约束把进给速度压到 80～90 mm/s。三阶轨迹上约 89% 的插补时刻至少有一条约束起作用，这是时间最优解的特点。
- **三阶轨迹在进入限速区之前就开始减速**，到 $s=0.55$ 时恰好降到 50 mm/s，离开限速区后再加速。它比二阶轨迹多用 0.098 s（约 2.9%），换来连续的加速度。
- **限速区内进给速度保持 50 mm/s**，但三阶轨迹的 $\ddot{s}$ 在相邻离散点之间来回摆动，各轴加加速度随之来回变化，幅值不到约束的 60%。这是时间最优解在一阶约束起作用时的常见现象；如果不希望这样，可以改用一般凸目标，见[一般凸目标](../guide/convex-objective.md)。

!!! note "离散点之间的进给速度"
    约束只施加在离散点上。按 1 ms 插补序列差分估计，限速区内的进给速度最大为 50.13 mm/s，比 50 mm/s 高 0.26%，出现在离散点之间。把离散点加密到 2001 个，这一超出量降到 0.035%，三阶用时变为 3.496 s。如果必须严格不超，可以加密离散点，或者给限速值留一点余量，原因见[离散点之间的约束](../formulation/discretization.md#between-grid)。

## 可以调整的参数 { #parameters }

| 参数             | 本例取值                               | 说明                                                                                     |
| ---------------- | -------------------------------------- | ---------------------------------------------------------------------------------------- |
| 进给速度上限     | 150 mm/s                               | 修改 `feed_max`                                                                          |
| 限速区           | $s\in[0.55,\,0.70]$ 内 50 mm/s         | 可以有多段、取不同的值，只要逐点给出 $F(s_k)$；也可以让 $F(s)$ 逐渐过渡，避免急减速 |
| 离散点数 $N+1$   | 1001                                   | 越密，离散点之间的超出量越小，计算越慢；见上面的说明                                   |
| 三阶线性化次数   | 2                                      | 本例第 2 次后已收敛                                                                      |
| 轮廓形状         | $R=40$ mm，$\varepsilon=0.25$，5 瓣    | 修改第 1 步中的公式                                                                      |

路径参数 $s$ 不是弧长，$s\in[0.55,\,0.70]$ 这一段在轮廓上的长度要看 $\lVert\boldsymbol{q}'\rVert$。如果限速区是按位置划定的，例如“$y<-20$ mm 的部分”，就逐点检查 $\boldsymbol{q}(s_k)$ 是否落在区域内，再给出 $F(s_k)$。

## 完整代码 { #full-code }

??? example "完整代码"

    === "Rust"

        `Cargo.toml` 中需要：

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

        除了 `copp-py`，还需要 SymPy：`python -m pip install "copp-py[sympy]"`。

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

运行后的输出如下（五种语言实测，数值相同，打印格式可能略有差别）：

```text
TOPP2-RA: t_f = 3.387 s, exceed = (0.0e+00, 1.5e-05)
TOPP3-SOCP: t_f = 3.485 s, 3486 samples, exceed = (-0.0e+00, 0.0e+00, 0.0e+00)
feed: max 150.00 mm/s, max in slow zone 50.00 mm/s
```

## 相关页面 { #related }

- [设置约束](../guide/constraints.md)：各类约束的接口，包括底层的一阶、二阶、三阶约束。
- [三阶工作流](../guide/third-order.md)：线性化、迭代次数和参考曲线的选择。
- [结果核验](../guide/verify.md)：`exceed_topp2`、`exceed_topp3` 和离散点之间的检查。
- [输出到控制周期](../guide/output-sampling.md)：按插补周期输出位置、速度、加速度。
