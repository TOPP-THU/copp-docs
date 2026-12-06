# 快速上手

本页用一个两轴平台的例子走完 COPP 的完整流程：先用 TOPP2-RA 生成满足速度、加速度约束的轨迹，再加入加加速度约束，用 TOPP3-SOCP 生成三阶轨迹。每一步都给出 Rust、Python、Matlab、C++、C 五种语言的写法，点选任一语言后，全站的代码块都会切换到这种语言。

还没有安装 COPP？请先看[安装指南](install.md)。

## COPP 解决什么问题 { #problem }

<figure markdown="span">
  ![从离散路径点到插补序列：光顺、施加约束、时间参数化、插补输出](../assets/images/quickstart/pipeline.svg)
</figure>

机器人、机床、运动平台的运动，往往从一组离散的路径点出发，最终要变成控制器在每个插补周期执行的一串指令。COPP 完成中间的全部过程：

1. **光顺**：把离散路径点光顺为一条 $\mathcal{C}^3$ 连续的几何路径 $\boldsymbol{q}=\boldsymbol{q}(s)$，$s$ 是路径参数。此时路径只规定“走哪里”，不规定“什么时候走到哪里”。
2. **施加约束**：给定各轴的速度、加速度、力矩、加加速度等约束。
3. **时间参数化**：求出 $s=s(t)$，得到轨迹 $\boldsymbol{q}=\boldsymbol{q}(s(t))$，$t\in[0,t_\text{f}]$。
4. **插补输出**：在插补时刻序列 $\{t_i\}_{i=0}^M$ 上导出 $\boldsymbol{q}(t_i)$。插补周期一般是 1 ms，即 $t_i=iT_\text{s}$，$T_\text{s}=1\ \text{ms}$。

COPP 在严格服从速度、加速度、力矩、加加速度等约束的前提下，实现指定目标函数的最优。最常用的目标是用时最短，即时间最优路径参数化（TOPP）；也可以是热能耗散、力矩全变分等一般凸目标（COPP）。严格的问题定义见[路径参数化问题](../formulation/problem.md)。

按约束的阶次，问题分为二阶和三阶：

|                | 二阶：TOPP2、COPP2   | 三阶：TOPP3、COPP3             |
| -------------- | -------------------- | ------------------------------ |
| 可以加的约束   | 速度、加速度、力矩等 | 另外还有加加速度、力矩变化率等 |
| 轨迹的加速度   | 可以跳变             | 连续                           |
| 本页使用的算法 | TOPP2-RA             | TOPP3-SOCP                     |
| 计算量         | 很小，本例不到 1 ms  | 较大，需要迭代求解             |

!!! tip "记号"
    路径参数的离散点记为 $s_0<s_1<\dots<s_N$，共 $N+1$ 个。$\boldsymbol{q}'$、$\boldsymbol{q}''$ 表示对 $s$ 求导，$\dot{\boldsymbol{q}}$、$\ddot{\boldsymbol{q}}$ 表示对时间 $t$ 求导。COPP 用 $a=\dot{s}^2$ 和 $b=\ddot{s}$ 描述沿路径的运动快慢。完整的记号见[符号与约定](../formulation/notation.md)。

## 示例问题 { #example }

一个两轴（X、Y）平台从静止出发，依次经过 5 个路径点后停下。每个轴的速度不超过 1 m/s、加速度不超过 2 m/s²，要求用时最短。

| 路径点 | $P_0$ | $P_1$ | $P_2$ | $P_3$ | $P_4$ |
| ------ | ----: | ----: | ----: | ----: | ----: |
| X (m)  |     0 |   0.2 |   0.5 |   0.7 |   1.0 |
| Y (m)  |     0 |   0.3 |  0.35 |   0.1 |   0.2 |

## 二阶轨迹：TOPP2-RA { #topp2 }

### 第 1 步：由路径点构造路径 { #topp2-step-1 }

`from_waypoints_interpolating` 生成一条依次经过全部路径点的样条 $\boldsymbol{q}(s)$。默认是五次样条，参数范围 $s\in[0,1]$，光滑程度满足三阶问题的要求。

=== "Rust"

    路径点用 `nalgebra::DMatrix` 传入，每列是一个路径点。需要在 `Cargo.toml` 中加入与 `copp` 相同版本的 `nalgebra = "0.35"`。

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

    `waypoints` 默认每行是一个路径点；传入 `layout="dim_major"` 可改为每列一个。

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

    `waypoints` 的每列是一个路径点。

    ```matlab
    waypoints = [0.0, 0.2, 0.5,  0.7, 1.0;    % axis 1
                 0.0, 0.3, 0.35, 0.1, 0.2];   % axis 2
    path = copp.Path.from_waypoints_interpolating(waypoints);
    ```

=== "C++"

    初始化列表中的每个内层列表是一个路径点。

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

    路径点按列主序存成 `DIM`×`NUM_WAYPOINTS` 矩阵，每列是一个路径点。

    C 示例用 `CHECK` 宏处理错误：调用失败时打印原因并跳到 `cleanup`，统一释放已创建的对象。宏定义、常量、变量声明和释放代码见[完整代码](#full-code)。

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

### 第 2 步：离散路径参数 { #topp2-step-2 }

COPP 在离散点上建立约束并求解。这里在 $[0,1]$ 上均匀取 1001 个离散点（$N=1000$），并把路径在这些点上的导数 $\boldsymbol{q}'$、$\boldsymbol{q}''$、$\boldsymbol{q}'''$ 存进 `Robot`。后面的三阶问题要用到 $\boldsymbol{q}'''$，所以这里直接采样到三阶；只解二阶问题时，用 `*_2nd` 版本即可。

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

### 第 3 步：设置速度、加速度约束 { #topp2-step-3 }

每个轴要求 $-1\le\dot{q}_j\le 1$（m/s）、$-2\le\ddot{q}_j\le 2$（m/s²）。上限和下限分别给出，因此也可以不对称；约束还可以随离散点变化，见[设置约束](../guide/constraints.md)。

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

    `(vel_max.as_slice(), n)` 表示把长度为 `DIM` 的约束值用于从第 0 个离散点开始的 `n` 个离散点。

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

### 第 4 步：求解 TOPP2-RA { #topp2-step-4 }

起点和终点都静止，即 $\dot{s}=0$，对应的边界条件是 $a=\dot{s}^2=0$。求解结果是每个离散点上的 $a_k=\dot{s}^2(s_k)$。TOPP2-RA 基于可达性分析，计算量很小，本例在普通台式机上不到 1 ms。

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

    Matlab 中离散点的下标从 1 开始。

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

### 第 5 步：计算各离散点的时刻 { #topp2-step-5 }

由 $a(s)$ 算出到达每个离散点的时刻 $t(s_k)$ 和总时间 $t_\text{f}$。本例 $t_\text{f}\approx 2.337\ \text{s}$。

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

### 第 6 步：按插补周期输出 { #topp2-step-6 }

在均匀时间网格 $t_i=iT_\text{s}$（$T_\text{s}=1\ \text{ms}$）上反解出 $s(t_i)$，再计算 $\boldsymbol{q}(t_i)=\boldsymbol{q}(s(t_i))$。网格末尾可以补上 $t=t_\text{f}$ 处的点，本例打开了这一选项，共得到 2337 个插补点，这就是可以下发给控制器的位置序列。

=== "Rust"

    `UniformTimeGrid` 的三个参数依次是起始时刻、插补周期和是否补上终点。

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

    省略的最后一个参数 `TimeGridOptions` 默认从 $t=0$ 开始，并补上终点。

    ```cpp
    const double dt = 1.0e-3;
    auto s_t = copp::interpolation::t_to_s_topp2_uniform(s, a_ra, time.t_s, dt);
    auto q_t = path.evaluate_q(s_t).q; // dim x s_t.size()
    ```

=== "C"

    `copp_t_to_s_uniform_2nd` 中的 `0.0, dt, true` 依次是起始时刻、插补周期和是否补上终点。C 接口通过 `copp_path_evaluate_up_to_2nd` 取得位置，同时返回的另外两个矩阵是对 $s$ 的导数，这里用不到。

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

!!! warning "速度、加速度前馈怎么算"
    `evaluate_q` 只返回位置。路径对象的 `evaluate_up_to_2nd` 等函数返回的 `dq`、`ddq` 是对 $s$ 的导数 $\boldsymbol{q}'$、$\boldsymbol{q}''$，**不是**速度和加速度。需要速度、加速度前馈时，用链式法则换算：

    $$
    \dot{\boldsymbol{q}}=\boldsymbol{q}'\dot{s},\qquad
    \ddot{\boldsymbol{q}}=\boldsymbol{q}''\dot{s}^2+\boldsymbol{q}'\ddot{s}.
    $$

    详见[输出到控制周期](../guide/output-sampling.md)。

### 第 7 步：检查约束 { #topp2-step-7 }

`exceed_topp2` 返回一阶、二阶约束在各离散点上的最大违反量，不大于 0 表示满足。本例返回 $(0,\ 2\times10^{-8})$，这样小的正数来自浮点舍入，可以视为满足。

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

下图是把插补序列按 1 ms 差分得到的各轴速度和加速度。时间最优轨迹在每一时刻都有某个约束处于边界上，加速度在 $\pm 2$ 之间直接跳变。

<figure markdown="span">
  ![TOPP2-RA 轨迹的各轴速度与加速度](../assets/images/quickstart/topp2-result.svg)
</figure>

## 三阶轨迹：TOPP3-SOCP { #third-order }

二阶轨迹的加速度会跳变，加加速度没有限制。本例中按 1 ms 差分估计，二阶轨迹的加加速度峰值约为 1700 m/s³，容易激起机械振动。给每个轴再加上 $|\dddot{q}_j|\le 10\ \text{m/s}^3$ 的约束，就得到三阶问题。

!!! note "为什么三阶问题要迭代求解"
    加加速度约束在 COPP 的变量下写成

    $$
    \sqrt{a}\,\bigl(g_a a+g_b b+g_c c+g_d\bigr)\le g_\text{max},\qquad c=\frac{\dddot{s}}{\dot{s}},
    $$

    其中 $\sqrt{a}$ 与其他变量相乘，是**非凸**约束，不能像二阶问题那样一次求出。COPP 用序列线性化求解：先在一条参考曲线 $a_\text{lin}(s)$ 附近把它线性化，得到凸问题并求解；再以这次的解作为新的参考曲线，重新线性化、再求解，依此类推。

    - 线性化后的约束比原约束更保守，所以**每一次**求出的轨迹都严格满足原来的约束，都可以直接使用。
    - 每多迭代一次，就要多解一个凸优化问题，计算量随之增加；一般情况下，终端时间会随迭代继续缩短，并较快收敛。

???+ info "线性化后的约束为什么更保守"
    把约束改写为 $g_a a+g_b b+g_c c+g_d\le g_\text{max}/\sqrt{a}$。右端的 $1/\sqrt{a}$ 是凸函数，它在 $a_\text{lin}$ 处的切线处处不高于它本身。用切线替换右端后，可行域只会缩小，即约束更保守，所以线性化问题的解一定满足原约束。参考曲线越接近最优解，切线与原函数越贴合，结果越不保守，这就是迭代能改进结果的原因。

### 第 1 步：追加加加速度约束 { #topp3-step-1 }

在二阶部分的 `Robot` 上继续追加，之前设置的速度、加速度约束都保留。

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

### 第 2 步：用 TOPP2-RA 的结果缩小搜索范围（可选） { #topp3-step-2 }

三阶轨迹多了加加速度约束，它的 $\dot{s}$ 一般不会超过 TOPP2-RA 的结果。`amax_substitute` 用 TOPP2-RA 的 $a(s)$ 替换 $a$ 原来的上界，缩小搜索范围。这一步可以省略，本例中省略后结果几乎不变。

=== "Rust"

    ```rust
    robot.constraints.amax_substitute(&a_ra, 0)?;
    ```

=== "Python"

    ```python
    robot.constraints.amax_substitute(a_ra, 0)
    ```

=== "Matlab"

    Matlab 接口目前没有 `amax_substitute`，跳过这一步即可。

=== "C++"

    ```cpp
    robot.constraints().amax_substitute(a_ra, 0);
    ```

=== "C"

    ```c
    CHECK(copp_robot_amax_substitute(robot, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0));
    ```

### 第 3 步：第 1 次线性化并求解 { #topp3-step-3 }

以 TOPP2-RA 的 $a(s)$ 作为参考曲线做线性化，然后求解 TOPP3-SOCP，底层使用锥规划求解器 Clarabel。三阶问题除了起止的 $a$，还要给出起止的 $b=\ddot{s}$，这里都取 0。`allow_almost_solved` 表示接受 Clarabel 精度略低的 `AlmostSolved` 状态。求解结果称为 profile，包含每个离散点上的 $a_k$ 和 $b_k$。

=== "Rust"

    `build_with_linearization` 会把线性化后的约束写进 `robot` 的约束存储，所以需要 `&mut robot`；参考曲线每变一次，都要重新构造问题。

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

    Matlab 中 `allow_almost_solved` 默认为 `true`。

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

### 第 4 步：重新线性化，再求解（可选） { #topp3-step-4 }

把上一次的解作为新的参考曲线，重复第 3 步。从第 2 次起，同时传入上一次的 $b$，每一行约束会各自选取更合适的线性化位置（自适应线性化），在 $a$ 接近 0 的起止段明显不那么保守：本例的第 2 次迭代用自适应线性化得到 2.669 s，只传 $a$ 时为 2.719 s。`num_iterations` 是线性化的总次数，取 1 就是只做第 3 步。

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

    构造函数的参数依次是：约束、$a$ 参考曲线、起始离散点、边界、起止静止段的最大区间数、$a$ 的下限保护值、$b$ 参考曲线。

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

线性化次数与终端时间的关系如下：

<figure markdown="span">
  ![线性化次数与终端时间](../assets/images/quickstart/topp3-iterations.svg)
</figure>

| 线性化次数                | 1      | 2      | 3      | 4      | 5         |
| ------------------------- | ------ | ------ | ------ | ------ | --------- |
| 终端时间 $t_\text{f}$ (s) | 2.907  | 2.669  | 2.643  | 2.638  | 2.637     |
| 与收敛值的差距            | 10.2%  | 1.2%   | 0.23%  | 0.015% | < 0.001%  |

本例每次求解约 0.1 s（Python，1001 个离散点，普通台式机），总计算时间大致与线性化次数成正比。迭代 2 次时，终端时间与收敛值只差约 1%；是否继续迭代，取决于你在计算时间和最优性之间如何取舍。

### 第 5 步：输出三阶轨迹 { #topp3-step-5 }

与二阶相同，只是换成三阶版本的函数，并传入完整的 profile：其中还记录了起止两端静止段的信息，时间重建会用到。本例迭代 2 次后 $t_\text{f}\approx 2.669\ \text{s}$，共 2669 个插补点。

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

### 第 6 步：检查约束 { #topp3-step-6 }

`exceed_topp3` 按**原始的**非线性加加速度约束检查，而不是线性化后的约束。本例三项都是 0。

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

下图对比二阶和三阶轨迹。三阶轨迹的加速度连续，加加速度也在 $\pm 10$ 之内，代价是用时从 2.337 s 增加到 2.669 s。还可以看到，加加速度在部分区段来回振荡，这是时间最优解的常见现象；如果不希望这样，见下面的“下一步”。

<figure markdown="span">
  ![第 1 轴的加速度与加加速度：二阶与三阶对比](../assets/images/quickstart/topp3-compare.svg)
</figure>

## 完整代码 { #full-code }

下面是把上面各步连起来的完整程序，二阶和三阶都在其中。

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

运行后的输出如下（Python 实测；其他语言的数值相同，打印格式可能略有差别）：

```text
TOPP2-RA: t_f = 2.3369 s, 2337 samples, exceed = (-0.0e+00, 2.0e-08)
TOPP3-SOCP: t_f = 2.6688 s, 2669 samples, exceed = (0.0e+00, 0.0e+00, 0.0e+00)
```

## 下一步 { #next }

<div class="grid cards" markdown>

-   **三阶算得太慢？**

    PRO 版的 COPP3-RDDP、TOPP3-RA 比开源三阶算法快得多。看看[开源版与 PRO](../reference/oss-vs-pro.md)。

-   **需要处理力矩约束？**

    给 `Robot` 提供逆动力学，就能加力矩约束。见[设置约束](../guide/constraints.md)和[力矩约束与热能目标](../examples/torque-thermal.md)。

-   **时间最优解的控制量振荡频繁？**

    改用一般凸目标，例如在终端时间之外加上热能耗散。见[一般凸目标](../guide/convex-objective.md)。

-   **要给伺服下发速度、加速度前馈？**

    见[输出到控制周期](../guide/output-sampling.md)。

-   **路径点很密，还带噪声？**

    插值样条会把噪声也跟上。试试[容差拟合](../guide/path.md#fitting)。

-   **起点、终点不是静止的？**

    见[边界条件](../guide/boundary.md)。

-   **求解报错或者无解？**

    排障指南即将推出，现在可以[联系我们](../troubleshooting/index.md#help)。

-   **想弄清背后的数学？**

    从[路径参数化问题](../formulation/problem.md)读起。

</div>
