# 离散网格

COPP 只在离散点 $s_0<s_1<\dots<s_N$ 上施加约束并求解，离散点之间按[离散化](../formulation/discretization.md)中的假设连接。离散点怎么取，决定了三件事：终端时间算得准不准、离散点之间是否满足约束、计算要多久。本页依次讨论离散点的数量、分布，以及长路径怎样分段求解。

与[快速上手](../get-started/quickstart.md#topp2-step-2)一样，$N$ 是区间数，离散点共 $N+1$ 个。离散点必须严格递增，并且都在路径的参数范围内（见[参数范围与越界](path.md#range)）。

## 离散点数量 { #count }

### 终端时间与计算时间 { #count-time }

下表是快速上手的例子在不同离散点数下的结果，离散点在 $[0,1]$ 上均匀分布。TOPP3-SOCP 线性化 2 次，耗时指每次线性化（构造问题加求解）的时间。耗时均在 Python 中测得，普通台式机。

| 离散点数 | TOPP2-RA $t_\text{f}$ (s) | TOPP2-RA 耗时 | TOPP3-SOCP $t_\text{f}$ (s) | TOPP3-SOCP 每次耗时 |
| -------: | ------------------------: | ------------: | --------------------------: | ------------------: |
|      101 |                    2.4032 |       0.02 ms |                      2.9017 |                7 ms |
|      201 |                    2.3631 |       0.04 ms |                      2.7836 |               17 ms |
|      501 |                    2.3428 |       0.10 ms |                      2.7020 |               54 ms |
|     1001 |                    2.3369 |       0.19 ms |                      2.6688 |              0.12 s |
|     2001 |                    2.3342 |       0.38 ms |                      2.6483 |              0.30 s |
|     5001 |                    2.3326 |       0.95 ms |                      2.6325 |               1.0 s |
|    10001 |                    2.3321 |        1.9 ms |                      2.6257 |               2.6 s |
|   100001 |                    2.3317 |         22 ms |                           — |                   — |

从表中可以看到：

- 离散点越多，终端时间越短，并逐渐收敛。TOPP2-RA 取 1001 个点时，比取 100001 个点长 0.22%。三阶问题收敛得慢一些：TOPP3-SOCP 从 1001 个点加密到 10001 个点，终端时间又缩短了 1.6%。
- TOPP2-RA 的计算时间与离散点数成正比，每个离散点约 0.2 µs，10 万个离散点也只要约 22 ms。
- TOPP3-SOCP 每次线性化的耗时增长得更快：离散点增加到 10 倍，耗时增加到约 22 倍。总耗时还要乘以线性化次数，见[三阶工作流](third-order.md)。

终端时间并不总是从上方收敛：离散点太稀、漏掉了路径上的急弯时，算出的终端时间反而偏短，见下一节。

### 离散点之间的约束 { #between-stations }

约束只在离散点上施加。在每个区间 $[s_k,s_{k+1}]$ 内，TOPP2 取 $b$ 为常数 $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$，$a$ 随 $s$ 线性变化，时间重建也基于这一假设。TOPP2-RA 的解在每个区间两端都满足约束；但在区间内部，$\boldsymbol{q}'(s)$、$\boldsymbol{q}''(s)$ 仍随 $s$ 变化，关节加速度

$$
\ddot{\boldsymbol{q}}=\boldsymbol{q}''(s)\,a+\boldsymbol{q}'(s)\,b
$$

可能在区间中部超出上限。下面用一个圆角转弯说明离散点间距的影响：

$$
\boldsymbol{q}(s)=\begin{bmatrix}s\\ \sqrt{s^2+\varepsilon^2}\end{bmatrix},\qquad s\in[-1,1],\quad \varepsilon=0.02.
$$

这条路径在 $s=0$ 附近转过约 90°，转角处的曲率半径为 $\varepsilon$。约束与快速上手相同（每轴速度上限 1，加速度上限 2），用 TOPP2-RA 求解，参考值取 40001 个离散点时的 $t_\text{f}=2.9616\ \text{s}$。最后一列是离散点之间关节加速度超出上限的最大比例，即 $\max_{t,i}\,|\ddot q_i(t)|/\ddot q_{i,\max}-1$。

| 离散点数 | 间距 $\Delta s$ | $t_\text{f}$ 相对参考值 | 加速度最大超出 |
| -------: | --------------: | ----------------------: | -------------: |
|       51 |            0.04 |                  −1.94% |            56% |
|      101 |            0.02 |                  −0.09% |            26% |
|      201 |            0.01 |                  +0.41% |           8.5% |
|      401 |           0.005 |                  +0.23% |           2.3% |
|     1001 |           0.002 |                  +0.10% |          0.37% |
|     2001 |           0.001 |                  +0.05% |         0.094% |
|     4001 |          0.0005 |                  +0.02% |         0.023% |

- 弯道处离散点太稀时，求解器只在少数几个点上“看到”弯道，终端时间反而偏短，离散点之间严重超限。
- 终端时间收敛不代表约束满足：101 个点时 $t_\text{f}$ 只差 0.09%，加速度却超出 26%。所以不能只靠比较 $t_\text{f}$ 来选离散点数，还要[核验结果](verify.md)。
- 弯道内的离散点足够密以后，超出量大致与 $\Delta s^2$ 成正比：间距减半，超出降到约 1/4。

路径两端也有类似现象。[路径点插值样条](path.md#endpoint-derivatives)默认在两端导数为 0，两端附近 $\boldsymbol{q}'$、$\boldsymbol{q}''$ 都趋于 0，离散点之间的超出不随加密而减小。快速上手的例子中，两端附近的超出约为 2%，但持续时间随加密缩短：101 个点时约 54 ms，1001 个点时约 0.7 ms，10001 个点时约 0.01 ms。除去两端各 5 个区间，其余部分的超出分别只有 $2.3\times10^{-3}$、$2.2\times10^{-5}$、$2.1\times10^{-7}$。

### 怎样选离散点数 { #count-choose }

1. **先看最急的弯**。弯道内要有足够多的离散点。上面的例子中，离散点间距取圆角半径的 1/10 左右（$\Delta s=0.002$）时，超出已降到 0.4% 以下。
2. **再看计算时间**。TOPP2-RA 很快，离散点可以取得很密；TOPP3-SOCP 等基于凸优化的算法耗时随离散点数增长得快，离散点数往往由计算时间决定。
3. **最后核验**。把离散点加密一倍重新求解，比较终端时间；再按控制周期在时间域核验约束，见[结果核验](verify.md)。哪里超出较多，就在哪里局部加密（见下一节）。

## 均匀网格与非均匀网格 { #nonuniform }

求解器对离散点的分布没有要求，只要严格递增即可。均匀网格最简单，快速上手用的就是它；路径上只有少数地方需要细分时，可以只在这些地方加密。

仍以上面的圆角路径为例：在 $|s|\le0.1$ 内取 $\Delta s=0.002$，其余部分取 $\Delta s=0.02$，共 191 个离散点。结果与均匀取 1001 个点相当：$t_\text{f}$ 相对参考值 +0.12%，加速度最大超出 0.37%。

离散点可以分几次追加。每次追加的第一个点必须大于已有的最后一个点，所以后两段去掉了与前一段重合的起点。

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

    `user_data` 指向的半径要在路径使用期间保持有效。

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

需要加密的是 $a(s)$ 变化剧烈的地方，它不一定是路径看上去弯的地方。快速上手的路径在两端附近 $\boldsymbol{q}'$ 趋于 0：同样长的一段 $s$ 只对应很短的一段路径，$a(s)$ 却变化剧烈，在 $s\in[0.001,0.05]$ 内从 4.2 降到 0.19。如果按路径长度均匀取 1001 个点，$s<0.05$ 内只剩 6 个离散点（按 $s$ 均匀取点有 50 个），$t_\text{f}=2.542\ \text{s}$，比按 $s$ 均匀取点的 2.337 s 长 8.8%。

## 长路径的分段处理 { #long-path }

TOPP2-RA 的耗时与离散点数成正比，离线规划时，通常把整条路径一次求解即可：下面例子中的路径有 4001 个离散点，整体求解只要 0.8 ms。需要分段的情形主要有两种：路径在运行中一段段到达，需要边接收边规划；或者离散点太多，单次求解的耗时或内存难以接受。本节介绍 `Robot` 中离散点的存放方式，以及用 TOPP2-RA 分窗口求解的做法。

### 离散点缓冲区 { #station-buffer }

`Robot` 用循环缓冲区存放离散点，以及离散点上的路径导数和约束。每个离散点有一个全局编号：第一个追加的离散点编号为 0（Matlab 中为 1），之后依次加 1。`append_s` 在末尾追加离散点，`pop_front_*` 从前端删除离散点；删除后，剩下的离散点编号不变。所有带离散点编号的参数，包括 `set_q_from_path_*` 的区间、约束的起始编号、求解器的 `idx_s_interval` 和 `idx_s_start`、`exceed_topp2` / `exceed_topp3` 的起始编号，用的都是全局编号，所以窗口沿路径移动时不需要重新编号。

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

    Matlab 的 `Robot` 从前端删除离散点只有 `pop_front_n`，也没有查询编号范围的方法。另外，目前 `set_q_from_path_2nd` / `set_q_from_path_3rd` 和各求解器的 `Problem` 在 Matlab 端按 `robot.len` 检查离散点编号，调用 `pop_front_n` 之后，编号大于 `robot.len` 的离散点会被误判为越界。所以在 Matlab 中分窗口求解时，暂时不要删除前端的离散点。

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

### 滚动窗口 { #receding-window }

滚动窗口每次只求解路径的一段：

1. 取 $W$ 个区间（$W+1$ 个离散点）作为窗口。窗口起点的 $a$ 取当前状态，终点设为静止，即 $a=0$。
2. 求解后只提交前 $C$ 个区间（$C<W$）。
3. 删除已提交的离散点，在末尾追加 $C$ 个新的离散点，以提交部分末端的 $a$ 作为下一个窗口的起点，重复第 2、3 步。包含路径终点的最后一个窗口全部提交。

窗口终点设为静止，是为了保证每个窗口都有解：上一个窗口的解在提交点之后能在窗口内停下来，沿着它减速到静止、再重新起步，就是下一个窗口的一个可行解。如果窗口终点不要求静止，提交点处的速度就可能过大，后面遇到急弯时来不及减速。

下面的代码延续快速上手中的变量（如 `vel_max`、`acc_max`），`s_all` 是整条路径的离散点（共 `n_all` 个），`a_all` 存放提交的结果。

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

    原因见上一节，这里不删除已提交的离散点，`Robot` 的容量按整条路径分配；求解时仍只用窗口内的离散点。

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

全部提交后，`a_all` 与整体求解得到的 $a$ 用法相同，时间重建和输出见[快速上手](../get-started/quickstart.md#topp2-step-5)。

下面用一条较长的路径比较窗口长度的影响。路径经过 41 个路径点

$$
P_k=\big(0.1k,\ 0.3\sin 0.9k+0.1\cos 2.3k\big),\qquad k=0,1,\dots,40,
$$

参数范围取 $[0,40]$，使 $P_k$ 位于 $s=k$；每两个相邻路径点之间 100 个区间，共 4001 个离散点；约束与快速上手相同。整体求解得到 $t_\text{f}=17.338\ \text{s}$。

| 窗口 $W$ | 提交 $C$ | 求解次数 | $t_\text{f}$ (s) | 相对整体求解 |
| -------: | -------: | -------: | ---------------: | -----------: |
|       50 |       25 |      159 |           19.148 |       +10.4% |
|      100 |       50 |       79 |           17.513 |        +1.0% |
|      200 |      100 |       39 |           17.342 |       +0.02% |
|      400 |      200 |       19 |           17.338 |         相同 |
|      800 |      400 |        9 |           17.338 |         相同 |

各种窗口长度下，结果都满足离散点上的约束。提交部分之后，窗口里还剩 $W-C$ 个区间，相当于前瞻距离：只要它不短于从当时的速度停下所需的距离（制动距离），“窗口终点静止”就不会影响已提交的部分，结果与整体求解完全相同。本例沿整体求解的速度，制动距离最长为 166 个区间，所以 $W-C=200$ 时结果相同，$W-C=100$ 时只慢 0.02%。$W$ 一定时，$C$ 越小前瞻越长，但求解次数越多。

- 在线规划时，每提交一段，就可以把这一段转换到时间域并输出。各段在时间上的衔接见[输出到控制周期](output-sampling.md)。
- 三阶问题（TOPP3、COPP3）分窗口时，衔接处除了 $a$ 还要给出 $b$，见[边界条件](boundary.md)。
