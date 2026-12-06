# 输出到控制周期

求解器给出的是离散点上的 $a$，三阶求解器还给出 $b$ 和静止区间数。下发给控制器之前，要按控制周期 $T$ 算出各个时刻的位置，往往还要算出速度、加速度、加加速度前馈。[快速上手](../get-started/quickstart.md#topp2-step-6)已经演示了在均匀时间网格上输出位置；本页说明怎样指定采样时刻、末尾不足一个周期怎样处理、分段输出时各段怎样衔接、怎样由路径导数算出前馈，以及二阶与三阶轨迹的差别。所用的公式见[输出与时间重建](../formulation/time-reconstruction.md)。本页的代码沿用快速上手中的变量。

## 采样时刻 { #sampling }

先用 `s_to_t_topp2`（三阶为 `s_to_t_topp3`，C 中为 `copp_s_to_t_2nd`、`copp_s_to_t_3rd`）算出到达各离散点的时刻 `t_s`，再用下面的函数在指定时刻求出 $s(t)$。时刻可以取均匀时间网格 $t_i=t_0+iT$，也可以自己给出。

| 语言 | 均匀时间网格 | 自定义采样时刻 |
| ---- | ------------ | -------------- |
| Rust | `UniformTimeGrid(t0, dt, include_final)` | `NonUniformTimeGrid(&t_sample)` |
| Python | `t_to_s_topp2_uniform(s, a, t_s, dt, t0=t0, include_final=...)` | `t_to_s_topp2_samples(s, a, t_s, t_sample)` |
| Matlab | `t_to_s_topp2(s, a, t_s, dt=dt, t0=t0, include_final=...)` | `t_to_s_topp2(s, a, t_s, t_sample=t_sample)` |
| C++ | `t_to_s_topp2_uniform(s, a, t_s, dt, TimeGridOptions{t0, include_final})` | `t_to_s_topp2_samples(s, a, t_s, t_sample)` |
| C | `copp_t_to_s_uniform_2nd(s, a, t_s, t0, dt, include_final, &s_t)` | `copp_t_to_s_non_uniform_2nd(s, a, t_s, t_sample, &s_t)` |

Rust 中两种情况都调用 `t_to_s_topp2(&s, &a, &t_s, mode)`，表中列出的是 `mode` 的取值，即 `InterpolationMode` 的两个变体；Python、Matlab、C++ 的函数在 `copp.interpolation`（C++ 中为 `copp::interpolation`）中。三阶轨迹把函数名中的 `topp2` 换成 `topp3`（C 中把 `2nd` 换成 `3rd`），并把 $a$ 换成完整的三阶结果：Rust 中为 `profile.as_parts()`，C 中为 $a$、$b$ 和两个静止区间数，其他语言直接传入 `profile`。

- **采样时刻必须严格递增。** 落在第一个离散点和最后一个离散点的时刻之外的采样时刻，得到的 $s$ 是 NaN。
- **起始时刻。** 计算 `t_s` 时可以指定起始时刻 $t_0$（快速上手中取 0，Matlab 中写成 `t0=...`），它把 `t_s` 整体平移，采样时刻也要按平移后的时间给出。分段输出时会用到，见[分段输出](#segments)。
- **`include_final` 在末尾补上终点**，即 $t=t(s_N)$ 处的 $s_N$，见下一节。

## 末尾不足一个周期 { #tail }

终端时间 $t_\text{f}$ 一般不是控制周期的整数倍，例如快速上手的 $t_\text{f}=2.3369\ \text{s}$，$T=1\ \text{ms}$。到达终点之前，最后一段运动不足一个周期，有两种处理方法：

- **补上终点。** 在均匀时间网格的末尾补上终点（`include_final`），控制器在下一个周期送出它。最后一小段运动本来不足一个周期，现在按一个周期送出，这一步被放慢了。停到静止时，这一步的位移很小，影响可以忽略。快速上手用的就是这种方法。
- **均匀拉伸。** 取 $m=\lceil t_\text{f}/T\rceil$，在 $t_i=i\,t_\text{f}/m$（$i=0,1,\dots,m$）处采样，再按周期 $T$ 依次送出，第 $m$ 个周期正好到达终点。这相当于把整条轨迹均匀地放慢，放慢的比例 $f=t_\text{f}/(mT)$ 不小于 $1-T/t_\text{f}$。各轴速度、加速度、加加速度分别变为原来的 $f$、$f^2$、$f^3$ 倍，所以轴向的速度、加速度、加加速度限制仍然满足；力矩等其他约束要重新核验，见[结果核验](verify.md#time-domain)。快速上手的例子中 $m=2337$，$f=0.99996$。

均匀拉伸的代码如下（二阶轨迹）：

=== "Rust"

    ```rust
    let m = (t_final / dt).ceil() as usize; // number of periods
    let t_sample: Vec<f64> = (0..=m).map(|i| (i as f64 / m as f64) * t_final).collect();
    let s_sample = t_to_s_topp2(&s, &a_ra, &t_s, InterpolationMode::NonUniformTimeGrid(&t_sample))?;
    let q_sample = path.evaluate_q(&s_sample)?.q; // send one column per period dt
    let f = t_final / (m as f64 * dt); // slow-down factor: feedforward times f, f^2, f^3
    ```

=== "Python"

    ```python
    m = int(np.ceil(t_final / dt))               # number of periods
    t_sample = np.linspace(0.0, t_final, m + 1)  # spacing t_final / m <= dt
    s_sample = copp.interpolation.t_to_s_topp2_samples(s, a_ra, t_s, t_sample)
    q_sample = path.evaluate_q(s_sample).q       # send one row per period dt
    f = t_final / (m * dt)                       # slow-down factor: feedforward times f, f^2, f^3
    ```

=== "Matlab"

    ```matlab
    m = ceil(t_final / dt);                   % number of periods
    t_sample = linspace(0, t_final, m + 1);   % spacing t_final / m <= dt
    s_sample = copp.interpolation.t_to_s_topp2(s, a_ra, t_s, t_sample=t_sample);
    q_sample = path.evaluate_q(s_sample);     % dim x (m + 1), send one column per period dt
    f = t_final / (m * dt);                   % slow-down factor: feedforward times f, f^2, f^3
    ```

=== "C++"

    `std::ceil` 需要 `#include <cmath>`。

    ```cpp
    const auto m = static_cast<std::size_t>(std::ceil(time.t_final / dt)); // number of periods
    std::vector<double> t_sample(m + 1);
    for (std::size_t i = 0; i <= m; ++i)
    {
        t_sample[i] = (static_cast<double>(i) / static_cast<double>(m)) * time.t_final;
    }
    auto s_sample = copp::interpolation::t_to_s_topp2_samples(s, a_ra, time.t_s, t_sample);
    auto q_sample = path.evaluate_q(s_sample).q; // dim x (m + 1), send one column per period dt
    const double f = time.t_final / (static_cast<double>(m) * dt); // slow-down factor: feedforward times f, f^2, f^3
    ```

=== "C"

    `ceil` 需要 `#include <math.h>`，`malloc` 需要 `#include <stdlib.h>`。

    ```c
    const size_t m = (size_t)ceil(t_final / dt); /* number of periods */
    double *t_sample = malloc((m + 1) * sizeof(double));
    for (size_t i = 0; i <= m; ++i)
    {
        t_sample[i] = ((double)i / (double)m) * t_final;
    }
    struct CoppVecF64 s_sample = {0};
    struct CoppMatrixF64 q_sample = {0}, dq_sample = {0}, ddq_sample = {0};
    CHECK(copp_t_to_s_non_uniform_2nd((struct CoppSliceF64){s, NUM_S},
                                      (struct CoppSliceF64){a_ra.data, a_ra.len},
                                      (struct CoppSliceF64){t_s.data, t_s.len},
                                      (struct CoppSliceF64){t_sample, m + 1},
                                      &s_sample));
    /* q_sample: DIM x (m + 1), send one column per period dt */
    CHECK(copp_path_evaluate_up_to_2nd(
        path, (struct CoppSliceF64){s_sample.data, s_sample.len}, &q_sample, &dq_sample, &ddq_sample));
    const double f = t_final / ((double)m * dt); /* slow-down factor: feedforward times f, f^2, f^3 */
    copp_matrix_f64_free(ddq_sample);
    copp_matrix_f64_free(dq_sample);
    copp_matrix_f64_free(q_sample);
    copp_vec_f64_free(s_sample);
    free(t_sample);
    ```

最后一个采样时刻要正好等于 $t_\text{f}$，稍大一点得到的 $s$ 就是 NaN。所以 Rust、C++、C 中写成 $i/m$ 乘以 $t_\text{f}$，而不是 $i$ 乘以 $t_\text{f}/m$；Python、Matlab 的 `linspace` 本身保证最后一个点等于 $t_\text{f}$。

## 分段输出 { #segments }

用[滚动窗口](grid.md#receding-window)等方法分段求解时，可以每提交一段就输出一段。各段的时间要接在一起，采样时刻也要沿用同一个均匀网格：

1. **时间轴接续。** 第 $j$ 段调用 `s_to_t_*` 时，起始时刻取上一段终点的时刻 $\tau_j$（第一段取 0），各段的 `t_s` 就接成一条时间轴。
2. **采样时刻接续。** 采样时刻都取全局网格 $iT$ 上的点。第 $j$ 段负责 $\tau_j<iT\le\tau_{j+1}$ 的那些时刻（第一段还包括 $t=0$），即 $i$ 从 $\lfloor\tau_j/T\rfloor+1$ 到 $\lfloor\tau_{j+1}/T\rfloor$，用自定义采样时刻求出 $s$。这样每个时刻只属于一段，衔接处不会重复，也不会漏掉。
3. **只有最后一段处理末尾。** 中间各段末尾不足一个周期的部分，由下一段的第一个采样时刻接上，不要补上终点；最后一段按[上一节](#tail)的方法处理。

三阶轨迹分段时，衔接处的 $a$、$b$ 要相同，见[分段规划时的衔接](boundary.md#junction-3rd)。

## 由路径导数计算前馈 { #derivatives }

位置由 $\boldsymbol q(s(t_i))$ 直接得到。速度、加速度、加加速度前馈用链式法则换算：

$$
\dot{\boldsymbol q}=\boldsymbol q'\dot s,\qquad
\ddot{\boldsymbol q}=\boldsymbol q''\dot s^2+\boldsymbol q'\ddot s,\qquad
\dddot{\boldsymbol q}=\boldsymbol q'''\dot s^3+3\boldsymbol q''\dot s\ddot s+\boldsymbol q'\dddot s,
$$

其中路径导数 $\boldsymbol q'$、$\boldsymbol q''$、$\boldsymbol q'''$ 由路径对象的 `evaluate_up_to_2nd`、`evaluate_up_to_3rd` 在 $s(t_i)$ 处求出。$\dot s$、$\ddot s$、$\dddot s$ 由采样点所在区间的 $a(s)$、$b(s)$ 直接算出，不需要对位置序列做差分：

- **二阶轨迹**，区间 $k$ 内：$\dot s=\sqrt{a_k+2b_k\sigma}$，$\ddot s=b_k$，其中 $\sigma=s-s_k$，$b_k=(a_{k+1}-a_k)/(2\Delta s_k)$。$\ddot s$ 在离散点处跳变，所以二阶轨迹没有加加速度前馈。
- **三阶轨迹**，普通区间 $k$ 内：$\dot s=\sqrt{a_k+2b_k\sigma+c_k\sigma^2}$，$\ddot s=b_k+c_k\sigma$，$\dddot s=c_k\dot s$，其中 $c_k=(b_{k+1}-b_k)/\Delta s_k$。
- **三阶轨迹从静止出发的开头 $N_\text{s}$ 个区间**内 $\dddot s$ 是常数 $\dddot s_0=2a_{N_\text{s}}^{3/2}/(9\ell^2)$，其中 $\ell=s_{N_\text{s}}-s_0$。由 $s-s_0=\tfrac16\dddot s_0\tau^3$ 求出离开起点的时间 $\tau$，则 $\dot s=\tfrac12\dddot s_0\tau^2$，$\ddot s=\dddot s_0\tau$。停到静止的末尾 $N_\text{f}$ 个区间按时间反过来处理：$\tau$ 换成到达终点还需的时间，$\ddot s$ 取负号，$\dddot s$ 仍是正的常数。见[静止区间](../formulation/time-reconstruction.md#stationary)。

下面的代码对快速上手第 6 步的 `s_t` 算出二阶轨迹的速度、加速度前馈。采样点正好落在离散点上时，$\ddot s$ 取右侧区间的值；最后一个点取最后一个区间的值。

=== "Rust"

    ```rust
    let d = path.evaluate_up_to_2nd(&s_t)?; // q', q'' at s(t_i), shape (DIM, s_t.len())
    let (dq, ddq) = (d.dq.unwrap(), d.ddq.unwrap());
    let mut qd = DMatrix::zeros(DIM, s_t.len());
    let mut qdd = DMatrix::zeros(DIM, s_t.len());
    let mut k = 0;
    for (i, &si) in s_t.iter().enumerate() {
        while k + 2 < s.len() && s[k + 1] <= si {
            k += 1; // interval k: s[k] <= si < s[k + 1]
        }
        let b = (a_ra[k + 1] - a_ra[k]) / (2.0 * (s[k + 1] - s[k]));
        let sd = (a_ra[k] + 2.0 * b * (si - s[k])).max(0.0).sqrt(); // ds/dt
        let sdd = b; // d2s/dt2
        for j in 0..DIM {
            qd[(j, i)] = dq[(j, i)] * sd;
            qdd[(j, i)] = ddq[(j, i)] * sd * sd + dq[(j, i)] * sdd;
        }
    }
    ```

=== "Python"

    ```python
    b = np.diff(a_ra) / (2.0 * np.diff(s))                                 # b_k of each interval
    k = np.clip(np.searchsorted(s, s_t, side="right") - 1, 0, len(s) - 2)  # interval k: s[k] <= s_t < s[k+1]
    sd = np.sqrt(np.maximum(a_ra[k] + 2.0 * b[k] * (s_t - s[k]), 0.0))     # ds/dt
    sdd = b[k]                                                             # d2s/dt2
    d = path.evaluate_up_to_2nd(s_t)  # q', q'' at s(t_i), shape (len(s_t), dim)
    qd = d.dq * sd[:, None]
    qdd = d.ddq * (sd**2)[:, None] + d.dq * sdd[:, None]
    ```

=== "Matlab"

    ```matlab
    k = discretize(s_t, s);                                % interval k: s(k) <= s_t < s(k+1)
    b = diff(a_ra) ./ (2 * diff(s));                       % b_k of each interval
    sd = sqrt(max(a_ra(k) + 2 * b(k) .* (s_t - s(k)), 0)); % ds/dt
    sdd = b(k);                                            % d2s/dt2
    [~, dq, ddq] = path.evaluate_up_to_2nd(s_t);           % dim x numel(s_t)
    qd = dq .* sd.';
    qdd = ddq .* (sd.^2).' + dq .* sdd.';
    ```

=== "C++"

    `std::max`、`std::sqrt` 需要 `#include <algorithm>` 和 `#include <cmath>`。

    ```cpp
    auto d = path.evaluate_up_to_2nd(s_t); // q', q'' at s(t_i), dim x s_t.size()
    const copp::Matrix &dq = d.dq.value();
    const copp::Matrix &ddq = d.ddq.value();
    copp::Matrix qd(dim, s_t.size()), qdd(dim, s_t.size());
    std::size_t k = 0;
    for (std::size_t i = 0; i < s_t.size(); ++i)
    {
        while (k + 2 < s.size() && s[k + 1] <= s_t[i]) // interval k: s[k] <= s_t[i] < s[k + 1]
        {
            ++k;
        }
        const double b = (a_ra[k + 1] - a_ra[k]) / (2.0 * (s[k + 1] - s[k]));
        const double sd = std::sqrt(std::max(a_ra[k] + 2.0 * b * (s_t[i] - s[k]), 0.0)); // ds/dt
        const double sdd = b;                                                            // d2s/dt2
        for (std::size_t j = 0; j < dim; ++j)
        {
            qd(j, i) = dq(j, i) * sd;
            qdd(j, i) = ddq(j, i) * sd * sd + dq(j, i) * sdd;
        }
    }
    ```

=== "C"

    `dq_ds`、`d2q_ds2` 是第 6 步中 `copp_path_evaluate_up_to_2nd` 返回的路径导数。`qd`、`qdd` 与它们一样按列主序存放。`sqrt`、`fmax` 需要 `#include <math.h>`，`malloc` 需要 `#include <stdlib.h>`。

    ```c
    double *qd = malloc(DIM * s_t.len * sizeof(double));
    double *qdd = malloc(DIM * s_t.len * sizeof(double));
    size_t k = 0;
    for (size_t i = 0; i < s_t.len; ++i)
    {
        const double si = s_t.data[i];
        while (k + 2 < NUM_S && s[k + 1] <= si) /* interval k: s[k] <= si < s[k + 1] */
        {
            ++k;
        }
        const double b = (a_ra.data[k + 1] - a_ra.data[k]) / (2.0 * (s[k + 1] - s[k]));
        const double sd = sqrt(fmax(a_ra.data[k] + 2.0 * b * (si - s[k]), 0.0)); /* ds/dt */
        const double sdd = b;                                                     /* d2s/dt2 */
        for (size_t j = 0; j < DIM; ++j)
        {
            const size_t idx = j + i * DIM;
            qd[idx] = dq_ds.data[idx] * sd;
            qdd[idx] = d2q_ds2.data[idx] * sd * sd + dq_ds.data[idx] * sdd;
        }
    }
    free(qdd);
    free(qd);
    ```

三阶轨迹对快速上手三阶部分第 5 步的 `s_t3` 计算，要处理两端的静止区间：

=== "Rust"

    ```rust
    let (a3, b3) = (&profile.a, &profile.b);
    let (ns, nf) = profile.num_stationary;
    let last = s.len() - 1; // index of the last station
    let d = path.evaluate_up_to_3rd(&s_t3)?; // q', q'', q''' at s(t_i)
    let (dq, ddq, dddq) = (d.dq.unwrap(), d.ddq.unwrap(), d.dddq.unwrap());
    let mut qd = DMatrix::zeros(DIM, s_t3.len());
    let mut qdd = DMatrix::zeros(DIM, s_t3.len());
    let mut qddd = DMatrix::zeros(DIM, s_t3.len());
    let mut k = 0;
    for (i, &si) in s_t3.iter().enumerate() {
        // ds/dt, d2s/dt2, d3s/dt3
        let (sd, sdd, sddd) = if ns > 0 && si < s[ns] {
            // stationary block at the start: constant d3s/dt3
            let jerk = 2.0 * a3[ns].powf(1.5) / (9.0 * (s[ns] - s[0]).powi(2));
            let tau = (6.0 * (si - s[0]) / jerk).cbrt(); // time since the start
            (0.5 * jerk * tau * tau, jerk * tau, jerk)
        } else if nf > 0 && si > s[last - nf] {
            // stationary block at the end
            let jerk = 2.0 * a3[last - nf].powf(1.5) / (9.0 * (s[last] - s[last - nf]).powi(2));
            let tau = (6.0 * (s[last] - si) / jerk).cbrt(); // time to the end
            (0.5 * jerk * tau * tau, -jerk * tau, jerk)
        } else {
            while k + 1 < last && s[k + 1] <= si {
                k += 1; // interval k: s[k] <= si < s[k + 1]
            }
            let x = si - s[k];
            let c = (b3[k + 1] - b3[k]) / (s[k + 1] - s[k]);
            let sd = (a3[k] + 2.0 * b3[k] * x + c * x * x).max(0.0).sqrt();
            (sd, b3[k] + c * x, c * sd)
        };
        for j in 0..DIM {
            qd[(j, i)] = dq[(j, i)] * sd;
            qdd[(j, i)] = ddq[(j, i)] * sd * sd + dq[(j, i)] * sdd;
            qddd[(j, i)] = dddq[(j, i)] * sd.powi(3) + 3.0 * ddq[(j, i)] * sd * sdd + dq[(j, i)] * sddd;
        }
    }
    ```

=== "Python"

    ```python
    a3, b3 = np.asarray(profile.a), np.asarray(profile.b)
    ns, nf = profile.num_stationary
    last = len(s) - 1                                                      # index of the last station
    k = np.clip(np.searchsorted(s, s_t3, side="right") - 1, 0, last - 1)  # interval k: s[k] <= s_t3 < s[k+1]
    x = s_t3 - s[k]
    c = np.diff(b3) / np.diff(s)                                           # c_k of each interval
    sd = np.sqrt(np.maximum(a3[k] + 2.0 * b3[k] * x + c[k] * x**2, 0.0))  # ds/dt
    sdd = b3[k] + c[k] * x                                                 # d2s/dt2
    sddd = c[k] * sd                                                       # d3s/dt3
    if ns > 0:  # stationary block at the start: constant d3s/dt3
        blk = s_t3 < s[ns]
        jerk = 2.0 * a3[ns] ** 1.5 / (9.0 * (s[ns] - s[0]) ** 2)
        tau = np.cbrt(6.0 * (s_t3[blk] - s[0]) / jerk)                     # time since the start
        sd[blk], sdd[blk], sddd[blk] = 0.5 * jerk * tau**2, jerk * tau, jerk
    if nf > 0:  # stationary block at the end
        blk = s_t3 > s[last - nf]
        jerk = 2.0 * a3[last - nf] ** 1.5 / (9.0 * (s[last] - s[last - nf]) ** 2)
        tau = np.cbrt(6.0 * (s[last] - s_t3[blk]) / jerk)                  # time to the end
        sd[blk], sdd[blk], sddd[blk] = 0.5 * jerk * tau**2, -jerk * tau, jerk
    d = path.evaluate_up_to_3rd(s_t3)  # q', q'', q''' at s(t_i)
    qd = d.dq * sd[:, None]
    qdd = d.ddq * (sd**2)[:, None] + d.dq * sdd[:, None]
    qddd = d.dddq * (sd**3)[:, None] + 3.0 * d.ddq * (sd * sdd)[:, None] + d.dq * sddd[:, None]
    ```

=== "Matlab"

    ```matlab
    a3 = profile.a; b3 = profile.b;                        % N x 1
    ns = profile.num_stationary_start; nf = profile.num_stationary_end;
    N = numel(s);
    k = discretize(s_t3, s);                               % interval k: s(k) <= s_t3 < s(k+1)
    x = s_t3 - s(k);
    c = diff(b3) ./ diff(s);                               % c_k of each interval
    sd = sqrt(max(a3(k) + 2 * b3(k) .* x + c(k) .* x.^2, 0));  % ds/dt
    sdd = b3(k) + c(k) .* x;                               % d2s/dt2
    sddd = c(k) .* sd;                                     % d3s/dt3
    if ns > 0  % stationary block at the start: constant d3s/dt3
        blk = s_t3 < s(1 + ns);
        jerk = 2 * a3(1 + ns)^1.5 / (9 * (s(1 + ns) - s(1))^2);
        tau = nthroot(6 * (s_t3(blk) - s(1)) / jerk, 3);  % time since the start
        sd(blk) = 0.5 * jerk * tau.^2; sdd(blk) = jerk * tau; sddd(blk) = jerk;
    end
    if nf > 0  % stationary block at the end
        blk = s_t3 > s(N - nf);
        jerk = 2 * a3(N - nf)^1.5 / (9 * (s(N) - s(N - nf))^2);
        tau = nthroot(6 * (s(N) - s_t3(blk)) / jerk, 3);  % time to the end
        sd(blk) = 0.5 * jerk * tau.^2; sdd(blk) = -jerk * tau; sddd(blk) = jerk;
    end
    [~, dq, ddq, dddq] = path.evaluate_up_to_3rd(s_t3);   % dim x numel(s_t3)
    qd = dq .* sd.';
    qdd = ddq .* (sd.^2).' + dq .* sdd.';
    qddd = dddq .* (sd.^3).' + 3 * ddq .* (sd .* sdd).' + dq .* sddd.';
    ```

=== "C++"

    `std::max`、`std::sqrt`、`std::cbrt`、`std::pow` 需要 `#include <algorithm>` 和 `#include <cmath>`。

    ```cpp
    const auto &a3 = profile.a;
    const auto &b3 = profile.b;
    const std::size_t ns = profile.num_stationary_start, nf = profile.num_stationary_end;
    const std::size_t last = s.size() - 1; // index of the last station
    auto d = path.evaluate_up_to_3rd(s_t3); // q', q'', q''' at s(t_i)
    const copp::Matrix &dq = d.dq.value();
    const copp::Matrix &ddq = d.ddq.value();
    const copp::Matrix &dddq = d.dddq.value();
    copp::Matrix qd(dim, s_t3.size()), qdd(dim, s_t3.size()), qddd(dim, s_t3.size());
    std::size_t k = 0;
    for (std::size_t i = 0; i < s_t3.size(); ++i)
    {
        const double si = s_t3[i];
        double sd = 0.0, sdd = 0.0, sddd = 0.0; // ds/dt, d2s/dt2, d3s/dt3
        if (ns > 0 && si < s[ns])
        {
            // stationary block at the start: constant d3s/dt3
            sddd = 2.0 * std::pow(a3[ns], 1.5) / (9.0 * std::pow(s[ns] - s[0], 2));
            const double tau = std::cbrt(6.0 * (si - s[0]) / sddd); // time since the start
            sd = 0.5 * sddd * tau * tau;
            sdd = sddd * tau;
        }
        else if (nf > 0 && si > s[last - nf])
        {
            // stationary block at the end
            sddd = 2.0 * std::pow(a3[last - nf], 1.5) / (9.0 * std::pow(s[last] - s[last - nf], 2));
            const double tau = std::cbrt(6.0 * (s[last] - si) / sddd); // time to the end
            sd = 0.5 * sddd * tau * tau;
            sdd = -sddd * tau;
        }
        else
        {
            while (k + 1 < last && s[k + 1] <= si) // interval k: s[k] <= si < s[k + 1]
            {
                ++k;
            }
            const double x = si - s[k];
            const double c = (b3[k + 1] - b3[k]) / (s[k + 1] - s[k]);
            sd = std::sqrt(std::max(a3[k] + 2.0 * b3[k] * x + c * x * x, 0.0));
            sdd = b3[k] + c * x;
            sddd = c * sd;
        }
        for (std::size_t j = 0; j < dim; ++j)
        {
            qd(j, i) = dq(j, i) * sd;
            qdd(j, i) = ddq(j, i) * sd * sd + dq(j, i) * sdd;
            qddd(j, i) = dddq(j, i) * sd * sd * sd + 3.0 * ddq(j, i) * sd * sdd + dq(j, i) * sddd;
        }
    }
    ```

=== "C"

    `qd`、`qdd`、`qddd` 与 `dq3` 等一样按列主序存放。`sqrt`、`cbrt`、`pow`、`fmax` 需要 `#include <math.h>`，`malloc` 需要 `#include <stdlib.h>`。

    ```c
    struct CoppMatrixF64 q3 = {0}, dq3 = {0}, ddq3 = {0}, dddq3 = {0};
    CHECK(copp_path_evaluate_up_to_3rd(
        path, (struct CoppSliceF64){s_t3.data, s_t3.len}, &q3, &dq3, &ddq3, &dddq3));
    const double *a3 = profile.a.data, *b3 = profile.b.data;
    const size_t ns = profile.num_stationary_start, nf = profile.num_stationary_end;
    const size_t last = NUM_S - 1; /* index of the last station */
    double *qd = malloc(DIM * s_t3.len * sizeof(double));
    double *qdd = malloc(DIM * s_t3.len * sizeof(double));
    double *qddd = malloc(DIM * s_t3.len * sizeof(double));
    size_t k = 0;
    for (size_t i = 0; i < s_t3.len; ++i)
    {
        const double si = s_t3.data[i];
        double sd = 0.0, sdd = 0.0, sddd = 0.0; /* ds/dt, d2s/dt2, d3s/dt3 */
        if (ns > 0 && si < s[ns])
        {
            /* stationary block at the start: constant d3s/dt3 */
            sddd = 2.0 * pow(a3[ns], 1.5) / (9.0 * pow(s[ns] - s[0], 2.0));
            const double tau = cbrt(6.0 * (si - s[0]) / sddd); /* time since the start */
            sd = 0.5 * sddd * tau * tau;
            sdd = sddd * tau;
        }
        else if (nf > 0 && si > s[last - nf])
        {
            /* stationary block at the end */
            sddd = 2.0 * pow(a3[last - nf], 1.5) / (9.0 * pow(s[last] - s[last - nf], 2.0));
            const double tau = cbrt(6.0 * (s[last] - si) / sddd); /* time to the end */
            sd = 0.5 * sddd * tau * tau;
            sdd = -sddd * tau;
        }
        else
        {
            while (k + 1 < last && s[k + 1] <= si) /* interval k: s[k] <= si < s[k + 1] */
            {
                ++k;
            }
            const double x = si - s[k];
            const double c = (b3[k + 1] - b3[k]) / (s[k + 1] - s[k]);
            sd = sqrt(fmax(a3[k] + 2.0 * b3[k] * x + c * x * x, 0.0));
            sdd = b3[k] + c * x;
            sddd = c * sd;
        }
        for (size_t j = 0; j < DIM; ++j)
        {
            const size_t idx = j + i * DIM;
            qd[idx] = dq3.data[idx] * sd;
            qdd[idx] = ddq3.data[idx] * sd * sd + dq3.data[idx] * sdd;
            qddd[idx] = dddq3.data[idx] * sd * sd * sd + 3.0 * ddq3.data[idx] * sd * sdd + dq3.data[idx] * sddd;
        }
    }
    free(qddd);
    free(qdd);
    free(qd);
    copp_matrix_f64_free(dddq3);
    copp_matrix_f64_free(ddq3);
    copp_matrix_f64_free(dq3);
    copp_matrix_f64_free(q3);
    ```

快速上手的例子中，二阶轨迹在各采样时刻的速度前馈最大为上限的 92.9%，加速度前馈最大为上限的 1.0017 倍，超出的 0.17% 在路径末端附近的离散点之间；三阶轨迹的速度、加速度、加加速度前馈最大分别为上限的 76.2%、1.00017 倍和 0.99998 倍。离散点之间的超出见[结果核验](verify.md#discrete-vs-continuous)。用[均匀拉伸](#tail)处理末尾时，前馈还要分别乘以 $f$、$f^2$、$f^3$。

## 二阶轨迹与三阶轨迹的差别 { #second-vs-third }

| | 二阶轨迹 | 三阶轨迹 |
| --- | --- | --- |
| 采样 $s(t)$ | `t_to_s_topp2`，只需要 $a$ | `t_to_s_topp3`，需要 $a$、$b$ 和静止区间数 |
| 加速度 | 在离散点处跳变 | 连续 |
| 加加速度 | 没有确定的值 | 有界，满足加加速度约束 |
| 可以下发的前馈 | 速度、加速度 | 速度、加速度、加加速度 |
| 起点、终点附近 | 第一个、最后一个区间内 $\ddot s$ 是常数，起动、停止时加速度直接跳变 | 静止区间内 $\dddot s$ 是常数，$\ddot s$ 从 0 开始线性变化；快速上手中开头这一段约 23 ms |

- **二阶轨迹的加加速度随周期变化。** 加速度在离散点处跳变 $\Delta\ddot q$ 时，按周期 $T$ 差分得到的加加速度约为 $\Delta\ddot q/T$，周期越短越大。快速上手的二阶轨迹加速度直接在 $\pm2$ 之间切换，加加速度没有上界。
- **三阶轨迹的加加速度在离散点处可以跳变**，但大小受加加速度约束限制，加速度前馈连续变化。
- 二阶与三阶在终端时间、加速度曲线上的完整对比，见[二阶与三阶对比](../examples/second-vs-third.md#results)。
