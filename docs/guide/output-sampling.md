# Output at the Control Period

The solver returns $a$ at the stations; the third-order solvers also return $b$ and the numbers of stationary intervals. Before you send the trajectory to the controller, you have to compute the position at each instant of the control period $T$, and often the velocity, acceleration and jerk feedforward as well. The [Quickstart](../get-started/quickstart.md#topp2-step-6) already shows how to output positions on a uniform time grid. This page explains how to choose the sample times, how to handle the last fraction of a period, how to join segments when you output them one at a time, how to compute feedforward from the path derivatives, and how second-order and third-order trajectories differ. For the formulas used, see [Output and Time Reconstruction](../formulation/time-reconstruction.md). The code on this page continues from the variables in the Quickstart.

## Sample times { #sampling }

First compute the time `t_s` at which each station is reached with `s_to_t_topp2` (`s_to_t_topp3` for third order; `copp_s_to_t_2nd` and `copp_s_to_t_3rd` in C), then use the functions below to compute $s(t)$ at the times you choose. The times can lie on a uniform time grid $t_i=t_0+iT$, or you can give them yourself.

| Language | Uniform time grid                                                         | Custom sample times                                      |
| -------- | ------------------------------------------------------------------------- | -------------------------------------------------------- |
| Rust     | `UniformTimeGrid(t0, dt, include_final)`                                  | `NonUniformTimeGrid(&t_sample)`                          |
| Python   | `t_to_s_topp2_uniform(s, a, t_s, dt, t0=t0, include_final=...)`           | `t_to_s_topp2_samples(s, a, t_s, t_sample)`              |
| Matlab   | `t_to_s_topp2(s, a, t_s, dt=dt, t0=t0, include_final=...)`                | `t_to_s_topp2(s, a, t_s, t_sample=t_sample)`             |
| C++      | `t_to_s_topp2_uniform(s, a, t_s, dt, TimeGridOptions{t0, include_final})` | `t_to_s_topp2_samples(s, a, t_s, t_sample)`              |
| C        | `copp_t_to_s_uniform_2nd(s, a, t_s, t0, dt, include_final, &s_t)`         | `copp_t_to_s_non_uniform_2nd(s, a, t_s, t_sample, &s_t)` |

In Rust, both cases call `t_to_s_topp2(&s, &a, &t_s, mode)`; the table lists the values of `mode`, which are the two variants of `InterpolationMode`. In Python, Matlab and C++, the functions are in `copp.interpolation` (`copp::interpolation` in C++). For a third-order trajectory, replace `topp2` in the function name with `topp3` (in C, replace `2nd` with `3rd`), and replace $a$ with the full third-order result: `profile.as_parts()` in Rust, $a$, $b$ and the two numbers of stationary intervals in C, and `profile` itself in the other languages.

- **The sample times must be strictly increasing.** Sample times before the time of the first station or after the time of the last station give NaN for $s$.
- **Start time.** When you compute `t_s`, you can give a start time $t_0$ (0 in the Quickstart; written `t0=...` in Matlab). It shifts all of `t_s`, and the sample times must then be given on the shifted time axis. You need this when you output segment by segment; see [Segmented output](#segments).
- **`include_final` appends the final point**, that is, $s_N$ at $t=t(s_N)$; see the next section.

## The last fraction of a period { #tail }

The terminal time $t_\text{f}$ is usually not a whole multiple of the control period. In the Quickstart, for example, $t_\text{f}=2.3369\ \text{s}$ and $T=1\ \text{ms}$. The last part of the motion before the end point is shorter than one period. There are two ways to handle it:

- **Append the final point.** Append the final point at the end of the uniform time grid (`include_final`); the controller sends it in the next period. The last bit of motion was shorter than one period but is now sent over a full period, so this step is slowed down. When the trajectory comes to rest, the displacement in this step is very small and the effect is negligible. The Quickstart uses this method.
- **Uniform stretch.** Take $m=\lceil t_\text{f}/T\rceil$, sample at $t_i=i\,t_\text{f}/m$ ($i=0,1,\dots,m$), and send the samples one per period $T$; the $m$-th period then reaches the end point exactly. This slows the whole trajectory down uniformly by the factor $f=t_\text{f}/(mT)$, which is at least $1-T/t_\text{f}$. The velocity, acceleration and jerk of each axis become $f$, $f^2$ and $f^3$ times their original values, so the axis velocity, acceleration and jerk limits are still satisfied. Other constraints, such as torque, must be verified again; see [Verify Results](verify.md#time-domain). In the Quickstart example, $m=2337$ and $f=0.99996$.

The code for a uniform stretch (second-order trajectory):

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

    `std::ceil` needs `#include <cmath>`.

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

    `ceil` needs `#include <math.h>`, and `malloc` needs `#include <stdlib.h>`.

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

The last sample time must equal $t_\text{f}$ exactly; a slightly larger one gives NaN for $s$. That is why Rust, C++ and C compute $i/m$ times $t_\text{f}$, not $i$ times $t_\text{f}/m$. In Python and Matlab, `linspace` itself makes the last point equal to $t_\text{f}$.

## Segmented output { #segments }

When you solve segment by segment, for example with a [receding window](grid.md#receding-window), you can output each segment as soon as it is committed. The times of the segments must join up, and the sample times must stay on one uniform grid:

1. **Join the time axes.** When you call `s_to_t_*` for segment $j$, take as its start time the time $\tau_j$ at the end of the previous segment (0 for the first segment). The `t_s` of all segments then form one time axis.
2. **Join the sample times.** Take every sample time from the global grid $iT$. Segment $j$ handles the times with $\tau_j<iT\le\tau_{j+1}$ (the first segment also includes $t=0$), that is, $i$ from $\lfloor\tau_j/T\rfloor+1$ to $\lfloor\tau_{j+1}/T\rfloor$, and computes $s$ at them with custom sample times. Each time then belongs to exactly one segment, so no sample is repeated or missed at the joints.
3. **Only the last segment handles the tail.** In the other segments, the last fraction of a period is picked up by the first sample time of the next segment, so do not append the final point. Handle the last segment as in [the previous section](#tail).

When you split a third-order trajectory into segments, $a$ and $b$ must be the same on both sides of each joint; see [Joining segments](boundary.md#junction-3rd).

## Feedforward from the path derivatives { #derivatives }

The position comes directly from $\boldsymbol q(s(t_i))$. The velocity, acceleration and jerk feedforward follow from the chain rule:

$$
\dot{\boldsymbol q}=\boldsymbol q'\dot s,\qquad
\ddot{\boldsymbol q}=\boldsymbol q''\dot s^2+\boldsymbol q'\ddot s,\qquad
\dddot{\boldsymbol q}=\boldsymbol q'''\dot s^3+3\boldsymbol q''\dot s\ddot s+\boldsymbol q'\dddot s,
$$

where the path derivatives $\boldsymbol q'$, $\boldsymbol q''$ and $\boldsymbol q'''$ are computed at $s(t_i)$ with `evaluate_up_to_2nd` and `evaluate_up_to_3rd` of the path object. $\dot s$, $\ddot s$ and $\dddot s$ are computed directly from $a(s)$ and $b(s)$ in the interval that contains the sample point; you do not need to difference the position sequence:

- **Second-order trajectory**, in interval $k$: $\dot s=\sqrt{a_k+2b_k\sigma}$ and $\ddot s=b_k$, where $\sigma=s-s_k$ and $b_k=(a_{k+1}-a_k)/(2\Delta s_k)$. $\ddot s$ jumps at the stations, so a second-order trajectory has no jerk feedforward.
- **Third-order trajectory**, in an ordinary interval $k$: $\dot s=\sqrt{a_k+2b_k\sigma+c_k\sigma^2}$, $\ddot s=b_k+c_k\sigma$ and $\dddot s=c_k\dot s$, where $c_k=(b_{k+1}-b_k)/\Delta s_k$.
- **In the first $N_\text{s}$ intervals of a third-order trajectory that starts from rest**, $\dddot s$ is the constant $\dddot s_0=2a_{N_\text{s}}^{3/2}/(9\ell^2)$, where $\ell=s_{N_\text{s}}-s_0$. Solve $s-s_0=\tfrac16\dddot s_0\tau^3$ for the time $\tau$ since leaving the start; then $\dot s=\tfrac12\dddot s_0\tau^2$ and $\ddot s=\dddot s_0\tau$. The last $N_\text{f}$ intervals, which come to rest, are handled with time reversed: $\tau$ becomes the time still needed to reach the end point, $\ddot s$ takes a minus sign, and $\dddot s$ is still a positive constant. See [Stationary intervals](../formulation/time-reconstruction.md#stationary).

The code below computes the velocity and acceleration feedforward of the second-order trajectory at `s_t` from Step 6 of the Quickstart. When a sample point falls exactly on a station, $\ddot s$ takes the value of the interval to its right; the last point takes the value of the last interval.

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

    `std::max` and `std::sqrt` need `#include <algorithm>` and `#include <cmath>`.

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

    `dq_ds` and `d2q_ds2` are the path derivatives returned by `copp_path_evaluate_up_to_2nd` in Step 6. `qd` and `qdd` are stored in column-major order, like them. `sqrt` and `fmax` need `#include <math.h>`, and `malloc` needs `#include <stdlib.h>`.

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

For the third-order trajectory, the code computes the feedforward at `s_t3` from Step 5 of the third-order part of the Quickstart, and it has to handle the stationary intervals at both ends:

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

    `std::max`, `std::sqrt`, `std::cbrt` and `std::pow` need `#include <algorithm>` and `#include <cmath>`.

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

    `qd`, `qdd` and `qddd` are stored in column-major order, like `dq3` and the other path derivatives. `sqrt`, `cbrt`, `pow` and `fmax` need `#include <math.h>`, and `malloc` needs `#include <stdlib.h>`.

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

In the Quickstart example, the largest velocity feedforward of the second-order trajectory over all sample times is 92.9% of the limit, and the largest acceleration feedforward is 1.0017 times the limit; the 0.17% excess lies between stations near the end of the path. For the third-order trajectory, the largest velocity, acceleration and jerk feedforward are 76.2%, 1.00017 times and 0.99998 times the limits. For excesses between stations, see [Verify Results](verify.md#discrete-vs-continuous). When you handle the tail with a [uniform stretch](#tail), also multiply the feedforward by $f$, $f^2$ and $f^3$ respectively.

## How second-order and third-order trajectories differ { #second-vs-third }

|                               | Second-order trajectory                                                                                     | Third-order trajectory                                                                                                                                  |
| ----------------------------- | ----------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Sampling $s(t)$               | `t_to_s_topp2`, needs only $a$                                                                              | `t_to_s_topp3`, needs $a$, $b$ and the numbers of stationary intervals                                                                                  |
| Acceleration                  | Jumps at the stations                                                                                       | Continuous                                                                                                                                              |
| Jerk                          | Has no defined value                                                                                        | Bounded; satisfies the jerk constraints                                                                                                                 |
| Feedforward that can be sent  | Velocity, acceleration                                                                                      | Velocity, acceleration, jerk                                                                                                                            |
| Near the start and end points | $\ddot s$ is constant in the first and last intervals, so the acceleration jumps when starting and stopping | $\dddot s$ is constant in the stationary intervals, and $\ddot s$ changes linearly from 0; in the Quickstart, this block at the start lasts about 23 ms |

- **The jerk of a second-order trajectory depends on the period.** When the acceleration jumps by $\Delta\ddot q$ at a station, the jerk obtained by differencing over the period $T$ is about $\Delta\ddot q/T$, and the shorter the period, the larger it is. The acceleration of the second-order trajectory in the Quickstart switches directly between $\pm2$, so its jerk has no upper bound.
- **The jerk of a third-order trajectory can jump at the stations**, but its size is limited by the jerk constraints, and the acceleration feedforward changes continuously.
- For a full comparison of second and third order in terminal time and acceleration profiles, see [Second Order vs. Third Order](../examples/second-vs-third.md#results).
