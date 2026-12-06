# Set Constraints

Constraints apply at stations: each constraint is an inequality in $a=\dot s^2$ and $b=\ddot s$ at that station, and in third-order problems also in $c=\dddot s/\dot s$. This page first explains the kinds of constraints and the rules for setting them. It then covers asymmetric, piecewise and $s$-varying constraints, torque constraints, and the low-level interface that writes constraint rows directly.

## Kinds of constraints { #kinds }

Joint velocity, acceleration and jerk can be expressed in terms of the path derivatives and $a$, $b$ and $c$:

$$
\dot{\boldsymbol q}=\boldsymbol q'\sqrt a,\qquad
\ddot{\boldsymbol q}=\boldsymbol q''a+\boldsymbol q'b,\qquad
\dddot{\boldsymbol q}=\sqrt a\,\bigl(\boldsymbol q'''a+3\boldsymbol q''b+\boldsymbol q'c\bigr).
$$

So the constraints at each station fall into three classes, which the library calls first-, second- and third-order constraints:

| Order | Form | Physical limits | Path derivatives needed |
| ---- | ---- | ------------------ | -------------- |
| First | $a\le a_{\max}$ | Velocity | $\boldsymbol q'$ |
| Second | $f_a a+f_b b\le f_{\max}$ | Acceleration, torque | $\boldsymbol q'$, $\boldsymbol q''$; torque also needs $\boldsymbol q$ |
| Third | $\sqrt a\,(g_a a+g_b b+g_c c+g_d)\le g_{\max}$ | Jerk | $\boldsymbol q'$, $\boldsymbol q''$, $\boldsymbol q'''$ |

- Second-order algorithms (TOPP2-RA, COPP2-SOCP) use only first- and second-order constraints; jerk limits have no effect on them. Third-order algorithms (TOPP3-SOCP, TOPP3-LP, COPP3-SOCP) use all three classes.
- Before adding constraints, append the stations and write the path derivatives into `Robot` (see [step 2 of the Quickstart](../get-started/quickstart.md#topp2-step-2)). The constraint coefficients are computed from these derivatives. Derivatives up to second order are enough for velocity, acceleration and torque limits; jerk limits need the third derivative. If derivatives are missing, you get the error `Required derivative data (...) is not fully available`.

## Rules for setting constraints { #rules }

The most common constraints are upper and lower limits on each axis. For the interfaces and how to use them, see [velocity and acceleration limits](../get-started/quickstart.md#topp2-step-3) and [jerk limits](../get-started/quickstart.md#topp3-step-1) in the Quickstart. Keep the following in mind:

- **Upper limits must be greater than 0, and lower limits less than 0.** This ensures that the state at rest ($a=b=c=0$) always satisfies the constraints. A limit of 0 or a limit with the wrong sign gives the error `... requires strict signed limits at every station ...`.
- **For an axis that needs no limit, use infinite limits.** Set the upper limit to $+\infty$ and the lower limit to $-\infty$. Infinity is written `f64::INFINITY` in Rust, `np.inf` in Python, `Inf` in Matlab, `std::numeric_limits<double>::infinity()` in C++ and `INFINITY` in C.
- **Constraints only accumulate.** Every constraint added at the same station must hold, so the tightest one takes effect. A looser constraint added later does not override an earlier one. To relax a constraint, create a new `Robot`.
- **Constraints are added by station index.** Each call applies only to a run of consecutive stations starting at a given index. For the indexing rules, see [Station buffer](grid.md#station-buffer).

## Asymmetric, piecewise and *s*-varying constraints { #varying }

Upper and lower limits are given separately, so they can be asymmetric; for example, a vertical axis may accelerate differently in its two directions. Each call applies only to a run of stations, so limits can be piecewise. Limit values can also differ at every station. Each row of the table below changes the Quickstart limits (velocity limit 1 and acceleration limit 2 on each axis) and solves with TOPP2-RA:

| Limits | $t_\text{f}$ (s) |
| ---- | ---------------: |
| Quickstart limits | 2.3369 |
| Acceleration range of axis 2 changed to $[-1,3]$ | 2.6072 |
| Velocity limit changed to 0.5 from $s=0.5$ on | 2.6282 |
| Both of the above changes | 2.8875 |
| Velocity limit varying with $s$: $v_{\max}(s)=1-0.5\sin\pi s$ | 2.5092 |

### Asymmetric and piecewise constraints { #asymmetric-piecewise }

The code below matches row 4 of the table: the velocity limit is 1 on the first half of the stations and 0.5 on the second half, and the acceleration range of axis 2 is $[-1,3]$.

=== "Rust"

    ```rust
    let (vel_max, vel_min) = ([1.0, 1.0], [-1.0, -1.0]);
    let (slow_max, slow_min) = ([0.5, 0.5], [-0.5, -0.5]);
    let (acc_max, acc_min) = ([2.0, 3.0], [-2.0, -1.0]);
    robot
        .with_axial_velocity((vel_max.as_slice(), 500), (vel_min.as_slice(), 500), 0)? // stations 0..499
        .with_axial_velocity((slow_max.as_slice(), n - 500), (slow_min.as_slice(), n - 500), 500)? // 500..1000
        .with_axial_acceleration((acc_max.as_slice(), n), (acc_min.as_slice(), n), 0)?;
    ```

=== "Python"

    ```python
    vel_max = np.array([1.0, 1.0])
    robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=500)                    # stations 0..499
    robot.add_velocity_limits(0.5 * vel_max, -0.5 * vel_max, start_idx_s=500, length=n - 500)  # 500..1000
    robot.add_acceleration_limits(np.array([2.0, 3.0]), np.array([-2.0, -1.0]), start_idx_s=0, length=n)
    ```

=== "Matlab"

    In Matlab, station indices start at 1, so $s=0.5$ is station 501. If you omit `length`, the limits apply up to the last station.

    ```matlab
    robot.add_velocity_limits([1; 1], [-1; -1], start_idx_s=1, length=500);  % stations 1..500
    robot.add_velocity_limits([0.5; 0.5], [-0.5; -0.5], start_idx_s=501);    % stations 501..1001
    robot.add_acceleration_limits([2; 3], [-2; -1]);
    ```

=== "C++"

    ```cpp
    const std::vector<double> vel_max{1.0, 1.0}, vel_min{-1.0, -1.0};
    const std::vector<double> slow_max{0.5, 0.5}, slow_min{-0.5, -0.5};
    const std::vector<double> acc_max{2.0, 3.0}, acc_min{-2.0, -1.0};
    robot.add_velocity_limits(vel_max, vel_min, 0, 500)           // stations 0..499
        .add_velocity_limits(slow_max, slow_min, 500, n - 500)    // stations 500..1000
        .add_acceleration_limits(acc_max, acc_min, 0, n);
    ```

=== "C"

    ```c
    const double vel_max[DIM] = {1.0, 1.0}, vel_min[DIM] = {-1.0, -1.0};
    const double slow_max[DIM] = {0.5, 0.5}, slow_min[DIM] = {-0.5, -0.5};
    const double acc_max[DIM] = {2.0, 3.0}, acc_min[DIM] = {-2.0, -1.0};
    CHECK(copp_add_axial_velocity_limits( /* stations 0..499 */
        robot, 0, 500, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
    CHECK(copp_add_axial_velocity_limits( /* stations 500..1000 */
        robot, 500, NUM_S - 500, (struct CoppSliceF64){slow_max, DIM}, (struct CoppSliceF64){slow_min, DIM}));
    CHECK(copp_add_axial_acceleration_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){acc_max, DIM}, (struct CoppSliceF64){acc_min, DIM}));
    ```

Because constraints only accumulate, you can also build the piecewise limit by first setting a velocity limit of 1 on the whole path and then 0.5 on the second half; the result is the same. The reverse does not work: if you first set 0.5 on the whole path and then 1 on the first half, the later limit of 1 has no effect.

### Constraints that vary with *s* { #s-varying }

When limit values vary with $s$, give the upper and lower limits as matrices with one column per station. Below, the velocity limit drops from 1 at both ends to 0.5 in the middle: $v_{\max}(s)=1-0.5\sin\pi s$. The solution satisfies $|\dot q_i|\le v_{\max}(s)$ at every station, with equality at some of them.

=== "Rust"

    ```rust
    use nalgebra::DMatrix;

    let pi = std::f64::consts::PI;
    let vel_max = DMatrix::from_fn(2, n, |_, k| 1.0 - 0.5 * (pi * s[k]).sin()); // 2 x n
    let vel_min = -&vel_max;
    robot.with_axial_velocity(&vel_max.as_view(), &vel_min.as_view(), 0)?;
    ```

=== "Python"

    By default each station is one row, so the matrix has shape `(n, dim)`. If your data is `(dim, n)`, add the argument `layout=copp.MatrixLayout.DIM_MAJOR`.

    ```python
    v = 1.0 - 0.5 * np.sin(np.pi * s)    # one value per station
    vel_max = np.column_stack([v, v])    # shape (n, 2)
    robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
    ```

=== "Matlab"

    ```matlab
    v = 1 - 0.5 * sin(pi * s(:).');   % 1-by-n, one value per station
    vel_max = [v; v];                 % 2-by-n
    robot.add_velocity_limits(vel_max, -vel_max);
    ```

=== "C++"

    ```cpp
    const double pi = std::acos(-1.0);
    copp::Matrix vel_max(dim, n), vel_min(dim, n);  // dim x n
    for (std::size_t k = 0; k < n; ++k)
    {
        for (std::size_t i = 0; i < dim; ++i)
        {
            vel_max(i, k) = 1.0 - 0.5 * std::sin(pi * s[k]);
            vel_min(i, k) = -vel_max(i, k);
        }
    }
    robot.add_velocity_limits(vel_max.view(), vel_min.view(), 0);
    ```

=== "C"

    ```c
    static double vel_max[DIM * NUM_S], vel_min[DIM * NUM_S]; /* DIM x NUM_S, column-major */
    for (size_t k = 0; k < NUM_S; ++k)
    {
        for (size_t i = 0; i < DIM; ++i)
        {
            vel_max[i + k * DIM] = 1.0 - 0.5 * sin(3.141592653589793 * s[k]);
            vel_min[i + k * DIM] = -vel_max[i + k * DIM];
        }
    }
    CHECK(copp_add_axial_velocity_limits_matrix(robot, 0,
                                                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(vel_max, DIM, NUM_S),
                                                COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(vel_min, DIM, NUM_S)));
    ```

Acceleration, jerk and torque limits take matrices in the same way.

## Torque constraints { #torque }

### Form of the dynamics model { #torque-model }

The torque constraint $\boldsymbol\tau_{\min}\le\boldsymbol\tau\le\boldsymbol\tau_{\max}$ needs the inverse dynamics, which computes the required joint torque $\boldsymbol\tau$ from $\boldsymbol q$, $\dot{\boldsymbol q}$ and $\ddot{\boldsymbol q}$. COPP requires the inverse dynamics to have the form

$$
\boldsymbol\tau=\boldsymbol M(\boldsymbol q)\,\ddot{\boldsymbol q}+\boldsymbol C(\boldsymbol q,\dot{\boldsymbol q})\,\dot{\boldsymbol q}+\boldsymbol g(\boldsymbol q)+\boldsymbol f\bigl(\boldsymbol q,\operatorname{sgn}\dot{\boldsymbol q}\bigr),
$$

where $\boldsymbol M$ is the inertia matrix, $\boldsymbol C$ accounts for the Coriolis and centrifugal forces, $\boldsymbol g$ is the gravity term, and $\boldsymbol f$ is friction that depends only on the direction of velocity, such as Coulomb friction. Substituting the expressions for $\dot{\boldsymbol q}$ and $\ddot{\boldsymbol q}$, for forward motion along the path ($\dot s>0$) the torque

$$
\boldsymbol\tau=\bigl(\boldsymbol M\boldsymbol q''+\boldsymbol C(\boldsymbol q,\boldsymbol q')\,\boldsymbol q'\bigr)\,a+\boldsymbol M\boldsymbol q'\,b+\boldsymbol g(\boldsymbol q)+\boldsymbol f\bigl(\boldsymbol q,\operatorname{sgn}\boldsymbol q'\bigr)
$$

is an affine function of $a$ and $b$, so the upper and lower torque limits of every axis become second-order constraints.

You only provide the inverse dynamics function; you do not supply $\boldsymbol M$, $\boldsymbol C$ and the other terms separately. The library calls the function 4 times at each station and computes the coefficients of the expression above from the differences of the results. The inverse dynamics function must therefore follow the form above exactly:

- $\boldsymbol C$ is homogeneous of degree one in velocity, that is, $\boldsymbol C(\boldsymbol q,\lambda\dot{\boldsymbol q})=\lambda\,\boldsymbol C(\boldsymbol q,\dot{\boldsymbol q})$. Coriolis and centrifugal terms derived from rigid-body dynamics always satisfy this.
- Friction depends only on the direction of velocity. At zero velocity the direction must be 0, not $\pm1$; we suggest treating any $|\dot q_i|\le10^{-16}$ as 0.
- No other terms are allowed, such as viscous friction $\boldsymbol B\dot{\boldsymbol q}$. Viscous friction is proportional to $\sqrt a$ and is not an affine function of $a$ and $b$. The coefficients the library computes are then exact only at $a=1$ and $a=2$, and at other speeds the torque exceeds its limits. In the [example below](#torque-example), adding viscous friction of $B=2\ \text{N·m·s/rad}$ to both axes makes the actual torque of axis 2 reach −5.03 N·m, about 0.6% beyond the lower limit. If viscous friction cannot be ignored, remove it from the inverse dynamics and tighten both torque limits by $B\,\dot q_{\max}$. Done this way in the same example, the torque of axis 2 with viscous friction included peaks at 4.9992 N·m, within the limit.

Also note the following:

- **The torque range must contain the gravity and friction torques.** Along the whole path, the limits must strictly contain $\boldsymbol g(\boldsymbol q)+\boldsymbol f(\boldsymbol q,\operatorname{sgn}\boldsymbol q')$. Otherwise the state at rest violates the constraints, and solving fails with the error `The reachable set is empty at index ...`. The smaller the margin, the less torque is left for acceleration and deceleration, and the longer the terminal time.
- **Without inverse dynamics, a unit point mass is assumed.** Then $\boldsymbol\tau=\ddot{\boldsymbol q}$, and torque limits are the same as acceleration limits.
- **Callback cost.** The inverse dynamics is called when you add torque limits, 4 times per station. In the example below, adding the torque limits in Python takes about 17 ms (1001 stations), while adding acceleration limits takes about 0.04 ms.

### Example: planar two-link arm { #torque-example }

Treat the Quickstart path as the two joint angles (in rad) of a two-link arm in a vertical plane: $q_1$ is measured from the horizontal, and $q_2$ is the angle of link 2 relative to link 1. Both links are uniform rods 0.5 m long, with masses of 2 kg and 1 kg. The limits are $|\dot q_i|\le1\ \text{rad/s}$, $|\tau_1|\le20\ \text{N·m}$ and $|\tau_2|\le5\ \text{N·m}$.

=== "Rust"

    The inverse dynamics model implements the two traits `RobotBasic` and `RobotTorque`. Create `Robot` with it in place of the dimension `DIM` used in the Quickstart. When the torque cannot be computed, return `Err(RobotDynamicsError::new(...))`.

    ```rust
    use copp::diag::RobotDynamicsError;
    use copp::robot::{Robot, RobotBasic, RobotTorque};

    /// Planar two-link arm in a vertical plane; q[0] is measured from the horizontal.
    struct TwoLink;

    impl RobotBasic for TwoLink {
        fn dim(&self) -> usize {
            2
        }
    }

    impl RobotTorque for TwoLink {
        fn inverse_dynamics(
            &self,
            q: &[f64],
            dq: &[f64],
            ddq: &[f64],
            tau: &mut [f64],
        ) -> Result<(), RobotDynamicsError> {
            let (m1, m2) = (2.0, 1.0); // link masses (kg)
            let (l, lc) = (0.5, 0.25); // link length, joint to centre of mass (m)
            let (i1, i2) = (m1 * l * l / 12.0, m2 * l * l / 12.0);
            let g = 9.81;
            let (c2, s2) = (q[1].cos(), q[1].sin());
            let m11 = i1 + i2 + m1 * lc * lc + m2 * (l * l + lc * lc + 2.0 * l * lc * c2);
            let m12 = i2 + m2 * (lc * lc + l * lc * c2);
            let m22 = i2 + m2 * lc * lc;
            let h = m2 * l * lc * s2;
            let g2 = m2 * lc * g * (q[0] + q[1]).cos();
            let g1 = (m1 * lc + m2 * l) * g * q[0].cos() + g2;
            tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] + dq[1]) * dq[1] + g1;
            tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
            Ok(())
        }
    }

    let mut robot = Robot::with_capacity(TwoLink, n);
    robot.with_s(s.as_slice())?.with_q_from_path_2nd(&path, 0, n)?;
    let (vel_max, vel_min) = ([1.0, 1.0], [-1.0, -1.0]);
    let (tau_max, tau_min) = ([20.0, 5.0], [-20.0, -5.0]);
    robot
        .with_axial_velocity((vel_max.as_slice(), n), (vel_min.as_slice(), n), 0)?
        .with_axial_torque((tau_max.as_slice(), n), (tau_min.as_slice(), n), 0)?;
    ```

=== "Python"

    The callback receives arrays of shape `(dim,)`, and its return value must also convert to an array of shape `(dim,)`. You can also pass an object with an `inverse_dynamics(q, dq, ddq)` method, or set the callback after creation with `robot.set_inverse_dynamics(...)`.

    ```python
    M1, M2 = 2.0, 1.0      # link masses (kg)
    L, LC = 0.5, 0.25      # link length, joint to centre of mass (m)
    I1, I2 = M1 * L**2 / 12, M2 * L**2 / 12
    G = 9.81


    def two_link(q, dq, ddq):
        """Planar two-link arm in a vertical plane; q[0] is measured from the horizontal."""
        c2, s2 = np.cos(q[1]), np.sin(q[1])
        m11 = I1 + I2 + M1 * LC**2 + M2 * (L**2 + LC**2 + 2 * L * LC * c2)
        m12 = I2 + M2 * (LC**2 + L * LC * c2)
        m22 = I2 + M2 * LC**2
        h = M2 * L * LC * s2
        g2 = M2 * LC * G * np.cos(q[0] + q[1])
        g1 = (M1 * LC + M2 * L) * G * np.cos(q[0]) + g2
        return np.array([
            m11 * ddq[0] + m12 * ddq[1] - h * (2 * dq[0] + dq[1]) * dq[1] + g1,
            m12 * ddq[0] + m22 * ddq[1] + h * dq[0] ** 2 + g2,
        ])


    robot = copp.Robot(dim, capacity=n, inverse_dynamics=two_link)
    robot.append_s(s)
    robot.set_q_from_path_2nd(path, 0, n)
    vel_max, tau_max = np.array([1.0, 1.0]), np.array([20.0, 5.0])
    robot.add_velocity_limits(vel_max, -vel_max, start_idx_s=0, length=n)
    robot.add_torque_limits(tau_max, -tau_max, start_idx_s=0, length=n)
    ```

=== "Matlab"

    Save the inverse dynamics as the function file `two_link.m`. The callback is called one point at a time: its arguments are `dim`×1 column vectors, and it returns a vector of `dim` elements.

    ```matlab
    function tau = two_link(q, dq, ddq)
    %TWO_LINK Planar two-link arm in a vertical plane; q(1) is measured from the horizontal.
    m1 = 2; m2 = 1;          % link masses (kg)
    L = 0.5; Lc = 0.25;      % link length, joint to centre of mass (m)
    I1 = m1 * L^2 / 12; I2 = m2 * L^2 / 12;
    G = 9.81;
    c2 = cos(q(2)); s2 = sin(q(2));
    m11 = I1 + I2 + m1 * Lc^2 + m2 * (L^2 + Lc^2 + 2 * L * Lc * c2);
    m12 = I2 + m2 * (Lc^2 + L * Lc * c2);
    m22 = I2 + m2 * Lc^2;
    h = m2 * L * Lc * s2;
    g2 = m2 * Lc * G * cos(q(1) + q(2));
    g1 = (m1 * Lc + m2 * L) * G * cos(q(1)) + g2;
    tau = [m11 * ddq(1) + m12 * ddq(2) - h * (2 * dq(1) + dq(2)) * dq(2) + g1;
           m12 * ddq(1) + m22 * ddq(2) + h * dq(1)^2 + g2];
    end
    ```

    ```matlab
    robot = copp.Robot(dim, Capacity=n);
    robot.set_inverse_dynamics(@two_link);
    robot.append_s(s);
    robot.set_q_from_path_2nd(path);
    robot.add_velocity_limits([1; 1], [-1; -1]);
    robot.add_torque_limits([20; 5], [-20; -5]);
    ```

=== "C++"

    The callback must write every element of `tau`. When the torque cannot be computed, throw `copp::Error` or another `std::exception`.

    ```cpp
    copp::InverseDynamics two_link = [](auto q, auto dq, auto ddq, auto tau) {
        // Planar two-link arm in a vertical plane; q[0] is measured from the horizontal.
        const double m1 = 2.0, m2 = 1.0;  // link masses (kg)
        const double l = 0.5, lc = 0.25;  // link length, joint to centre of mass (m)
        const double i1 = m1 * l * l / 12.0, i2 = m2 * l * l / 12.0;
        const double g = 9.81;
        const double c2 = std::cos(q[1]), s2 = std::sin(q[1]);
        const double m11 = i1 + i2 + m1 * lc * lc + m2 * (l * l + lc * lc + 2.0 * l * lc * c2);
        const double m12 = i2 + m2 * (lc * lc + l * lc * c2);
        const double m22 = i2 + m2 * lc * lc;
        const double h = m2 * l * lc * s2;
        const double g2 = m2 * lc * g * std::cos(q[0] + q[1]);
        const double g1 = (m1 * lc + m2 * l) * g * std::cos(q[0]) + g2;
        tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] + dq[1]) * dq[1] + g1;
        tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
    };

    copp::Robot robot(dim, two_link, n);
    robot.append_s(s).set_q_from_path_2nd(path, 0, n);
    const std::vector<double> vel_max{1.0, 1.0}, vel_min{-1.0, -1.0};
    const std::vector<double> tau_max{20.0, 5.0}, tau_min{-20.0, -5.0};
    robot.add_velocity_limits(vel_max, vel_min, 0, n).add_torque_limits(tau_max, tau_min, 0, n);
    ```

=== "C"

    The callback must write all `dim` elements of `tau` and return `COPP_STATUS_OK`; any other status means the torque cannot be computed. `user_data` is passed to the callback unchanged, so you can use it to pass model parameters.

    ```c
    /* Planar two-link arm in a vertical plane; q[0] is measured from the horizontal. */
    static enum CoppStatus two_link(void *user_data, size_t dim, const double *q, const double *dq,
                                    const double *ddq, double *tau)
    {
        (void)user_data;
        if (dim != 2)
        {
            return COPP_STATUS_INVALID_ARGUMENT;
        }
        const double m1 = 2.0, m2 = 1.0; /* link masses (kg) */
        const double l = 0.5, lc = 0.25; /* link length, joint to centre of mass (m) */
        const double i1 = m1 * l * l / 12.0, i2 = m2 * l * l / 12.0;
        const double g = 9.81;
        const double c2 = cos(q[1]), s2 = sin(q[1]);
        const double m11 = i1 + i2 + m1 * lc * lc + m2 * (l * l + lc * lc + 2.0 * l * lc * c2);
        const double m12 = i2 + m2 * (lc * lc + l * lc * c2);
        const double m22 = i2 + m2 * lc * lc;
        const double h = m2 * l * lc * s2;
        const double g2 = m2 * lc * g * cos(q[0] + q[1]);
        const double g1 = (m1 * lc + m2 * l) * g * cos(q[0]) + g2;
        tau[0] = m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] + dq[1]) * dq[1] + g1;
        tau[1] = m12 * ddq[0] + m22 * ddq[1] + h * dq[0] * dq[0] + g2;
        return COPP_STATUS_OK;
    }

    /* ... */
    CHECK(copp_robot_create(DIM, NUM_S, &robot));
    CHECK(copp_robot_set_inverse_dynamics(robot, two_link, NULL));
    CHECK(copp_robot_append_s(robot, (struct CoppSliceF64){s, NUM_S}));
    CHECK(copp_robot_sample_path_2nd(robot, path, 0, NUM_S));
    const double vel_max[DIM] = {1.0, 1.0}, vel_min[DIM] = {-1.0, -1.0};
    const double tau_max[DIM] = {20.0, 5.0}, tau_min[DIM] = {-20.0, -5.0};
    CHECK(copp_add_axial_velocity_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){vel_max, DIM}, (struct CoppSliceF64){vel_min, DIM}));
    CHECK(copp_add_axial_torque_limits(
        robot, 0, NUM_S, (struct CoppSliceF64){tau_max, DIM}, (struct CoppSliceF64){tau_min, DIM}));
    ```

Solving with TOPP2-RA gives the following results:

- $t_\text{f}=1.3162\ \text{s}$. With velocity limits only, it is 1.2540 s, so the torque limits are active on only part of the path.
- At both ends of every interval, $\tau_1\in[-14.20,\,20.00]$ N·m and $\tau_2\in[-5.00,\,4.95]$ N·m, both within the limits.
- Along this path, the gravity torque of axis 1 reaches at most 12.26 N·m. With $\tau_1$ limits of ±10 N·m, the state at rest violates the constraints and solving fails. With ±12.5 N·m the problem can be solved, but $t_\text{f}$ grows to 2.4156 s.

## Low-level constraint interface { #raw }

Per-axis velocity, acceleration, jerk and torque limits all end up as the [three classes of constraints above](#kinds). When a constraint you need cannot be expressed axis by axis, you can write constraint rows directly. For example:

- quantities that depend on several axes together, such as the composite velocity $\|\dot{\boldsymbol q}\|$ or the motor accelerations of a CoreXY mechanism;
- Cartesian-space constraints mapped through the Jacobian;
- dynamics models that do not have the [form above](#torque-model): compute $f_a$, $f_b$ and $f_{\max}$ yourself and write them in.

The rules for writing constraint rows are:

- **Shape.** One call writes $R$ constraint rows at each of $N$ consecutive stations, starting at a given index. The coefficient matrices have shape $R\times N$, one column per station. The notes in the examples below show how each language passes them.
- **First-order constraints keep the minimum.** At each station, the smallest $a_{\max}$ among the $R$ rows is compared with the existing bound, and the smaller of the two is stored. $a_{\max}$ must be greater than 0 and may be $+\infty$ (no limit); other values give an error.
- **Second- and third-order constraints are appended row by row.** Each call appends $R$ rows and leaves the existing rows unchanged. The right-hand sides $f_{\max}$ and $g_{\max}$ must be greater than 0 so that the state at rest strictly satisfies the constraints. The library does not check this. With a right-hand side of 0, the solution may reach $a=0$ partway along the path, and time reconstruction then reports an error. With a negative right-hand side, the state at rest violates the constraint, and solving usually fails.
- **Rewrite lower bounds as upper bounds.** For example, $f_a a+f_b b\ge f_{\min}$ becomes $-f_a a-f_b b\le -f_{\min}$. In Rust, Python and C++, the second- and third-order interfaces take an `is_negative` argument: pass the original coefficients and the lower bound $f_{\min}$ (which is negative), and the library negates the whole row. In Matlab and C, negate the row yourself.

The coefficients come from the path derivatives: compute $\boldsymbol q'$, $\boldsymbol q''$ and $\boldsymbol q'''$ at the stations, then substitute them into the formulas in [Kinds of constraints](#kinds). In a third-order constraint, $g_d$ is the term inside the parentheses that contains none of $a$, $b$, $c$. For example, in the torque rate, the derivative of the gravity term $\frac{\mathrm d}{\mathrm dt}\boldsymbol g(\boldsymbol q)=\frac{\partial\boldsymbol g}{\partial\boldsymbol q}\boldsymbol q'\sqrt a$ gives $g_d=\frac{\partial\boldsymbol g}{\partial\boldsymbol q}\boldsymbol q'$.

### Example: composite velocity (first-order constraint) { #raw-velocity }

Treat the two Quickstart axes as the $x$ and $y$ axes of a two-axis machine, and limit the composite velocity to $\|\dot{\boldsymbol q}\|\le v$. Since $\|\dot{\boldsymbol q}\|^2=\|\boldsymbol q'\|^2a$, this gives the first-order constraint

$$
a\le\frac{v^2}{\|\boldsymbol q'\|^2},
$$

with no limit at stations where $\boldsymbol q'=\boldsymbol 0$. With only the per-axis Quickstart limits, the composite velocity peaks at 1.134. Adding the constraint with $v=0.8$ increases $t_\text{f}$ from 2.3369 s to 2.4230 s, and the maximum composite velocity over the stations is exactly 0.8.

=== "Rust"

    The first-order interface accepts a slice (one row per station) or an $R\times N$ matrix view.

    ```rust
    let v: f64 = 0.8; // resultant speed limit
    let dq = path.evaluate_up_to_2nd(&s)?.dq.unwrap(); // 2 x n
    let amax: Vec<f64> = dq
        .column_iter()
        .map(|col| {
            let norm2 = col.norm_squared();
            if norm2 > 0.0 { v * v / norm2 } else { f64::INFINITY } // no limit where q' = 0
        })
        .collect();
    robot.constraints.with_constraint_1order(amax.as_slice(), 0)?;
    ```

=== "Python"

    Arrays passed to the low-level interface must be two-dimensional. The default shape is $(N,R)$, one row per station; with only one constraint row per station, the shape must still be $(N,1)$. If your data is $(R,N)$, add the argument `layout=copp.MatrixLayout.DIM_MAJOR`.

    ```python
    v = 0.8                                     # resultant speed limit
    dq = path.evaluate_up_to_2nd(s).dq          # shape (n, 2)
    norm2 = np.sum(dq**2, axis=1)
    amax = np.full(n, np.inf)                   # no limit where q' = 0
    amax[norm2 > 0] = v**2 / norm2[norm2 > 0]
    robot.constraints.add_constraint_1st(amax[:, None], 0)   # shape (n, 1)
    ```

=== "Matlab"

    The coefficients can be a $1\times N$ row vector (one row per station) or an $R\times N$ matrix with one column per station. An $N\times 1$ column vector raises no error, but it is read as $N$ rows at a single station, so transpose column vectors first. Set the start index with `start_idx_s`; the default is 1.

    ```matlab
    v = 0.8;                                  % resultant speed limit
    [~, dq] = path.evaluate_up_to_2nd(s);     % 2-by-n
    norm2 = sum(dq.^2, 1);
    amax = inf(1, n);                         % no limit where q' = 0
    amax(norm2 > 0) = v^2 ./ norm2(norm2 > 0);
    robot.add_raw_constraint_1st(amax);
    ```

=== "C++"

    The first-order interface accepts a `copp::Span` (one row per station) or an $R\times N$ `copp::MatrixView`. The example needs `#include <limits>`.

    ```cpp
    const double v = 0.8;  // resultant speed limit
    const copp::Matrix dq = *path.evaluate_up_to_2nd(s).dq;  // 2 x n
    std::vector<double> amax(n, std::numeric_limits<double>::infinity());  // no limit where q' = 0
    for (std::size_t k = 0; k < n; ++k)
    {
        const double norm2 = dq(0, k) * dq(0, k) + dq(1, k) * dq(1, k);
        if (norm2 > 0.0)
        {
            amax[k] = v * v / norm2;
        }
    }
    robot.constraints().add_constraint_1st(amax, 0);
    ```

=== "C"

    Pass the coefficients as a `CoppMatrixViewF64` of shape $R\times N$; column-major storage is recommended. Free the matrices returned by `copp_path_evaluate_up_to_2nd` with `copp_matrix_f64_free`.

    ```c
    const double v = 0.8; /* resultant speed limit */
    double amax[NUM_S];
    struct CoppMatrixF64 q = {0}, dq = {0}, ddq = {0}; /* DIM x NUM_S, column-major */
    CHECK(copp_path_evaluate_up_to_2nd(path, (struct CoppSliceF64){s, NUM_S}, &q, &dq, &ddq));
    for (size_t k = 0; k < NUM_S; ++k)
    {
        const double *col = dq.data + k * dq.rows;
        const double norm2 = col[0] * col[0] + col[1] * col[1];
        amax[k] = norm2 > 0.0 ? v * v / norm2 : INFINITY; /* no limit where q' = 0 */
    }
    copp_matrix_f64_free(ddq);
    copp_matrix_f64_free(dq);
    copp_matrix_f64_free(q);
    CHECK(copp_add_raw_constraint_1st(robot, 0, COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(amax, 1, NUM_S)));
    ```

### Example: CoreXY motor limits (second- and third-order constraints) { #raw-corexy }

In a CoreXY mechanism, two motors together drive the $x$ and $y$ axes. The motor positions (measured as belt travel) are $x+y$ and $x-y$. Limiting the motor accelerations to $|\ddot x\pm\ddot y|\le A$ gives, at each station, 2 second-order upper-bound rows and 2 lower-bound rows, with coefficients

$$
f_a=q_1''\pm q_2'',\qquad f_b=q_1'\pm q_2'.
$$

Limiting the motor jerk to $|\dddot x\pm\dddot y|\le J$ as well gives third-order constraints with coefficients

$$
g_a=q_1'''\pm q_2''',\qquad g_b=3\,(q_1''\pm q_2''),\qquad g_c=q_1'\pm q_2',\qquad g_d=0.
$$

Keep the Quickstart velocity limits and replace the per-axis acceleration limits with motor acceleration limits ($A=2$). TOPP2-RA gives $t_\text{f}=2.8599\ \text{s}$, longer than the 2.3369 s with per-axis limits: when both axes accelerate at 2 in the same direction, one motor's acceleration already reaches 4, so the motor limits are tighter. Adding the motor jerk limits ($J=10$) and running TOPP3-SOCP with 2 linearizations gives $t_\text{f}=3.2041\ \text{s}$.

=== "Rust"

    The second- and third-order interfaces accept $R\times N$ matrix views; convert a `DMatrix` with `as_view()`. When the last argument is `true`, the whole row is negated before it is written.

    ```rust
    use nalgebra::DMatrix;

    let (acc, jerk) = (2.0, 10.0); // motor acceleration and jerk limits
    let d = path.evaluate_up_to_3rd(&s)?;
    let p = DMatrix::from_row_slice(2, 2, &[1.0, 1.0, 1.0, -1.0]); // motor positions: p * q
    let dm = &p * d.dq.unwrap(); // 2 x n: 2 rows per station
    let ddm = &p * d.ddq.unwrap();
    let dddm = &p * d.dddq.unwrap();
    let ddm3 = &ddm * 3.0;
    let zero = DMatrix::<f64>::zeros(2, n);
    let acc_max = DMatrix::from_element(2, n, acc);
    let acc_min = DMatrix::from_element(2, n, -acc);
    let jerk_max = DMatrix::from_element(2, n, jerk);
    let jerk_min = DMatrix::from_element(2, n, -jerk);

    let cons = &mut robot.constraints;
    // ddm a + dm b <= acc, and >= -acc
    cons.with_constraint_2order(&ddm.as_view(), &dm.as_view(), &acc_max.as_view(), 0, false)?;
    cons.with_constraint_2order(&ddm.as_view(), &dm.as_view(), &acc_min.as_view(), 0, true)?;
    // sqrt(a) (dddm a + 3 ddm b + dm c) <= jerk, and >= -jerk
    let (ga, gb, gc, gd) = (dddm.as_view(), ddm3.as_view(), dm.as_view(), zero.as_view());
    cons.with_constraint_3order(&ga, &gb, &gc, &gd, &jerk_max.as_view(), 0, false)?;
    cons.with_constraint_3order(&ga, &gb, &gc, &gd, &jerk_min.as_view(), 0, true)?;
    ```

=== "Python"

    ```python
    acc, jerk = 2.0, 10.0                     # motor acceleration and jerk limits
    d = path.evaluate_up_to_3rd(s)            # d.dq, d.ddq, d.dddq: shape (n, 2)
    P = np.array([[1.0, 1.0], [1.0, -1.0]])   # motor positions: P @ q
    dm, ddm, dddm = d.dq @ P.T, d.ddq @ P.T, d.dddq @ P.T   # shape (n, 2): 2 rows per station
    acc_max, jerk_max = np.full((n, 2), acc), np.full((n, 2), jerk)
    zero = np.zeros((n, 2))

    cons = robot.constraints
    cons.add_constraint_2nd(ddm, dm, acc_max, 0)                      # ddm a + dm b <= acc
    cons.add_constraint_2nd(ddm, dm, -acc_max, 0, is_negative=True)   # ddm a + dm b >= -acc
    cons.add_constraint_3rd(dddm, 3 * ddm, dm, zero, jerk_max, 0)
    cons.add_constraint_3rd(dddm, 3 * ddm, dm, zero, -jerk_max, 0, is_negative=True)
    ```

=== "Matlab"

    Matlab has no `is_negative` argument: negate both the coefficients and the right-hand side of the lower-bound rows yourself.

    ```matlab
    acc = 2; jerk = 10;                                % motor acceleration and jerk limits
    [~, dq, ddq, dddq] = path.evaluate_up_to_3rd(s);   % 2-by-n each
    P = [1, 1; 1, -1];                                 % motor positions: P * q
    dm = P * dq; ddm = P * ddq; dddm = P * dddq;       % 2-by-n: 2 rows per station
    acc_max = acc * ones(2, n); jerk_max = jerk * ones(2, n); zero = zeros(2, n);

    robot.add_raw_constraint_2nd(ddm, dm, acc_max);      % ddm a + dm b <= acc
    robot.add_raw_constraint_2nd(-ddm, -dm, acc_max);    % ddm a + dm b >= -acc
    robot.add_raw_constraint_3rd(dddm, 3 * ddm, dm, zero, jerk_max);
    robot.add_raw_constraint_3rd(-dddm, -3 * ddm, -dm, zero, jerk_max);
    ```

=== "C++"

    ```cpp
    const double acc = 2.0, jerk = 10.0;  // motor acceleration and jerk limits
    const auto d = path.evaluate_up_to_3rd(s);
    const copp::Matrix &dq = *d.dq, &ddq = *d.ddq, &dddq = *d.dddq;  // 2 x n
    copp::Matrix dm(2, n), ddm(2, n), ddm3(2, n), dddm(2, n), zero(2, n);  // 2 rows per station
    for (std::size_t k = 0; k < n; ++k)
    {
        for (std::size_t r = 0; r < 2; ++r)
        {
            const double sign = r == 0 ? 1.0 : -1.0;  // motor positions: q0 + q1 and q0 - q1
            dm(r, k) = dq(0, k) + sign * dq(1, k);
            ddm(r, k) = ddq(0, k) + sign * ddq(1, k);
            dddm(r, k) = dddq(0, k) + sign * dddq(1, k);
            ddm3(r, k) = 3.0 * ddm(r, k);
        }
    }
    const copp::Matrix acc_max(2, n, std::vector<double>(2 * n, acc));
    const copp::Matrix acc_min(2, n, std::vector<double>(2 * n, -acc));
    const copp::Matrix jerk_max(2, n, std::vector<double>(2 * n, jerk));
    const copp::Matrix jerk_min(2, n, std::vector<double>(2 * n, -jerk));

    robot.constraints()
        .add_constraint_2nd(ddm.view(), dm.view(), acc_max.view(), 0)
        .add_constraint_2nd(ddm.view(), dm.view(), acc_min.view(), 0, true)
        .add_constraint_3rd(dddm.view(), ddm3.view(), dm.view(), zero.view(), jerk_max.view(), 0)
        .add_constraint_3rd(dddm.view(), ddm3.view(), dm.view(), zero.view(), jerk_min.view(), 0, true);
    ```

=== "C"

    The C interface has no `is_negative` argument. Here the negated lower-bound rows are stored together with the upper-bound rows, 4 rows per station, and written in one call.

    ```c
    enum { ROWS = 4 }; /* per station: motor A, motor B, then both negated for the lower bounds */
    static double fa[ROWS * NUM_S], fb[ROWS * NUM_S], fmax[ROWS * NUM_S];
    static double ga[ROWS * NUM_S], gb[ROWS * NUM_S], gc[ROWS * NUM_S], gd[ROWS * NUM_S], gmax[ROWS * NUM_S];
    const double acc = 2.0, jerk = 10.0; /* motor acceleration and jerk limits */
    struct CoppMatrixF64 q = {0}, dq = {0}, ddq = {0}, dddq = {0}; /* DIM x NUM_S, column-major */
    CHECK(copp_path_evaluate_up_to_3rd(path, (struct CoppSliceF64){s, NUM_S}, &q, &dq, &ddq, &dddq));
    for (size_t k = 0; k < NUM_S; ++k)
    {
        for (size_t r = 0; r < ROWS; ++r)
        {
            const double motor = r % 2 == 0 ? 1.0 : -1.0; /* motor positions: q0 + q1 and q0 - q1 */
            const double sign = r < 2 ? 1.0 : -1.0;       /* rows 2 and 3 are negated lower bounds */
            const size_t i = r + k * ROWS, j = k * dq.rows;
            const double dm = dq.data[j] + motor * dq.data[j + 1];
            const double ddm = ddq.data[j] + motor * ddq.data[j + 1];
            const double dddm = dddq.data[j] + motor * dddq.data[j + 1];
            fa[i] = sign * ddm;
            fb[i] = sign * dm;
            fmax[i] = acc;
            ga[i] = sign * dddm;
            gb[i] = sign * 3.0 * ddm;
            gc[i] = sign * dm;
            gd[i] = 0.0;
            gmax[i] = jerk;
        }
    }
    copp_matrix_f64_free(dddq);
    copp_matrix_f64_free(ddq);
    copp_matrix_f64_free(dq);
    copp_matrix_f64_free(q);
    CHECK(copp_add_raw_constraint_2nd(robot, 0,
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(fa, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(fb, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(fmax, ROWS, NUM_S)));
    CHECK(copp_add_raw_constraint_3rd(robot, 0,
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(ga, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(gb, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(gc, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(gd, ROWS, NUM_S),
                                      COPP_MATRIX_VIEW_F64_COLUMN_MAJOR(gmax, ROWS, NUM_S)));
    ```

Constraints written through the low-level interface are stored together with the per-axis limits, so `exceed_topp2` and `exceed_topp3` in [Verify Results](verify.md) check them as well.
