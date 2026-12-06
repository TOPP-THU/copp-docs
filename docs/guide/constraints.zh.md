# 设置约束

约束施加在离散点上：每个约束都是关于该离散点上 $a=\dot s^2$、$b=\ddot s$ 的不等式，三阶问题中还有 $c=\dddot s/\dot s$。本页先说明约束的分类和设置规则，再依次介绍非对称、分段和随 $s$ 变化的约束，力矩约束，以及直接写入约束行的底层接口。

## 约束的分类 { #kinds }

关节的速度、加速度、加加速度可以用路径导数和 $a$、$b$、$c$ 表示：

$$
\dot{\boldsymbol q}=\boldsymbol q'\sqrt a,\qquad
\ddot{\boldsymbol q}=\boldsymbol q''a+\boldsymbol q'b,\qquad
\dddot{\boldsymbol q}=\sqrt a\,\bigl(\boldsymbol q'''a+3\boldsymbol q''b+\boldsymbol q'c\bigr).
$$

因此，每个离散点上的约束分为三类，库中称为一阶、二阶、三阶约束：

| 类别 | 形式 | 由哪些物理约束得到 | 需要的路径导数 |
| ---- | ---- | ------------------ | -------------- |
| 一阶 | $a\le a_{\max}$ | 速度 | $\boldsymbol q'$ |
| 二阶 | $f_a a+f_b b\le f_{\max}$ | 加速度、力矩 | $\boldsymbol q'$、$\boldsymbol q''$，力矩还需要 $\boldsymbol q$ |
| 三阶 | $\sqrt a\,(g_a a+g_b b+g_c c+g_d)\le g_{\max}$ | 加加速度 | $\boldsymbol q'$、$\boldsymbol q''$、$\boldsymbol q'''$ |

- 二阶算法（TOPP2-RA、COPP2-SOCP）只使用一阶、二阶约束，加加速度约束对它们不起作用；三阶算法（TOPP3-SOCP、TOPP3-LP、COPP3-SOCP）三类约束都使用。
- 添加约束前，要先追加离散点，并把路径导数写入 `Robot`（见[快速上手第 2 步](../get-started/quickstart.md#topp2-step-2)），约束的系数由这些导数算出。写入二阶导数就可以设置速度、加速度和力矩约束；加加速度约束需要三阶导数。导数不全时会报错：`Required derivative data (...) is not fully available`。

## 设置规则 { #rules }

最常用的约束是给每个轴分别设上下限，接口和用法见快速上手的[速度、加速度约束](../get-started/quickstart.md#topp2-step-3)和[加加速度约束](../get-started/quickstart.md#topp3-step-1)。设置时注意以下几点：

- **上限必须大于 0，下限必须小于 0。** 这保证静止状态（$a=b=c=0$）总是满足约束。上下限为 0 或符号不对时会报错：`... requires strict signed limits at every station ...`。
- **不需要限制的轴，上下限取无穷大。** 上限取 $+\infty$，下限取 $-\infty$。Rust 中写作 `f64::INFINITY`，Python 中写作 `np.inf`，Matlab 中写作 `Inf`，C++ 中写作 `std::numeric_limits<double>::infinity()`，C 中写作 `INFINITY`。
- **约束只会累加。** 同一个离散点上多次添加的约束都要满足，起作用的是最严的那个；后加的宽松约束不会覆盖先加的约束。要放宽约束，需要重新创建 `Robot`。
- **约束按离散点编号添加。** 每次调用只作用于从起始编号开始的一段连续离散点，编号规则见[离散点缓冲区](grid.md#station-buffer)。

## 非对称、分段和随 *s* 变化的约束 { #varying }

上下限分别给出，所以可以不对称，例如竖直轴在两个方向上的加速能力不同；每次调用只作用于一段离散点，所以可以分段；约束值还可以每个离散点各不相同。下表在快速上手的约束（每轴速度上限 1，加速度上限 2）基础上分别做了修改，用 TOPP2-RA 求解：

| 约束 | $t_\text{f}$ (s) |
| ---- | ---------------: |
| 快速上手的约束 | 2.3369 |
| 第 2 轴的加速度范围改为 $[-1,3]$ | 2.6072 |
| 从 $s=0.5$ 起，速度上限改为 0.5 | 2.6282 |
| 以上两项同时修改 | 2.8875 |
| 速度上限随 $s$ 变化：$v_{\max}(s)=1-0.5\sin\pi s$ | 2.5092 |

### 非对称约束与分段约束 { #asymmetric-piecewise }

下面的代码对应上表第 4 行：前一半离散点的速度上限为 1，后一半为 0.5；第 2 轴的加速度范围为 $[-1,3]$。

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

    Matlab 中离散点从 1 开始编号，$s=0.5$ 是第 501 个离散点。省略 `length` 时，约束作用到最后一个离散点。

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

由于约束只会累加，分段约束也可以先对整条路径设速度上限 1，再对后半段设 0.5，结果相同。反过来先设 0.5、再设 1 则不行：后设的上限 1 不起作用。

### 随 *s* 变化的约束 { #s-varying }

约束值随 $s$ 变化时，把上下限写成矩阵，每个离散点一列。下面的速度上限从两端的 1 逐渐降到中间的 0.5：$v_{\max}(s)=1-0.5\sin\pi s$。求解结果在各离散点上都满足 $|\dot q_i|\le v_{\max}(s)$，并在部分离散点上取等号。

=== "Rust"

    ```rust
    use nalgebra::DMatrix;

    let pi = std::f64::consts::PI;
    let vel_max = DMatrix::from_fn(2, n, |_, k| 1.0 - 0.5 * (pi * s[k]).sin()); // 2 x n
    let vel_min = -&vel_max;
    robot.with_axial_velocity(&vel_max.as_view(), &vel_min.as_view(), 0)?;
    ```

=== "Python"

    默认每个离散点一行，矩阵形状为 `(n, dim)`。数据是 `(dim, n)` 时，加上参数 `layout=copp.MatrixLayout.DIM_MAJOR`。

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

加速度、加加速度和力矩约束的矩阵形式与此相同。

## 力矩约束 { #torque }

### 动力学模型的形式 { #torque-model }

力矩约束 $\boldsymbol\tau_{\min}\le\boldsymbol\tau\le\boldsymbol\tau_{\max}$ 需要逆动力学，即由 $\boldsymbol q$、$\dot{\boldsymbol q}$、$\ddot{\boldsymbol q}$ 算出所需的关节力矩 $\boldsymbol\tau$。COPP 要求逆动力学具有如下形式：

$$
\boldsymbol\tau=\boldsymbol M(\boldsymbol q)\,\ddot{\boldsymbol q}+\boldsymbol C(\boldsymbol q,\dot{\boldsymbol q})\,\dot{\boldsymbol q}+\boldsymbol g(\boldsymbol q)+\boldsymbol f\bigl(\boldsymbol q,\operatorname{sgn}\dot{\boldsymbol q}\bigr),
$$

其中 $\boldsymbol M$ 是惯性矩阵，$\boldsymbol C$ 对应科氏力和离心力，$\boldsymbol g$ 是重力项，$\boldsymbol f$ 是只与速度方向有关的摩擦，例如库仑摩擦。代入 $\dot{\boldsymbol q}$、$\ddot{\boldsymbol q}$ 的表达式，沿路径正向运动（$\dot s>0$）时

$$
\boldsymbol\tau=\bigl(\boldsymbol M\boldsymbol q''+\boldsymbol C(\boldsymbol q,\boldsymbol q')\,\boldsymbol q'\bigr)\,a+\boldsymbol M\boldsymbol q'\,b+\boldsymbol g(\boldsymbol q)+\boldsymbol f\bigl(\boldsymbol q,\operatorname{sgn}\boldsymbol q'\bigr)
$$

是 $a$、$b$ 的仿射函数，所以每个轴的力矩上下限都化为二阶约束。

只需要提供逆动力学函数，不需要单独给出 $\boldsymbol M$、$\boldsymbol C$ 等各项：库在每个离散点上调用它 4 次，由结果之差算出上式中的系数。因此，逆动力学函数必须严格符合上面的形式：

- $\boldsymbol C$ 对速度是一次齐次的，即 $\boldsymbol C(\boldsymbol q,\lambda\dot{\boldsymbol q})=\lambda\,\boldsymbol C(\boldsymbol q,\dot{\boldsymbol q})$。由刚体动力学得到的科氏力和离心力项都满足这一条。
- 摩擦只取决于速度的方向。速度为 0 时方向必须取 0，不能取 $\pm1$；建议把 $|\dot q_i|\le10^{-16}$ 都当作 0。
- 不能含有粘性摩擦 $\boldsymbol B\dot{\boldsymbol q}$ 等其他项。粘性摩擦与 $\sqrt a$ 成正比，不是 $a$、$b$ 的仿射函数，库算出的系数只在 $a=1$ 和 $a=2$ 时准确，其他速度下力矩会超限。在[下面的例子](#torque-example)中，两个轴都加上 $B=2\ \text{N·m·s/rad}$ 的粘性摩擦后，第 2 轴的实际力矩达到 −5.03 N·m，超出下限约 0.6%。粘性摩擦不可忽略时，可以把它从逆动力学中去掉，同时把力矩上下限各收紧 $B\,\dot q_{\max}$。同一例子中这样处理后，计入粘性摩擦的第 2 轴力矩最大为 4.9992 N·m，不超限。

此外还要注意：

- **力矩范围要包含重力和摩擦力矩。** 上下限必须在整条路径上严格包含 $\boldsymbol g(\boldsymbol q)+\boldsymbol f(\boldsymbol q,\operatorname{sgn}\boldsymbol q')$，否则静止状态就不满足约束，求解失败，报错 `The reachable set is empty at index ...`。余量越小，能用于加减速的力矩越少，终端时间越长。
- **没有提供逆动力学时，按单位质量点计算。** 这时 $\boldsymbol\tau=\ddot{\boldsymbol q}$，力矩约束与加速度约束相同。
- **回调函数的开销。** 逆动力学在添加力矩约束时调用，每个离散点 4 次。下面的例子在 Python 中添加力矩约束约需 17 ms（1001 个离散点），而添加加速度约束约需 0.04 ms。

### 示例：平面二连杆机械臂 { #torque-example }

把快速上手的路径看成竖直平面内二连杆机械臂的两个关节角（单位为 rad）：$q_1$ 从水平方向量起，$q_2$ 是第 2 根连杆相对第 1 根连杆的转角。两根连杆都是长 0.5 m 的均质杆，质量分别为 2 kg 和 1 kg。约束为 $|\dot q_i|\le1\ \text{rad/s}$、$|\tau_1|\le20\ \text{N·m}$、$|\tau_2|\le5\ \text{N·m}$。

=== "Rust"

    逆动力学模型实现 `RobotBasic` 和 `RobotTorque` 两个 trait，用它代替快速上手中的维数 `DIM` 创建 `Robot`。无法计算时返回 `Err(RobotDynamicsError::new(...))`。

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

    回调函数的参数是形状为 `(dim,)` 的数组，返回值也要能转换为形状为 `(dim,)` 的数组。也可以传入带有 `inverse_dynamics(q, dq, ddq)` 方法的对象，或在创建后用 `robot.set_inverse_dynamics(...)` 设置。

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

    把逆动力学保存为函数文件 `two_link.m`。回调函数逐点调用，参数是 `dim`×1 的列向量，返回值是 `dim` 个元素的向量。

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

    回调函数必须写满 `tau` 的每个元素；无法计算时抛出 `copp::Error` 或其他 `std::exception`。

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

    回调函数必须写满 `tau` 的 `dim` 个元素并返回 `COPP_STATUS_OK`；返回其他状态表示无法计算。`user_data` 原样传给回调函数，可以用来传递模型参数。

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

用 TOPP2-RA 求解，结果如下：

- $t_\text{f}=1.3162\ \text{s}$。只有速度约束时为 1.2540 s，可见力矩约束只在部分路段起作用。
- 在每个区间的两端，$\tau_1\in[-14.20,\,20.00]$ N·m，$\tau_2\in[-5.00,\,4.95]$ N·m，都在限值内。
- 沿这条路径，第 1 轴的重力力矩最大为 12.26 N·m。把 $\tau_1$ 的上下限改为 ±10 N·m，静止状态就不满足约束，求解失败；改为 ±12.5 N·m 可以求解，但 $t_\text{f}$ 增加到 2.4156 s。

## 底层约束接口 { #raw }

各轴的速度、加速度、加加速度、力矩约束最终都转化为[上面三类约束](#kinds)。需要的约束不能逐轴表示时，可以直接写入约束行，例如：

- 多个轴共同决定的量，如合成速度 $\|\dot{\boldsymbol q}\|$、CoreXY 结构中的电机加速度；
- 经过雅可比矩阵换算的笛卡尔空间约束；
- 不符合[上述形式](#torque-model)的动力学模型，可以自己算出 $f_a$、$f_b$、$f_{\max}$ 后写入。

写入规则如下：

- **形状。** 一次调用为从起始编号开始的 $N$ 个连续离散点各写入 $R$ 行约束，系数矩阵的形状为 $R\times N$，每个离散点一列。各语言的写法见下面例子中的说明。
- **一阶约束取最小值。** 每个离散点上，$R$ 行中最小的 $a_{\max}$ 与已有的上限取最小值后保存。$a_{\max}$ 必须大于 0，可以为 $+\infty$（表示不限制），否则报错。
- **二阶、三阶约束逐行追加。** 每次调用追加 $R$ 行，原有的行保持不变。右端项 $f_{\max}$、$g_{\max}$ 必须大于 0，这样静止状态才严格满足约束。库不检查这一点：右端项为 0 时，求解结果可能在路径中途出现 $a=0$，时间重建会报错；右端项为负时，静止状态不满足约束，求解通常失败。
- **下限要改写成上限。** 例如 $f_a a+f_b b\ge f_{\min}$ 写作 $-f_a a-f_b b\le -f_{\min}$。Rust、Python、C++ 的二阶、三阶接口提供 `is_negative` 参数：传入原来的系数和下限 $f_{\min}$（为负），库会把整行取反；Matlab 和 C 中需要自己取反。

系数由路径导数算出：先在离散点上计算 $\boldsymbol q'$、$\boldsymbol q''$、$\boldsymbol q'''$，再代入[约束的分类](#kinds)中的公式。三阶约束中的 $g_d$ 对应括号内不含 $a$、$b$、$c$ 的项，例如力矩变化率中重力项的导数 $\frac{\mathrm d}{\mathrm dt}\boldsymbol g(\boldsymbol q)=\frac{\partial\boldsymbol g}{\partial\boldsymbol q}\boldsymbol q'\sqrt a$ 对应 $g_d=\frac{\partial\boldsymbol g}{\partial\boldsymbol q}\boldsymbol q'$。

### 示例：合成速度（一阶约束） { #raw-velocity }

把快速上手中的两个轴看成两轴机床的 $x$、$y$ 轴，限制合成速度 $\|\dot{\boldsymbol q}\|\le v$。由 $\|\dot{\boldsymbol q}\|^2=\|\boldsymbol q'\|^2a$ 得一阶约束

$$
a\le\frac{v^2}{\|\boldsymbol q'\|^2},
$$

$\boldsymbol q'=\boldsymbol 0$ 的离散点上不限制。只有快速上手的各轴约束时，合成速度最大为 1.134；再加上 $v=0.8$ 的约束，$t_\text{f}$ 从 2.3369 s 增加到 2.4230 s，各离散点上的合成速度最大恰为 0.8。

=== "Rust"

    一阶接口接受切片（每个离散点一行），也接受 $R\times N$ 的矩阵视图。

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

    底层接口的数组必须是二维的，默认形状为 $(N,R)$，即每个离散点一行；每个离散点只有一行约束时也要写成 $(N,1)$。数据是 $(R,N)$ 时，加上参数 `layout=copp.MatrixLayout.DIM_MAJOR`。

    ```python
    v = 0.8                                     # resultant speed limit
    dq = path.evaluate_up_to_2nd(s).dq          # shape (n, 2)
    norm2 = np.sum(dq**2, axis=1)
    amax = np.full(n, np.inf)                   # no limit where q' = 0
    amax[norm2 > 0] = v**2 / norm2[norm2 > 0]
    robot.constraints.add_constraint_1st(amax[:, None], 0)   # shape (n, 1)
    ```

=== "Matlab"

    系数可以是 $1\times N$ 的行向量（每个离散点一行），也可以是 $R\times N$ 的矩阵，每一列对应一个离散点。$N\times 1$ 的列向量不会报错，但会被当作同一个离散点上的 $N$ 行约束，所以列向量要先转置。起始编号用 `start_idx_s` 指定，默认为 1。

    ```matlab
    v = 0.8;                                  % resultant speed limit
    [~, dq] = path.evaluate_up_to_2nd(s);     % 2-by-n
    norm2 = sum(dq.^2, 1);
    amax = inf(1, n);                         % no limit where q' = 0
    amax(norm2 > 0) = v^2 ./ norm2(norm2 > 0);
    robot.add_raw_constraint_1st(amax);
    ```

=== "C++"

    一阶接口接受 `copp::Span`（每个离散点一行），也接受 $R\times N$ 的 `copp::MatrixView`。示例需要 `#include <limits>`。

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

    系数用 `CoppMatrixViewF64` 传入，形状为 $R\times N$，推荐按列存储。`copp_path_evaluate_up_to_2nd` 返回的矩阵要用 `copp_matrix_f64_free` 释放。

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

### 示例：CoreXY 的电机约束（二阶、三阶约束） { #raw-corexy }

CoreXY 结构的两个电机共同驱动 $x$、$y$ 两轴，电机位置（按皮带行程计）分别为 $x+y$ 和 $x-y$。限制两个电机的加速度 $|\ddot x\pm\ddot y|\le A$，每个离散点上有 2 行二阶约束的上限和 2 行下限，系数为

$$
f_a=q_1''\pm q_2'',\qquad f_b=q_1'\pm q_2'.
$$

再限制电机的加加速度 $|\dddot x\pm\dddot y|\le J$，三阶约束的系数为

$$
g_a=q_1'''\pm q_2''',\qquad g_b=3\,(q_1''\pm q_2''),\qquad g_c=q_1'\pm q_2',\qquad g_d=0.
$$

保留快速上手的速度约束，把各轴加速度约束换成电机加速度约束（$A=2$），TOPP2-RA 求得 $t_\text{f}=2.8599\ \text{s}$，比各轴约束时的 2.3369 s 长：两轴同向以加速度 2 运动时，一个电机的加速度就达到 4，所以电机约束更严。再加上电机加加速度约束（$J=10$），用 TOPP3-SOCP 线性化 2 次，求得 $t_\text{f}=3.2041\ \text{s}$。

=== "Rust"

    二阶、三阶接口接受 $R\times N$ 的矩阵视图，`DMatrix` 用 `as_view()` 转换。最后一个参数为 `true` 时，整行取反后写入。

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

    Matlab 没有 `is_negative` 参数，下限行的系数和右端项都要自己取反。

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

    C 接口没有 `is_negative` 参数。这里把取反后的下限行和上限行放在一起，每个离散点 4 行，一次写入。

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

底层接口写入的约束与各轴约束存放在一起，[结果核验](verify.md)中的 `exceed_topp2`、`exceed_topp3` 也会检查它们。
