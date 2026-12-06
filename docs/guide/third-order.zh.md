# 三阶工作流

三阶问题（TOPP3-SOCP、TOPP3-LP、COPP3-SOCP）的三阶约束是非凸的。求解时先在一条参考曲线附近把它线性化，解一个凸问题；再把结果作为新的参考曲线，重复几次，结果逐次改进。本页给出完整的流程，并说明第 1 次的参考曲线怎样选、`amax_substitute` 有什么作用、两种线性化方式有什么区别，以及迭代几次。线性化的原理见[三阶约束的线性化](../formulation/solver-guarantees.md#linearization)。

## 完整流程 { #workflow }

1. **二阶求解。** 在同样的一阶、二阶约束和边界条件下求解 TOPP2-RA，得到 `a_ra`。
2. **（可选）替换 *a* 的上界。** 用 `a_ra` 替换一阶约束给出的上界，见[下文](#amax-substitute)。
3. **第 1 次线性化。** 以 `a_ra` 为参考曲线，直接线性化，求解。
4. **重新线性化。** 以上一次结果的 $a$、$b$ 为参考曲线，自适应线性化，再求解。
5. **判断收敛。** 终端时间的改进小于设定值，或者达到次数上限时停止；否则回到第 4 步。

每一次的结果都满足全部约束，可以在任何一次停下。下面的代码按这个流程求解快速上手的三阶问题，替换快速上手三阶部分的[第 3、4 步](../get-started/quickstart.md#topp3-step-3)：终端时间的改进小于 1% 时停止，最多线性化 5 次。

=== "Rust"

    默认是直接线性化；`with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&b))` 改为自适应线性化。

    ```rust
    let options = ClarabelOptionsBuilder::new().allow_almost_solved(true).build()?;
    let max_iterations = 5;
    let rel_tol = 0.01; // stop when t_f improves by less than 1 %
    // 1st linearization: direct, at the TOPP2-RA result
    let mut profile = {
        let problem = Topp3ProblemBuilder::new(&mut robot, 0, &a_ra, (0.0, 0.0), (0.0, 0.0))
            .build_with_linearization()?;
        topp3_socp(&problem, &options)?
    };
    let mut t_prev = s_to_t_topp3(&s, profile.as_parts(), 0.0)?.0;
    println!("linearization 1: t_f = {t_prev:.4} s");
    for k in 2..=max_iterations {
        // later ones: adaptive, at the previous result (a and b)
        profile = {
            let problem = Topp3ProblemBuilder::new(&mut robot, 0, &profile.a, (0.0, 0.0), (0.0, 0.0))
                .with_linearization_mode(LinearizationModeTopp3::GivenFeasibleAdaptive(&profile.b))
                .build_with_linearization()?;
            topp3_socp(&problem, &options)?
        };
        let t_final = s_to_t_topp3(&s, profile.as_parts(), 0.0)?.0;
        println!("linearization {k}: t_f = {t_final:.4} s");
        if t_prev - t_final < rel_tol * t_final {
            break;
        }
        t_prev = t_final;
    }
    ```

=== "Python"

    传入 `b_linearization` 时为自适应线性化，省略或取 `None` 时为直接线性化。

    ```python
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    max_iterations = 5
    rel_tol = 0.01               # stop when t_f improves by less than 1 %
    a_lin, b_lin = a_ra, None    # 1st linearization: direct, at the TOPP2-RA result
    for k in range(1, max_iterations + 1):
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            b_linearization=b_lin,
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
        t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        print(f"linearization {k}: t_f = {t_final3:.4f} s")
        if k > 1 and t_prev - t_final3 < rel_tol * t_final3:
            break
        a_lin, b_lin = profile.a, profile.b    # later ones: adaptive, at the previous result
        t_prev = t_final3
    ```

=== "Matlab"

    传入 `b_linearization` 时为自适应线性化，省略或取 `[]` 时为直接线性化。

    ```matlab
    options = copp.solver.topp3_socp.Options();
    max_iterations = 5;
    rel_tol = 0.01;   % stop when t_f improves by less than 1 %
    a_lin = a_ra;     % 1st linearization: direct, at the TOPP2-RA result
    b_lin = [];
    for k = 1:max_iterations
        problem = copp.solver.topp3_socp.Problem(robot, a_lin, ...
            idx_s_start=1, a_boundary=[0, 0], b_boundary=[0, 0], b_linearization=b_lin);
        profile = copp.solver.topp3_socp.solve(problem, options);
        [t_final3, t_s3] = copp.interpolation.s_to_t_topp3(s, profile);
        fprintf("linearization %d: t_f = %.4f s\n", k, t_final3);
        if k > 1 && t_prev - t_final3 < rel_tol * t_final3
            break
        end
        a_lin = profile.a;   % later ones: adaptive, at the previous result
        b_lin = profile.b;
        t_prev = t_final3;
    end
    ```

=== "C++"

    构造函数的最后一个参数是 $b$ 参考曲线，非空时为自适应线性化，为空时为直接线性化。

    ```cpp
    copp::clarabel::Options options;
    options.allow_almost_solved = true;
    const copp::Boundary3 boundary{0.0, 0.0, 0.0, 0.0};
    const int max_iterations = 5;
    const double rel_tol = 0.01;              // stop when t_f improves by less than 1 %
    std::vector<double> a_lin = a_ra, b_lin;  // 1st linearization: direct, at the TOPP2-RA result
    copp::Profile3rd profile;
    double t_prev = 0.0;
    for (int k = 1; k <= max_iterations; ++k)
    {
        copp::solver::topp3::Problem problem3{robot.constraints(), a_lin, 0, boundary, 1, 1.0e-10, b_lin};
        profile = copp::solver::topp3_socp::solve(problem3, options);
        const double t_final = copp::interpolation::s_to_t_topp3(s, profile, 0.0).t_final;
        std::printf("linearization %d: t_f = %.4f s\n", k, t_final);
        if (k > 1 && t_prev - t_final < rel_tol * t_final)
        {
            break;
        }
        a_lin = profile.a;  // later ones: adaptive, at the previous result
        b_lin = profile.b;
        t_prev = t_final;
    }
    ```

=== "C"

    `b_linearization` 字段非空时为自适应线性化，为空切片时为直接线性化。`profile`、`next` 沿用快速上手中的变量。

    ```c
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.allow_almost_solved = true;
    const int max_iterations = 5;
    const double rel_tol = 0.01; /* stop when t_f improves by less than 1 % */
    struct Topp3Problem problem3 = {
        robot,
        0,
        (struct CoppSliceF64){a_ra.data, a_ra.len}, /* 1st linearization: direct, at the TOPP2-RA result */
        0.0, 0.0, /* a_start, a_final */
        0.0, 0.0, /* b_start, b_final */
        1, 1,     /* num_stationary_max_start, num_stationary_max_end */
        1e-10,    /* a_linearization_floor */
    };
    double t_prev = 0.0;
    for (int k = 1; k <= max_iterations; ++k)
    {
        CHECK(topp3_socp(problem3, options, &next));
        copp_profile_3rd_free(profile);
        profile = next;
        next = (struct CoppProfile3rd){0};
        double t_final = 0.0;
        struct CoppVecF64 t_s_k = {0};
        CHECK(copp_s_to_t_3rd((struct CoppSliceF64){s, NUM_S},
                              (struct CoppSliceF64){profile.a.data, profile.a.len},
                              (struct CoppSliceF64){profile.b.data, profile.b.len},
                              profile.num_stationary_start,
                              profile.num_stationary_end,
                              0.0,
                              &t_final,
                              &t_s_k));
        copp_vec_f64_free(t_s_k);
        printf("linearization %d: t_f = %.4f s\n", k, t_final);
        if (k > 1 && t_prev - t_final < rel_tol * t_final)
        {
            break;
        }
        /* later ones: adaptive, at the previous result */
        problem3.a_linearization = (struct CoppSliceF64){profile.a.data, profile.a.len};
        problem3.b_linearization = (struct CoppSliceF64){profile.b.data, profile.b.len};
        t_prev = t_final;
    }
    ```

本例线性化 3 次后停止，第 3 次只比第 2 次缩短了 0.026 s，不到 1%：

```text
linearization 1: t_f = 2.9074 s
linearization 2: t_f = 2.6688 s
linearization 3: t_f = 2.6433 s
```

COPP3-SOCP 的流程相同，只是问题中多一个目标列表，见[一般凸目标](convex-objective.md#copp3)。

## 第 1 次的参考曲线 { #reference }

第 1 次线性化的参考曲线 $a_\text{lin}$ 每个离散点一个值，长度等于求解区间的离散点数。

- **一般用 TOPP2-RA 的结果。** 三阶问题多了加加速度等三阶约束，它的解一般不会超过 TOPP2-RA 的结果，所以直接线性化带来的 $a\le 3a_\text{lin}$ 限制不起作用。这个结果在第 1 步已经求出，也不需要调参。
- **参考曲线影响第 1 次的结果，也影响能否求解。** 只要求解成功，结果就满足约束；但参考曲线离解越远，结果越保守。参考曲线不合适时，线性化后的问题还可能无解，起止状态不是静止时尤其如此（见[迭代](../formulation/solver-guarantees.md#iteration)）。下表是快速上手的例子中几种参考曲线的终端时间（s），第 2 次起用自适应线性化：

| 参考曲线               | 第 1 次 | 第 2 次 | 第 3 次 | 第 5 次 |
| ---------------------- | ------: | ------: | ------: | ------: |
| TOPP2-RA 的结果        |   2.907 |   2.669 |   2.643 |   2.637 |
| TOPP2-RA 结果的 0.1 倍 |   4.462 |   2.660 |   2.638 |   2.637 |
| TOPP2-RA 结果的 10 倍  |   4.296 |   2.745 |   2.666 |   2.638 |
| 常数：上述结果的平均值 |   2.701 |   2.639 |   2.637 |   2.637 |

- **参考曲线太小，解会被压住；太大，线性化偏保守。** 取 0.1 倍时，解处处不能超过参考曲线的 3 倍，第 1 次用时 4.462 s；取 10 倍时，切线离解太远，第 1 次用时 4.296 s，之后收敛得也慢。
- **迭代后差别很快变小**，表中各种参考曲线到第 5 次的结果几乎相同。本例中常数参考曲线的第 1 次结果比 TOPP2-RA 的结果还好，但常数在解比它大 3 倍以上的地方会把解压住；TOPP2-RA 的结果一般不低于三阶的解，没有这个问题，所以适合作为默认的选择。
- **已有三阶结果时，用它作参考曲线**，同时传入它的 $b$，直接做自适应线性化。例如重新求解路径的一部分时，以整条路径三阶结果的相应部分为参考，见[三阶算法的衔接](boundary.md#junction-3rd)。

## 替换 *a* 的上界 { #amax-substitute }

`amax_substitute` 用给定的曲线（一般是 TOPP2-RA 的结果）替换各离散点上 $a$ 的上界，即速度约束等一阶约束给出的上界。三阶问题的解一般不会超过 TOPP2-RA 的结果，所以替换后结果几乎不变，只是缩小了搜索范围。它的主要作用是让自适应线性化起作用：

- **自适应线性化要用到有限的上界。** 有余量的约束行要在 $a$ 的上界处线性化；某个离散点上没有速度约束等一阶约束时，上界是无穷大，这些行只能退回到直接线性化。快速上手的例子去掉速度约束后，不替换上界时第 2 次线性化的终端时间是 2.719 s，与直接线性化差不多；替换后是 2.669 s。
- **已有有限的上界时，替换与否结果几乎相同。** 快速上手的例子有速度约束，替换与不替换，各次的终端时间相差不到 0.001 s。

=== "Rust"

    ```rust
    robot.constraints.amax_substitute(&a_ra, 0)?; // TOPP2-RA result on this robot, same boundary conditions
    ```

=== "Python"

    ```python
    robot.constraints.amax_substitute(a_ra, 0)  # TOPP2-RA result on this robot, same boundary conditions
    ```

=== "Matlab"

    Matlab 中没有 `amax_substitute`，可以用底层一阶约束加入 $a\le a_\text{ra}$，效果相同。底层一阶约束与原有的上界取较小值，不会放宽约束；它的上界必须为正，所以 `a_ra` 为 0 的点（静止的端点）改为 `inf`。`a_ra` 是列向量，要转置成行向量，见[合成速度](constraints.md#raw-velocity)中的说明。

    ```matlab
    amax = a_ra.';         % TOPP2-RA result on this robot, same boundary conditions; 1-by-n
    amax(amax <= 0) = inf; % the bound must be positive: no extra bound at the rest end points
    robot.add_raw_constraint_1st(amax);
    ```

=== "C++"

    ```cpp
    robot.constraints().amax_substitute(a_ra, 0);  // TOPP2-RA result on this robot, same boundary conditions
    ```

=== "C"

    ```c
    /* TOPP2-RA result on this robot, same boundary conditions */
    CHECK(copp_robot_amax_substitute(robot, (struct CoppSliceF64){a_ra.data, a_ra.len}, 0));
    ```

使用时注意：

- **它是替换，不是取较小值。** 传入的曲线比原来的上界大时，等于放宽了一阶约束，而且 `exceed_topp2`、`exceed_topp3` 按替换后的上界检查，发现不了。例如把快速上手的速度上限改为 0.3 m/s，求解 TOPP2-RA 后用结果的 2 倍调用 `amax_substitute`，再求解 TOPP2-RA，轴的速度最大达到 0.424 m/s，超出上限 41%，而 `exceed_topp2` 报告没有超出。所以只传入在同一个 `Robot`、同样的约束下求出的 TOPP2-RA 结果；想避免误用，也可以像 Matlab 那样用底层一阶约束加入 $a\le a_\text{ra}$（各语言的写法见[合成速度](constraints.md#raw-velocity)），它与原有的上界取较小值，不会放宽约束。
- **边界条件要相同。** 三阶问题的起止状态不是静止时，TOPP2-RA 也要用同样的 $a$ 边界求解。从静止求出的 TOPP2-RA 结果在起止段偏低，用它替换上界，可能把三阶问题的一部分解排除在外。
- **替换的是 `Robot` 中存储的约束**，之后在这个 `Robot` 上的求解都使用替换后的上界。

## 直接线性化与自适应线性化 { #modes }

|              | 直接线性化                                     | 自适应线性化                                       |
| ------------ | ---------------------------------------------- | -------------------------------------------------- |
| 参考         | $a_\text{lin}$                                 | 上一次三阶结果的 $a$ 和 $b$                        |
| 线性化的位置 | 每个离散点上的所有约束行都在 $a_{\text{lin},k}$ 处 | 每一行各自选取：有余量的行取得高，接近上限的行留在参考点附近 |
| 限制         | $a_k\le 3a_{\text{lin},k}$                     | 没有这个限制                                       |
| 一般用于     | 第 1 次线性化                                  | 第 2 次起                                          |

两种方式下，上一次的结果在新的线性化问题中都仍然可行，所以以它为参考重新线性化，目标值不会变差。在快速上手的例子中，两种方式各次的终端时间（s）如下：

| 线性化次数     |     1 |     2 |     3 |     4 |     5 |
| -------------- | ----: | ----: | ----: | ----: | ----: |
| 第 2 次起自适应 | 2.907 | 2.669 | 2.643 | 2.638 | 2.637 |
| 始终直接       | 2.907 | 2.719 | 2.652 | 2.638 | 2.637 |

- **自适应线性化收敛更快**，最终两者收敛到同一个值。从静止出发、停到静止的问题中，起止段的 $a$ 接近 0，直接线性化的 $a\le 3a_\text{lin}$ 在这里限制最明显。$a$ 始终远离 0 时，两者的结果很接近。
- **两者每次的计算时间相近**，本例都约 0.1 s。
- **$b$ 参考曲线要来自三阶求解的结果**，与 $a$ 参考曲线取自同一个结果，长度相同（长度不同时报错）。TOPP2-RA 结果的 $b$ 按区间定义，不满足三阶的离散关系，不能代替：本例用 TOPP2-RA 结果差分得到的 $b$ 做自适应线性化，第 1 次的终端时间从 2.907 s 变成了 4.584 s。
- **自适应线性化要用到 *a* 的有限上界**，见[替换 *a* 的上界](#amax-substitute)。

## 迭代次数与收敛判断 { #iterations }

- **一般线性化 2～3 次。** 第 2 次通常就能追回大部分差距：快速上手的例子中，第 1 次比收敛值多 10.2%，第 2 次多 1.2%，第 3 次多 0.23%（见[线性化次数与终端时间](../get-started/quickstart.md#topp3-step-4)）。加加速度约束越紧，第 1 次越保守，多迭代一两次越划算，见[二阶与三阶对比](../examples/second-vs-third.md#results)。
- **按相邻两次的改进判断收敛。** TOPP3-SOCP 看终端时间，如上面的代码。COPP3-SOCP 的目标不只是时间，看目标值的改进：expert 版本的求解函数（`solve_expert`，Rust、C 中为 `copp3_socp_expert`）在结果中给出目标值。
- **计算时间与次数成正比。** 本例每次约 0.1 s。计算时间有上限时，固定次数（例如 2 次）更容易估计耗时。
- **每一次的结果都可以直接使用。** 后面某次求解失败时，可以直接使用上一次的结果。
- **TOPP3-LP 的迭代方式相同**，本例各次的终端时间与 TOPP3-SOCP 相同，每次约 0.07 s；它只保证 $\int a\,\mathrm{d}s$ 不变差，见[迭代](../formulation/solver-guarantees.md#iteration)。
