# 诊断与日志

出错时，COPP 在每种语言中都会给出一条错误信息，说明是哪个函数、因为什么失败。需要了解求解过程时，可以打开日志。本页说明各语言怎样捕获和区分错误，日志有哪些级别、输出到哪里，以及 C 接口怎样取得详细的错误信息。

## 各语言的错误类型 { #errors }

|        | 出错时                                         | 区分错误的来源                                                                                                                                       |
| ------ | ---------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| Rust   | 返回 `Err(CoppError)`                          | `CoppError` 的变体，例如 `ConstraintError`（约束）、`PathError`（路径）、`Infeasible`（无解）、`ClarabelSolverStatus`（Clarabel 没有正常结束）      |
| Python | 抛出 `copp.CoppError`                          | 约束、路径方面的错误是它的子类 `copp.ConstraintError`、`copp.PathError`；参数的类型、取值等由 Python 层检查的错误是 `ValueError` 等标准异常          |
| Matlab | `error`                                        | 错误标识符，例如 `copp:ConstraintError`、`copp:PathError`、`copp:SolverError`、`copp:RobotDynamicsError`、`copp:InvalidArgument`                    |
| C++    | 抛出 `copp::Error`（派生自 `std::runtime_error`） | 只能从 `what()` 的文字区分，`status()` 只分 `invalid_input`、`bridge_error` 两类                                                                   |
| C      | 返回不等于 `COPP_STATUS_OK` 的状态码           | 状态码按来源分段：200～299 是约束，300～399 是路径，400～499 是求解器，500 是逆动力学；1～6 是空指针、长度或形状不对等通用错误，100 是读写文件出错 |

错误信息的文字在各语言中相同，先是报告错误的函数，然后是原因。例如把快速上手例子中起点的 $a$ 改为 100，TOPP2-RA 报告：

```text
topp2_ra reported an infeasibility: The reachable set is empty at index 1 during the forward pass where a_max = 6.884087922298041, a_min = 15.809211431813985
```

它指出在离散点 1 的前向计算中，可达集的上界 6.88 小于下界 15.8，即从这个起点状态出发，到离散点 1 时已经不能满足约束。原因是起点的 $a$ 太大，见[边界值的限制](boundary.md#limits)。

下面的代码沿用快速上手二阶部分的变量，捕获这个错误并打印错误信息。

=== "Rust"

    `CoppError` 在 `copp::diag` 中。用 `?` 把错误一直传到 `main` 时，程序退出前打印的也是这段文字。

    ```rust
    let fast_start = Topp2ProblemBuilder::new(&robot, (0, n - 1), (100.0, 0.0)).build()?;
    let ra_options = ReachSet2OptionsBuilder::new().build()?;
    match topp2_ra(&fast_start, &ra_options) {
        Ok(a) => println!("solved: {} stations", a.len()),
        Err(CoppError::Infeasible(solver, detail)) => eprintln!("{solver}: no feasible solution: {detail}"),
        Err(error) => eprintln!("{error}"),
    }
    ```

=== "Python"

    ```python
    fast_start = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, n - 1), a_boundary=(100.0, 0.0)
    )
    try:
        a = copp.solver.topp2_ra.solve(fast_start, copp.solver.topp2_ra.Options())
    except copp.ConstraintError as error:   # constraint data: shapes, station ranges, path derivatives
        print("constraint error:", error)
    except copp.CoppError as error:         # any other error reported by the COPP core
        print("COPP error:", error)
    ```

=== "Matlab"

    这个错误的标识符是 `copp:SolverError`，`err.message` 的开头还有状态码的说明 `solver error: infeasible: `。

    ```matlab
    fast_start = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[100, 0]);
    try
        a = copp.solver.topp2_ra.solve(fast_start, copp.solver.topp2_ra.Options());
    catch err
        fprintf("%s\n%s\n", err.identifier, err.message);
    end
    ```

=== "C++"

    不想处理异常时，把 `copp::no_throw` 作为最后一个参数，函数不抛出异常，而是返回 `copp::Expected<T>`。

    ```cpp
    namespace topp2 = copp::solver::topp2_ra;
    topp2::Problem fast_start{robot.constraints(), copp::IndexInterval{0, n - 1}, copp::Boundary2{100.0, 0.0}};
    try
    {
        auto a = topp2::solve(fast_start);
    }
    catch (const copp::Error &error)
    {
        std::fprintf(stderr, "%s\n", error.what());
    }

    auto result = topp2::solve(fast_start, copp::no_throw);  // no exception
    if (!result)
    {
        std::fprintf(stderr, "%s\n", result.error().message.c_str());
    }
    ```

=== "C"

    `ra_options` 是快速上手中的 TOPP2-RA 选项。`copp_status_message` 只给出状态码的简短说明，这里是 `solver error: infeasible`（状态码 400）；详细信息要用 `copp_last_error_message` 读取，见 [C 接口的 last error](#c-last-error)。

    ```c
    struct Topp2Problem fast_start = {robot, 0, NUM_S - 1, 100.0, 0.0};
    struct CoppVecF64 a_fast = {0};
    enum CoppStatus status = topp2_ra(fast_start, ra_options, &a_fast);
    if (status != COPP_STATUS_OK)
    {
        fprintf(stderr, "%s (%d): %s\n", copp_status_message(status), (int)status, copp_last_error_message());
    }
    copp_vec_f64_free(a_fast);
    ```

不同来源的错误，信息的详细程度不同：

- **约束、路径的输入错误在设置时就会报告**，并指出具体的问题，例如 `s` 不是严格递增时，报告 `` `s` must be strictly increasing; first violation at local index 0. `` 这样的信息。
- **TOPP2-RA 指出出错的离散点，以及是在前向还是后向计算中**，如上例。
- **基于 Clarabel 的求解器（COPP2-SOCP 和三阶求解器）只报告 Clarabel 的结束状态**，例如 `topp3_socp reported a failure in Clarabel solver with status PrimalInfeasible`，不指出位置。这时可以先用 TOPP2-RA 在同样的约束和边界条件上求解，见[开源算法之间的取舍](choose-solver.md#tradeoffs)。另外，expert 版本的求解函数在状态不被接受时不报错，而是返回 Clarabel 的结束状态、迭代次数和残差，可以用来查看求解停在了哪里。

## 日志 { #logging }

### 日志级别 { #levels }

日志在每个求解器的选项中分别打开，选项名为 `verbosity`，默认为 Silent，不输出任何内容。

| 级别           | 输出的内容                                                                                                            |
| -------------- | --------------------------------------------------------------------------------------------------------------------- |
| Silent（默认） | 不输出                                                                                                                |
| Summary        | 求解的开始、结束和用时；基于 Clarabel 的求解器还给出 Clarabel 的结束状态                                              |
| Debug          | 另外给出求解过程的细节：TOPP2-RA 逐个离散点报告可达集退化、数值修复等情况；基于 Clarabel 的求解器给出问题的规模       |
| Trace          | 另外给出每一步的中间结果，例如 TOPP2-RA 每个离散点的可达集                                                            |

下面的写法替换快速上手中相应的选项，把 TOPP2-RA 和 TOPP3-SOCP 的日志级别设为 Summary：

=== "Rust"

    `Verbosity` 在 `copp::diag` 中。

    ```rust
    let ra_options = ReachSet2OptionsBuilder::new().verbosity(Verbosity::Summary).build()?;
    let options = ClarabelOptionsBuilder::new()
        .verbosity(Verbosity::Summary)
        .allow_almost_solved(true)
        .build()?;
    ```

=== "Python"

    `verbosity` 也可以写成 `copp.Verbosity.SUMMARY`。

    ```python
    ra_options = copp.solver.topp2_ra.Options(verbosity="summary")
    options = copp.solver.topp3_socp.Options(verbosity="summary", allow_almost_solved=True)
    ```

=== "Matlab"

    ```matlab
    ra_options = copp.solver.topp2_ra.Options(verbosity="summary");
    options = copp.solver.topp3_socp.Options(verbosity="summary");
    ```

=== "C++"

    ```cpp
    copp::solver::topp2_ra::Options ra_options;
    ra_options.verbosity = copp::Verbosity::Summary;
    copp::clarabel::Options options;
    options.verbosity = copp::Verbosity::Summary;
    options.allow_almost_solved = true;
    ```

=== "C"

    ```c
    struct Topp2RaOptions ra_options;
    CHECK(topp2_ra_default_options(&ra_options));
    ra_options.verbosity = COPP_VERBOSITY_SUMMARY;
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.verbosity = COPP_VERBOSITY_SUMMARY;
    options.allow_almost_solved = true;
    ```

求解时输出：

```text
topp2_ra started: 0 <= idx_s <= 1000, a_start = 0, a_final = 0.
reach_set2 started: 0 <= idx_s <= 1000, a_start = 0, a_final = 0.
Backward reachable set will be computed.
reach_set2: backward total elapsed time = 153 us.
topp2_ra: total elapsed time = 842 us.
topp3_socp started: 0 <= idx_s <= 1000, s_len = 1001, num_stationary=(1, 1).
topp3_socp: ready to solve with row/col/val/b/cones = 51907/51907/51907/24962/2001 and n_var = 4000.
topp3_socp: solve done, status = Solved, elapsed = 119 ms.
```

- **Summary 每次求解只有几行，可以一直打开**，用来确认用时，以及 Clarabel 的结束状态是 `Solved` 还是精度略低的 `AlmostSolved`。
- **TOPP2-RA 的 Debug、Trace 日志逐个离散点输出，会拖慢求解。** 本例输出到文件时，Debug 级别约 700 行，Trace 约 1 万行，TOPP2-RA 的用时从 0.4 ms 分别增加到 3.5 ms、50 ms。基于 Clarabel 的求解器在各级别都只有十几行。
- **Debug 中的“退化”不一定是错误。** TOPP2-RA 的 Debug 日志中经常出现 `degenerate`（可达集的上下界几乎相等）和 `Recovered the forward step`，在正常求解中也会大量出现。

### Clarabel 的迭代过程 { #clarabel-log }

COPP2-SOCP 和三阶求解器调用 Clarabel 求解锥规划。要看 Clarabel 每次迭代的残差、步长等，把日志级别设为 Debug 或 Trace，同时打开 Clarabel 设置中的 `verbose`。日志级别为 Silent 或 Summary 时，`verbose` 会被关掉，以免两层日志混在一起。

=== "Rust"

    从默认选项中取出 Clarabel 设置再修改，不需要直接依赖 `clarabel` crate。

    ```rust
    let mut settings = ClarabelOptionsBuilder::new().build()?.clarabel_settings().clone();
    settings.verbose = true; // Clarabel's own iteration log
    let options = ClarabelOptionsBuilder::with_clarabel_setting(settings)
        .verbosity(Verbosity::Debug)
        .build()?;
    ```

=== "Python"

    ```python
    settings = copp.clarabel.Settings(verbose=True)   # Clarabel's own iteration log
    options = copp.solver.topp3_socp.Options(verbosity="debug", clarabel_settings=settings)
    ```

=== "Matlab"

    ```matlab
    settings = copp.clarabel.Settings(verbose=true);   % Clarabel's own iteration log
    options = copp.solver.topp3_socp.Options(verbosity="debug", clarabel_settings=settings);
    ```

=== "C++"

    ```cpp
    copp::clarabel::Options options;
    options.verbosity = copp::Verbosity::Debug;
    options.clarabel_settings.verbose = true;  // Clarabel's own iteration log
    ```

=== "C"

    ```c
    struct CoppClarabelOptions options;
    CHECK(copp_clarabel_default_options(&options));
    options.verbosity = COPP_VERBOSITY_DEBUG;
    options.clarabel_settings.verbose = true; /* Clarabel's own iteration log */
    ```

Clarabel 先打印问题规模和设置，然后每次迭代一行，最后给出结束状态。快速上手中第 1 次线性化的求解如下（中间省略）：

```text
iter    pcost        dcost       gap       pres      dres      k/t        μ       step
---------------------------------------------------------------------------------------------
  0  +0.0000e+00  -8.5599e+07  8.56e+07  9.92e-01  1.40e-05  1.00e+00  1.91e+06   ------
  1  +1.0802e+06  -1.3099e+08  1.22e+02  9.95e-01  2.36e-05  2.97e+06  1.26e+06  9.90e-01
 34  +2.9085e+00  +2.9085e+00  7.87e-08  3.16e-12  2.40e-10  1.37e-11  1.91e-06  9.86e-01
 35  +2.9085e+00  +2.9085e+00  9.48e-10  3.81e-14  2.59e-10  1.65e-13  2.30e-08  9.88e-01
---------------------------------------------------------------------------------------------
Terminated with status = Solved
```

### 输出位置 { #output }

日志默认写到进程的标准输出。只有 Rust 可以改到别处。

=== "Rust"

    `copp::diag::set_verbosity_output` 可以把日志改为追加写入文件，每行带时间和级别；也可以交给 `log` 门面，Summary、Debug、Trace 分别对应 `info`、`debug`、`trace`，这时程序中要先初始化一个 logger，例如 `env_logger`。这是整个进程的设置，对所有求解器都起作用。

    ```rust
    use copp::diag::{VerbosityOutput, set_verbosity_output};
    // append to a file; missing directories are created
    set_verbosity_output(VerbosityOutput::File("logs/copp.log".into()))?;
    ```

    TOPP2-RA 在 Summary 级别写入文件的内容如下（节选）：

    ```text
    [2026-12-05 21:13:18.778] [INFO] reach_set2 started: 0 <= idx_s <= 1000, a_start = 0, a_final = 0.
    [2026-12-05 21:13:18.778] [INFO] Backward reachable set will be computed.
    [2026-12-05 21:13:18.778] [INFO] reach_set2: backward total elapsed time = 379 us.
    [2026-12-05 21:13:18.778] [INFO] topp2_ra: total elapsed time = 1.738 ms.
    ```

=== "Python"

    日志由底层库直接写到进程的标准输出，不经过 `sys.stdout`，所以 `contextlib.redirect_stdout` 等方法捕获不到。需要保存时，在启动 Python 时重定向输出，例如 `python plan.py > plan.log`。

=== "Matlab"

    日志由底层库直接写到 MATLAB 进程的标准输出，不会显示在命令行窗口中。需要查看日志时，从终端用 `matlab -batch` 运行脚本。

=== "C++"

    日志写到进程的标准输出，可以在启动程序时重定向，例如 `./plan > plan.log`。

=== "C"

    日志写到进程的标准输出，可以在启动程序时重定向，例如 `./plan > plan.log`。

程序自己的输出（Python 的 `print`、C 的 `printf` 等）重定向到文件时有缓冲，与日志的先后顺序可能对不上。需要对照时，在求解前刷新自己的输出，例如 Python 中用 `print(..., flush=True)`，C 中调用 `fflush(stdout)`。

## C 接口的 last error { #c-last-error }

C 接口的每个函数都返回 `enum CoppStatus`。状态码只说明错误的类别，`copp_status_message` 给出它的简短说明，例如 `solver error: infeasible`；具体原因，例如上例中 `The reachable set is empty at index 1 ...` 这样的信息，要从 last error 中读取。

- **`copp_last_error_message()` 返回最近一次失败的详细信息**（UTF-8 字符串），`copp_last_error_code()` 返回对应的状态码。
- **成功的调用会清空 last error**，所以要在失败之后、调用其他 COPP 函数之前读取。返回的指针也只在下一次调用 COPP 函数之前有效；需要保留时，用 `copp_last_error_message_copy` 复制到自己的缓冲区。
- **last error 按线程保存**，要在出错的线程上读取。
- **回调函数出错时也可以写入原因。** 逆动力学等回调函数返回非 OK 的状态之前，先用 `copp_set_last_error_message(status, message)` 写入原因，这段文字会出现在求解函数报告的错误信息中。

=== "Rust"

    Rust 中详细信息就在返回的 `CoppError` 中，没有 last error。

=== "Python"

    异常的文字中已经包含详细信息。

=== "Matlab"

    Matlab 接口报错时已经读取了 last error，`err.message` 中包含详细信息。

=== "C++"

    `copp::Error::what()` 中已经包含详细信息。

=== "C"

    快速上手中的 `CHECK` 宏只打印了状态码的说明。改成下面这样，出错时还会打印详细信息：

    ```c
    #define CHECK(call)                                                            \
        do                                                                         \
        {                                                                          \
            enum CoppStatus status_ = (call);                                      \
            if (status_ != COPP_STATUS_OK)                                         \
            {                                                                      \
                fprintf(stderr, "%s failed: %s: %s\n", #call,                      \
                        copp_status_message(status_), copp_last_error_message());  \
                goto cleanup;                                                      \
            }                                                                      \
        } while (0)
    ```
