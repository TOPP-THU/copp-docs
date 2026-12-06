# Diagnostics and Logging

When something goes wrong, COPP gives an error message in every language that says which function failed and why. When you want to see what the solver is doing, you can turn on logging. This page explains how to catch errors and tell them apart in each language, which log levels there are and where the log goes, and how to get the detailed error message in the C interface.

## Error types in each language { #errors }

|        | On error                                                 | Telling errors apart                                                                                                                                                                                                                                     |
| ------ | -------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Rust   | Returns `Err(CoppError)`                                 | Variants of `CoppError`, such as `ConstraintError` (constraints), `PathError` (path), `Infeasible` (no solution) and `ClarabelSolverStatus` (Clarabel did not finish normally)                                                                           |
| Python | Raises `copp.CoppError`                                  | Constraint and path errors are its subclasses `copp.ConstraintError` and `copp.PathError`; errors checked by the Python layer, such as argument types and values, are standard exceptions such as `ValueError`                                           |
| Matlab | `error`                                                  | Error identifiers, such as `copp:ConstraintError`, `copp:PathError`, `copp:SolverError`, `copp:RobotDynamicsError` and `copp:InvalidArgument`                                                                                                            |
| C++    | Throws `copp::Error` (derived from `std::runtime_error`) | Only from the text of `what()`; `status()` distinguishes just two kinds, `invalid_input` and `bridge_error`                                                                                                                                              |
| C      | Returns a status code other than `COPP_STATUS_OK`        | Status codes are grouped by source: 200 to 299 are constraints, 300 to 399 the path, 400 to 499 the solvers, 500 the inverse dynamics; 1 to 6 are general errors such as null pointers or wrong lengths or shapes, and 100 is a file read or write error |

The text of an error message is the same in every language: first the function that reports the error, then the reason. For example, if you change the start $a$ in the Quickstart example to 100, TOPP2-RA reports:

```text
topp2_ra reported an infeasibility: The reachable set is empty at index 1 during the forward pass where a_max = 6.884087922298041, a_min = 15.809211431813985
```

It says that in the forward pass at station 1, the upper bound of the reachable set, 6.88, is below the lower bound, 15.8. That is, starting from this state, the constraints can no longer be satisfied by station 1. The cause is that the start $a$ is too large; see [Limits on boundary values](boundary.md#limits).

The code below continues from the variables of the second-order part of the Quickstart. It catches this error and prints the message.

=== "Rust"

    `CoppError` is in `copp::diag`. If you pass the error all the way up to `main` with `?`, the program prints this same text before it exits.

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

    The identifier of this error is `copp:SolverError`, and `err.message` also starts with a description of the status code, `solver error: infeasible: `.

    ```matlab
    fast_start = copp.solver.topp2_ra.Problem(robot, idx_s_interval=[1, n], a_boundary=[100, 0]);
    try
        a = copp.solver.topp2_ra.solve(fast_start, copp.solver.topp2_ra.Options());
    catch err
        fprintf("%s\n%s\n", err.identifier, err.message);
    end
    ```

=== "C++"

    If you do not want to handle exceptions, pass `copp::no_throw` as the last argument. The function then does not throw; it returns `copp::Expected<T>` instead.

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

    `ra_options` holds the TOPP2-RA options from the Quickstart. `copp_status_message` gives only a short description of the status code, here `solver error: infeasible` (status code 400). Read the details with `copp_last_error_message`; see [Last error in the C interface](#c-last-error).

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

Errors from different sources come with different levels of detail:

- **Input errors in constraints and the path are reported as soon as you set them**, and they name the exact problem. For example, when `s` is not strictly increasing, the message is `` `s` must be strictly increasing; first violation at local index 0. ``.
- **TOPP2-RA names the station where it failed, and whether this happened in the forward or the backward pass**, as in the example above.
- **Solvers based on Clarabel (COPP2-SOCP and the third-order solvers) report only Clarabel's termination status**, such as `topp3_socp reported a failure in Clarabel solver with status PrimalInfeasible`, without a location. In that case, first solve with TOPP2-RA under the same constraints and boundary conditions; see [Trade-offs among the open-source algorithms](choose-solver.md#tradeoffs). In addition, the expert solve functions do not report an error when the status is not accepted. Instead, they return Clarabel's termination status, the number of iterations and the residuals, which show where the solve stopped.

## Logging { #logging }

### Log levels { #levels }

Logging is turned on separately in the options of each solver. The option is `verbosity`; the default is Silent, which prints nothing.

| Level            | What is printed                                                                                                                                                                  |
| ---------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Silent (default) | Nothing                                                                                                                                                                          |
| Summary          | Start, end and elapsed time of the solve; solvers based on Clarabel also print Clarabel's termination status                                                                     |
| Debug            | Adds details of the solve: TOPP2-RA reports degenerate reachable sets, numerical repairs and similar events station by station; solvers based on Clarabel print the problem size |
| Trace            | Adds the intermediate results of every step, such as the reachable set of TOPP2-RA at each station                                                                               |

The code below replaces the corresponding options in the Quickstart and sets the log level of TOPP2-RA and TOPP3-SOCP to Summary:

=== "Rust"

    `Verbosity` is in `copp::diag`.

    ```rust
    let ra_options = ReachSet2OptionsBuilder::new().verbosity(Verbosity::Summary).build()?;
    let options = ClarabelOptionsBuilder::new()
        .verbosity(Verbosity::Summary)
        .allow_almost_solved(true)
        .build()?;
    ```

=== "Python"

    `verbosity` can also be written as `copp.Verbosity.SUMMARY`.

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

The solve then prints:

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

- **Summary prints only a few lines per solve, so you can leave it on.** Use it to check the elapsed time, and whether Clarabel's termination status is `Solved` or the slightly less accurate `AlmostSolved`.
- **The Debug and Trace logs of TOPP2-RA print station by station and slow the solve down.** In this example, with the log written to a file, Debug gives about 700 lines and Trace about 10,000, and the TOPP2-RA time grows from 0.4 ms to 3.5 ms and 50 ms respectively. Solvers based on Clarabel print only a dozen or so lines at every level.
- **"Degenerate" in the Debug log is not necessarily an error.** The Debug log of TOPP2-RA often contains `degenerate` (the upper and lower bounds of the reachable set are almost equal) and `Recovered the forward step`; both appear in large numbers even in normal solves.

### Clarabel's iterations { #clarabel-log }

COPP2-SOCP and the third-order solvers call Clarabel to solve a conic program. To see Clarabel's residuals, step sizes and so on at each iteration, set the log level to Debug or Trace and also turn on `verbose` in the Clarabel settings. At the Silent and Summary levels, `verbose` is turned off so that the two layers of logs do not get mixed up.

=== "Rust"

    Take the Clarabel settings from the default options and modify them; you do not need a direct dependency on the `clarabel` crate.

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

Clarabel first prints the problem size and its settings, then one line per iteration, and finally the termination status. For the first linearization in the Quickstart, the output is as follows (middle part omitted):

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

### Where the log goes { #output }

By default, the log goes to the standard output of the process. Only Rust can send it elsewhere.

=== "Rust"

    `copp::diag::set_verbosity_output` can append the log to a file instead, with the time and level on each line. It can also hand the log to the `log` facade, with Summary, Debug and Trace mapped to `info`, `debug` and `trace`; your program must then initialize a logger first, such as `env_logger`. This setting applies to the whole process and to all solvers.

    ```rust
    use copp::diag::{VerbosityOutput, set_verbosity_output};
    // append to a file; missing directories are created
    set_verbosity_output(VerbosityOutput::File("logs/copp.log".into()))?;
    ```

    At the Summary level, TOPP2-RA writes the following to the file (excerpt):

    ```text
    [2026-12-05 21:13:18.778] [INFO] reach_set2 started: 0 <= idx_s <= 1000, a_start = 0, a_final = 0.
    [2026-12-05 21:13:18.778] [INFO] Backward reachable set will be computed.
    [2026-12-05 21:13:18.778] [INFO] reach_set2: backward total elapsed time = 379 us.
    [2026-12-05 21:13:18.778] [INFO] topp2_ra: total elapsed time = 1.738 ms.
    ```

=== "Python"

    The underlying library writes the log directly to the standard output of the process, bypassing `sys.stdout`, so methods such as `contextlib.redirect_stdout` cannot capture it. To keep the log, redirect the output when you start Python, for example `python plan.py > plan.log`.

=== "Matlab"

    The underlying library writes the log directly to the standard output of the MATLAB process, so it does not appear in the Command Window. To see the log, run the script from a terminal with `matlab -batch`.

=== "C++"

    The log goes to the standard output of the process. Redirect it when you start the program, for example `./plan > plan.log`.

=== "C"

    The log goes to the standard output of the process. Redirect it when you start the program, for example `./plan > plan.log`.

When your program's own output (`print` in Python, `printf` in C and so on) is redirected to a file, it is buffered, so its order relative to the log may not match. When you need to line them up, flush your own output before solving, for example with `print(..., flush=True)` in Python or `fflush(stdout)` in C.

## Last error in the C interface { #c-last-error }

Every function of the C interface returns `enum CoppStatus`. The status code gives only the category of the error, and `copp_status_message` gives a short description of it, such as `solver error: infeasible`. The specific reason, such as `The reachable set is empty at index 1 ...` in the example above, must be read from the last error.

- **`copp_last_error_message()` returns the details of the most recent failure** (a UTF-8 string), and `copp_last_error_code()` returns the corresponding status code.
- **A successful call clears the last error**, so read it after the failure and before you call any other COPP function. The returned pointer is also valid only until the next call to a COPP function; to keep the message, copy it into your own buffer with `copp_last_error_message_copy`.
- **The last error is stored per thread**, so read it on the thread where the error occurred.
- **Callbacks can also record a reason when they fail.** Before a callback such as the inverse dynamics returns a status other than OK, it can record the reason with `copp_set_last_error_message(status, message)`. That text then appears in the error message reported by the solve function.

=== "Rust"

    In Rust, the details are in the returned `CoppError`; there is no last error.

=== "Python"

    The text of the exception already contains the details.

=== "Matlab"

    The Matlab interface reads the last error when it reports an error, so `err.message` contains the details.

=== "C++"

    `copp::Error::what()` already contains the details.

=== "C"

    The `CHECK` macro in the Quickstart prints only the description of the status code. Change it as below, and it also prints the details when an error occurs:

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
