# API Documentation

This page lists the API documentation for each language (past versions included), how to generate it locally, and how each library is organized into modules.

## Documentation { #documentation }

=== "Rust"

    The Rust documentation is hosted on docs.rs:

    - [v0.2.3 (Latest)](https://docs.rs/copp/0.2.3/copp/)
    - [v0.2.2](https://docs.rs/copp/0.2.2/copp/)
    - [v0.2.1](https://docs.rs/copp/0.2.1/copp/)
    - [v0.2.0](https://docs.rs/copp/0.2.0/copp/)
    - [v0.1.0](https://docs.rs/copp/0.1.0/copp/)

    To inspect unreleased updates on the main branch, we recommend generating the documentation locally from the `copp` repository root:

    ```shell
    cargo doc --no-deps --open
    ```

    The generated documentation includes mathematical foundations, path and constraint construction methods, logging and output conventions, error definitions, and solver interfaces.

=== "Python"

    Python documentation:

    - [v0.2.3 (Latest)](../python/v0.2.3/index.html)
    - [v0.2.2](../python/v0.2.2/index.html)
    - [v0.2.1](../python/v0.2.1/index.html)

    To generate the Python documentation locally, install Sphinx and build the HTML pages from the `copp` repository root:

    ```sh
    python -m pip install -U sphinx
    python -m sphinx -E -b html bindings/python/docs/source bindings/python/docs/build/html
    ```

    The generated entry page is `bindings/python/docs/build/html/index.html`.

=== "Matlab"

    MATLAB documentation:

    - [v0.2.3 (Latest)](../matlab/v0.2.3/index.html)
    - [v0.2.2](../matlab/v0.2.2/index.html)

    It can also be generated locally through `publish`. Run these commands in the **MATLAB Command Window**, not in a system shell:

    ```matlab
    cd bindings/matlab/docs
    build_docs()
    ```

    `build_docs` adds `bindings/matlab` to the MATLAB path itself, so no manual `addpath` is needed. It does, however, execute the code in the documentation pages (`EvalCode` defaults to `true`), and those pages call the COPP API, so the MEX gateway must already be built. Check it first:

    ```matlab
    copp.version()
    ```

    If that errors, build the MEX before generating the documentation, as described in the [installation guide](../get-started/install.md).

    To generate the documentation without leaving a system shell, use MATLAB batch mode:

    ```powershell
    matlab -batch "cd('bindings/matlab/docs'); build_docs()"
    ```

    The generated entry page is `bindings/matlab/docs/html/index.html`.

=== "C++"

    C++ documentation:

    - [v0.2.3 (Latest)](../cpp/v0.2.3/index.html)
    - [v0.2.2](../cpp/v0.2.2/index.html)

    The C++ API documentation is generated with Doxygen from `bindings/cpp/include/copp/*.hpp`, `bindings/cpp/docs/*.md`, and the example code. To inspect the C++ interface on the development branch, generate it locally from the `copp` repository root:

    ```sh
    doxygen bindings/cpp/Doxyfile
    ```

    The generated entry page is `bindings/cpp/docs/html/index.html`. Rendering include graphs and call graphs additionally requires Graphviz; if formulas do not display correctly, check the Doxygen MathJax configuration first.

=== "C"

    C documentation:

    - [v0.2.3 (Latest)](../c/v0.2.3/index.html)
    - [v0.2.2](../c/v0.2.2/index.html)
    - [v0.2.1](../c/v0.2.1/index.html)
    - [v0.2.0](../c/v0.2.0/index.html)

    To generate the C documentation locally, install Doxygen, Graphviz, and PowerShell 7 (`pwsh`, used to regenerate headers), then run the corresponding command from the `copp` repository root:

    === "Linux"

        ```sh
        # Debian/Ubuntu example. Install PowerShell 7 separately so that `pwsh` is available.
        sudo apt install doxygen graphviz
        sh bindings/c/scripts/generate_docs.sh
        ```

    === "Windows"

        ```powershell
        winget install Doxygen.Doxygen Graphviz.Graphviz Microsoft.PowerShell
        powershell -ExecutionPolicy Bypass -File bindings/c/scripts/generate_docs.ps1
        ```

    === "macOS"

        ```sh
        brew install doxygen graphviz powershell
        sh bindings/c/scripts/generate_docs.sh
        ```

    The generated entry page is `bindings/c/docs/html/index.html`.

## Project architecture { #project-architecture }

=== "Rust"

    | Module        | Responsibility                                                           |
    | ------------- | ------------------------------------------------------------------------ |
    | `path`        | Path construction, parameter range, second/third derivatives.            |
    | `robot`       | Robot dimension, inverse dynamics, and physical constraint entry points. |
    | `constraints` | Lower-level constraint interfaces.                                       |
    | `solver`      | Solvers for each problem class.                                          |
    | `diag`        | Error types, logging verbosity, and diagnostic information.              |

=== "Python"

    | Module                  | Responsibility                                                                                                                                    |
    | ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------- |
    | `copp_py`               | Top-level package exporting common types, functions, and submodule entry points.                                                                  |
    | `copp_py.path`          | `Path`, `SplineConfig`, path evaluation, waypoint splines, automatic differentiation, and user-evaluator paths.                                   |
    | `copp_py.robot`         | `Robot`, path sampling, velocity/acceleration/jerk/torque constraints, advanced physical constraint entry points, and inverse-dynamics callbacks. |
    | `copp_py.constraints`   | Raw `Constraints` buffers, first/second/third-order low-level constraints, `amax_substitute`, and sliding-window operations.                      |
    | `copp_py.solver`        | Solver namespace containing `topp2_ra`, `reach_set2`, `copp2_socp`, `topp3_lp`, `topp3_socp`, and `copp3_socp`.                                   |
    | `copp_py.interpolation` | `Profile3rd`, second/third-order `s_to_t_*`, `t_to_s_*`, and `a_to_b_topp2` trajectory post-processing.                                           |
    | `copp_py.objective`     | COPP2/COPP3 objective descriptions, including time, linear, thermal-energy, and torque-total-variation objectives.                                |
    | `copp_py.clarabel`      | Clarabel SOCP options, settings, solver status, and expert diagnostic results.                                                                    |
    | `copp_py.core`          | Version, error types, enums, matrix layouts, and common type conventions.                                                                         |

=== "Matlab"

    | Module               | Responsibility                                                         |
    | -------------------- | ---------------------------------------------------------------------- |
    | `copp`               | Top-level package providing `version`, `Path`, `Robot`, `Profile3rd`.  |
    | `copp.Path`          | Waypoint, evaluator, parametric, symbolic, and CasADi paths.           |
    | `copp.Robot`         | Station grid, path sampling, velocity/acceleration/jerk/torque limits. |
    | `copp.objective`     | COPP objectives: time, linear, thermal energy, torque total variation. |
    | `copp.solver`        | `topp2_ra`, `reach_set2`, `copp2_socp`, `topp3_*`, `copp3_*`.          |
    | `copp.interpolation` | Second/third-order `s_to_t_*`, `t_to_s_*`, and `a_to_b_topp2`.         |
    | `copp.clarabel`      | Clarabel solver options, settings, and direct solve method.            |
    | `copp.diag`          | MATLAB exception facade, verbosity, and MEX last-error snapshots.      |

=== "C++"

    | Header / Namespace        | Responsibility                                                                              |
    | ------------------------- | ------------------------------------------------------------------------------------------- |
    | `copp/copp.hpp`           | Umbrella header containing the C++ public facade.                                           |
    | `copp/core.hpp`           | Core types such as `Matrix`, `Span`, `Error`, and `Expected`.                               |
    | `copp/path.hpp`           | Waypoint / parametric / evaluator path construction and derivatives.                        |
    | `copp/robot.hpp`          | `Robot`, `Constraints`, inverse-dynamics callbacks, and physical constraints.               |
    | `copp/interpolation.hpp`  | TOPP2 / TOPP3 profiles and time interpolation.                                              |
    | `copp/solver/*.hpp`       | TOPP/COPP solver namespaces with problem/options/result types.                              |
    | `copp/eigen.hpp`          | Optional Eigen adapter; the core headers do not depend on Eigen.                            |
    | CMake target `copp::copp` | Link entry point for downstream C++ projects; the C ABI is also available as `copp::c_abi`. |

=== "C"

    | Header                 | Responsibility                                                                      |
    | ---------------------- | ----------------------------------------------------------------------------------- |
    | `copp/copp.h`          | Umbrella header containing the complete C ABI.                                      |
    | `copp/core.h`          | Status codes, last error, matrix/vector views, and Clarabel options.                |
    | `copp/path.h`          | Path handles, spline paths, callback paths, and path evaluation.                    |
    | `copp/robot.h`         | Robot handles, path sampling, physical constraints, and inverse-dynamics callbacks. |
    | `copp/formulation.h`   | TOPP/COPP problem descriptors, objectives, and profile types.                       |
    | `copp/interpolation.h` | Second/third-order trajectory post-processing and interpolation.                    |
    | `copp/topp2.h`         | TOPP2-RA and ReachSet2 interfaces.                                                  |
    | `copp/copp2.h`         | COPP2-SOCP interface.                                                               |
    | `copp/topp3.h`         | TOPP3-LP and TOPP3-SOCP interfaces.                                                 |
    | `copp/copp3.h`         | COPP3-SOCP interface.                                                               |
