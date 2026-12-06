# 各语言 API 文档

本页列出各语言的 API 文档（含历史版本）、本地生成方法和模块划分。

## 文档 { #documentation }

=== "Rust"

    Rust 文档托管在 docs.rs：

    - [v0.2.3 (Latest)](https://docs.rs/copp/0.2.3/copp/)
    - [v0.2.2](https://docs.rs/copp/0.2.2/copp/)
    - [v0.2.1](https://docs.rs/copp/0.2.1/copp/)
    - [v0.2.0](https://docs.rs/copp/0.2.0/copp/)
    - [v0.1.0](https://docs.rs/copp/0.1.0/copp/)

    如果需要查看 main branch 上尚未发布的更新，我们推荐在 `copp` 仓库根目录本地生成文档：

    ```shell
    cargo doc --no-deps --open
    ```

    生成的文档包含数学基础、路径/约束构造方法、日志和输出约定、错误定义以及求解器接口。

=== "Python"

    Python 文档如下：

    - [v0.2.3 (Latest)](../../python/v0.2.3/index.html)
    - [v0.2.2](../../python/v0.2.2/index.html)
    - [v0.2.1](../../python/v0.2.1/index.html)

    如果需要本地生成 Python 文档，先安装 Sphinx，然后在 `copp` 仓库根目录运行：

    ```sh
    python -m pip install -U sphinx
    python -m sphinx -E -b html bindings/python/docs/source bindings/python/docs/build/html
    ```

    生成的入口页面是 `bindings/python/docs/build/html/index.html`。

=== "Matlab"

    MATLAB 文档如下：

    - [v0.2.3 (Latest)](../../matlab/v0.2.3/index.html)
    - [v0.2.2](../../matlab/v0.2.2/index.html)

    也可以在本地通过 `publish` 生成。下列命令需要在 **MATLAB 命令行窗口**中运行，而不是系统终端：

    ```matlab
    cd bindings/matlab/docs
    build_docs()
    ```

    `build_docs` 会自行把 `bindings/matlab` 加入 MATLAB 路径，不需要手动 `addpath`。但它会执行文档页面中的代码（`EvalCode` 默认为 `true`），而这些页面会调用 COPP 接口，因此 MEX 网关必须事先编译好。可以先检查：

    ```matlab
    copp.version()
    ```

    如果这一步报错，请先按[安装指南](../get-started/install.md)的说明构建 MEX，再生成文档。

    如果不希望离开系统终端，可以使用 MATLAB 的 batch 模式：

    ```powershell
    matlab -batch "cd('bindings/matlab/docs'); build_docs()"
    ```

    生成的入口页面位于 `bindings/matlab/docs/html/index.html`。

=== "C++"

    C++ 文档如下：

    - [v0.2.3 (Latest)](../../cpp/v0.2.3/index.html)
    - [v0.2.2](../../cpp/v0.2.2/index.html)

    C++ API 文档使用 Doxygen 生成，内容来自 `bindings/cpp/include/copp/*.hpp`、`bindings/cpp/docs/*.md` 和示例代码。如果需要查看开发分支上的 C++ 接口，可以在 `copp` 仓库根目录本地生成：

    ```sh
    doxygen bindings/cpp/Doxyfile
    ```

    生成的入口页面是 `bindings/cpp/docs/html/index.html`。若希望渲染 include 关系图和调用图，需要额外安装 Graphviz；若公式显示异常，优先检查 Doxygen 的 MathJax 配置。

=== "C"

    C 文档如下：

    - [v0.2.3 (Latest)](../../c/v0.2.3/index.html)
    - [v0.2.2](../../c/v0.2.2/index.html)
    - [v0.2.1](../../c/v0.2.1/index.html)
    - [v0.2.0](../../c/v0.2.0/index.html)

    如果需要本地生成 C 文档，先安装 Doxygen、Graphviz 和 PowerShell 7（即 `pwsh`，脚本会用它重新生成头文件），然后在 `copp` 仓库根目录运行对应命令：

    === "Linux"

        ```sh
        # Debian/Ubuntu 示例；还需要单独安装 PowerShell 7，确保 `pwsh` 在 PATH 中。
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

    生成的入口页面是 `bindings/c/docs/html/index.html`。

## 项目架构 { #project-architecture }

=== "Rust"

    | 模块          | 负责内容                             |
    | ------------- | ------------------------------------ |
    | `path`        | 路径构造、参数范围、二阶/三阶求导。  |
    | `robot`       | 机器人维度、逆动力学、物理约束入口。 |
    | `constraints` | 更底层的约束接口。                   |
    | `solver`      | 各个求解器。                         |
    | `diag`        | 错误类型、日志 verbosity、诊断信息。 |

=== "Python"

    | 模块                    | 负责内容                                                                                              |
    | ----------------------- | ----------------------------------------------------------------------------------------------------- |
    | `copp_py`               | 顶层包，导出常用类型、函数和子模块入口。                                                              |
    | `copp_py.path`          | `Path`、`SplineConfig`、路径求值、waypoint 样条、自动微分与用户 evaluator 路径。                      |
    | `copp_py.robot`         | `Robot`、路径采样、速度/加速度/jerk/力矩约束、高级物理约束入口和逆动力学 callback。                   |
    | `copp_py.constraints`   | `Constraints` 原始约束缓冲区、一/二/三阶底层约束、`amax_substitute` 和滑动窗口操作。                  |
    | `copp_py.solver`        | 求解器命名空间，包含 `topp2_ra`、`reach_set2`、`copp2_socp`、`topp3_lp`、`topp3_socp`、`copp3_socp`。 |
    | `copp_py.interpolation` | `Profile3rd`、二阶/三阶 `s_to_t_*`、`t_to_s_*` 和 `a_to_b_topp2` 轨迹后处理。                         |
    | `copp_py.objective`     | COPP2/COPP3 目标函数描述，包括时间、线性、热能耗散、力矩全变分等目标。                                |
    | `copp_py.clarabel`      | Clarabel SOCP 选项、设置、solver 状态和 expert 诊断结果。                                             |
    | `copp_py.core`          | 版本、错误类型、枚举、矩阵布局和通用类型约定。                                                        |

=== "Matlab"

    | 模块                 | 负责内容                                                           |
    | -------------------- | ------------------------------------------------------------------ |
    | `copp`               | 顶层包，提供 `version`、`Path`、`Robot`、`Profile3rd` 等常用类型。 |
    | `copp.Path`          | waypoint、evaluator、parametric、symbolic、CasADi 路径。           |
    | `copp.Robot`         | 站点网格、路径采样、速度/加速度/jerk/力矩约束。                    |
    | `copp.objective`     | 时间、线性、热能耗散、力矩全变分等 COPP 目标描述。                 |
    | `copp.solver`        | `topp2_ra`、`reach_set2`、`copp2_socp`、`topp3_*`、`copp3_*`。     |
    | `copp.interpolation` | 二阶/三阶 `s_to_t_*`、`t_to_s_*` 和 `a_to_b_topp2`。               |
    | `copp.clarabel`      | Clarabel 求解器选项、设置和 direct solve method。                  |
    | `copp.diag`          | MATLAB exception facade、verbosity 和 MEX last-error 快照。        |

=== "C++"

    | Header / Namespace        | 负责内容                                               |
    | ------------------------- | ------------------------------------------------------ |
    | `copp/copp.hpp`           | Umbrella header，包含 C++ public facade。              |
    | `copp/core.hpp`           | `Matrix`、`Span`、`Error`、`Expected` 等核心类型。     |
    | `copp/path.hpp`           | Waypoint / parametric / evaluator path 构造与求导。    |
    | `copp/robot.hpp`          | `Robot`、`Constraints`、逆动力学 callback 和物理约束。 |
    | `copp/interpolation.hpp`  | TOPP2 / TOPP3 profile 与时间插值。                     |
    | `copp/solver/*.hpp`       | TOPP/COPP 求解器 namespace 和 problem/options/result。 |
    | `copp/eigen.hpp`          | 可选 Eigen adapter；核心头不直接依赖 Eigen。           |
    | CMake target `copp::copp` | 下游 C++ 工程链接入口；C ABI 另有 `copp::c_abi`。      |

=== "C"

    | 头文件                 | 负责内容                                               |
    | ---------------------- | ------------------------------------------------------ |
    | `copp/copp.h`          | Umbrella header，包含完整 C ABI。                      |
    | `copp/core.h`          | 状态码、last error、矩阵/向量视图、Clarabel 选项。     |
    | `copp/path.h`          | 路径句柄、样条路径、callback 路径、路径求值。          |
    | `copp/robot.h`         | 机器人句柄、路径采样、物理约束、逆动力学 callback。    |
    | `copp/formulation.h`   | TOPP/COPP problem descriptor、目标函数、profile 类型。 |
    | `copp/interpolation.h` | 二阶/三阶轨迹后处理与插补。                            |
    | `copp/topp2.h`         | TOPP2-RA 和 ReachSet2 接口。                           |
    | `copp/copp2.h`         | COPP2-SOCP 接口。                                      |
    | `copp/topp3.h`         | TOPP3-LP 和 TOPP3-SOCP 接口。                          |
    | `copp/copp3.h`         | COPP3-SOCP 接口。                                      |
