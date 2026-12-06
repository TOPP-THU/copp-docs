# COPP 文档

[![License: MIT](https://img.shields.io/badge/license-MIT-yellow.svg)](https://github.com/TOPP-THU/copp/blob/main/LICENSE) [![Website](https://img.shields.io/badge/website-copp.pro-2ff0d8)](https://copp.pro/) [![Docs](https://img.shields.io/badge/docs-docs.copp.pro-1f6feb)](https://docs.copp.pro/) [![Crates.io](https://img.shields.io/crates/v/copp.svg?color=b7410e)](https://crates.io/crates/copp) [![PyPI](https://img.shields.io/pypi/v/copp-py.svg?color=3A6DA8)](https://pypi.org/project/copp-py/)

[![Rust](https://img.shields.io/badge/Rust-native-b7410e)](https://docs.rs/copp/latest/copp/) [![C](https://img.shields.io/badge/C-ABI-a8b9cc)](https://github.com/TOPP-THU/copp/blob/main/bindings/c/README.md) [![Python](https://img.shields.io/badge/Python-bindings-ffd43b)](https://github.com/TOPP-THU/copp/blob/main/bindings/python/README.md) [![C++](https://img.shields.io/badge/C%2B%2B-bindings-00599c)](https://github.com/TOPP-THU/copp/blob/main/bindings/cpp/README.md) [![MATLAB](https://img.shields.io/badge/MATLAB-toolbox-e16737)](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization)

COPP 是一个开源的最优路径参数化库：给定几何路径和速度、加速度、力矩、加加速度等约束，生成严格服从约束、指定目标函数最优的轨迹，并按控制周期导出插补序列。COPP 支持二阶、三阶问题，支持时间最优和一般凸目标；核心用 Rust 编写，同时提供 Python、Matlab、C++、C 接口。

<figure markdown="span">
  ![从离散路径点到插补序列：光顺、施加约束、时间参数化、插补输出](assets/images/quickstart/pipeline.svg)
</figure>

## 从这里开始 { #start }

<div class="grid cards" markdown>

-   **[快速上手](get-started/quickstart.md)**

    用一个两轴平台的例子，从路径点开始，依次生成二阶、三阶轨迹，每一步都有五种语言的代码。

-   **[安装指南](get-started/install.md)**

    Rust、Python、Matlab、C++、C 的安装方法，以及如何检查版本。

-   **[使用指南](guide/path.md)**

    构造路径、设置约束、选择求解器、输出到控制周期等具体任务的做法。

-   **[案例](examples/planar-contour.md)**

    从输入数据到约束核验的完整案例。

-   **[数学定义](formulation/notation.md)**

    符号约定、问题的严格定义，以及代码中每个量对应的数学含义。

-   **[API 参考](reference/api.md)**

    各语言的 API 文档（含历史版本）、开源版与 PRO 的区别、引用方式。

-   **[调优与排障](troubleshooting/index.md)**

    按症状排查的指南即将推出；现在提供三阶问题计算太慢时的建议。

</div>

## 算法一览 { #algorithms }

开源版提供以下算法：

|            | 二阶：速度、加速度、力矩等约束 | 三阶：另外还有加加速度、力矩变化率等约束 |
| ---------- | ------------------------------ | ---------------------------------------- |
| 时间最优   | TOPP2-RA                       | TOPP3-SOCP、TOPP3-LP                     |
| 一般凸目标 | COPP2-SOCP                     | COPP3-SOCP                               |

如果使用 PRO 版，我们推荐如下方案：

|            | 二阶：速度、加速度、力矩等约束 | 三阶：另外还有加加速度、力矩变化率等约束 |
| ---------- | ------------------------------ | ---------------------------------------- |
| 时间最优   | TOPP2-RA                       | TOPP3-RA、COPP3-RDDP                     |
| 一般凸目标 | COPP2-RDDP                     | COPP3-RDDP                               |

三阶时间最优问题中，TOPP3-RA 计算开销最低，适合加加速度约束较宽松的场景；COPP3-RDDP 以终端时间为目标求解，最优性和数值稳定性更好，适合困难的长路径。

开源算法之间如何取舍，见[选择求解器](guide/choose-solver.md)；开源版与 PRO 版的性能对比，见[开源版与 PRO](reference/oss-vs-pro.md)。

## 版本与联系 { #versions }

本文档对应 COPP v0.2.3。

- 各语言历史版本的 API 文档见[各语言 API 文档](reference/api.md)。
- 如需 PRO 授权、商业合作或技术咨询，请联系 [hello@copp.pro](mailto:hello@copp.pro)。
