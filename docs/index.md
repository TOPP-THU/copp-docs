# COPP Documentation

[![License: MIT](https://img.shields.io/badge/license-MIT-yellow.svg)](https://github.com/TOPP-THU/copp/blob/main/LICENSE) [![Website](https://img.shields.io/badge/website-copp.pro-2ff0d8)](https://copp.pro/) [![Docs](https://img.shields.io/badge/docs-docs.copp.pro-1f6feb)](https://docs.copp.pro/) [![Crates.io](https://img.shields.io/crates/v/copp.svg?color=b7410e)](https://crates.io/crates/copp) [![PyPI](https://img.shields.io/pypi/v/copp-py.svg?color=3A6DA8)](https://pypi.org/project/copp-py/)

[![Rust](https://img.shields.io/badge/Rust-native-b7410e)](https://docs.rs/copp/latest/copp/) [![C](https://img.shields.io/badge/C-ABI-a8b9cc)](https://github.com/TOPP-THU/copp/blob/main/bindings/c/README.md) [![Python](https://img.shields.io/badge/Python-bindings-ffd43b)](https://github.com/TOPP-THU/copp/blob/main/bindings/python/README.md) [![C++](https://img.shields.io/badge/C%2B%2B-bindings-00599c)](https://github.com/TOPP-THU/copp/blob/main/bindings/cpp/README.md) [![MATLAB](https://img.shields.io/badge/MATLAB-toolbox-e16737)](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization)

COPP is an open-source library for optimal path parameterization. Given a geometric path and limits on velocity, acceleration, torque, jerk and so on, it generates a trajectory that strictly satisfies the constraints and is optimal for the chosen objective, then outputs it as setpoints sampled at the control period. COPP solves second- and third-order problems, with a time-optimal or a general convex objective. The core is written in Rust, with interfaces for Python, Matlab, C++ and C.

<figure markdown="span">
  ![From discrete waypoints to setpoints: smoothing, applying constraints, time parameterization, sampled output](assets/images/quickstart/pipeline.svg)
</figure>

## Start here { #start }

<div class="grid cards" markdown>

-   **[Quickstart](get-started/quickstart.md)**

    A two-axis example that goes from waypoints to a second-order and then a third-order trajectory, with code in all five languages at every step.

-   **[Installation](get-started/install.md)**

    How to install COPP for Rust, Python, Matlab, C++ and C, and how to check the version.

-   **[User Guide](guide/path.md)**

    How to do specific tasks: build a path, set constraints, choose a solver, output at the control period.

-   **[Examples](examples/planar-contour.md)**

    Complete cases, from the input data to checking the constraints.

-   **[Mathematical Formulation](formulation/notation.md)**

    Notation, the precise definition of the problem, and what each quantity in the code means mathematically.

-   **[API Reference](reference/api.md)**

    API documentation for each language (past versions included), the open-source and PRO editions compared, and how to cite COPP.

-   **[Troubleshooting](troubleshooting/index.md)**

    A guide to troubleshooting by symptom is coming soon; for now, advice for when third-order problems solve too slowly.

</div>

## Algorithms { #algorithms }

The open-source edition provides these algorithms:

|                          | Second order: velocity, acceleration, torque and similar constraints | Third order: jerk, torque rate and similar constraints as well |
| ------------------------ | -------------------------------------------------------------------- | -------------------------------------------------------------- |
| Time-optimal             | TOPP2-RA                                                             | TOPP3-SOCP, TOPP3-LP                                           |
| General convex objective | COPP2-SOCP                                                           | COPP3-SOCP                                                     |

With the PRO edition, we recommend:

|                          | Second order: velocity, acceleration, torque and similar constraints | Third order: jerk, torque rate and similar constraints as well |
| ------------------------ | -------------------------------------------------------------------- | -------------------------------------------------------------- |
| Time-optimal             | TOPP2-RA                                                             | TOPP3-RA, COPP3-RDDP                                           |
| General convex objective | COPP2-RDDP                                                           | COPP3-RDDP                                                     |

For third-order time-optimal problems, TOPP3-RA has the lowest computational cost and suits loose jerk limits. COPP3-RDDP solves with the terminal time as its objective; its optimality and numerical stability are better, and it suits difficult, long paths.

To choose among the open-source algorithms, see [Choose a solver](guide/choose-solver.md). For the performance of the open-source and PRO editions compared, see [Open source vs. PRO](reference/oss-vs-pro.md).

## Versions and contact { #versions }

This documentation covers COPP v0.2.3.

- API documentation for past versions of each language: [API documentation](reference/api.md).
- For PRO licensing, commercial collaboration or technical consulting, contact [hello@copp.pro](mailto:hello@copp.pro).
