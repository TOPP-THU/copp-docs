# Troubleshooting

!!! note "Coming soon"
    A full guide to diagnosing problems by symptom is being written and will come in a later release.

## Third-order problems solve too slowly { #slow-third-order }

The open-source third-order solvers (TOPP3-SOCP, TOPP3-LP and COPP3-SOCP) call Clarabel to solve a conic or linear program at every iteration, which takes time: in the [Benchmark](../reference/oss-vs-pro.md#benchmark) (7 axes, 1000 intervals), TOPP3-SOCP takes about 290 ms on average and COPP3-SOCP about 300 ms. Before comparing times, make sure Rust is built in release mode; a debug build is much slower.

If the open-source third-order solvers are too slow for your application, we recommend **COPP PRO**:

- **Several to dozens of times faster.** In the same Benchmark, TOPP3-RA takes about 11 ms with 1 iteration and about 20 ms with 2 iterations, and COPP3-RDDP about 66 ms.
- **Better suited to embedded systems.** The PRO algorithms do not call a general-purpose conic solver such as Clarabel and need little computation, so they suit deployment on embedded controllers and online planning during the motion.

For how the PRO algorithms differ and when to use each, see [Open Source vs. PRO](../reference/oss-vs-pro.md#algorithm-selection). For licensing and technical consulting, contact [hello@copp.pro](mailto:hello@copp.pro).

## Getting help { #help }

For other problems, contact [hello@copp.pro](mailto:hello@copp.pro). To help us locate the problem, please include:

- the COPP version (see [Installation: check the version](../get-started/install.md#version)), the language and the operating system;
- how the path is built and the number of stations;
- the constraint and boundary-condition settings;
- the complete error message or log.
