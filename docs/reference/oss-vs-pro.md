# Open Source vs. PRO

The open-source edition of COPP (MIT license) provides five algorithms: TOPP2-RA, COPP2-SOCP, TOPP3-SOCP, TOPP3-LP and COPP3-SOCP. This documentation covers only the open-source edition. The PRO edition adds three high-speed algorithms: COPP2-RDDP, TOPP3-RA and COPP3-RDDP.

The [benchmark](#benchmark) below (random 7-axis spline paths, 1000 intervals per path) gives a sense of scale:

- Third-order time-optimal: the open-source TOPP3-SOCP takes about 290 ms on average; the PRO TOPP3-RA takes about 11 ms with 1 iteration and about 20 ms with 2 iterations.
- Third-order convex objective: the open-source COPP3-SOCP takes about 301 ms on average; the PRO COPP3-RDDP about 66 ms.
- Second-order convex objective: the open-source COPP2-SOCP takes about 270 ms on average; the PRO COPP2-RDDP about 13 ms.

If the computation time of third-order problems is your bottleneck, [contact us](#contact) about the PRO edition.

## Algorithm selection { #algorithm-selection }

The choice of algorithm in `copp` depends mainly on three factors: whether the problem is second or third order, whether the objective is time-optimal or a general convex objective, and whether you need the higher performance of the PRO edition.

| Problem class | Algorithm  | Edition     | Notes                                                                                                                                                                                                                                                                                                                       |
| ------------- | ---------- | ----------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| TOPP2         | TOPP2-RA   | Open source | High-speed method based on reachability analysis. In common benchmarks, its error relative to global-optimization baselines is typically below $10^{-4}$, which makes it the default choice for second-order time-optimal problems.                                                                                         |
| COPP2         | COPP2-SOCP | Open source | Formulated as an SOCP and solved with `clarabel`. Globally optimal under the convex formulation, but usually much more expensive to compute than RA-style methods.                                                                                                                                                          |
| COPP2         | COPP2-RDDP | PRO         | Original high-speed method; keeps globally optimal solution quality and is substantially faster than COPP2-SOCP.                                                                                                                                                                                                            |
| TOPP3         | TOPP3-SOCP | Open source | Conic formulation based on `clarabel`; usually returns high-quality KKT solutions, but can be computationally expensive on specific datasets.                                                                                                                                                                               |
| TOPP3         | TOPP3-LP   | Open source | Linear-objective approximation of TOPP3-SOCP; usually faster, but can be suboptimal under tight jerk constraints, so it is recommended mainly when the jerk bounds are loose.                                                                                                                                               |
| TOPP3         | TOPP3-RA   | PRO         | High-speed third-order method based on reachability analysis; can be suboptimal under tight jerk constraints, so it is recommended mainly when the jerk bounds are loose.                                                                                                                                                   |
| COPP3         | COPP3-SOCP | Open source | Conic formulation based on `clarabel`; usually strong practical optimality, at a high computational cost.                                                                                                                                                                                                                   |
| COPP3         | COPP3-RDDP | PRO         | High-speed original method that returns KKT solutions close to TOPP3-SOCP in quality while running substantially faster than TOPP3-SOCP, TOPP3-LP and COPP3-SOCP. COPP3-RDDP can also serve as a high-quality TOPP3 solver; on long paths, it can have better practical optimality and numerical stability than COPP3-SOCP. |

More specifically, choose as follows:

| Scenario                                                                           | Recommended algorithm   | Edition     | Main reason                                                                                           | Caveat                                                 | Alternative                          |
| ---------------------------------------------------------------------------------- | ----------------------- | ----------- | ----------------------------------------------------------------------------------------------------- | ------------------------------------------------------ | ------------------------------------ |
| Second-order time-optimal, very low computation time required                      | TOPP2-RA                | Open source | Excellent trade-off between speed and performance; near-global-optimal in typical benchmarks.         | The objective is fixed to minimum time.                |                                      |
| Second-order convex objective, emphasis on global solution quality                 | COPP2-SOCP              | Open source | Convex conic formulation; globally optimal under the model assumptions.                               | Computation time higher than RA/RDDP-style methods.    | For a large speedup, use COPP2-RDDP. |
| Second-order convex objective, maximum computational efficiency                    | COPP2-RDDP              | PRO         | Keeps globally optimal solution quality while computing much faster.                                  | Requires a PRO license.                                | COPP2-SOCP.                          |
| Third order, best optimality quality in the open-source edition                    | TOPP3-SOCP / COPP3-SOCP | Open source | Strong KKT solution quality and broad applicability.                                                  | Can be computationally expensive on specific datasets. | For a large speedup, use COPP3-RDDP. |
| Third-order time-optimal, faster open-source approximation                         | TOPP3-LP                | Open source | Use it when your own path dataset shows better speed/performance with it.                             | Can be suboptimal under tight jerk constraints.        | TOPP3-SOCP or COPP3-RDDP.            |
| Third-order time-optimal, loose jerk bounds and very low computation time required | TOPP3-RA                | PRO         | Very low computational cost.                                                                          | Can be suboptimal under tight jerk constraints.        | COPP3-RDDP or TOPP3-SOCP.            |
| Third order, high quality and high stability, especially for difficult long paths  | COPP3-RDDP              | PRO         | Strong practical optimality and high computation speed; usually more stable on long-horizon problems. | Requires a PRO license.                                | COPP3-SOCP.                          |

For the trade-offs among the open-source algorithms, see [Choose a Solver](../guide/choose-solver.md).

## Benchmark { #benchmark }

The open-source rows of the tables below can be reproduced with `tests/test_random_spline.rs` in the repository. The PRO rows (COPP2-RDDP, TOPP3-RA, COPP3-RDDP) come from tests under the same conditions on the PRO edition, so they are not in the open-source test file. Test conditions:

- `release, --include-ignored`
- CPU: Intel(R) Core(TM) Ultra 9 285K.
- Dataset: 100 random 7-DOF spline paths, each discretized into 1000 intervals.

All metrics are given as `mean ± std`. Computation time depends on the machine and its load, so the absolute numbers will differ from your own runs; what is meaningful is the relative comparison between methods.

### Time-optimal { #time-optimal }

| Method                 | Edition     |  Computation time (ms) |    Terminal time (s) |
| ---------------------- | ----------- | ---------------------: | -------------------: |
| TOPP2-RA               | Open source |    0.615425 ± 0.244409 | 40.903420 ± 1.378671 |
| COPP2-SOCP             | Open source |  149.969964 ± 9.364334 | 40.900039 ± 1.378613 |
| COPP2-RDDP             | PRO         |    5.436142 ± 0.465495 | 40.900135 ± 1.378613 |
| TOPP3-LP               | Open source | 327.074029 ± 28.893341 | 41.422945 ± 1.381874 |
| TOPP3-SOCP             | Open source | 289.654071 ± 12.862133 | 41.418608 ± 1.381202 |
| COPP3-SOCP             | Open source | 285.004302 ± 13.471264 | 41.418608 ± 1.381202 |
| TOPP3-RA (Iteration 1) | PRO         |   10.571045 ± 0.857653 | 41.499200 ± 1.385735 |
| TOPP3-RA (Iteration 2) | PRO         |   20.300932 ± 1.237908 | 41.399867 ± 1.386791 |

### Convex objective { #convex-objective }

In this test, the TOPP methods still optimize the terminal time.

| Method     | Edition     |  Computation time (ms) |        Objective value |
| ---------- | ----------- | ---------------------: | ---------------------: |
| TOPP2-RA   | Open source |    0.534700 ± 0.069296 | 217.444861 ± 12.462360 |
| COPP2-SOCP | Open source | 270.059250 ± 52.073677 |   96.517354 ± 3.641154 |
| COPP2-RDDP | PRO         |   12.667700 ± 0.429214 |   96.525785 ± 3.639733 |
| TOPP3-LP   | Open source |  348.000000 ± 9.326314 | 211.611085 ± 12.367224 |
| TOPP3-SOCP | Open source | 301.227000 ± 12.938498 | 211.974066 ± 12.323865 |
| COPP3-SOCP | Open source | 301.227000 ± 12.938498 |   96.634962 ± 3.613264 |
| COPP3-RDDP | PRO         |   65.823050 ± 0.087893 |   98.708998 ± 3.354004 |

If your measured computation times differ greatly from the tables above, first make sure that Rust is compiled in release mode and that the test conditions match those above.

## Contact { #contact }

For a COPP PRO license, commercial collaboration, technical consulting or general questions, contact [hello@copp.pro](mailto:hello@copp.pro).
