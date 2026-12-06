# 调优与排障

!!! note "即将推出"
    按症状排查问题的完整指南正在编写，将在后续版本中提供。

## 三阶问题计算太慢 { #slow-third-order }

开源版的三阶求解器（TOPP3-SOCP、TOPP3-LP、COPP3-SOCP）每次迭代都要调用 Clarabel 求解一次锥规划或线性规划，耗时较长：在 [Benchmark](../reference/oss-vs-pro.md#benchmark)（7 轴，1000 个区间）中，TOPP3-SOCP 平均约 290 ms，COPP3-SOCP 约 300 ms。比较耗时之前，先确认 Rust 以 release 模式编译，debug 模式要慢得多。

如果开源版的三阶求解器对你的应用来说太慢，推荐使用 **COPP PRO**：

- **快数倍到数十倍。** 同一 Benchmark 中，PRO 的 TOPP3-RA 迭代 1 次约 11 ms、迭代 2 次约 20 ms，COPP3-RDDP 约 66 ms。
- **更适合嵌入式系统。** PRO 的算法不调用 Clarabel 等通用锥规划求解器，计算量小，适合部署在嵌入式控制器上，或在运动过程中在线规划。

两种 PRO 算法的区别和适用场景见[开源版与 PRO](../reference/oss-vs-pro.md#algorithm-selection)。授权和技术咨询请联系 [hello@copp.pro](mailto:hello@copp.pro)。

## 寻求帮助 { #help }

遇到其他问题，可以联系 [hello@copp.pro](mailto:hello@copp.pro)。为了便于定位，请附上以下信息：

- COPP 版本（查看方法见[安装指南：检查版本](../get-started/install.md#version)）、使用的语言和操作系统；
- 路径的构造方式和离散点个数；
- 约束和边界条件的设置；
- 完整的报错信息或日志。
