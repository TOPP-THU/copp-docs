# 安装指南

COPP 的算法实现在同一个 Rust 核心库中，Rust、Python、Matlab、C++、C 五种接口调用的是同一套代码，结果一致。按你使用的语言选择安装方式：

| 语言   | 获取方式                                                                                      | 环境要求              |
| ------ | --------------------------------------------------------------------------------------------- | --------------------- |
| Rust   | [crates.io](https://crates.io/crates/copp)                                                    | Rust 1.89 或更新      |
| Python | [PyPI：copp-py](https://pypi.org/project/copp-py/)                                            | 源码构建需 Python 3.9 或更新 |
| Matlab | [File Exchange](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization) 或 [GitHub Releases](https://github.com/TOPP-THU/copp/releases) | MATLAB R2024b 或更新 |
| C++    | [GitHub Releases](https://github.com/TOPP-THU/copp/releases) 预编译 SDK，或从源码构建         | 支持 C++17 的编译器   |
| C      | [GitHub Releases](https://github.com/TOPP-THU/copp/releases) 预编译 SDK，或从源码构建         | C 编译器              |

本页以 v0.2.3 为例。

## 安装 { #install }

=== "Rust"

    `copp` 已经发布到 [crates.io](https://crates.io/crates/copp)，在项目的 `Cargo.toml` 中加入：

    ```toml
    [dependencies]
    copp = "0.2.3"
    ```

    `copp` v0.2.3 需要 Rust 1.89 或更新版本。我们强烈建议用 Release 模式构建（例如 `cargo run --release`），计算速度会显著提高。

    用路径点构造路径时需要传入 `nalgebra` 矩阵，此时再加上与 `copp` 相同版本的 `nalgebra`：

    ```toml
    nalgebra = "0.35"
    ```

=== "Python"

    Python 包发布在 [PyPI：copp-py](https://pypi.org/project/copp-py/)，安装命令是：

    ```sh
    python -m pip install copp-py
    ```

    导入时的包名是 `copp_py`，通常写成：

    ```python
    import copp_py as copp
    ```

    如果要用 JAX 自动求导来定义路径（`copp.Path.from_jax`），还需要安装 JAX：

    ```sh
    python -m pip install "copp-py[jax]"
    ```

    **从源码构建**：需要 Python 3.9 或更新版本、Rust/Cargo、`maturin`，以及平台的 C/C++ 编译工具链：Windows 上建议安装带 C++ 工作负载的 Visual Studio Build Tools，Linux 上使用 GCC 或 Clang，macOS 上使用 Xcode Command Line Tools。

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    python -m pip install -U pip
    python -m pip install -U maturin numpy jax
    maturin develop --release --features python
    ```

    `maturin develop` 会把 Rust 扩展模块直接安装到当前 Python 环境中。

=== "Matlab"

    每个发布版本都会在 [MATLAB File Exchange](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization) 和 [GitHub Releases](https://github.com/TOPP-THU/copp/releases) 提供预编译的 MATLAB toolbox。从 v0.2.3 起，所有支持的平台（Windows x86-64、Linux x86-64、macOS arm64 和 macOS x86-64）共用同一个 `.mltbx` 文件：其中包含每个平台的 MEX 网关，MATLAB 会自动加载与当前机器匹配的那一个，无需按平台挑选下载文件。需要 MATLAB R2024b 或更新版本。

    **方式一：附加功能资源管理器**。这是最简单的方式：打开 [File Exchange 页面](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization)，直接安装。

    **方式二：从 GitHub Releases 安装**。下载 `copp-matlab.mltbx`。每个发布版本都以两个文件名提供该 toolbox，并各自附带一个 `.sha256` 校验文件：`copp-matlab.mltbx` 始终指向最新版本，`copp-matlab-<tag>.mltbx` 是该版本号对应的固定副本。下载后在 MATLAB 中双击安装，或在命令行窗口执行：

    ```matlab
    matlab.addons.toolbox.installToolbox("copp-matlab.mltbx", true)
    copp.version()
    ```

    请不要手动解压 `.mltbx`：它是 MATLAB 的 toolbox 安装包，安装过程会自动管理 MATLAB 路径。

    **方式三：安装脚本**。[`install_copp.m`](https://raw.githubusercontent.com/TOPP-THU/copp/main/bindings/matlab/install_copp.m) 可以自动完成方式二的步骤，并自动找到最新版本。它不包含在安装后的 toolbox 中：请单独下载这一个文件，在 MATLAB 中 `cd` 到保存它的文件夹再运行。该文件夹本身不能包含 `+copp` 包，因此不能是源码仓库中的 `bindings/matlab`，否则安装后的检查会找到本地的包，而不是已安装的 toolbox：

    ```matlab
    install_copp()                    % 最新发布版本
    install_copp(Version="v0.2.3")    % 指定发布版本
    ```

    **从源码构建**：还需要 Rust/Cargo 和 MATLAB 支持的 C++ 编译器。

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    cargo build --release --lib --features matlab
    ```

    Cargo 的 `matlab` feature 在内部复用 C ABI，因此不会在默认的纯 Rust 构建中引入 MATLAB 相关代码。然后在 MATLAB 命令行窗口中执行：

    ```matlab
    cd bindings/matlab
    mex -setup C++   % 仅首次或更换编译器时需要
    build()
    addpath(pwd)
    rehash
    copp.version()
    ```

    `build()` 默认静态链接，这也是推荐的构建方式；`build(Linkage="dynamic")` 生成的 MEX 文件更小，但需要保证运行时能找到 native library。

    有两个路径构造接口需要额外依赖：`copp.Path.from_symbolic` 需要 Symbolic Math Toolbox，`copp.Path.from_casadi` 需要 CasADi。其余功能只需基础 MATLAB。

=== "C++"

    C++ SDK 适合希望使用 RAII、`namespace copp`、`std::vector`、`copp::Matrix` 以及可选 Eigen adapter 的工程。发布版本的预编译 C++ SDK 可以从 [GitHub Releases](https://github.com/TOPP-THU/copp/releases) 获取。C++ 目前没有像 crates.io、PyPI 那样统一的官方包平台，常见做法是 GitHub Releases 加 CMake package，vcpkg、Conan 等方式以后再考虑提供。

    **从源码构建**：需要 Cargo、CMake 和支持 C++17 的编译工具链：Windows 上建议安装带 C++ 工作负载的 Visual Studio Build Tools，Linux 上使用 GCC 或 Clang，macOS 上使用 Xcode Command Line Tools。若使用 `copp/eigen.hpp`，还需要安装 Eigen；只使用核心 C++ API 时，可以在 CMake 中关闭 Eigen adapter。

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    ```

    C++ facade 位于 Cargo 的 `cpp` feature 下，先在仓库根目录构建 native library：

    ```sh
    cargo build --release --lib --features cpp
    ```

    然后配置并构建 CMake 工程：

    === "Linux"

        ```sh
        cmake -S bindings/cpp -B bindings/cpp/build -DCOPP_CPP_WITH_EIGEN=OFF -DCMAKE_BUILD_TYPE=Release
        cmake --build bindings/cpp/build
        ```

    === "Windows"

        ```powershell
        cmake -S bindings/cpp -B bindings/cpp/build -DCOPP_CPP_WITH_EIGEN=OFF
        cmake --build bindings/cpp/build --config Release
        ```

    === "macOS"

        ```sh
        cmake -S bindings/cpp -B bindings/cpp/build -DCOPP_CPP_WITH_EIGEN=OFF -DCMAKE_BUILD_TYPE=Release
        cmake --build bindings/cpp/build
        ```

    如果要安装成下游 CMake 工程可以查找的 package：

    === "Linux"

        ```sh
        cmake --install bindings/cpp/build --prefix <install-prefix>
        ```

    === "Windows"

        ```powershell
        cmake --install bindings/cpp/build --config Release --prefix <install-prefix>
        ```

    === "macOS"

        ```sh
        cmake --install bindings/cpp/build --prefix <install-prefix>
        ```

    把 `<install-prefix>` 换成自己的安装路径，例如 `C:/copp-install` 或 `$PWD/copp-install`。

    下游工程中这样使用：

    ```cmake
    find_package(copp CONFIG REQUIRED)

    add_executable(app main.cpp)
    target_link_libraries(app PRIVATE copp::copp)
    ```

    配置下游工程时，把安装前缀传给 CMake：

    ```sh
    cmake -S app -B app/build -DCMAKE_PREFIX_PATH=<install-prefix>
    cmake --build app/build --config Release
    ```

    如果希望静态链接，在上面对应平台的 COPP CMake 配置命令中加入 `-DCOPP_LINK_STATIC=ON`。如果希望使用共享库，则加入 `-DCOPP_LINK_STATIC=OFF`，并确保运行时可以找到 `copp.dll`、`libcopp.so` 或 `libcopp.dylib`。

=== "C"

    C ABI 适合 C/C++ 工程、其他语言的绑定和已有的机器人软件栈。发布版本的预编译 C ABI SDK 可以从 [GitHub Releases](https://github.com/TOPP-THU/copp/releases) 获取。

    **从源码构建**：需要 Cargo、CMake 和 C 编译工具链：Windows 上建议安装带 C++ 工作负载的 Visual Studio Build Tools，Linux 上使用 GCC 或 Clang，macOS 上使用 Xcode Command Line Tools。

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    ```

    C ABI 位于 Cargo 的 `c` feature 下，先在仓库根目录构建 native library：

    ```sh
    cargo build --release --lib --features c
    ```

    然后配置并构建 CMake 工程：

    === "Linux"

        ```sh
        cmake -S bindings/c -B bindings/c/build -DCMAKE_BUILD_TYPE=Release
        cmake --build bindings/c/build
        ```

    === "Windows"

        ```powershell
        cmake -S bindings/c -B bindings/c/build
        cmake --build bindings/c/build --config Release
        ```

    === "macOS"

        ```sh
        cmake -S bindings/c -B bindings/c/build -DCMAKE_BUILD_TYPE=Release
        cmake --build bindings/c/build
        ```

    如果要安装成下游 CMake 工程可以查找的 package：

    === "Linux"

        ```sh
        cmake --install bindings/c/build --prefix <install-prefix>
        ```

    === "Windows"

        ```powershell
        cmake --install bindings/c/build --config Release --prefix <install-prefix>
        ```

    === "macOS"

        ```sh
        cmake --install bindings/c/build --prefix <install-prefix>
        ```

    把 `<install-prefix>` 换成自己的安装路径，例如 `C:/copp-install` 或 `$PWD/copp-install`。

    下游工程中这样使用：

    ```cmake
    find_package(copp CONFIG REQUIRED)

    add_executable(app main.c)
    target_link_libraries(app PRIVATE copp::copp)
    ```

    配置下游工程时，把安装前缀传给 CMake：

    ```sh
    cmake -S app -B app/build -DCMAKE_PREFIX_PATH=<install-prefix>
    cmake --build app/build --config Release
    ```

    如果希望静态链接，在上面对应平台的 COPP CMake 配置命令中加入 `-DCOPP_LINK_STATIC=ON`。

    如果需要重新生成 C 头文件，先安装 `cbindgen`，再运行头文件生成脚本。普通用户直接使用仓库中已生成的 `bindings/c/include/copp/` 头文件即可。

    === "Linux"

        ```sh
        pwsh -NoProfile -File bindings/c/scripts/generate_headers.ps1
        ```

    === "Windows"

        ```powershell
        powershell -ExecutionPolicy Bypass -File bindings/c/scripts/generate_headers.ps1
        ```

    === "macOS"

        ```sh
        pwsh -NoProfile -File bindings/c/scripts/generate_headers.ps1
        ```

## 检查版本 { #version }

安装完成后，确认实际用到的 COPP 版本：

=== "Rust"

    在项目目录下运行：

    ```sh
    cargo tree -p copp --depth 0
    ```

    应输出 `copp v0.2.3`。

=== "Python"

    ```sh
    python -c "import copp_py as copp; print(copp.version())"
    ```

=== "Matlab"

    ```matlab
    copp.version()
    ```

    `copp.version()` 通过 MEX 网关读取所链接的 native library 的版本，所以调用成功也说明 toolbox 已正确加载。

=== "C++"

    ```cpp
    #include <iostream>

    #include <copp/copp.hpp>

    int main()
    {
        std::cout << "COPP version: " << copp::version() << "\n";
    }
    ```

=== "C"

    `copp_version()` 返回运行时链接的库的版本，`COPP_VERSION_STRING` 是编译时头文件的版本，两者应当一致。

    ```c
    #include <stdio.h>

    #include "copp/copp.h"

    int main(void)
    {
        printf("library %s, headers %s\n", copp_version(), COPP_VERSION_STRING);
        return 0;
    }
    ```

## 下一步 { #next }

安装完成后，用[快速上手](quickstart.md)生成第一条轨迹。
