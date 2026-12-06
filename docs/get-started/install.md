# Installation

COPP's algorithms are implemented in a single Rust core library. The Rust, Python, Matlab, C++, and C interfaces all call the same code and give the same results. Choose the installation method for the language you use:

| Language | How to get it                                                                                 | Requirements          |
| -------- | --------------------------------------------------------------------------------------------- | --------------------- |
| Rust     | [crates.io](https://crates.io/crates/copp)                                                    | Rust 1.89 or newer    |
| Python   | [PyPI: copp-py](https://pypi.org/project/copp-py/)                                            | Python 3.9 or newer to build from source |
| Matlab   | [File Exchange](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization) or [GitHub Releases](https://github.com/TOPP-THU/copp/releases) | MATLAB R2024b or newer |
| C++      | Prebuilt SDK from [GitHub Releases](https://github.com/TOPP-THU/copp/releases), or build from source | A C++17-capable compiler |
| C        | Prebuilt SDK from [GitHub Releases](https://github.com/TOPP-THU/copp/releases), or build from source | A C compiler          |

This page uses v0.2.3 as the example version.

## Install { #install }

=== "Rust"

    The `copp` crate is published on [crates.io](https://crates.io/crates/copp). Add it to your project's `Cargo.toml`:

    ```toml
    [dependencies]
    copp = "0.2.3"
    ```

    `copp` v0.2.3 requires Rust 1.89 or newer. We strongly recommend building in Release mode (for example `cargo run --release`): computation is substantially faster.

    Building a path from waypoints takes an `nalgebra` matrix. In that case, also add `nalgebra`, at the same version that `copp` uses:

    ```toml
    nalgebra = "0.35"
    ```

=== "Python"

    The Python package is published on [PyPI: copp-py](https://pypi.org/project/copp-py/). Install it with:

    ```sh
    python -m pip install copp-py
    ```

    The import package name is `copp_py`, typically used as:

    ```python
    import copp_py as copp
    ```

    To define paths with JAX automatic differentiation (`copp.Path.from_jax`), also install JAX:

    ```sh
    python -m pip install "copp-py[jax]"
    ```

    **Build from source**: you need Python 3.9 or newer, Rust/Cargo, `maturin`, and the platform C/C++ compiler toolchain: Visual Studio Build Tools with the C++ workload on Windows, GCC or Clang on Linux, or Xcode Command Line Tools on macOS.

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    python -m pip install -U pip
    python -m pip install -U maturin numpy jax
    maturin develop --release --features python
    ```

    `maturin develop` installs the Rust extension module directly into the current Python environment.

=== "Matlab"

    A prebuilt MATLAB toolbox is published with every release on [MATLAB File Exchange](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization) and on [GitHub Releases](https://github.com/TOPP-THU/copp/releases). Starting with v0.2.3, a single `.mltbx` file covers every supported platform (Windows x86-64, Linux x86-64, macOS arm64, and macOS x86-64): it ships the MEX gateway for each of them, and MATLAB loads the one that matches the current machine. There is no per-platform download to choose. MATLAB R2024b or newer is required.

    **Option 1: Add-On Explorer**. This is the simplest route: open the [File Exchange page](https://www.mathworks.com/matlabcentral/fileexchange/184715-copp-convex-objective-path-parameterization) and install from there.

    **Option 2: install from GitHub Releases**. Download `copp-matlab.mltbx`. Every release attaches the toolbox under two names, each with a `.sha256` checksum file: `copp-matlab.mltbx` always points at the newest release, and `copp-matlab-<tag>.mltbx` is the fixed copy for that version tag. After downloading, double-click the file in MATLAB to install it, or run in the Command Window:

    ```matlab
    matlab.addons.toolbox.installToolbox("copp-matlab.mltbx", true)
    copp.version()
    ```

    Do not unpack the `.mltbx` file manually: it is a MATLAB toolbox installer, and installing it manages the MATLAB path for you.

    **Option 3: install script**. [`install_copp.m`](https://raw.githubusercontent.com/TOPP-THU/copp/main/bindings/matlab/install_copp.m) automates the steps of Option 2 and finds the newest release on its own. It is not part of the installed toolbox: download that single file, `cd` in MATLAB to the folder you saved it in, and run it there. That folder must not itself contain a `+copp` package, so it cannot be `bindings/matlab` of a source clone. Otherwise the post-install check finds the local package instead of the installed toolbox:

    ```matlab
    install_copp()                    % latest release
    install_copp(Version="v0.2.3")    % a specific release
    ```

    **Build from source**: you additionally need Rust/Cargo and a MATLAB-supported C++ compiler.

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    cargo build --release --lib --features matlab
    ```

    The Cargo `matlab` feature reuses the C ABI internally, so it does not bring MATLAB code into default pure-Rust builds. Then, in the MATLAB Command Window:

    ```matlab
    cd bindings/matlab
    mex -setup C++   % only needed the first time, or when changing compiler
    build()
    addpath(pwd)
    rehash
    copp.version()
    ```

    `build()` links statically by default, which is the recommended build. `build(Linkage="dynamic")` produces a smaller MEX file, but the native library must be discoverable at runtime.

    Two path constructors need extra dependencies: `copp.Path.from_symbolic` requires the Symbolic Math Toolbox, and `copp.Path.from_casadi` requires CasADi. Everything else needs only base MATLAB.

=== "C++"

    The C++ SDK suits projects that want RAII, `namespace copp`, `std::vector`, `copp::Matrix`, and an optional Eigen adapter. Prebuilt C++ SDKs for released versions are available from [GitHub Releases](https://github.com/TOPP-THU/copp/releases). C++ currently has no single official package platform comparable to crates.io or PyPI. The common approach is GitHub Releases plus a CMake package; vcpkg, Conan, and similar channels may be considered later.

    **Build from source**: you need Cargo, CMake, and a C++17-capable compiler toolchain: Visual Studio Build Tools with the C++ workload on Windows, GCC or Clang on Linux, or Xcode Command Line Tools on macOS. If you use `copp/eigen.hpp`, you also need Eigen. If you only use the core C++ API, you can turn off the Eigen adapter in CMake.

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    ```

    The C++ facade is gated behind the Cargo `cpp` feature. First build the native library from the repository root:

    ```sh
    cargo build --release --lib --features cpp
    ```

    Then configure and build the CMake project:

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

    To install it as a package that downstream CMake projects can find:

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

    Replace `<install-prefix>` with your own installation path, for example `C:/copp-install` or `$PWD/copp-install`.

    Use it from a downstream project as follows:

    ```cmake
    find_package(copp CONFIG REQUIRED)

    add_executable(app main.cpp)
    target_link_libraries(app PRIVATE copp::copp)
    ```

    Pass the installation prefix to CMake when configuring the downstream project:

    ```sh
    cmake -S app -B app/build -DCMAKE_PREFIX_PATH=<install-prefix>
    cmake --build app/build --config Release
    ```

    For static linking, add `-DCOPP_LINK_STATIC=ON` to the COPP CMake configure command for your platform above. For a shared library, add `-DCOPP_LINK_STATIC=OFF` instead, and make sure `copp.dll`, `libcopp.so`, or `libcopp.dylib` can be found at runtime.

=== "C"

    The C ABI suits C/C++ projects, bindings for other languages, and existing robotics software stacks. Prebuilt C ABI SDKs for released versions are available from [GitHub Releases](https://github.com/TOPP-THU/copp/releases).

    **Build from source**: you need Cargo, CMake, and a C compiler toolchain: Visual Studio Build Tools with the C++ workload on Windows, GCC or Clang on Linux, or Xcode Command Line Tools on macOS.

    ```sh
    git clone https://github.com/TOPP-THU/copp.git
    cd copp
    ```

    The C ABI is gated behind the Cargo `c` feature. First build the native library from the repository root:

    ```sh
    cargo build --release --lib --features c
    ```

    Then configure and build the CMake project:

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

    To install it as a package that downstream CMake projects can find:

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

    Replace `<install-prefix>` with your own installation path, for example `C:/copp-install` or `$PWD/copp-install`.

    Use it from a downstream project as follows:

    ```cmake
    find_package(copp CONFIG REQUIRED)

    add_executable(app main.c)
    target_link_libraries(app PRIVATE copp::copp)
    ```

    Pass the installation prefix to CMake when configuring the downstream project:

    ```sh
    cmake -S app -B app/build -DCMAKE_PREFIX_PATH=<install-prefix>
    cmake --build app/build --config Release
    ```

    For static linking, add `-DCOPP_LINK_STATIC=ON` to the COPP CMake configure command for your platform above.

    To regenerate the C headers, install `cbindgen` first, then run the header-generation script. Most users can use the generated headers under `bindings/c/include/copp/` in the repository directly.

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

## Check the version { #version }

After installing, confirm which COPP version you are actually using:

=== "Rust"

    Run in your project directory:

    ```sh
    cargo tree -p copp --depth 0
    ```

    The output should be `copp v0.2.3`.

=== "Python"

    ```sh
    python -c "import copp_py as copp; print(copp.version())"
    ```

=== "Matlab"

    ```matlab
    copp.version()
    ```

    `copp.version()` reads the version of the linked native library through the MEX gateway, so a successful call also confirms that the toolbox loaded correctly.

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

    `copp_version()` returns the version of the library linked at runtime, and `COPP_VERSION_STRING` is the version of the headers used at compile time. The two should match.

    ```c
    #include <stdio.h>

    #include "copp/copp.h"

    int main(void)
    {
        printf("library %s, headers %s\n", copp_version(), COPP_VERSION_STRING);
        return 0;
    }
    ```

## Next steps { #next }

Once COPP is installed, generate your first trajectory with the [Quickstart](quickstart.md).
