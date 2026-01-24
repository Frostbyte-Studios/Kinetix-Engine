# Building Kinetix Engine (Frostbyte-Studios)

Follow these steps to set up your environment and build the Kinetix Engine on macOS.

## 1. Prerequisites

### System Tools
Install **Homebrew**, **CMake**, and **Ninja**:
```bash
brew install cmake ninja
```

### Frameworks & SDKs
1.  **Qt 6:**  
    ```bash
    brew install qt
    ```
2.  **Vulkan SDK:**  
    Download and run the [macOS Installer](https://vulkan.lunarg.com/sdk/home#mac).  
    *Recommended version: 1.4.335.1*

## 2. Clone & Setup Dependencies

> [!IMPORTANT]
> **Avoid Spaces in Project Path:** Many dependencies (like OpenSSL via gRPC) will fail to build if your project path contains spaces (e.g., `/Frostbyte-Studios/`). 
> If your path has spaces, please move it or use a symbolic link (see Troubleshooting).

1.  **Clone the Repository:**
    ```bash
    git clone --recursive https://github.com/Frostbyte-Studios/Kinetix-Engine.git
    cd Kinetix-Engine
    ```
2.  **Initialize vcpkg:**
    ```bash
    ./external/vcpkg/bootstrap-vcpkg.sh
    ```

## 3. Build

Run these commands from the project root:

```bash
# Configure the project
cmake -B build -S . \
  -DCMAKE_TOOLCHAIN_FILE=external/vcpkg/scripts/buildsystems/vcpkg.cmake \
  -DCMAKE_PREFIX_PATH=$(brew --prefix qt) \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

# Compile
cmake --build build
```

## 4. Troubleshooting
- **No Vulkan found:** Ensure you've sourced the Vulkan environment script if you didn't install it system-wide:  
  `source ~/VulkanSDK/1.4.335.1/setup-env.sh`
- **Qt not found:** Verify that `CMAKE_PREFIX_PATH` points to your Homebrew Qt installation.
