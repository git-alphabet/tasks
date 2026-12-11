# 手眼标定库

用于眼在手上的离线标定。给定多组工具位姿和标定板观测，求相机到工具坐标系的刚体变换。依赖支持 C++17 的编译器、CMake 3.16 及 OpenCV 4 的 `core`、`calib3d` 模块。Ubuntu 上可通过 `libopencv-dev` 获得 OpenCV 开发文件。

## 构建和运行示例

在本目录执行以下命令。示例用合成的机械臂位姿和固定标定板观测验证变换方向，输出的平移应接近 `[0.03, -0.01, 0.08]` 米。

```bash
cmake -S . -B build -DHAND_EYE_CALIBRATION_BUILD_EXAMPLE=ON
cmake --build build
./build/hand_eye_example
```

## 在 CMake 项目中使用

将本目录添加为子目录即可使用。

```cmake
add_subdirectory(path/to/hand-eye-calibration)
target_link_libraries(my_app PRIVATE hand_eye_calibration::hand_eye_calibration)
```

也可将库安装到指定目录。

```bash
cmake --install build --prefix /path/to/install
```

配置调用方时，将安装路径传给 `-DCMAKE_PREFIX_PATH=/path/to/install`，并在调用方的 `CMakeLists.txt` 中使用以下写法。

```cmake
find_package(hand_eye_calibration CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE hand_eye_calibration::hand_eye_calibration)
```

## 输入和输出

包含 `hand_eye_calibration/hand_eye.hpp`，将配对位姿填入 `std::vector<hand_eye_calibration::Sample>`，再传给 `hand_eye_calibration::calibrate_eye_in_hand(samples)`。

`Pose` 使用 `cv::Matx33d` 表示旋转，使用 `cv::Vec3d` 表示平移。对源坐标系中的列向量 `p`，变换后的点为 `rotation * p + translation`。

| 字段 | 变换方向 | 数据来源 |
| --- | --- | --- |
| `Sample::tool_to_base` | 工具 → 固定基座 | 观测时的工具位姿 |
| `Sample::target_to_camera` | 固定标定板 → 相机 | 同一次观测的标定板位姿，例如使用 `solvePnP` 并用 `Rodrigues` 转换旋转向量 |
| 返回值 | 相机 → 工具 | 使用 OpenCV 的 Park 方法求得的固定变换 |

整个采集过程中保持标定板相对于基座固定。两类输入的平移使用同一个长度单位，输出沿用该单位。至少传入三组有限且有效的刚体位姿，工具的相对旋转需覆盖至少两根非平行轴。函数对输入错误抛出 `std::invalid_argument`，对求解失败抛出 `std::runtime_error`。可用留出样本依次应用标定板到相机、相机到工具、工具到基座的变换，检查标定板在基座坐标系中的位姿是否一致。
