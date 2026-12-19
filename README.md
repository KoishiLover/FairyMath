# FairyMath

FairyMath 是一个用于 **2D 游戏** 的 C++20 数学库。它提供双精度向量、平面旋转和四种形状的相交检测，支持任意角度的矩形与椭圆。

整个库由三个头文件组成，只依赖 C++ 标准库。你可以直接使用它，也可以通过 CMake 将它接入游戏项目。

[快速上手](#快速上手) · [接入项目](#接入项目) · [几何约定](#几何约定) · [运行示例与测试](#运行示例与测试) · [API 文档](#api-文档)

## 快速上手

一颗半径为 1 的子弹从左向右飞行，每帧移动 1 个单位。它会在哪一帧碰到旋转了 45° 的椭圆？

将下面的代码保存为 `main.cpp`，把 FairyMath 的 `include/` 加入头文件搜索路径，并启用 C++20。

```cpp
#include <fairy/math/intersects.h>
#include <iostream>

int main() {
    using namespace fairy::math;

    Circle bullet{{-20.0, 0.0}, 1.0};
    const Vec2 velocity{1.0, 0.0};
    const Ellipse enemy{{8.0, 0.0}, {5.0, 2.0}, Rotation2D{toRadians(45.0)}};

    for (int frame = 0; frame <= 40; ++frame) {
        if (intersects(bullet, enemy)) {
            std::cout << "hit at frame " << frame << '\n';
            break;
        }
        bullet.center = bullet.center + velocity;
    }
}
```

输出为 `hit at frame 25`。第 0 帧检查初始位置，第 25 帧子弹的圆心到达 `(5, 0)`。

`intersects` 判断两个形状在**当前时刻**是否有公共点。要区分刚刚进入、持续重叠和刚刚离开，可以像 [碰撞示例](examples/collision.cpp) 那样记录上一帧的结果。高速物体可能在两帧之间穿过目标，单次检测不会检查沿途轨迹。

## 接入项目

直接使用头文件时，只需保留 `include/fairy/math/` 的目录结构。使用 MSVC 时建议启用 `/utf-8`。

### 将源码放入项目

使用 CMake 3.23 或更高版本。假设你的项目根目录下有 `main.cpp`，FairyMath 位于 `external/FairyMath/`，可以这样编写 `CMakeLists.txt`。

```cmake
cmake_minimum_required(VERSION 3.23)
project(MyGame LANGUAGES CXX)

add_subdirectory(external/FairyMath)
add_executable(MyGame main.cpp)
target_link_libraries(MyGame PRIVATE FairyMath::FairyMath)
```

`FairyMath::FairyMath` 是一个 `INTERFACE` 目标，会传递头文件路径、C++20 要求及 MSVC 的 UTF-8 编译选项。作为子项目使用时，默认不会添加示例和测试。

### 使用已安装的库

在 FairyMath 根目录运行以下命令，将头文件和 CMake 包配置安装到 `out/install/`。

```sh
cmake -S . -B out/package -DBUILD_TESTING=OFF -DFAIRYMATH_BUILD_EXAMPLES=OFF
cmake --install out/package --config Release --prefix out/install
```

在上面的游戏项目中，将 `add_subdirectory(external/FairyMath)` 换成下面这一行，保留原有的 `target_link_libraries`。

```cmake
find_package(FairyMath CONFIG REQUIRED)
```

配置游戏项目时，给 `CMAKE_PREFIX_PATH` 传入安装目录的绝对路径，例如 `-DCMAKE_PREFIX_PATH="D:/libs/FairyMath/out/install"`。

## 几何约定

所有接口都位于 `fairy::math` 命名空间。坐标和长度使用 `double`，同一次检测中的形状应使用相同的坐标系和长度单位。

| 头文件 | 主要接口 |
| --- | --- |
| [vec2.h](include/fairy/math/vec2.h) | `Vec2`、`Rotation2D`、点积、叉积、距离、归一化、角度换算 |
| [geometry.h](include/fairy/math/geometry.h) | `Circle`、`AABB`、`OBB`、`Ellipse` 及局部坐标变换 |
| [intersects.h](include/fairy/math/intersects.h) | 四种形状的全部 10 种相交组合，支持交换参数顺序 |

### 角度和向量

- 在 X 向右、Y 向上的坐标系中，正角表示逆时针旋转。`rotate` 和 `Rotation2D` 接受弧度，可用 `toRadians(90.0)` 将度数转换为弧度。
- 同一角度要旋转多个向量时，可以复用一个 `Rotation2D`。`apply` 执行正向旋转，`applyInverse` 执行逆向旋转。
- `normalized({0.0, 0.0})` 返回零向量。只需比较距离时，可以用 `distanceSquared(a, b)` 与距离阈值的平方比较。

### 碰撞形状

| 类型 | 尺寸参数 | 如何理解 |
| --- | --- | --- |
| `Circle` | `radius` | 半径，允许为零 |
| `AABB` | `halfSize` | 轴对齐矩形的半宽、半高 |
| `OBB` | `halfSize`、`rotation` | 沿矩形局部轴测量的半宽、半高，以及绕中心的旋转 |
| `Ellipse` | `semiAxes`、`rotation` | 沿局部 X、Y 轴排列的两个半轴长度，以及绕中心的旋转 |

例如，宽 80、高 20 的矩形应传入 `halfSize = {40.0, 10.0}`。椭圆的两个半轴按局部轴排列，无需把长半轴放在前面。

边界接触和完全包含都算相交。圆半径和矩形半尺寸应非负。椭圆的任一半轴长度非正时，`contains` 和 `intersects` 返回 `false`。调用 `toUnitCircle` 或 `vectorToUnitCircle` 前，请确保两个半轴长度都大于零。

浮点舍入可能影响接近相切时的结果。椭圆与椭圆的检测会按坐标和尺寸预留舍入余量，极小的间隙可能被视为相切。

## 运行示例与测试

在 FairyMath 根目录运行以下命令。独立构建时，`FAIRYMATH_BUILD_EXAMPLES` 和 `BUILD_TESTING` 默认开启。

```sh
cmake -S . -B out/local -DCMAKE_BUILD_TYPE=Release
cmake --build out/local --config Release
ctest --test-dir out/local -C Release --output-on-failure
```

| 可执行目标 | 运行效果 |
| --- | --- |
| [fairymath_motion](examples/motion.cpp) | 生成五发扇形弹，输出每颗子弹的速度和第 10 帧的位置 |
| [fairymath_collision](examples/collision.cpp) | 输出圆形子弹进入和离开旋转矩形、椭圆的帧号 |

在 Visual Studio 中可以直接选择上面的可执行目标运行。使用 Visual Studio 生成器时，Release 示例位于 `out/local/examples/Release/`。使用单配置 Ninja 时，示例位于 `out/local/examples/`。

`fairymath_collision` 的输出如下。

```text
frame 9  enter box
frame 20  leave box
frame 25  enter ellipse
frame 32  leave ellipse
```

[测试](tests/) 分为向量、几何变换和相交检测三组，覆盖极大与极小向量的归一化、正逆旋转、形状相切与分离、参数交换以及随机角度下的旋转椭圆。

## API 文档

头文件中的中文注释可直接在编辑器中查看。安装 Doxygen 后，在项目根目录运行 `doxygen Doxyfile`，然后打开 `out/docs/html/index.html`。

## 项目来源

FairyMath 源自 [FairySTG](https://github.com/KoishiLover/FairySTG) 的二维数学模块。新算法在引擎中验证后，会按需同步到这里，并补充独立测试与文档。

## 许可证

FairyMath 采用 [MIT License](LICENSE)。
