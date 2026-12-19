/// @file vec2.h
/// @brief 双精度二维向量、旋转和角度换算。
/// @author AshiyaYuki 芦屋雪
#pragma once

#include <cmath>
#include <numbers>

/// @brief 二维向量、几何形状与相交检测。默认 X 向右、Y 向上，正角表示逆时针旋转。
namespace fairy::math {

    /// @brief 二维向量，也可表示平面上的点。默认值为原点。
    struct Vec2 {
        double x = 0.0; ///< X 分量。
        double y = 0.0; ///< Y 分量。
    };

    /// @brief 逐分量相加。
    /// @param a 第一个向量。
    /// @param b 第二个向量。
    /// @return 两个向量的和。
    [[nodiscard]] constexpr Vec2 operator+(Vec2 a, Vec2 b) noexcept {
        return {a.x + b.x, a.y + b.y};
    }

    /// @brief 逐分量相减。
    /// @param a 被减向量。
    /// @param b 减去的向量。
    /// @return 从点 b 指向点 a 的向量。
    [[nodiscard]] constexpr Vec2 operator-(Vec2 a, Vec2 b) noexcept {
        return {a.x - b.x, a.y - b.y};
    }

    /// @brief 将向量按标量缩放。
    /// @param v 输入向量。
    /// @param scale 缩放系数，负值会反转方向。
    /// @return 缩放后的向量。
    [[nodiscard]] constexpr Vec2 operator*(Vec2 v, double scale) noexcept {
        return {v.x * scale, v.y * scale};
    }

    /// @brief 将标量乘以向量。
    /// @param scale 缩放系数。
    /// @param v 输入向量。
    /// @return 与 @c v*scale 相同的结果。
    [[nodiscard]] constexpr Vec2 operator*(double scale, Vec2 v) noexcept {
        return v * scale;
    }

    /// @brief 计算点积。
    /// @param a 第一个向量。
    /// @param b 第二个向量。
    /// @return 对应分量乘积之和。当 b 为单位向量时，结果是 a 在 b 上的有向投影长度。
    [[nodiscard]] constexpr double dot(Vec2 a, Vec2 b) noexcept {
        return a.x * b.x + a.y * b.y;
    }

    /// @brief 将向量逆时针旋转 90 度。
    /// @param v 输入向量。
    /// @return 等长的垂直向量 (-y, x)。
    [[nodiscard]] constexpr Vec2 perpCCW(Vec2 v) noexcept {
        return {-v.y, v.x};
    }

    /// @brief 将向量顺时针旋转 90 度。
    /// @param v 输入向量。
    /// @return 等长的垂直向量 (y, -x)。
    [[nodiscard]] constexpr Vec2 perpCW(Vec2 v) noexcept {
        return {v.y, -v.x};
    }

    /// @brief 缓存一组正弦和余弦，适合用同一角度反复旋转向量。
    class Rotation2D {
    public:
        /// @brief 构造平面旋转。
        /// @param radians 旋转角，单位为弧度。正值表示逆时针。
        explicit Rotation2D(double radians) noexcept
            : axisX_{std::cos(radians), std::sin(radians)} {}

        /// @brief 按构造时指定的角度正向旋转。
        /// @param v 局部坐标系中的向量。
        /// @return 世界坐标系中的向量，不含平移。
        [[nodiscard]] constexpr Vec2 apply(Vec2 v) const noexcept {
            return axisX_ * v.x + perpCCW(axisX_) * v.y;
        }

        /// @brief 将向量投影到旋转后的两个局部坐标轴。
        /// @param v 世界坐标系中的向量。
        /// @return 局部坐标系中的向量，不含平移。
        [[nodiscard]] constexpr Vec2 applyInverse(Vec2 v) const noexcept {
            return {dot(axisX_, v), dot(perpCCW(axisX_), v)};
        }

    private:
        Vec2 axisX_; ///< 旋转后的单位 X 轴。
    };

    /// @brief 计算二维叉积的标量值。
    /// @param a 起始向量。
    /// @param b 目标向量。
    /// @return 正值表示逆时针转向，负值表示顺时针转向。共线或存在零向量时为零。
    [[nodiscard]] constexpr double cross(Vec2 a, Vec2 b) noexcept {
        return a.x * b.y - a.y * b.x;
    }

    /// @brief 计算向量长度的平方。
    /// @param v 输入向量。
    /// @return 点积 dot(v, v)，可用于比较长度。
    [[nodiscard]] constexpr double lengthSquared(Vec2 v) noexcept {
        return dot(v, v);
    }

    /// @brief 计算两点间距离的平方。
    /// @param a 第一个点。
    /// @param b 第二个点。
    /// @return 向量 b - a 的长度平方。
    [[nodiscard]] constexpr double distanceSquared(Vec2 a, Vec2 b) noexcept {
        return lengthSquared(b - a);
    }

    /// @brief 计算向量的欧氏长度。
    /// @param v 输入向量。
    /// @return 使用 std::hypot 计算的非负长度。
    [[nodiscard]] inline double length(Vec2 v) noexcept {
        return std::hypot(v.x, v.y);
    }

    /// @brief 计算两点间的欧氏距离。
    /// @param a 第一个点。
    /// @param b 第二个点。
    /// @return 两点之间的直线距离。
    [[nodiscard]] inline double distance(Vec2 a, Vec2 b) noexcept {
        return length(b - a);
    }

    /// @brief 将向量绕原点旋转。
    /// @param v 输入向量。
    /// @param radians 旋转角，单位为弧度。
    /// @return 旋转后的向量。
    [[nodiscard]] inline Vec2 rotate(Vec2 v, double radians) noexcept {
        return Rotation2D{radians}.apply(v);
    }

    /// @brief 将向量归一化。先按最大分量的绝对值缩放，避免直接平方导致溢出或下溢。
    /// @param v 分量有限的输入向量。
    /// @return 与 v 同向的单位向量。输入为零向量时返回零向量。
    [[nodiscard]] inline Vec2 normalized(Vec2 v) noexcept {
        const double scale = std::fmax(std::abs(v.x), std::abs(v.y));

        if (scale == 0.0) {
            return {};
        }

        const Vec2 u = {v.x / scale, v.y / scale};

        return u * (1.0 / std::sqrt(lengthSquared(u)));
    }

    /// @brief 将度数转换为弧度。
    /// @param degrees 以度为单位的角度。
    /// @return 对应的弧度值，不限制角度范围。
    [[nodiscard]] constexpr double toRadians(double degrees) noexcept {
        return degrees * (std::numbers::pi / 180.0);
    }

    /// @brief 将弧度转换为度数。
    /// @param radians 以弧度为单位的角度。
    /// @return 对应的度数，不限制角度范围。
    [[nodiscard]] constexpr double toDegrees(double radians) noexcept {
        return radians * (180.0 / std::numbers::pi);
    }

} // namespace fairy::math
