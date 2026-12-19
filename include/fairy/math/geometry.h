/// @file geometry.h
/// @brief 二维碰撞形状和世界坐标到局部坐标的转换。
/// @author AshiyaYuki 芦屋雪
#pragma once

#include "vec2.h"

#include <cassert>
#include <cmath>

namespace fairy::math {
    /// @brief 可绕中心旋转的矩形，尺寸沿自身的局部坐标轴测量。
    struct OBB {
        Vec2 center{};            ///< 世界坐标系中的中心点。
        Vec2 halfSize{};          ///< 半宽与半高，两个分量均应非负。
        Rotation2D rotation{0.0}; ///< 从局部坐标系到世界坐标系的旋转。

        /// @brief 把世界坐标点变换到矩形局部坐标系。
        /// @param point 世界坐标点。
        /// @return 以矩形中心为原点、沿矩形两条边取轴的局部坐标。
        [[nodiscard]] constexpr Vec2 toLocal(Vec2 point) const noexcept {
            return rotation.applyInverse(point - center);
        }

        /// @brief 判断点是否位于旋转矩形内。
        /// @param point 世界坐标点。
        /// @return 点在内部或边界上时返回 true。
        [[nodiscard]] bool contains(Vec2 point) const noexcept {
            const Vec2 p = toLocal(point);

            return std::abs(p.x) <= halfSize.x && std::abs(p.y) <= halfSize.y;
        }

        /// @brief 计算矩形沿指定轴的投影半径。
        /// @param axis 世界坐标系中的投影轴。
        /// @return 投影区间的半宽。轴为单位向量时结果是实际长度，否则随轴长等比例缩放。
        [[nodiscard]] double projectionRadius(Vec2 axis) const noexcept {
            const Vec2 localAxis = rotation.applyInverse(axis);

            return halfSize.x * std::abs(localAxis.x) + halfSize.y * std::abs(localAxis.y);
        }
    };

    /// @brief 含边界的圆盘，半径为零时退化为一个点。
    struct Circle {
        Vec2 center{};       ///< 世界坐标系中的中心点。
        double radius = 0.0; ///< 非负半径。
    };

    /// @brief 边平行于世界坐标轴的矩形。
    struct AABB {
        Vec2 center{};   ///< 世界坐标系中的中心点。
        Vec2 halfSize{}; ///< 半宽与半高，两个分量均应非负。
    };

    /// @brief 可绕中心旋转的椭圆，半轴按局部 X、Y 轴排列。
    struct Ellipse {
        Vec2 center{};            ///< 世界坐标系中的中心点。
        Vec2 semiAxes{};          ///< 局部 X、Y 方向的半轴长度，无需按大小排序。
        Rotation2D rotation{0.0}; ///< 从局部坐标系到世界坐标系的旋转。

        /// @brief 把世界坐标点变换到椭圆局部坐标系。
        /// @param point 世界坐标点。
        /// @return 以椭圆中心为原点、沿两条半轴取轴的局部坐标，保留原始尺度。
        [[nodiscard]] constexpr Vec2 toLocal(Vec2 point) const noexcept {
            return rotation.applyInverse(point - center);
        }

        /// @brief 将方向向量变换到椭圆对应的单位圆坐标系。
        /// @param v 世界坐标系中的向量。
        /// @pre 两个半轴长度都必须大于零。
        /// @return 先逆向旋转再按半轴长度分别缩放的向量，不减去中心坐标。
        [[nodiscard]] constexpr Vec2 vectorToUnitCircle(Vec2 v) const noexcept {
            assert(semiAxes.x > 0.0 && semiAxes.y > 0.0);
            const Vec2 local = rotation.applyInverse(v);
            return {local.x / semiAxes.x, local.y / semiAxes.y};
        }

        /// @brief 将世界坐标点映射到椭圆对应的单位圆坐标系。
        /// @param point 世界坐标点。
        /// @pre 两个半轴长度都必须大于零。
        /// @return 变换后的点。椭圆中心映射到原点，边界映射到单位圆周。
        [[nodiscard]] constexpr Vec2 toUnitCircle(Vec2 point) const noexcept {
            return vectorToUnitCircle(point - center);
        }

        /// @brief 判断点是否位于椭圆内。
        /// @param point 世界坐标点。
        /// @return 点在内部或边界上时返回 true。任一半轴长度非正时返回 false。
        [[nodiscard]] constexpr bool contains(Vec2 point) const noexcept {
            if (semiAxes.x <= 0 || semiAxes.y <= 0) {
                return false;
            }
            return lengthSquared(toUnitCircle(point)) <= 1.0;
        }
    };
} // namespace fairy::math
