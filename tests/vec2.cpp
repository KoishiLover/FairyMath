#include <fairy/math/vec2.h>
#include "check.h"

using namespace fairy::math;

constexpr Vec2 v{3.0, 4.0};
static_assert(lengthSquared(v) == 25.0);
static_assert(distanceSquared(v, {6.0, 8.0}) == 25.0);
static_assert(dot(v, perpCCW(v)) == 0.0);
static_assert(cross(v, perpCCW(v)) == 25.0);
static_assert(cross(v, perpCW(v)) == -25.0);
static_assert((2.0 * v + v - v).x == 6.0);

int main() {
    CHECK(length(v) == 5.0);
    CHECK(distance(v, {6.0, 8.0}) == 5.0);
    const Vec2 zero = normalized({});
    CHECK(zero.x == 0.0 && zero.y == 0.0);

    // 防止归一化时直接对极大或极小分量求平方。
    for (const double scale : {1.0, 1e200, 1e-200}) {
        const Vec2 n = normalized(v * scale);
        CHECK(almostEqual(n.x, 0.6));
        CHECK(almostEqual(n.y, 0.8));
    }

    CHECK(almostEqual(toDegrees(toRadians(-135.0)), -135.0));
    const Vec2 turned = rotate(v, toRadians(90.0));
    CHECK(almostEqual(turned.x, -4.0));
    CHECK(almostEqual(turned.y, 3.0));

    const Rotation2D rotation{toRadians(-37.0)};
    const Vec2 restored = rotation.applyInverse(rotation.apply(v));
    CHECK(almostEqual(restored.x, v.x));
    CHECK(almostEqual(restored.y, v.y));
}
