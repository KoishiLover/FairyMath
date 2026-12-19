#include <fairy/math/intersects.h>
#include "check.h"

#include <random>

using namespace fairy::math;

namespace {
    // 以未旋转形状沿 X 轴的半径之和作为相切距离，同时检查两个参数顺序。
    template <class A, class B> void checkPair(const char* name, const A& a, B b, double reach) {
        std::cout << "Checking " << name << std::endl;
        for (const double x : {0.0, reach - 0.01, reach, reach + 0.01}) {
            b.center.x = x;
            CHECK(intersects(a, b) == (x <= reach));
            CHECK(intersects(b, a) == (x <= reach));
        }
    }

    void checkAllPairs() {
        const Circle circle{{}, 2.0};
        const AABB box{{}, {3.0, 2.0}};
        const OBB obb{{}, {4.0, 1.0}};
        const Ellipse ellipse{{}, {5.0, 2.0}};

        checkPair("Circle/Circle", circle, circle, 4.0);
        checkPair("Circle/AABB", circle, box, 5.0);
        checkPair("Circle/OBB", circle, obb, 6.0);
        checkPair("Circle/Ellipse", circle, ellipse, 7.0);
        checkPair("AABB/AABB", box, box, 6.0);
        checkPair("AABB/OBB", box, obb, 7.0);
        checkPair("AABB/Ellipse", box, ellipse, 8.0);
        checkPair("OBB/OBB", obb, obb, 8.0);
        checkPair("OBB/Ellipse", obb, ellipse, 9.0);
        checkPair("Ellipse/Ellipse", ellipse, ellipse, 10.0);
    }

    void checkSpecialCases() {
        const Rotation2D quarterTurn{toRadians(90.0)};
        const OBB box{{}, {4.0, 1.0}};
        CHECK(!intersects(box, OBB{{0.0, 3.0}, {4.0, 1.0}}));
        CHECK(intersects(box, OBB{{0.0, 3.0}, {4.0, 1.0}, quarterTurn}));
        CHECK(intersects(box, Circle{{4.6, 1.6}, 1.0}));
        CHECK(!intersects(box, Circle{{4.8, 1.8}, 1.0}));

        const Ellipse ellipse{{}, {4.0, 1.0}, quarterTurn};
        CHECK(intersects(ellipse, Circle{{0.0, 4.5}, 1.0}));
        CHECK(!intersects(ellipse, Circle{{4.5, 0.0}, 1.0}));
        CHECK(intersects(ellipse, OBB{{}, {10.0, 10.0}}));
        CHECK(intersects(ellipse, OBB{{0.0, 3.0}, {0.2, 0.2}}));
        CHECK(!intersects(ellipse, OBB{{2.0, 0.0}, {0.2, 0.2}}));

        const Ellipse flat{{}, {0.0, 1.0}};
        CHECK(!intersects(flat, Circle{{}, 1.0}));
        CHECK(!intersects(flat, box));
        CHECK(!intersects(ellipse, flat));

        // 比理论相切距离多一个浮点步长，仍在椭圆的舍入容差内。
        const Ellipse left{{}, {4.0, 1.0}};
        CHECK(intersects(left, Ellipse{{std::nextafter(8.0, 9.0), 0.0}, {4.0, 1.0}}));
    }

    void checkRotatedEllipses() {
        // 同方向椭圆沿共同长轴移动，已知分界距离为 4 + 2。
        std::mt19937 random{20261219};
        std::uniform_real_distribution<double> angle(-180.0, 180.0);
        for (int i = 0; i < 500; ++i) {
            const double radians = toRadians(angle(random));
            const Rotation2D rotation{radians};
            const Ellipse a{{12.0, -9.0}, {4.0, 1.0}, rotation};
            for (const double d : {5.99, 6.0, 6.01}) {
                const Ellipse b{a.center + rotation.apply({d, 0.0}), {2.0, 0.5}, rotation};
                CHECK(intersects(a, b) == (d <= 6.0));
                CHECK(intersects(b, a) == (d <= 6.0));
            }

            // 两个关于竖直轴镜像的椭圆，在中心距等于两倍水平投影半径时相切。
            const double reach = 2.0 * std::hypot(4.0 * std::cos(radians), std::sin(radians));
            for (const double gap : {-0.001, 0.001}) {
                const Ellipse c{a.center + Vec2{reach + gap, 0.0}, a.semiAxes,
                                Rotation2D{-radians}};
                CHECK(intersects(a, c) == (gap < 0.0));
                CHECK(intersects(c, a) == (gap < 0.0));
            }
        }
    }
} // namespace

int main() {
    checkAllPairs();
    checkSpecialCases();
    checkRotatedEllipses();
}
