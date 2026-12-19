#include <fairy/math/geometry.h>
#include "check.h"

using namespace fairy::math;

int main() {
    const Rotation2D rotation{toRadians(90.0)};
    const OBB box{{10.0, 20.0}, {4.0, 1.0}, rotation};
    const Vec2 local = box.toLocal({9.0, 23.0});
    CHECK(almostEqual(local.x, 3.0));
    CHECK(almostEqual(local.y, 1.0));
    CHECK(box.contains({10.0, 23.0}));
    CHECK(!box.contains({13.0, 20.0}));
    CHECK(almostEqual(box.projectionRadius({1.0, 0.0}), 1.0));
    CHECK(almostEqual(box.projectionRadius({0.0, 1.0}), 4.0));

    const Ellipse ellipse{{10.0, 20.0}, {4.0, 2.0}, rotation};
    const Vec2 point = ellipse.toUnitCircle({9.0, 22.0});
    const Vec2 vector = ellipse.vectorToUnitCircle({-1.0, 2.0});
    CHECK(almostEqual(point.x, 0.5) && almostEqual(point.y, 0.5));
    CHECK(almostEqual(point.x, vector.x) && almostEqual(point.y, vector.y));
    CHECK(ellipse.contains(ellipse.center));
    CHECK(ellipse.contains({10.0, 23.0}));
    CHECK(!ellipse.contains({13.0, 20.0}));

    const Ellipse flat{{}, {3.0, 0.0}};
    CHECK(!flat.contains({}));
}
