#include <fairy/math/intersects.h>

#include <iostream>

int main() {
    using namespace fairy::math;

    // 从左向右移动的圆形子弹，依次穿过旋转矩形和椭圆。
    Circle bullet{{-20.0, 0.0}, 1.0};
    const OBB box{{-6.0, 0.0}, {4.0, 2.0}, Rotation2D{toRadians(30.0)}};
    const Ellipse ellipse{{8.0, 0.0}, {5.0, 2.0}, Rotation2D{toRadians(45.0)}};

    // intersects 返回当前是否相交。与上一帧比较，就能只在进入和离开时输出。
    bool inBox = false;
    bool inEllipse = false;
    for (int frame = 0; frame <= 40; ++frame) {
        const bool hitsBox = intersects(bullet, box);
        const bool hitsEllipse = intersects(bullet, ellipse);
        if (hitsBox != inBox) {
            std::cout << "frame " << frame << (hitsBox ? "  enter" : "  leave") << " box\n";
        }
        if (hitsEllipse != inEllipse) {
            std::cout << "frame " << frame << (hitsEllipse ? "  enter" : "  leave") << " ellipse\n";
        }
        inBox = hitsBox;
        inEllipse = hitsEllipse;
        bullet.center.x += 1.0;
    }
}
