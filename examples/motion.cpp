#include <fairy/math/vec2.h>

#include <iomanip>
#include <iostream>

int main() {
    using namespace fairy::math;

    // 从同一个发射点打出五发扇形弹，每帧移动 4 个单位。
    constexpr Vec2 origin{100.0, 50.0};
    constexpr Vec2 forward{0.0, 4.0};
    std::cout << std::fixed << std::setprecision(2);

    for (int degrees = -30; degrees <= 30; degrees += 15) {
        const Vec2 velocity = rotate(forward, toRadians(degrees));
        const Vec2 position = origin + velocity * 10.0;
        std::cout << std::setw(3) << degrees << " deg   velocity = (" << velocity.x << ", "
                  << velocity.y << ")   frame 10 = (" << position.x << ", " << position.y << ")\n";
    }
}
