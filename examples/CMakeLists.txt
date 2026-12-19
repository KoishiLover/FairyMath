add_executable(fairymath_motion motion.cpp)
target_link_libraries(fairymath_motion PRIVATE FairyMath::FairyMath)

add_executable(fairymath_collision collision.cpp)
target_link_libraries(fairymath_collision PRIVATE FairyMath::FairyMath)
