cmake_minimum_required(VERSION 3.23)
project(FairyMath LANGUAGES CXX)

# 纯头文件库。使用方链接 FairyMath::FairyMath 即可获得头文件路径和 C++20 要求。
add_library(FairyMath INTERFACE)
add_library(FairyMath::FairyMath ALIAS FairyMath)
target_compile_features(FairyMath INTERFACE cxx_std_20)
# MSVC 默认的本地代码页可能误读头文件中的 UTF-8 注释。
target_compile_options(FairyMath INTERFACE "$<$<COMPILE_LANG_AND_ID:CXX,MSVC>:/utf-8>")

# HEADERS 文件集的 BASE_DIRS 会自动成为使用方的 include 目录。
target_sources(FairyMath INTERFACE
    FILE_SET HEADERS
    BASE_DIRS include
    FILES
        include/fairy/math/vec2.h
        include/fairy/math/geometry.h
        include/fairy/math/intersects.h
)

option(FAIRYMATH_BUILD_EXAMPLES "Build FairyMath examples" ${PROJECT_IS_TOP_LEVEL})
if(FAIRYMATH_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# 作为子项目接入时，避免给宿主项目添加测试或安装规则。
if(PROJECT_IS_TOP_LEVEL)
    option(BUILD_TESTING "Build FairyMath tests" ON)
    if(BUILD_TESTING)
        enable_testing()
        add_subdirectory(tests)
    endif()

    if(FAIRYMATH_BUILD_EXAMPLES)
        set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT fairymath_collision)
    endif()

    include(GNUInstallDirs)
    install(FILES LICENSE DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/FairyMath")
    install(TARGETS FairyMath EXPORT FairyMathTargets
        FILE_SET HEADERS DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    install(EXPORT FairyMathTargets
        FILE FairyMathConfig.cmake
        NAMESPACE FairyMath::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/FairyMath)
endif()
