cmake_minimum_required(VERSION 3.20)
project(texnitis_mbf_controllers CXX)

# Milestone M3: LookaheadController adapter that delegates to
# texnitis_nav_core. DiffDrivePurePursuit follows in milestone M4.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(mbf_abstract_core REQUIRED)
find_package(mbf_simple_core REQUIRED)
find_package(mbf_msgs REQUIRED)
find_package(mbf_utility REQUIRED)
find_package(texnitis_mbf_common REQUIRED)
find_package(texnitis_nav_core REQUIRED CONFIG)

# MPPI アダプタは texnitis_nav_core の mppi モジュールにリンクするので、nav_core を
# NAV_CORE_WITH_MPPI=ON でビルドしていないと解決できない。option() 宣言が無いと
# BUILD_MPPI_CONTROLLER は未定義=偽として扱われ、MPPI が黙ってビルドされない。
#
# 既定値は「インストール済みの nav_core が実際に MPPI 入りかどうか」に追従させる。
# こうしておけば素の colcon build は必ず通り、nav_core 側の設定と食い違わない。
# TEXNITIS_NAV_CORE_WITH_MPPI は texnitis_nav_coreConfig.cmake が定義する。
if(NOT DEFINED TEXNITIS_NAV_CORE_WITH_MPPI)
    # この変数を持たない古い nav_core Config のときは安全側（OFF）に倒す。
    set(TEXNITIS_NAV_CORE_WITH_MPPI OFF)
endif()
option(BUILD_MPPI_CONTROLLER
    "Build the CasADi MPPI controller adapter (requires nav_core built with NAV_CORE_WITH_MPPI=ON)"
    ${TEXNITIS_NAV_CORE_WITH_MPPI})

# 明示的に ON を渡されたのに nav_core が MPPI 無しなら、リンク時や実行時ではなく
# ここで止める。実機構成 (texnitis_mbf.yaml の controllers: ["r2_mppi"]) は MPPI を
# 要求するので、この不一致を黙って通すとプラグインのロード失敗になる。
if(BUILD_MPPI_CONTROLLER AND NOT TEXNITIS_NAV_CORE_WITH_MPPI)
    message(FATAL_ERROR
        "BUILD_MPPI_CONTROLLER=ON but the installed texnitis_nav_core was built "
        "without MPPI. Rebuild nav_core with -DNAV_CORE_WITH_MPPI=ON (needs CasADi), "
        "or pass -DBUILD_MPPI_CONTROLLER=OFF to skip the MPPI adapter.")
endif()

set(controller_sources
    src/lookahead_controller.cpp
    src/diff_drive_pure_pursuit_controller.cpp
    src/dwpp_controller.cpp
)
if(BUILD_MPPI_CONTROLLER)
    list(APPEND controller_sources
        src/casadi_mppi_controller.cpp
    )
    set(_plugins_xml plugins.xml)
else()
    set(_plugins_xml plugins_no_mppi.xml)
endif()

add_library(texnitis_mbf_controllers SHARED ${controller_sources})

target_include_directories(texnitis_mbf_controllers
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(texnitis_mbf_controllers
    PUBLIC
        rclcpp
        geometry_msgs
        nav_msgs
        pluginlib
        tf2
        tf2_geometry_msgs
        tf2_ros
        mbf_abstract_core
        mbf_simple_core
        mbf_msgs
        mbf_utility
        texnitis_mbf_common
)

target_link_libraries(texnitis_mbf_controllers
    PRIVATE
        texnitis_nav_core::texnitis_nav_core
)

pluginlib_export_plugin_description_file(mbf_simple_core ${_plugins_xml})

install(DIRECTORY include/
    DESTINATION include
)

install(
    TARGETS texnitis_mbf_controllers
    EXPORT texnitis_mbf_controllersTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

install(FILES ${_plugins_xml} DESTINATION share/${PROJECT_NAME}
    RENAME plugins.xml)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(texnitis_mbf_controllersTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
    rclcpp geometry_msgs nav_msgs pluginlib tf2 tf2_geometry_msgs tf2_ros
    mbf_abstract_core mbf_simple_core mbf_msgs mbf_utility texnitis_mbf_common
)

ament_package()
