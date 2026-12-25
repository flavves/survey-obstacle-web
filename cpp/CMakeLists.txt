cmake_minimum_required(VERSION 3.16)

project(
    survey_obstacle_planner
    VERSION 0.9.0
    DESCRIPTION "Qt-free C++20 obstacle-avoiding UAV survey mission planner (Clipper2 + Visibility Graph + Dijkstra + 2-Opt)"
    LANGUAGES CXX
)

option(SURVEY_PLANNER_BUILD_TESTS "Build C++ unit and parity tests" ON)
option(SURVEY_PLANNER_BUILD_EXAMPLES "Build C++ example binaries" ON)
option(SURVEY_PLANNER_USE_SYSTEM_CLIPPER2 "Prefer an already installed Clipper2 package if found" ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# Dependency: Clipper2 (pure C++20, Boost 1.0 license, zero Qt dependency)
# ---------------------------------------------------------------------------
set(_clipper2_target "")
if(SURVEY_PLANNER_USE_SYSTEM_CLIPPER2)
    find_package(Clipper2 QUIET)
    if(TARGET Clipper2::Clipper2)
        set(_clipper2_target Clipper2::Clipper2)
    elseif(TARGET Clipper2)
        set(_clipper2_target Clipper2)
    endif()
endif()

if(NOT _clipper2_target)
    include(FetchContent)
    set(CLIPPER2_UTILS OFF CACHE BOOL "" FORCE)
    set(CLIPPER2_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(CLIPPER2_TESTS OFF CACHE BOOL "" FORCE)
    set(CLIPPER2_USINGZ "OFF" CACHE STRING "" FORCE)
    FetchContent_Declare(
        Clipper2
        GIT_REPOSITORY https://github.com/AngusJohnson/Clipper2.git
        GIT_TAG Clipper2_2.0.1
        GIT_SHALLOW TRUE
        SOURCE_SUBDIR CPP
    )
    FetchContent_MakeAvailable(Clipper2)
    set(_clipper2_target Clipper2)
endif()

# ---------------------------------------------------------------------------
# Library target: survey_obstacle_planner (pure C++20, zero Qt)
# ---------------------------------------------------------------------------
add_library(survey_obstacle_planner
    src/geo.cpp
    src/area2d.cpp
    src/planner.cpp
    src/export.cpp
)
add_library(survey_obstacle_planner::survey_obstacle_planner ALIAS survey_obstacle_planner)

target_compile_features(survey_obstacle_planner PUBLIC cxx_std_20)
target_include_directories(survey_obstacle_planner
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(survey_obstacle_planner PRIVATE ${_clipper2_target})

if(MSVC)
    target_compile_options(survey_obstacle_planner PRIVATE /W4 /permissive-)
else()
    target_compile_options(survey_obstacle_planner PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------------------
# Examples
# ---------------------------------------------------------------------------
if(SURVEY_PLANNER_BUILD_EXAMPLES)
    add_executable(basic_survey examples/basic_survey.cpp)
    target_link_libraries(basic_survey PRIVATE survey_obstacle_planner::survey_obstacle_planner)
endif()

# ---------------------------------------------------------------------------
# Tests (pure standard C++20 harness via CTest)
# ---------------------------------------------------------------------------
if(SURVEY_PLANNER_BUILD_TESTS)
    include(CTest)
    if(BUILD_TESTING)
        add_executable(test_planner tests/test_planner.cpp)
        target_link_libraries(test_planner PRIVATE survey_obstacle_planner::survey_obstacle_planner)
        target_compile_definitions(test_planner PRIVATE
            PARITY_CASES="${CMAKE_CURRENT_SOURCE_DIR}/../tests/parity/cases.txt")
        if(MSVC)
            target_compile_options(test_planner PRIVATE /W4 /permissive-)
        else()
            target_compile_options(test_planner PRIVATE -Wall -Wextra -Wpedantic)
        endif()
        add_test(NAME survey_obstacle_planner_tests COMMAND test_planner)
    endif()
endif()
