cmake_minimum_required(VERSION 3.16)
project(flex_joint_sil LANGUAGES C CXX)

option(FLEX_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(FLEX_BUILD_TESTS "Build GoogleTest SIL suite" ON)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

add_library(flex_joint_core STATIC
    "${REPO_ROOT}/control_core/flex_joint_ctrl.c"
    "${REPO_ROOT}/control_core/flex_pil_protocol.c"
)
target_include_directories(flex_joint_core PUBLIC "${REPO_ROOT}/control_core")

add_library(flex_joint_core_shared SHARED
    "${REPO_ROOT}/control_core/flex_joint_ctrl.c"
    "${REPO_ROOT}/control_core/flex_pil_protocol.c"
)
target_include_directories(flex_joint_core_shared PUBLIC "${REPO_ROOT}/control_core")

if (NOT MSVC)
    target_compile_options(flex_joint_core PRIVATE -Wall -Wextra -Werror -pedantic -Wshadow -Wconversion)
    target_compile_options(flex_joint_core_shared PRIVATE -Wall -Wextra -Werror -pedantic)
    target_link_libraries(flex_joint_core PUBLIC m)
    target_link_libraries(flex_joint_core_shared PUBLIC m)
    if (FLEX_ENABLE_SANITIZERS)
        target_compile_options(flex_joint_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(flex_joint_core PUBLIC -fsanitize=address,undefined)
    endif()
endif()

if (FLEX_BUILD_TESTS)
    include(CTest)
    find_package(GTest QUIET)
    if (NOT GTest_FOUND)
        include(FetchContent)
        FetchContent_Declare(
            googletest
            URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
        )
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif()

    add_executable(test_flex_joint_sil test_flex_joint_sil.cpp)
    target_link_libraries(test_flex_joint_sil PRIVATE flex_joint_core GTest::gtest_main)
    if (NOT MSVC)
        target_compile_options(test_flex_joint_sil PRIVATE -Wall -Wextra -Werror)
        if (FLEX_ENABLE_SANITIZERS)
            target_compile_options(test_flex_joint_sil PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(test_flex_joint_sil PRIVATE -fsanitize=address,undefined)
        endif()
    endif()

    include(GoogleTest)
    gtest_discover_tests(test_flex_joint_sil)
endif()
