cmake_minimum_required(VERSION 3.16)
project(tracker_tests)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)



include(FetchContent)
FetchContent_Declare(
  googletest
  URL https://github.com/google/googletest/archive/03597a01ee50ed33e9dfd640b249b4be3799d395.zip
)
FetchContent_MakeAvailable(googletest)
enable_testing()

add_subdirectory(../components/tracker_core tracker_core_build)



add_executable(
tracker_test
tracker_test.cc
)




target_link_libraries(tracker_test PRIVATE tracker_core GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(tracker_test)