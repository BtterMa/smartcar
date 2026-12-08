cmake_minimum_required(VERSION 3.15)
project(binarize_demo CXX)

add_executable(binarize_demo demo.cpp binarize.cpp)
target_compile_features(binarize_demo PRIVATE cxx_std_17)
if (MSVC)
    target_compile_options(binarize_demo PRIVATE /O2)
endif()
