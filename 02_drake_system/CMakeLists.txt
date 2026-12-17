cmake_minimum_required(VERSION 3.15)
project(Drake_Example LANGUAGES CXX)

find_package(drake REQUIRED)

add_executable(main inverted_pendulum.cc)

target_link_libraries(main PRIVATE drake::drake)
