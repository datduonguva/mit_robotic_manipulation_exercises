cmake_minimum_required(VERSION 3.15)
project(Drake_Example LANGUAGES CXX)

find_package(drake REQUIRED)

add_executable(particle particle.cc)

target_link_libraries(particle PRIVATE drake::drake)
