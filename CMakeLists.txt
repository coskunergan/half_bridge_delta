# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
set(ZEPHYR_EXTRA_MODULES $ENV{ZEPHYR_BASE}../../modules/zpp)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(Project)

FILE(GLOB app_sources src/*.cpp
                        src/*.c   
                        )
target_sources(app PRIVATE ${app_sources})

# Obtain number
file(READ version.txt VERSION_STR)
STRING(REGEX MATCHALL "[0-9]" VERSION_PARTS "${VERSION_STR}")
LIST(GET VERSION_PARTS 0 VERSION_MAJOR)
LIST(GET VERSION_PARTS 1 VERSION_MINOR)
LIST(GET VERSION_PARTS 2 VERSION_PATCH)

add_compile_definitions(VERSION_MAJOR=${VERSION_MAJOR})
add_compile_definitions(VERSION_MINOR=${VERSION_MINOR})
add_compile_definitions(VERSION_PATCH=${VERSION_PATCH})

# target_compile_definitions(app PRIVATE TEST_CODE)

target_compile_options(app PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wno-invalid-offsetof>)

include_directories(inc)
