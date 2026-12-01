cmake_minimum_required(VERSION 3.16)

project(MCell LANGUAGES CXX)

set(EXECUTABLE_NAME Lab3)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

file(GLOB_RECURSE PROJECT_HEADERS CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.h
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.hpp
)

file(GLOB_RECURSE PROJECT_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
)

set(MAIN_SOURCES ${PROJECT_SOURCES})
list(FILTER MAIN_SOURCES INCLUDE REGEX ".*/main\\.(c|cpp)$")

set(LIBRARY_SOURCES ${PROJECT_SOURCES})
list(FILTER LIBRARY_SOURCES EXCLUDE REGEX ".*/main\\.(c|cpp)$")

if(LIBRARY_SOURCES)
    add_library(mcell_core STATIC
        ${LIBRARY_SOURCES}
        ${PROJECT_HEADERS}
    )

    target_include_directories(mcell_core PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    target_compile_options(mcell_core PRIVATE -O3)
else()
    add_library(mcell_core INTERFACE)

    target_include_directories(mcell_core INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
endif()

add_executable(${EXECUTABLE_NAME}
    ${MAIN_SOURCES}
)

target_compile_options(${EXECUTABLE_NAME} PRIVATE -O3)

target_link_libraries(${EXECUTABLE_NAME} PRIVATE
    mcell_core
)

file(GLOB EXTERNAL_CMAKE_FILES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/external/*/CMakeLists.txt
)

foreach(EXTERNAL_CMAKE_FILE ${EXTERNAL_CMAKE_FILES})
    get_filename_component(EXTERNAL_DIR ${EXTERNAL_CMAKE_FILE} DIRECTORY)
    get_filename_component(EXTERNAL_NAME ${EXTERNAL_DIR} NAME)
    add_subdirectory(${EXTERNAL_DIR} ${CMAKE_BINARY_DIR}/external/${EXTERNAL_NAME})
endforeach()

