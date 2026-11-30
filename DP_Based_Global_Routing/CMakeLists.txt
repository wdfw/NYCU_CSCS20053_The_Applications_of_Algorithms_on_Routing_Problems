cmake_minimum_required(VERSION 3.1)
project(GlobalRouter)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Choose the type of build." FORCE)

# 1. 尋找 OpenMP 套件 (新增)
find_package(OpenMP REQUIRED)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

add_subdirectory(src/flute3 src/flute3/build)

file(GLOB_RECURSE MAIN_SOURCES "src/*.cpp")
list(FILTER MAIN_SOURCES EXCLUDE REGEX "src/flute3/.*")

add_executable(router ${MAIN_SOURCES})

# 2. 原本的連結
# 3. 連結 OpenMP 到你的執行檔 (修改)
# 這裡使用 OpenMP::OpenMP_CXX，它會自動幫你加上編譯參數 (-fopenmp) 與連結函式庫
target_link_libraries(router 
    flute 
    OpenMP::OpenMP_CXX
)

# 4. 確保標頭檔路徑正確
target_include_directories(router PUBLIC 
    "${CMAKE_SOURCE_DIR}/src/flute3"
    "${CMAKE_SOURCE_DIR}/src"
)