cmake_minimum_required(VERSION 3.16)

project(diff_drive_sim
    VERSION 1.0
    LANGUAGES CXX
)

# ---------- C++ Standard ----------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenGL REQUIRED)
find_package(GLUT REQUIRED)

# ---------- Executable ----------
add_executable(diff_drive
    src/main.cpp
          src/DiffDriveModel.cpp 
          src/MPCController.cpp 
          src/Robot.cpp 
          src/Visualization.cpp
)

# ---------- Include directories ----------
target_include_directories(diff_drive
    PRIVATE
        ${PROJECT_SOURCE_DIR}/include
)

# ---------- Link libraries ----------
target_link_libraries(diff_drive
    PRIVATE
        OpenGL::GL
        OpenGL::GLU
        GLUT::GLUT
)

# ---------- Warnings (optional but good) ----------
target_compile_options(diff_drive
    PRIVATE
        -Wall
        -Wextra
        -Wpedantic
)