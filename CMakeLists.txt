# ============================================================
# CMakeLists.txt — Basketball Throw Simulation
# Rizon4s + 4-finger gripper throwing a basketball into a hoop
#
# How to build (from the cs225a build directory):
#   cmake ..
#   make simviz_basket controller_basket
#
# How to run:
#   Launch from cs225a/project_starter/basket so relative asset paths resolve:
#   Terminal 1:  ~/cs225_wd/cs225a/bin/basket/simviz_basket
#   Terminal 2:  ~/cs225_wd/cs225a/bin/basket/controller_basket
# ============================================================

# ── Define the project folder path so C++ code can find world/robot files ──
set(BASKETBALL_FOLDER "${CMAKE_CURRENT_SOURCE_DIR}")
add_definitions(-DBASKETBALL_FOLDER="${BASKETBALL_FOLDER}")

# These macros are expected by the code to locate URDF files.
# Adjust the paths if your cs225a setup uses different conventions.
add_definitions(-DWORLD_FILES_FOLDER="${BASKETBALL_FOLDER}")
add_definitions(-DROBOT_FILES_FOLDER="${BASKETBALL_FOLDER}")

# ── Output directory ────────────────────────────────────────────────────────
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY
    ${CS225A_BINARY_DIR}/basket)

# ── Executables ─────────────────────────────────────────────────────────────
ADD_EXECUTABLE(simviz_basket
    simviz.cpp
    ${CS225A_COMMON_SOURCE})

ADD_EXECUTABLE(controller_basket
    controller.cpp
    ${CS225A_COMMON_SOURCE})

# ── Link against SAI / cs225a common libraries ───────────────────────────────
TARGET_LINK_LIBRARIES(simviz_basket
    ${CS225A_COMMON_LIBRARIES})

TARGET_LINK_LIBRARIES(controller_basket
    ${CS225A_COMMON_LIBRARIES})
