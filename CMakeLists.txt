project(mujoco_rl)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(OpenGL_GL_PREFERENCE GLVND)

find_package(mujoco REQUIRED)
find_package(glfw3 REQUIRED)
find_package(pybind11 REQUIRED)

pybind11_add_module(mujoco_rl src/mujoco_rl.cpp src/python_bindings.cpp)

target_link_libraries(mujoco_rl mujoco::mujoco mujoco::libmujoco_simulate glfw)

set_target_properties(mujoco_rl PROPERTIES POSITION_INDEPENDENT_CODE ON)



