# Mujoco_RL

This project contains bindings for the mujoco simulator so it can be used for reinforcement learning in python for our robodog Pluto

## Setup

Install mujoco dependencies 
```
sudo apt install -y \
    libglu1-mesa-dev libglfw3-dev libx11-dev libx11-xcb-dev libxext-dev libxrandr-dev \
    libxinerama-dev libxcursor-dev libxi-dev libxxf86vm-dev libxfixes-dev libxrender-dev libxkbcommon-dev \
    libxkbcommon-x11-dev libwayland-dev wayland-protocols libegl1-mesa-dev libgles2-mesa-dev libglvnd-dev libosmesa6-dev
    
```
Clone and install mujoco into the desired folder
```
git clone https://github.com/google-deepmind/mujoco.git
cd mujoco
cmake -DCMAKE_BUILD_TYPE=Release -DMUJOCO_SIMULATE_USE_SYSTEM_GLFW=ON .. && sudo make install
```

Install pybind11

```
sudo pip3 install "pybind11[global]" --break-system-packages
```