# RT_Crowd-Sim

A **real-time crowd simulation engine** built with C++ and OpenGL.  
Supports 1,000+ autonomous agents navigating a shared environment with goal-based pathfinding, dynamic obstacle avoidance, and group behaviours.

![C++17](https://img.shields.io/badge/C%2B%2B-17-blue) ![OpenGL](https://img.shields.io/badge/OpenGL-2.1-green) ![GLFW](https://img.shields.io/badge/GLFW-3.3-orange)

## Features

| Feature | Details |
|---|---|
| **A\* Pathfinding** | Grid-based A\* with octile heuristic and 8-directional movement |
| **Quadtree Spatial Partitioning** | Rebuilt every frame to accelerate neighbour queries |
| **Social Force Model** | Driving force + exponential agent-agent repulsion + wall repulsion |
| **Group Behaviours** | Lane formation emerges from mild intra-group cohesion |
| **Dynamic Obstacles** | Click to place walls at runtime — nearby agents repath automatically |
| **Multithreaded** | Simulation runs on a dedicated thread; main thread handles rendering & input |

## Controls

| Key | Action |
|---|---|
| **Left Click** | Place a new obstacle |
| **Q** | Toggle quadtree visualisation |
| **P** | Toggle path visualisation |
| **Esc** | Quit |

## Build & Run

```bash
# Prerequisites: CMake ≥ 3.14, a C++17 compiler, OpenGL drivers
# macOS: brew install cmake
# Linux: sudo apt install cmake libgl-dev libx11-dev libxrandr-dev libxi-dev

mkdir build && cd build
cmake ..
make -j$(nproc)
./crowd_sim
```

## Architecture

```
src/
├── main.cpp          Entry point, GLFW window, threading
├── agent.h           Agent data (position, velocity, path, group)
├── quadtree.h/cpp    Recursive quadtree for spatial queries
├── pathfinder.h/cpp  A* grid pathfinder
├── simulation.h/cpp  Core loop — forces, integration, repathing
└── renderer.h/cpp    OpenGL 2.1 immediate-mode renderer
```

## How It Works

1. Two groups of 500 agents spawn on opposite sides of the map.  
2. Each agent computes an A\* path to its goal through a navigation grid.  
3. Every frame the simulation rebuilds a quadtree, queries nearby agents, and computes social forces (goal attraction, agent repulsion, obstacle repulsion, group cohesion).  
4. Velocities and positions are integrated; stuck agents periodically repath.  
5. The renderer draws agents, obstacles, and optional debug overlays (quadtree cells, paths).
