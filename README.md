# Gravity Spacetime Simulator

A real-time 3D gravity simulator written in C++ using SDL2. It visualizes how massive objects warp spacetime by deforming a 3D wireframe mesh, similar to the classic "rubber sheet" analogy from general relativity.

## What it does

- Simulates N-body gravitational physics in real time. All bodies attract each other following Newton's law of gravitation.
- Renders a 3D wireframe mesh that deforms based on gravitational potential. Heavier objects create deeper wells in the mesh.
- Bodies collide and merge. When two objects get close enough, they combine into one, conserving momentum and blending their properties.
- The mesh depth is normalized so gravity wells stay visible no matter how many bodies you add.
- Includes a catalog of real celestial bodies: Sun, Mercury, Venus, Earth, Moon, Mars, Jupiter, Saturn, Uranus, Neptune, plus Black Hole, Neutron Star, Red Dwarf, White Dwarf, and Asteroid.

## Controls

- Left click drag: Rotate camera
- Right click: Place the selected body on the mesh
- Arrow keys: Orbit camera
- WASD: Pan camera
- Scroll wheel: Zoom in/out
- Tab / Shift+Tab: Cycle through the body catalog
- Space: Pause / Resume
- F1: Inner solar system preset
- F2: Full solar system preset
- F3: Black hole system preset
- F4: Collision course preset (two stars heading at each other)
- T: Toggle trails
- C: Clear trails
- R: Reset everything
- ESC or Q: Quit

## Building

Requires SDL2. On macOS with Homebrew:

```
brew install sdl2
```

Then compile:

```
g++ -std=c++17 -O2 -Wall $(sdl2-config --cflags) -o gravity_sim gravity_sim.cpp $(sdl2-config --libs)
```

Or use the included Makefile:

```
make
```

## Running

```
./gravity_sim
```

## Dependencies

- C++17 compiler
- SDL2
