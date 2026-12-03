# Self-Driving Car Simulator

A 2D self-driving car simulator in C++ (SFML 3), driving on a road built from real map data of Willow Springs International Raceway.

## Features

- Real track: the roughly 3.9 km Big Willow loop, built from OpenStreetMap data. It is a two-lane road with white edge lines and a double yellow center line.
- Ray-cast perception: 73 rays fan out 90 degrees to each side and see where the painted lines are.
- Lane keeping: pure pursuit toward the middle of the lane.
- Speed control: a PID controller chases a target speed based on how sharp the upcoming turn looks and how far ahead the road is clear.
- Lane recovery: if the car ends up in the opposing lane or off the road, it works out where it is from the line colors and steers back to the right lane.
- First person and top down views. The top down view shows the sensor rays and the point the autopilot is aiming at.


## Controls

| Key | Action |
| --- | --- |
| Arrow keys | Drive manually |
| A | Toggle autopilot |
| V | First person / top down |
| Z | Zoom out to the whole track (top down) |
| R | Reset to the start line |
| Esc | Quit |

The speed bar in the corner is white when you drive, green on autopilot, and orange while the autopilot is navigating back to the right lane.

## Instructions

Needs CMake 3.28 or newer, git, and a C++17 compiler.

```
git clone <this repo>
cd <this repo>
cmake -B build
cmake --build build --config Release
```

Then run `selfDriving` from `build`

- Visual Studio: File > Open > Folder, pick the repo, and run `selfDriving.exe`.

## Data

Track data is from OpenStreetMap (way 10440074), (c) OpenStreetMap contributors, available under the [ODbL](https://www.openstreetmap.org/copyright).