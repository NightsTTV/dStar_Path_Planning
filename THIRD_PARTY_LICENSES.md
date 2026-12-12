# Third-Party Licenses

This project includes code from the projects below. Both use the MIT License, and their copyright notices and license text are reproduced here, as that license requires.

| Project | Used for | Where |
|---|---|---|
| [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (commit `ef64608`) | D* Lite (`PathPlanning/DStarLite/d_star_lite.py`, by vss2sn); `angle_mod` (`utils/angle.py`); `bresenham` (`Mapping/lidar_to_grid_map`, by Erno Horvath and Csaba Hajdu); `rectangle_check` (`PathPlanning/HybridAStar/car.py`); the target search from `PathTracking/pure_pursuit/pure_pursuit.py`; the line-of-sight test from `PathPlanning/ThetaStar/theta_star.py`; the ρ and α lines from `PathFinderController` | `src/drive_in_scene.py` and the readable files in `src/` |
| [mobile-robotics-occupancy-grid-mapping](https://github.com/KarimAmer45/mobile-robotics-occupancy-grid-mapping) by Karim Amer | `prob2logodds`, `logodds2prob`, `inv_sensor_model`, and the per-beam update loop of the occupancy grid | `OccupancyGrid` in `src/drive_in_scene.py` and `src/occupancy.py` |

The CoppeliaSim simulator and the Robotnik Summit XL model are not included in this license. They are covered by CoppeliaSim's own terms.

---

## PythonRobotics

```
The MIT License (MIT)

Copyright (c) 2016 - now Atsushi Sakai and other contributors:
https://github.com/AtsushiSakai/PythonRobotics/contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## mobile-robotics-occupancy-grid-mapping

```
MIT License

Copyright (c) 2026 Karim Amer

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
