# Evidence from the physical rover

Photos and screenshots from the real rover.

Trial counts, success rates and what went wrong are under [Physical trials](#physical-trials). There are no logs or recordings behind them in this repository.

| File | What it shows |
|---|---|
| `rover_front.jpg`, `rover_top.jpg` | The rover, with the linear actuator, BTS7960 driver and moisture module on top |
| `indoor_course.jpg`, `indoor_corner.jpg`, `indoor_green_markers.jpg` | Indoor course of about 1 m x 1 m, with black line and green markers |
| `2026-03-31_rviz_odometry.png` | Odometry during a turn, shown in RViz |
| `2026-04-08_vision_line_lost.png` | Vision node reporting that the line is lost |
| `2026-04-13_vision_green_marker.png` | Green marker detection on the approach |
| `2026-04-15_ros_topics.png` | ROS 2 topics on the rover, including `/odometry/filtered` from the EKF |
| `2026-04-20_1041_soil_sensors.png`, `2026-04-20_1045_soil_sensors.png` | Live temperature (left) and wet/dry signal (right) |
| `2026-04-22_vision_tracking.png`, `2026-04-22_vision_corner.png` | Line tracking, and the line at a corner |
| `2026-04-22_0859_rviz_ekf.png`, `2026-04-22_0902a_rviz_ekf.png`, `2026-04-22_0902b_rviz_ekf.png` | Odometry during movement and turning. Green was the display colour used for the EKF output. |

Dates come from the screenshot files. The photos are undated.

## Sensor readings, 20 April 2026

My test on real soil, read from the two screenshots.

| Time (IST) | DS18B20 temperature | `soil/moisture_alert` |
|---|---|---|
| 10:41 | 34.312 °C | `false` |
| 10:45 | 31.875 °C | changes from `false` to `true` |

## Physical trials

I ran the rover indoors on tile and outdoors on flat dirt.

| | Indoor | Outdoor |
|---|---|---|
| Total trials | 20 | 27 |
| Successful traversals | 15 (75.0%) | 14 (51.9%) |
| Failed: line loss | 4 | 8 |
| Failed: safety stop (camera freeze) | 1 | 3 |
| Failed: lighting/threshold | 0 | 2 |

Each failed trial is counted under one failure mode:

- **Line loss:** the line left the camera's field of view and the trial failed. Known causes, such as wheel slip, corners and the search ending early, are described under [What went wrong and why](#what-went-wrong-and-why).
- **Safety stop (camera freeze):** the camera frames froze and the software deadman switch stopped the rover, so it would not keep driving forward on old information. In `rover_behavior.py`, line following stops if no vision message arrives for 0.5 s.
- **Lighting/threshold:** the light affected the vision thresholds.

The table gives counts only. The notes below are from the field runs of June to August 2026, written while the trials ran. I did not keep logs or recordings of those runs.

### What I observed

The rover followed the line, stopped at the green marker, lowered the probe and raised it again. Probe travel was restricted indoors; in soft soil outdoors it could extend fully. Green walls were sometimes detected as markers and chair shadows as the line, and size limits reduced this but did not remove it. The camera frames sometimes froze, so I added a check to stop the rover when that happened.

### What went wrong and why

These are the problems I noted during the runs. The table counts failures by mode; I did not count how often each problem below happened.

**Indoors**
- **Missed line:** in some runs the rover missed the black tape and kept rotating until my timeout stopped it.

**Outdoors**
- **Search ended too early:** the wheels slipped a lot while turning. The EKF heading drifted, so the rover sometimes stopped before it had really scanned the full search angle.
- **Slipped off the course:** once, the rover slipped while moving, went past the stopping area and could not find the next line.
- **Lighting:** changes in light caused several problems. Tree shade was not one of them, because the size limits I had added after the indoor shadow problems handled it.
- **Corners:** getting around the corners was the hardest part.

**Ground conditions:** I lightly watered the ground so that loose, dry soil would not affect the driving too much. The soil was in between dry and wet, so these runs do not show how the rover handles fully dry or very wet soil.
