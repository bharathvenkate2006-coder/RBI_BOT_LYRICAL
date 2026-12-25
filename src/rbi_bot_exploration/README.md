# rbi_bot exploration

rbi_bot drives through an unknown hall by itself, maps it, returns to its start and saves the map.

```bash
ros2 launch rbi_bot_exploration explore.launch.py sim:=true
```

| Argument | Meaning |
|---|---|
| `system` | `lidar2d` (default, the real robot), `camera` or `lidar3d`; only `lidar2d` was tested |
| `traffic` | `false` turns the simulated vehicles off |
| `max_time` | seconds after which it returns home even if the map is not complete |
| `map`, `map_folder` | name and folder of the saved map |

`/exploration/state` tells what it is doing: exploring, returning, saving, finished or stopped.
It chooses places from which it sees much unknown floor for little driving. It avoids aisles where it has just seen vehicles.
If the program hangs while starting it ends after 25 s and starts again; this happened once and the cause is not known.
A restart in the middle of an exploration takes the present place as the new "start".
