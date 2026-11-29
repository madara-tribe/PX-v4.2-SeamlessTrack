# legacy/

Intermediate servo nodes from the move of px3 from Python (v4.1) to C++ (v4.2). Kept as a record. They are not built
by default and are not used by `px3_launch`.

| Folder | What it is |
|---|---|
| `hw_px3_py/` | First C++ port of the v4.1 Python servo node. It mirrors the Python behavior (for example `int(x_angle)`, clamped to 0–180°) |
| `hw_px3_cpp/` | Cleaned-up version of the same C++ node, with the Telemetrix serial code split into a class |

The current servo node is `SeamlessTrack/px3` (`Px3ServoNode`). It runs in the same process as px2.
