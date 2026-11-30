# Control Station architecture

The application keeps `main.py` as a small executable entry point and places UI responsibilities in the `control_station` package.

## Modules

| Module | Responsibility |
|---|---|
| `common.py` | Shared Qt imports, theme, reusable widgets, and process-group helpers |
| `device_page.py` | PEAK USB detection and CAN interface setup |
| `robot_control_page.py` | Robot launch modes, motion programs, and process lifecycle |
| `robot_status_page.py` | Telemetry, joint/TCP health, CSV display, and player configuration |
| `parameters_page.py` | Runtime parameter readback, backups, hardware source/build workflow |
| `main_window.py` | Main window composition, tabs, clock, and coordinated shutdown |

## Run

The existing launch command remains unchanged:

```bash
source /opt/ros/humble/setup.bash
source ~/openarmx_ws/install/setup.bash
python main.py
```

## Safety boundary

The application must only stop processes that it launched and can identify through its own process handles, process groups, or session records. Startup must not scan `/proc` and terminate arbitrary ROS 2/RViz processes merely because they belong to the same user or inherit a ROS environment. Use the Robot Control page's explicit stop/shutdown actions for application-owned jobs.

## Refactoring approach

This change is a structural extraction intended to keep the current page behavior intact. The shared import facade in `common.py` is a transitional compatibility layer; subsequent cleanup should replace wildcard imports with explicit imports, add type annotations, and introduce focused unit tests around process ownership, telemetry parsing, and configuration persistence before deeper behavioral optimization.
