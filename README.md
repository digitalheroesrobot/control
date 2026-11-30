# OpenArmX Robot Control Station

PySide6 desktop control station for OpenArmX, targeting Ubuntu 22.04 and ROS 2 Humble.

## Run

From the repository root:

    python3 -m pip install -r requirements.txt
    python3 main.py

## Project layout

    control_station/
        app.py                 Application bootstrap
        common.py              Shared theme, widgets, process helpers
        window.py              Main window and page composition
        pages/device.py        PEAK USB detection and CAN setup
        pages/robot_control.py MoveIt and robot process control
        pages/robot_status.py  Telemetry, joint limits, fault history
        pages/parameters.py    Hardware parameters and build workflow
    main.py                    Stable application entry point

## Design notes

- Page widgets are separated by responsibility; shared Qt widgets and process utilities live in common.py.
- main.py remains the stable launch entry point.
- Startup no longer scans /proc and terminates arbitrary ROS 2/RViz processes. The application shuts down only process groups it explicitly starts and tracks. This avoids disrupting ROS sessions owned by other terminals or applications.
- A CAN interface being UP does not prove motor communication or robot readiness.

## Development checks

The project targets Python 3.10+ and follows PEP 8 conventions. Ruff is configured for linting and formatting; run:

    ruff check .
    ruff format --check .
    python3 -m compileall -q main.py control_station

Run the GUI on the robot host after checking workspace paths and hardware state. GUI startup and real-robot motion must be validated separately; syntax checks do not validate ROS graph or hardware behavior.
