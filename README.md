# BCN eMotorsport Vehicle Dynamics Control

Vehicle dynamics control software developed for a BCN eMotorsport Formula Student electric car and used during the **2025 Formula Student competitions**. The repository collects five ROS 1 C++ nodes that turn driver or autonomous commands into safe per-wheel motor targets.

This system forms the **lower control layer** of the vehicle. It sits between the driver or autonomous-driving stack and the four motor inverters, providing the same torque allocation, traction, power, regenerative-braking, and safety functions in both manual driving and autonomous mode:

- **Torque Vectoring** generates the baseline longitudinal-force demand and yaw-moment correction, then allocates torque across the four wheels.
- **Traction Control** limits wheel speed and drive torque to regulate longitudinal slip.
- **Power Control** keeps battery power below its target and distributes the resulting torque correction.
- **Regenerative Control** regulates charging current during braking and distributes regenerative torque.
- **Control Master** combines the controllers' requests, applies vehicle and component safety limits, and publishes the final commands to each inverter.

This is an archival release of software developed for the car, not a standalone or production-ready ROS stack. It depends on team-specific message packages and parameter files that are not included here.

![BCN eMotorsport Formula Student car](docs/images/bcne-motorsport-car.jpg)

## System overview

The complete control-system diagram is available as [a PDF](docs/control-system-overview.pdf).

At a high level, the data flow is:

```text
driver / autonomous command + state estimation + vehicle feedback
                              |
                              v
                    torque_vectoring
                       /    |    \
                      v     v     v
       traction_control  power_control  regenerative_control
                      \     |     /
                       v    v    v
                         ctrl_master
                              |
                              v
                    four inverter commands
```

The nodes exchange `ctrl_msgs` messages and also consume vehicle data from `shrd_msgs`, `el_msgs`, `as_msgs`, and standard ROS message packages. Manual driving supplies pedal and steering inputs, while autonomous mode supplies commands from the autonomous-driving stack; both paths converge on this shared lower control layer. Most control loops run from ROS timers at configurable frequencies (100 Hz by default).

## Repository contents

Each top-level controller directory is a catkin package. In all five packages, `package.xml` declares ROS dependencies, `CMakeLists.txt` defines the C++17 build, `launch/` contains the node launch file, `src/main.cpp` starts the ROS node, and the main header/implementation pair contains the controller state and algorithm.

### `ctrl_master/`

The final arbitration and safety layer. It combines torque and velocity requests from the four lower-level controllers, handles EV/DV and AWD/RWD configurations, checks pedal plausibility, and derates commands for battery/motor/inverter temperature, inverter I²t, battery state of charge, and regenerative-speed constraints.

- `include/CtrlMaster.h` — controller interface, safety-limit bit mask, state, limits, and per-wheel command arrays.
- `include/utils/Subscribers.h` — declarations for driver/autonomous inputs, controller outputs, motor feedback, battery data, and ready-to-drive callbacks.
- `src/CtrlMaster.cpp` — target selection, safety derating, status reporting, and final inverter-command publication.
- `src/utils/Subscribers.cpp` — ROS subscriber setup and conversion of incoming messages into controller state.
- `launch/ctrl_master.launch` — ROS launch definition for the node.

### `torque_vectoring/`

The main vehicle-level controller. It filters the acceleration/braking command, computes a yaw-rate reference, applies feed-forward and feedback yaw control, determines feasible longitudinal force and yaw moment, and uses an OSQP-based allocator to obtain per-wheel torques. It also supports raw fallback allocation, EV/DV modes, brake vectoring, and ideal regenerative-braking distribution.

- `include/TorqueVectoring.h` and `src/TorqueVectoring.cpp` — main controller, yaw control, constraints, optimization, and torque publication.
- `include/utils/Subscribers.h` and `src/utils/Subscribers.cpp` — steering, pedal, autonomous-command, IMU, estimation, motor, pressure, battery, car-mode, and ready-to-drive inputs.
- `include/modules/IdealBraking.h` and `src/modules/IdealBraking.cpp` — hydraulic/electric brake blending and ideal front/rear braking calculations.
- `include/utils/lut.hh` and `src/utils/lut.cpp` — CSV loading and CasADi one- and two-dimensional lookup-table interpolation.
- `data/*.csv` — motor torque curve and precomputed yaw-rate/longitudinal-force maps indexed by speed and steering.
- `launch/tv.launch` — ROS launch definition for the node.

### `traction_control/`

Computes a desired slip ratio for each wheel, converts it into motor-speed limits, and applies PI feedback with anti-windup to request negative torque corrections when driven-wheel slip is excessive.

- `include/TractionControl.h` and `src/TractionControl.cpp` — slip target, speed limiting, torque feedback, optional feed-forward model, and ROS callbacks.
- `data/FxTable.csv`, `Fz.csv`, `slipRatio.csv`, and `stfTable.csv` — tire-model lookup data used during controller development.
- `data/create_csv.m` — MATLAB helper used to generate/export the lookup data.
- `launch/tc.launch` — ROS launch definition for the node.

### `power_control/`

Estimates battery power from voltage and current, ramps the allowed power target, and uses PI feedback with anti-windup to reduce motor torque when the power limit is approached. The correction can be distributed according to wheel loads and available front/rear torque margin.

- `include/PowerControl.h` and `src/PowerControl.cpp` — power target, PI controller, torque saturation/distribution, and ROS I/O.
- `src/PowerControl.cpp.save` — archived development copy retained from the original repository.
- `data/powerTable.csv`, `powerVector.csv`, `rpmsVector.csv`, `trqTable.csv`, and `trqVector.csv` — motor power/torque lookup grids.
- `launch/pc.launch` — ROS launch definition for the node.

### `regenerative_control/`

Limits battery charging current during regenerative braking. It builds a speed-dependent current target, uses PI feedback with anti-windup, and distributes the resulting regenerative torque across the available motors.

- `include/RegenerativeControl.h` and `src/RegenerativeControl.cpp` — current target, current controller, regenerative-torque distribution, and ROS I/O.
- `data/intensity_controller/` — motor power and torque grids used by the current controller.
- `data/slip_controller/` — longitudinal tire-force, vertical-load, stiffness, and slip-ratio lookup vectors from controller development.
- `launch/rb.launch` — ROS launch definition for the node.

Machine-specific `.vscode/` settings were omitted from the public-facing tree because they only contained local absolute paths. They remain visible in the preserved historical commits.

## Selected results

### Regenerative braking

Measured regenerative-braking response and charging-current control:

![Regenerative braking performance](docs/images/regenerative-braking-performance.png)

### Torque vectoring

Yaw-moment demand (YMD) comparison with torque vectoring enabled and disabled:

![Torque vectoring on versus off](docs/images/torque-vectoring-on-vs-off.jpeg)

### Power control

Measured behavior of the battery power-limiting controller:

![Power control performance](docs/images/power-control-performance.png)

## Building

The code targets **ROS 1/catkin** and **C++17**. A compatible catkin workspace must also provide:

- the team-specific `ctrl_msgs`, `shrd_msgs`, `el_msgs`, and `as_msgs` packages;
- `roscpp`, `rospy`, `std_msgs`, `sensor_msgs`, and `roslib` as required by each package;
- Eigen3 and CasADi;
- `osqp-cpp` for `torque_vectoring` (the original CMake file expects it at `$HOME/osqp-cpp`);
- the original `/CTRL/...` ROS parameters and the rest of the vehicle interface.

With those dependencies available, place or clone this repository's five package directories under a catkin workspace's `src/` directory, then run `catkin_make` (or your workspace's equivalent build command) from the workspace root.

The repository cannot be built in isolation because the custom message definitions and complete vehicle configuration are not part of this archive.

## History

The five controllers originally lived in separate Git repositories. Their active development histories were merged into this monorepo without squashing:

- `ctrl_master`: `master`
- `power_control`: `master`
- `regenerative_control`: `master`
- `torque_vectoring`: `dev/solver`
- `traction_control`: `master`

Use `git log --graph --all` to inspect the preserved ancestry. The import commits only place each history under its current top-level directory; original commits still show their original repository-relative paths.

## Acknowledgements

Developed as part of the BCN eMotorsport Formula Student project. The code and results are published as an engineering archive of the vehicle dynamics control work.

## License

No open-source license has been selected yet. Until a license file is added, copyright remains with the respective authors and the code should be treated as **all rights reserved**.
