# wolf_controller_core

Only one `ControllerCore` may exist in a process. A second construction fails
before it can overwrite retained process-wide robot/configuration storage;
destruction releases the lease for later reconfiguration. Multiple robot
controllers require separate processes, including separate Gazebo servers.
Multiple controller managers in one simulator process are not isolated.

Whole-body locomotion algorithms for the ROS 2 Jazzy WoLF workspace.
The controller core uses the coordinated RBDL-backed WBID and state estimator.

For MPC observations, centroidal momentum uses world axes; contact forces are
rotated from their local sensor frame without adding the contact translation.
Raw external forces are stored separately so each update rotates the original
sample rather than a world-frame value. EXT contact diagnostics come from the
inverse-dynamics contact schedule rather than the WPG gait generator.

Current and requested control modes use atomic access. The ROS 2 MPC transport
also checks pending EXT requests through `getRequestedControlMode()`, so a
request waiting for all-foot contact can be canceled if its prepared references
expire before activation. Build the core, controller and WBID from the same coordinated revision to keep
their shared C++ interfaces compatible.

Each ANOMALY update selects posture DOWN before it can expose IDLE. A fresh
stand-up request after that visible IDLE transition survives the deferred
fault-exit callback; requests made during a fault cannot carry UP into recovery.
Reasserting the current state preserves any pending exit/entry callbacks.
The sustained joint-overspeed check covers all actuated limbs using the URDF
velocity limits, including configured arm joints.
For arm-equipped models the stand-up and stand-down references blend smoothly
between the current base height and the terrain-relative semantic height.
The arm profile completes the height ramp before the Cartesian task takes
authority. The stand-down posture reference advances toward the SRDF resting
posture and its vertical velocity comes from the same height ramp.

The Eigen-only regression test `test/contact_force_frames_test.cpp` checks that
contact translation has no effect and that world rotation is applied correctly.

Swing trajectories are owned through `TrajectoryInterface` pointers. Its virtual
destructor ensures the concrete trajectory and its members are destroyed when
the gait generator releases or replaces them. `test/foot_trajectory_lifetime_test.cpp` checks derived resource cleanup through
the same base-pointer ownership path. It compiles the
actual trajectory sources in isolation; the full controller gate also exercises
the installed libraries. Build `wpg` and its controller consumers together.

`setJointState` takes actuated-joint vectors only, after initialization. It
validates all four vector sizes before changing the internal tails and leaves
the six floating-base coordinates unchanged. The model-backed controller regression checks this bulk API's dimensions and
state preservation separately from its live indexed-setter path.

For source development or image maintenance, configure and run the native
regressions with ament/colcon inside a prepared builder/development container:

```bash
colcon build --packages-up-to wolf_controller_core --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select wolf_controller_core
colcon test-result --verbose
```

The tests check force-frame arithmetic, trajectory ownership, process isolation
and preservation of pending state transitions. The controller
plugin owns ROS lifecycle, command arbitration and validation of update periods;
closed-loop stability and deadline measurements require simulation or hardware.

## Setup

Deploy the compiled Docker image built by
[wolf-setup](https://github.com/graiola/wolf-setup), which includes the coordinated
controller, planner and robot descriptions. Its entrypoint loads the installed
workspace; no host WoLF installation or runtime workspace build is required.
