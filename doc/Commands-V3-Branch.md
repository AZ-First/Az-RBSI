# Commands V3 branch

`commands_v3` uses the WPILib 2027 beta 1 Commands V3 library and the V3 `Scheduler`,
`Mechanism`, `Command`, and `Trigger` APIs. Teleop drive, Autopilot drive-to-pose,
the example flywheel, and the custom drive feedforward and wheel-radius
characterization commands use V3 coroutines. `Robot.robotPeriodic()` runs the V3
scheduler on the robot loop thread. V3 `Mechanism` has no automatic periodic hook;
`RBSIMechanism` explicitly registers its input and logging callback (including
simulation updates) with `Scheduler.addPeriodic(...)`. The separate
`VirtualSubsystem.periodicAll()` pass runs directly from `Robot.robotPeriodic()`.
Periodic callbacks should not command actuators. The disabled-mode module stop
runs from `Robot.disabledStart()` and `Robot.disabledPeriodic()`.

PathPlanner autos remain disabled on this branch. The pinned PathPlanner
library returns V2 commands and requires V2 subsystems. ChoreoLib 2027 alpha-3
also imports Commands V2, so its vendordep and `ChoreoAutoController.java` are
preserved with `.disabled` suffixes. The previous PathPlanner and Choreo
integration remains in `Commands V3 deferred` comments for later ports.
Re-enable those dependencies only when V3-compatible releases are available,
then adapt their command and mechanism interfaces and restore their tests.

The alpha Commands V3 vendordeps for YAGSL and YAMS are retained with `.disabled`
suffixes. The checked-in `src/main/deploy/swerve` files use the old JSON format,
and `swervedrive.json` selects a roboRIO `navx_spi` gyro. Restoring the YAGSL path
requires beta-compatible libraries, regenerated JSON, and a Systemcore-compatible
gyro. `SwerveType.PHOENIX6` remains the configured drive type.

`AutoType.MANUAL` is the supported setting. The WPILib `Selectable` chooser
offers a do-nothing default, the two custom drive characterization commands,
and the V3 SysId drive routines. Example flywheel SysId choices appear only in
simulation or when real flywheel hardware is explicitly selected. Drive SysId includes a one-second
zero-output settling period. SysId state and flywheel inputs remain available
in AdvantageKit logs for the characterization workflow.
The REAL robot container leaves the example flywheel disabled by default. Select
`Constants.kExampleFlywheelHardware` only after updating and checking its sample
device IDs, configuration, and limits; see `SUPPORTED-CONFIGURATIONS.md`.
Replace or extend the manual chooser options in `RobotContainer` for a
competition autonomous routine. `RBSIMechanism` implements the V3
`Mechanism` interface and retains its timed periodic callback registration.

The PathPlanner deploy files are retained for a future V3-compatible integration,
but they do not run on this branch. The general autonomous guide describes the
V2 branch; the SysId guide applies to the restored V3 routines as well.

Use the bundled WPILib Java 25 JDK to build and test:

```sh
JAVA_HOME=/path/to/wpilib/2027/jdk/25 ./gradlew clean build
```

GradleRIO configures the JVM options for Commands V3 on the robot, in simulation,
and in tests.
