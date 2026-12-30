// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.
//
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.SwerveConstants.*;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import frc.robot.Constants;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.FieldConstants;
import frc.robot.subsystems.imu.Imu;
import frc.robot.util.ConcurrentTimeInterpolatableBuffer;
import frc.robot.util.RBSIEnum.Mode;
import frc.robot.util.RBSIMechanism;
import frc.robot.util.RBSIParsing;
import frc.robot.util.TimedPose;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Drive mechanism (RBSIMechanism)
 *
 * <p>The Drive subsystem controls the individual swerve Modules and owns the odometry of the robot.
 * The odometry is updated from both the swerve modules and (optionally) the vision subsystem.
 */
public class Drive extends RBSIMechanism {
  private static final AtomicInteger nextAlertInstance = new AtomicInteger();
  private final int alertInstance = nextAlertInstance.getAndIncrement();

  // Declare Hardware
  private final Imu imu;
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR

  private final SysIdRoutine sysId;
  // Pose Buffer Declarations
  private final ConcurrentTimeInterpolatableBuffer<Pose2d> poseBuffer =
      ConcurrentTimeInterpolatableBuffer.createBuffer(DrivebaseConstants.kPoseBufferHistorySecs);
  private final ConcurrentTimeInterpolatableBuffer<Double> yawBuffer =
      ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(
          DrivebaseConstants.kPoseBufferHistorySecs);
  private final ConcurrentTimeInterpolatableBuffer<Double> yawRateBuffer =
      ConcurrentTimeInterpolatableBuffer.createDoubleBuffer(
          DrivebaseConstants.kPoseBufferHistorySecs);

  // Declare an alert
  private final Alert gyroDisconnectedAlert =
      new Alert(
          "gyroDisconnected" + alertInstance,
          "Disconnected gyro, using kinematics as fallback.",
          Level.HIGH);
  private final Alert pathPlannerStartPoseAlert =
      new Alert(
          "pathPlannerStartPose" + alertInstance,
          "PathPlanner auto start pose is outside the allowed radius.",
          Level.HIGH);
  private boolean pathPlannerStartBlocked = false;
  private PathPlannerStartAction pendingPathPlannerStartAction;
  private Pose2d pendingPathPlannerStartPose;

  enum PathPlannerStartAction {
    RESET_TO_PATH_START,
    USE_VISION_POSE,
    BLOCK_AUTO
  }

  // Commands V3 deferred: PathPlanner start-pose state
  //   private final Alert pathPlannerStartPoseAlert =
  //       new Alert("PathPlanner auto start pose is outside the allowed radius.", AlertType.ERROR);
  //   private boolean pathPlannerStartBlocked = false;
  //   private PathPlannerStartAction pendingPathPlannerStartAction;
  //   private Pose2d pendingPathPlannerStartPose;
  //
  //   enum PathPlannerStartAction {
  //     RESET_TO_PATH_START,
  //     USE_VISION_POSE,
  //     BLOCK_AUTO
  //   }
  // End deferred integration.
  // Declare odometry and pose-related variables
  // This one is package-private; used in DriveOdometry, PhoenixOdometryThread, and
  // SparkOdometryThread
  static final Lock odometryLock = new ReentrantLock();
  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator m_PoseEstimator =
      new SwerveDrivePoseEstimator(kinematics, Rotation2d.ZERO, lastModulePositions, Pose2d.ZERO);

  // Declare PID controller and siumulation physics
  private ProfiledPIDController angleController;
  private DriveSimPhysics simPhysics;
  private final Field2d field = new Field2d();

  // Pose reset gate (vision + anything latency-sensitive)
  private volatile long poseResetEpoch = 0; // monotonic counter
  private volatile double lastPoseResetTimestamp = Double.NEGATIVE_INFINITY;
  private volatile double lastAcceptedVisionReceiptTimestamp = Double.NEGATIVE_INFINITY;
  private volatile double lastAcceptedVisionMeasurementTimestamp = Double.NEGATIVE_INFINITY;

  // Pose Regimes (ENABLED, DISABLED_COAST, DISABLE_STATIONARY)
  private boolean lastEnabled = false;
  private double disabledCoastUntilTs = Double.NEGATIVE_INFINITY;
  private double disabledCoastStartTs = Double.NEGATIVE_INFINITY;
  private final double[] lastWheelDistM = new double[4];
  private boolean haveLastWheelDist = false;
  private int stationaryLoops = 0;

  // Related to vision injection of pose
  private boolean disabledVisionInitialized = false;
  private Pose2d lastDisabledVisionPose = new Pose2d();
  private double lastDisabledVisionTs = Double.NaN;
  private final LatestSampleQueue<TimedPose> pendingVisionMeasurements =
      new LatestSampleQueue<>(16);
  private long droppedVisionMeasurements = 0;

  /** Constructor */
  public Drive(Imu imu) {
    this.imu = imu;

    // Define the Angle Controller
    angleController =
        new ProfiledPIDController(
            DrivebaseConstants.kSpinP,
            DrivebaseConstants.kSpinI,
            DrivebaseConstants.kSpinD,
            new TrapezoidProfile.Constraints(
                getMaxAngularSpeedRadPerSec(), getMaxAngularAccelRadPerSecPerSec()));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Commands V3 deferred: Choreo heading controller
    //     m_pathThetaController.enableContinuousInput(-Math.PI, Math.PI);
    // End deferred integration.
    // If REAL (i.e., NOT simulation), parse out the module types
    if (Constants.getMode() == Mode.REAL) {

      // Case out the swerve types because Az-RBSI supports a lot
      switch (Constants.getSwerveType()) {
        case PHOENIX6:
          // This one is easy because it's all CTRE all the time
          for (int i = 0; i < 4; i++) {
            modules[i] = new Module(new ModuleIOTalonFX(i), i);
          }
          break;

        case YAGSL:
          // Then parse the module(s)
          Byte modType = RBSIParsing.parseModuleType();
          for (int i = 0; i < 4; i++) {
            switch (modType) {
              case 0b00000000: // ALL-CTRE
                if (kImuType.equals("navx") || kImuType.equals("navx_spi")) {
                  modules[i] = new Module(new ModuleIOTalonFX(i), i);
                } else {
                  throw new RuntimeException(
                      "For an all-CTRE drive base, use Phoenix Tuner X Swerve Generator instead of YAGSL!");
                }
                break;
              case 0b00010000: // Blended Talon Drive / NEO Steer
                modules[i] = new Module(new ModuleIOBlended(i), i);
                break;
              case 0b01010000: // NEO motors + CANcoder
                modules[i] = new Module(new ModuleIOSparkCANcoder(i), i);
                break;
              case 0b01010100: // NEO motors + analog encoder
                modules[i] = new Module(new ModuleIOSpark(i), i);
                break;
              default:
                throw new RuntimeException("Invalid swerve module combination");
            }
          }
          break;

        default:
          throw new RuntimeException("Invalid Swerve Drive Type");
      }

      // Start odometry thread (for the real robot)
      PhoenixOdometryThread.getInstance().start();
      SparkOdometryThread.getInstance().start();

    } else {

      // If SIM, just order up some SIM modules!
      for (int i = 0; i < 4; i++) {
        modules[i] = new Module(new ModuleIOSim(), i);
      }

      // Load the physics simulator
      simPhysics =
          new DriveSimPhysics(
              kinematics,
              RobotConstants.kMomentOfInertiaKgMetersSq, // kg m^2
              RobotConstants.kMaxWheelTorqueNm); // Nm
    }

    // Usage reporting for swerve template
    HAL.reportUsage("RobotDrive", "Swerve_AdvantageKit");

    // Commands V3 deferred: PathPlanner AutoBuilder
    //     // Configure Autonomous Path Building for PathPlanner based on `AutoType`
    //     switch (Constants.getAutoType()) {
    //       case PATHPLANNER:
    //         try {
    //           // Configure AutoBuilder for PathPlanner
    //           AutoBuilder.configure(
    //               this::getPose,
    //               this::resetPoseFromPathPlanner,
    //               this::getChassisVelocities,
    //               (speeds, feedforwards) -> runVelocity(speeds),
    //               new PPHolonomicDriveController(
    //                   new PIDConstants(
    //                       DrivebaseConstants.kStrafeP,
    //                       DrivebaseConstants.kStrafeI,
    //                       DrivebaseConstants.kStrafeD),
    //                   new PIDConstants(
    //                       DrivebaseConstants.kSpinP,
    //                       DrivebaseConstants.kSpinI,
    //                       DrivebaseConstants.kSpinD)),
    //               AutoConstants.kPathPlannerConfig,
    //               () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
    //               this);
    //         } catch (Exception e) {
    //           DriverStationErrors.reportError(
    //               "Failed to load PathPlanner config and configure AutoBuilder",
    // e.getStackTrace());
    //         }
    //         Pathfinding.setPathfinder(new LocalADStarAK());
    //         PathPlannerLogging.setLogActivePathCallback(
    //             (activePath) -> {
    //               Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
    //             });
    //         PathPlannerLogging.setLogTargetPoseCallback(
    //             (targetPose) -> {
    //               Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
    //             });
    //         break;
    //
    //       case CHOREO:
    //         // Choreo autos are configured in RobotContainer through AutoFactory.
    //         break;
    //
    //       case MANUAL:
    //         // Nothing to be done for MANUAL; may just use AutoPilot
    //         break;
    //       default:
    //     }
    //
    // End deferred integration.

    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                SysIdRoutine.Config.DEFAULT_RAMP_RATE,
                SysIdRoutine.Config.DEFAULT_STEP_VOLTAGE,
                SysIdRoutine.Config.DEFAULT_TIMEOUT,
                state -> {
                  Logger.recordOutput("SysIdTestState", state.toString());
                  Logger.recordOutput("Drive/SysIdState", state.toString());
                }),
            new SysIdRoutine.SysIdMechanism(
                voltage -> runCharacterization(voltage.in(Volts)), null, this, "Drive"));
  }

  /************************************************************************* */
  /** Called by the callback that RBSIMechanism registers with the command scheduler. */
  @Override
  public void rbsiPeriodic() {
    Telemetry.log("Field", field);
    field.setRobotPose(m_PoseEstimator.getEstimatedPosition());
  }

  /**
   * Simulation Periodic Method
   *
   * <p>This function runs only for simulation, but does similar processing to the REAL periodic
   * function. Instead of reading back what the modules actually say, use physics to predict where
   * the module would have gone.
   */
  @Override
  public void simulationPeriodic() {

    // IMPORTANT: do not run sim physics during REPLAY
    if (Constants.getMode() != Mode.SIM) {
      return;
    }

    final double dt = Constants.kLoopPeriodSecs;

    // Advance module wheel physics
    for (int i = 0; i < modules.length; i++) {
      modules[i].simulationPeriodic();
    }

    // Get module states from modules (ok to allocate; can be cached later if desired)
    final SwerveModuleVelocity[] moduleStates = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      moduleStates[i] = modules[i].getState();
    }

    // Update SIM physics (linear & angular motion of the robot)
    simPhysics.update(moduleStates, dt);

    // Feed the simulated IMU from authoritative physics
    final double yawRad = simPhysics.getYaw().getRadians();
    final double omegaRadPerSec = simPhysics.getOmegaRadPerSec();

    final double ax = simPhysics.getLinearAccel().getX();
    final double ay = simPhysics.getLinearAccel().getY();

    imu.simulationSetYawRad(yawRad);
    imu.simulationSetOmegaRadPerSec(omegaRadPerSec);
    imu.simulationSetLinearAccelMps2(ax, ay, 0.0);

    // Logging ONLY for physics (NOT estimator)
    Logger.recordOutput("Sim/Pose", simPhysics.getPose());
    Logger.recordOutput("Sim/YawRad", yawRad);
    Logger.recordOutput("Sim/OmegaRadPerSec", omegaRadPerSec);
    Logger.recordOutput("Sim/LinearAccelXY_mps2", new double[] {ax, ay});
  }

  /************************************************************************* */
  /** Drive Base Action Functions ****************************************** */

  /**
   * Sets the swerve drive motors to brake/coast mode.
   *
   * @param brake True to set motors to brake mode, false for coast.
   */
  public void setMotorBrake(boolean brake) {
    for (Module swerveModule : modules) {
      swerveModule.setBrakeMode(brake);
    }
  }

  /** Stop the drive. */
  public void stop() {
    runVelocity(new ChassisVelocities());
  }

  /** Stops every module during the robot's disabled lifecycle. */
  public void stopForDisable() {
    for (Module module : modules) {
      module.stop();
    }
    Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
    Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Translation2d[] moduleTranslations = getModuleTranslations();
    Rotation2d[] headings = new Rotation2d[moduleTranslations.length];
    for (int i = 0; i < moduleTranslations.length; i++) {
      headings[i] = moduleTranslations[i].getAngle().orElse(Rotation2d.ZERO);
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisVelocities speeds) {
    // Commands V3 deferred: PathPlanner blocked-start safety gate
    //     if (pathPlannerStartBlocked && RobotState.isAutonomousEnabled()) {
    //       for (Module module : modules) {
    //         module.stop();
    //       }
    //       Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
    //       Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
    //       return;
    //     }
    // End deferred integration.
    // Calculate module setpoints
    ChassisVelocities discreteSpeeds = speeds.discretize(Constants.kLoopPeriodSecs);
    SwerveModuleVelocity[] setpointStates = kinematics.toSwerveModuleVelocities(discreteSpeeds);
    setpointStates =
        SwerveDriveKinematics.desaturateWheelVelocities(
            setpointStates, getMaxLinearSpeedMetersPerSec());

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < modules.length; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /**
   * Runs the drive in a straight line with the specified drive output
   *
   * @param output Specified drive output for characterization
   */
  public void runCharacterization(double output) {
    for (Module module : modules) {
      module.runCharacterization(output);
    }
  }

  /**
   * Reset the heading for the ProfiledPIDController
   *
   * <p>Call this when: (A) robot is disabled, (B) gyro is zeroed, (C) autonomous starts
   */
  public void resetHeadingController() {
    angleController.reset(getHeading().getRadians());
  }

  /**
   * Update the Disabled Coast State
   *
   * <p>The purpose of this function is to determine the coasting state of the robot on the ENABLE
   * -> DISABLE edge. While the robot coasts to a stop, the wheel odometry will continue to
   * integrate with usual vision input. Once the robot stops moving (within tolerance), the vision
   * injection to the Pose will take over.
   *
   * @param enabledNow Are we enabled now?
   * @param disabledNow Are we disabled now?
   * @param now When is now?
   * @param yawRateRadPerSec Current drivebase rotation rate
   * @param odomPositions List of module odometry positions
   */
  public void updateDisabledCoastState(
      boolean enabledNow,
      boolean disabledNow,
      double now,
      double yawRateRadPerSec,
      SwerveModulePosition[] odomPositions) {

    // Don’t end coast “instantly” right after disable edge
    final boolean pastMin =
        (now - disabledCoastStartTs) >= DrivebaseConstants.kDisabledCoastMinSeconds;

    // Detect ENABLED -> DISABLED edge -- set `disabledCoastUntilTs` when COAST-phase ends
    if (lastEnabled && !enabledNow) {
      disabledCoastStartTs = now;
      disabledCoastUntilTs = now + DrivebaseConstants.kDisabledCoastSeconds;

      stationaryLoops = 0;
      haveLastWheelDist = false; // reset delta baseline on transition
    }
    lastEnabled = enabledNow;

    // If not disabled, no coast.
    if (!disabledNow) {
      stationaryLoops = 0;
      haveLastWheelDist = false;
      return;
    }

    // If coast already expired, nothing to do.
    if (now >= disabledCoastUntilTs) {
      return;
    }

    // Need odometry positions to detect motion
    if (odomPositions == null || odomPositions.length < modules.length) {
      return;
    }

    // Compute max wheel delta this loop. The first sample after a reset only establishes the
    // baseline and should not count as stationary.
    double maxDelta = 0.0;
    boolean hadLastWheelDist = haveLastWheelDist;
    if (haveLastWheelDist) {
      for (int i = 0; i < modules.length; i++) {
        double dist = odomPositions[i].distance;
        double d = Math.abs(dist - lastWheelDistM[i]);
        if (d > maxDelta) maxDelta = d;
      }
    }

    // Update baseline for next loop
    for (int i = 0; i < modules.length; i++) {
      lastWheelDistM[i] = odomPositions[i].distance;
    }
    haveLastWheelDist = true;

    // Stationary test (must have baseline)
    if (hadLastWheelDist
        && maxDelta <= DrivebaseConstants.kStationaryMaxWheelDeltaM
        && Math.abs(yawRateRadPerSec) <= DrivebaseConstants.kStationaryMaxYawRateRadPerSec) {
      stationaryLoops++;
    } else {
      stationaryLoops = 0;
    }

    // End coast early if stationary long enough
    if (pastMin && stationaryLoops >= DrivebaseConstants.kStationaryLoopsToEndCoast) {
      disabledCoastUntilTs = now; // expires immediately
    }

    // Debug logs (optional)
    Logger.recordOutput("Odometry/Coast/active", isDisabledCoast(now));
    Logger.recordOutput("Odometry/Coast/untilTs", disabledCoastUntilTs);
    Logger.recordOutput("Odometry/Coast/stationaryLoops", stationaryLoops);
    Logger.recordOutput("Odometry/Coast/maxWheelDeltaM", maxDelta);
    Logger.recordOutput("Odometry/Coast/yawRateRadPerSec", yawRateRadPerSec);
  }

  /************************************************************************* */
  /** Returns a drive quasistatic test after a short zero-output settling period. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return runRepeatedly(() -> runCharacterization(0.0))
        .named("Drive SysId settle")
        .withTimeout(Seconds.of(DrivebaseConstants.kSysIdPreRunStopSecs))
        .andThen(sysId.quasistatic(direction))
        .named("Drive SysId " + sysIdDirectionLabel(direction) + " Quasistatic");
  }

  /** Returns a drive dynamic test after a short zero-output settling period. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return runRepeatedly(() -> runCharacterization(0.0))
        .named("Drive SysId settle")
        .withTimeout(Seconds.of(DrivebaseConstants.kSysIdPreRunStopSecs))
        .andThen(sysId.dynamic(direction))
        .named("Drive SysId " + sysIdDirectionLabel(direction) + " Dynamic");
  }

  private static String sysIdDirectionLabel(SysIdRoutine.Direction direction) {
    return direction == SysIdRoutine.Direction.FORWARD ? "Forward" : "Reverse";
  }

  /** Getter Functions ***************************************************** */

  /** Returns the module array */
  public Module[] getModules() {
    return modules;
  }

  /** Return the profiled PID angle controller. */
  public ProfiledPIDController getAngleController() {
    return angleController;
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleStates() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Positions")
  SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleStates());
  }

  /**
   * Returns the current odometry pose.
   *
   * <p>If the code is running as pure simulation (i.e., not REPLAY of a log), return the simulated
   * physics pose. Otherwise, return the pose from the pose estimator.
   */
  public Pose2d getPose() {
    if (Constants.isPureSim()) {
      return simPhysics.getPose();
    }
    return m_PoseEstimator.getEstimatedPosition();
  }

  /** Returns the field-aligned heading from the pose estimator. */
  @AutoLogOutput(key = "Odometry/Yaw")
  public Rotation2d getHeading() {
    if (Constants.isPureSim()) {
      return simPhysics.getYaw();
    }
    return m_PoseEstimator.getEstimatedPosition().getRotation();
  }

  /** Returns the physical gyro reading used as the estimator's sensor reference. */
  private Rotation2d getRawGyroHeading() {
    if (Constants.isPureSim()) {
      return simPhysics.getYaw();
    }
    return imu.getYaw();
  }

  /**
   * Returns the measured chassis speeds of the modules in FIELD coordinates.
   *
   * <p>+X = field forward +Y = field left CCW+ = counterclockwise
   */
  @AutoLogOutput(key = "SwerveChassisVelocities/FieldMeasured")
  public ChassisVelocities getFieldRelativeSpeeds() {
    // Robot-relative measured speeds from modules
    ChassisVelocities robotRelative = getChassisVelocities();
    // Convert to field-relative using authoritative yaw
    return robotRelative.toFieldRelative(getHeading());
  }

  /**
   * Returns the FIELD-relative linear velocity of the robot's center.
   *
   * <p>+X = field forward +Y = field left
   */
  @AutoLogOutput(key = "Drive/FieldLinearVelocity")
  public Translation2d getFieldLinearVelocity() {
    ChassisVelocities fieldSpeeds = getFieldRelativeSpeeds();
    return new Translation2d(fieldSpeeds.vx, fieldSpeeds.vy);
  }

  /** Returns interpolated odometry pose at a given timestamp. */
  public Optional<Pose2d> getPoseAtTime(double timestampSeconds) {
    return poseBuffer.getSample(timestampSeconds);
  }

  /** Returns the oldest timestamp in the current pose buffer. */
  public double getPoseBufferOldestTime() {
    return poseBuffer.getOldestTimestamp().orElse(Double.NaN);
  }

  /** Returns the newest timestamp in the current pose buffer. */
  public double getPoseBufferNewestTime() {
    return poseBuffer.getNewestTimestamp().orElse(Double.NaN);
  }

  /**
   * Max abs yaw rate over [t0, t1] using buffered yaw-rate history
   *
   * @param t0 Interval start
   * @param t1 interval end
   * @return Maximum yaw rate
   */
  public OptionalDouble getMaxAbsYawRateRadPerSec(double t0, double t1) {
    // If end before start, return empty
    if (t1 < t0) return OptionalDouble.empty();

    // Get the subset of entries from the buffer
    var sub = yawRateBuffer.getSamplesInRange(t0, true, t1, true);
    if (sub.isEmpty()) return OptionalDouble.empty();

    double maxAbs = 0.0;
    for (double value : sub.values()) {
      maxAbs = Math.max(maxAbs, Math.abs(value));
    }
    return OptionalDouble.of(maxAbs);
  }

  /** Get the last EPOCH of a pose reset */
  public long getPoseResetEpoch() {
    return poseResetEpoch;
  }

  /** Get the last TIMESTAMP of a pose reset */
  public double getLastPoseResetTimestamp() {
    return lastPoseResetTimestamp;
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return DrivebaseConstants.kMaxLinearSpeedMetersPerSec;
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / kDriveBaseRadiusMeters;
  }

  /** Returns the maximum linear acceleration in meters per sec per sec. */
  public double getMaxLinearAccelMetersPerSecPerSec() {
    return DrivebaseConstants.kMaxLinearAccelMetersPerSecSq;
  }

  /** Returns the maximum angular acceleration in radians per sec per sec */
  public double getMaxAngularAccelRadPerSecPerSec() {
    return getMaxLinearAccelMetersPerSecPerSec() / kDriveBaseRadiusMeters;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
      new Translation2d(kFLXPosMeters, kFLYPosMeters),
      new Translation2d(kFRXPosMeters, kFRYPosMeters),
      new Translation2d(kBLXPosMeters, kBLYPosMeters),
      new Translation2d(kBRXPosMeters, kBRYPosMeters)
    };
  }

  /** Returns whether the robot is currently in the DISABLED_COAST state */
  public boolean isDisabledCoast() {
    return isDisabledCoast(Timer.getTimestamp());
  }

  /** Returns whether the robot was in the DISABLED_COAST state at time `timestamp` */
  public boolean isDisabledCoast(double timestamp) {
    return RobotState.isDisabled() && (timestamp < disabledCoastUntilTs);
  }

  /** Returns the disabledCoastStartTs variable */
  public double getDisabledCoastStartTs() {
    return disabledCoastStartTs;
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[modules.length];
    for (int i = 0; i < modules.length; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the average velocity of the modules in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (Module module : modules) {
      output += module.getFFCharacterizationVelocity();
    }
    return output / modules.length;
  }

  /************************************************************************* */
  /* Setter Functions ****************************************************** */

  /**
   * Resets the current odometry pose
   *
   * @param pose The specified pose to which to reset the pose estimator
   */
  public void resetPose(Pose2d pose) {
    final double now = Timer.getTimestamp();
    if (Constants.isPureSim()) {
      simPhysics.reset(pose);
    }
    m_PoseEstimator.resetPosition(getRawGyroHeading(), getModulePositions(), pose);
    lastAcceptedVisionReceiptTimestamp = Double.NEGATIVE_INFINITY;
    markPoseReset(now);
    poseBufferAddSample(now, pose);
  }

  // Commands V3 deferred: PathPlanner pose-start preflight and reset
  //   /** Validates PathPlanner's starting pose and returns whether autonomous may run. */
  //   public boolean validatePathPlannerAutoStart(Pose2d pathStartPose) {
  //     pendingPathPlannerStartAction = evaluatePathPlannerStart(pathStartPose);
  //     pendingPathPlannerStartPose = pathStartPose;
  //     return pendingPathPlannerStartAction != PathPlannerStartAction.BLOCK_AUTO;
  //   }
  //
  //   private PathPlannerStartAction evaluatePathPlannerStart(Pose2d pathStartPose) {
  //     final double now = TimeUtil.now();
  //     final double visionAge = now - lastAcceptedVisionReceiptTimestamp;
  //     final boolean hasRecentVision =
  //         Double.isFinite(visionAge)
  //             && visionAge >= 0.0
  //             && visionAge <= DrivebaseConstants.kPathPlannerVisionFreshnessSec;
  //     final Pose2d currentPose = getPose();
  //     final double startDistanceMeters =
  //         currentPose.getTranslation().getDistance(pathStartPose.getTranslation());
  //     final PathPlannerStartAction action =
  //         determinePathPlannerStartAction(
  //             currentPose,
  //             pathStartPose,
  //             hasRecentVision,
  //             DrivebaseConstants.kPathPlannerStartToleranceMeters);
  //
  //     pathPlannerStartBlocked = action == PathPlannerStartAction.BLOCK_AUTO;
  //     pathPlannerStartPoseAlert.setText(
  //         String.format(
  //             "PathPlanner auto blocked: robot is %.2f m from the requested start (limit %.2f
  // m).",
  //             startDistanceMeters, DrivebaseConstants.kPathPlannerStartToleranceMeters));
  //     pathPlannerStartPoseAlert.set(pathPlannerStartBlocked);
  //
  //     Logger.recordOutput("Auto/NominalStartingPose", pathStartPose);
  //     Logger.recordOutput("Auto/PoseBeforeResetDecision", currentPose);
  //     Logger.recordOutput("Auto/VisionMeasurementAgeSec", visionAge);
  //     Logger.recordOutput(
  //         "Auto/LastVisionMeasurementTimestamp", lastAcceptedVisionMeasurementTimestamp);
  //     Logger.recordOutput("Auto/StartPoseDistanceMeters", startDistanceMeters);
  //     Logger.recordOutput("Auto/StartPoseAction", action.toString());
  //     Logger.recordOutput("Auto/StartPoseBlocked", pathPlannerStartBlocked);
  //     Logger.recordOutput(
  //         "Auto/PoseResetSkippedForVision", action == PathPlannerStartAction.USE_VISION_POSE);
  //
  //     return action;
  //   }
  //
  //   static PathPlannerStartAction determinePathPlannerStartAction(
  //       Pose2d currentPose, Pose2d pathStartPose, boolean hasRecentVision, double
  // toleranceMeters) {
  //     boolean estimatorUninitialized = currentPose.getTranslation().getNorm() <= 1e-6;
  //     if (!hasRecentVision || estimatorUninitialized) {
  //       return PathPlannerStartAction.RESET_TO_PATH_START;
  //     }
  //
  //     double distance = currentPose.getTranslation().getDistance(pathStartPose.getTranslation());
  //     return Double.isFinite(distance) && distance <= toleranceMeters
  //         ? PathPlannerStartAction.USE_VISION_POSE
  //         : PathPlannerStartAction.BLOCK_AUTO;
  //   }
  //
  //   /** Applies PathPlanner's starting-pose policy from AutoBuilder's reset callback. */
  //   private void resetPoseFromPathPlanner(Pose2d pose) {
  //     PathPlannerStartAction action;
  //     boolean usingPreflightDecision =
  //         pendingPathPlannerStartAction != null
  //             && pendingPathPlannerStartPose != null
  //             && pendingPathPlannerStartPose.getTranslation().getDistance(pose.getTranslation())
  //                 <= 1e-6
  //             && Math.abs(
  //                     pendingPathPlannerStartPose
  //                         .getRotation()
  //                         .minus(pose.getRotation())
  //                         .getRadians())
  //                 <= 1e-6;
  //
  //     if (usingPreflightDecision) {
  //       action = pendingPathPlannerStartAction;
  //     } else {
  //       action = evaluatePathPlannerStart(pose);
  //     }
  //     pendingPathPlannerStartAction = null;
  //     pendingPathPlannerStartPose = null;
  //
  //     boolean resetSuppressed = action != PathPlannerStartAction.RESET_TO_PATH_START;
  //     Logger.recordOutput("Auto/PathPlannerResetUsedPreflightDecision", usingPreflightDecision);
  //     Logger.recordOutput("Auto/PathPlannerResetSuppressed", resetSuppressed);
  //
  //     if (!resetSuppressed) {
  //       resetPose(pose);
  //     }
  //   }
  // End deferred integration.
  /** Sets the field heading to face from the alliance wall into the field. */
  public void zeroHeadingForAlliance() {
    setFieldHeading(
        FieldConstants.driverForwardHeading(MatchState.getAlliance().orElse(Alliance.BLUE)));
  }

  /** Sets the field heading to +X, toward the blue alliance wall. */
  public void zeroHeading() {
    setFieldHeading(Rotation2d.ZERO);
  }

  private void setFieldHeading(Rotation2d heading) {
    resetPose(new Pose2d(getPose().getTranslation(), heading));
    resetHeadingController();
  }

  /**
   * Adds a vision measurement safely into the PoseEstimator
   *
   * @param measurement The pose @ timestamp to add to the pose estimator
   */
  // Called by Vision via consumer.accept(TimedPose). Odometry applies queued measurements while it
  // already owns the estimator lock.
  public void addVisionMeasurement(TimedPose meas) {
    if (pendingVisionMeasurements.offerLatest(meas)) {
      droppedVisionMeasurements++;
    }
  }

  /** Applies a bounded number of queued vision measurements. Caller must own odometryLock. */
  int applyQueuedVisionMeasurements(int maxMeasurements) {
    int processed = 0;
    while (processed < maxMeasurements) {
      TimedPose measurement = pendingVisionMeasurements.poll();
      if (measurement == null) {
        break;
      }
      applyVisionMeasurementLocked(measurement);
      processed++;
    }

    Logger.recordOutput("Vision/EstimatorQueueDepth", pendingVisionMeasurements.size());
    Logger.recordOutput("Vision/EstimatorQueueDropped", droppedVisionMeasurements);
    Logger.recordOutput("Vision/EstimatorQueueProcessed", processed);
    return processed;
  }

  private void applyVisionMeasurementLocked(TimedPose meas) {
    final double t = meas.timestampSeconds();
    final Pose2d vision = meas.pose();

    if (!RobotState.isDisabled()) {
      disabledVisionInitialized = false;
      lastDisabledVisionTs = Double.NaN;
      m_PoseEstimator.addVisionMeasurement(vision, t, meas.stdDevs());
      markVisionMeasurementAccepted(t);
      return;
    }

    final boolean coast = isDisabledCoast(t);
    if (coast) {
      final double coastAge = t - getDisabledCoastStartTs();
      if (coastAge >= 0.0 && coastAge < DrivebaseConstants.kDisabledVisionIgnoreAfterDisableSec) {
        return;
      }
    }

    final double alpha =
        coast
            ? Math.min(
                DrivebaseConstants.kDisabledVisionBlendAlpha,
                DrivebaseConstants.kDisabledVisionCoastBlendAlpha)
            : DrivebaseConstants.kDisabledVisionBlendAlpha;
    final boolean stale =
        Double.isFinite(lastDisabledVisionTs)
            && (t - lastDisabledVisionTs) > DrivebaseConstants.kDisabledVisionStale;

    if (coast) {
      disabledVisionInitialized = false;
    }

    if (!disabledVisionInitialized && !coast) {
      disabledVisionInitialized = true;
      lastDisabledVisionPose = vision;
      lastDisabledVisionTs = t;

      m_PoseEstimator.resetPosition(getRawGyroHeading(), getModulePositions(), vision);
      markPoseReset(t);
      poseBufferAddSample(t, vision);
      markVisionMeasurementAccepted(t);

      Logger.recordOutput("Vision/DisabledInitSnap", true);
      Logger.recordOutput("Vision/DisabledReject", false);
      Logger.recordOutput("Vision/DisabledBlendAlphaUsed", alpha);
      return;
    }
    Logger.recordOutput("Vision/DisabledInitSnap", false);

    final Pose2d gateRef = Double.isFinite(lastDisabledVisionTs) ? lastDisabledVisionPose : vision;
    final double deltaTranslation = gateRef.getTranslation().getDistance(vision.getTranslation());
    final double deltaRotation =
        Math.abs(gateRef.getRotation().minus(vision.getRotation()).getRadians());

    if (!stale
        && (deltaTranslation > DrivebaseConstants.kDisabledVisionMaxJumpM
            || deltaRotation > DrivebaseConstants.kDisabledVisionMaxJumpRad)) {
      Logger.recordOutput("Vision/DisabledReject", true);
      Logger.recordOutput("Vision/DisabledBlendAlphaUsed", alpha);
      return;
    }
    Logger.recordOutput("Vision/DisabledReject", false);

    lastDisabledVisionPose = vision;
    lastDisabledVisionTs = t;

    // Preserve estimator history after the one initialization snap so delayed measurements remain
    // meaningful and Vision does not have to reset its smoothing gate on every frame.
    m_PoseEstimator.addVisionMeasurement(vision, t, meas.stdDevs());
    final Pose2d fusedPose = m_PoseEstimator.getEstimatedPosition();
    poseBufferAddSample(t, fusedPose);
    markVisionMeasurementAccepted(t);

    Logger.recordOutput("Vision/DisabledBlendedPose", fusedPose);
    Logger.recordOutput("Vision/DisabledBlendAlphaUsed", 0.0);
  }

  private void markVisionMeasurementAccepted(double measurementTimestamp) {
    lastAcceptedVisionMeasurementTimestamp = measurementTimestamp;
    lastAcceptedVisionReceiptTimestamp = Timer.getTimestamp();
  }

  /**
   * Sets the EPOCH and TIMESTAMP for a pose reset
   *
   * @param fpgaNow The FPGA timestamp of the pose reset
   */
  private void markPoseReset(double fpgaNow) {
    lastPoseResetTimestamp = fpgaNow;
    poseResetEpoch++;
    Logger.recordOutput("Drive/PoseResetEpoch", poseResetEpoch);
    Logger.recordOutput("Drive/PoseResetTimestamp", lastPoseResetTimestamp);
  }

  /************************************************************************* */
  /**
   * DriveOdometry Helpers (package-private)
   *
   * <p>The pose estimator and pose buffers are owned by Drive, but DriveOdometry needs access to
   * them in order to update and process the odometry. These functions are the appropriate
   * pass-throughs to allow this functionality.
   */

  /** Update the pose estimator at a timestamp */
  void poseEstimatorUpdateWithTime(double t, Rotation2d yaw, SwerveModulePosition[] positions) {
    m_PoseEstimator.updateWithTime(t, yaw, positions);
  }

  /** Add a sample to the pose buffer */
  void poseBufferAddSample(double t, Pose2d pose) {
    poseBuffer.addSample(t, pose);
  }

  /** Yaw buffer helper */
  double yawBufferSampleOr(double t, double fallbackYawRad) {
    return yawBuffer.getSample(t).orElse(fallbackYawRad);
  }

  /** Yaw buffer helper */
  void yawBuffersAddSample(double t, double yawRad, double yawRateRadPerSec) {
    yawBuffer.addSample(t, yawRad);
    yawRateBuffer.addSample(t, yawRateRadPerSec);
  }

  /** Yaw buffer helper */
  void yawBuffersFillFromQueue(double[] yawTs, double[] yawPosRad) {
    for (int k = 0; k < yawTs.length; k++) {
      yawBuffer.addSample(yawTs[k], yawPosRad[k]);
      if (k > 0) {
        double dt = yawTs[k] - yawTs[k - 1];
        if (dt > 1e-6) {
          yawRateBuffer.addSample(yawTs[k], yawRateRadPerSec(yawPosRad[k - 1], yawPosRad[k], dt));
        }
      }
    }
  }

  /** Yaw buffer helper */
  void yawBuffersAddSampleIndexAligned(double t, double[] yawTs, double[] yawPos, int i) {
    yawBuffer.addSample(t, yawPos[i]);
    if (i > 0) {
      double dt = yawTs[i] - yawTs[i - 1];
      if (dt > 1e-6) {
        yawRateBuffer.addSample(t, yawRateRadPerSec(yawPos[i - 1], yawPos[i], dt));
      }
    }
  }

  static double yawRateRadPerSec(double previousYawRad, double currentYawRad, double dtSec) {
    if (dtSec <= 1e-6) return 0.0;
    return MathUtil.angleModulus(currentYawRad - previousYawRad) / dtSec;
  }

  /** Set the gyroDisconnectedAlert */
  void setGyroDisconnectedAlert(boolean disconnected) {
    gyroDisconnectedAlert.set(disconnected);
  }

  /************************************************************************* */
  /** Simulation Getter Functions (from simPhysics) */
  public Pose2d getSimPose() {
    return simPhysics.getPose();
  }

  public double getSimYawRad() {
    return simPhysics.getYaw().getRadians();
  }

  public double getSimYawRateRadPerSec() {
    return simPhysics.getOmegaRadPerSec();
  }

  /************************************************************************* */
  /** CHOREO SECTION ******************************************************* */

  /** Choreo: Reset odometry */
  public void resetOdometry(Pose2d pose) {
    resetPose(pose);
  }

  // Commands V3 deferred: Choreo PID controllers
  //   // Choreo Controller Values
  //   private final PIDController m_pathXController =
  //       new PIDController(
  //           AutoConstants.kChoreoDrivePID.kP,
  //           AutoConstants.kChoreoDrivePID.kI,
  //           AutoConstants.kChoreoDrivePID.kD);
  //   private final PIDController m_pathYController =
  //       new PIDController(
  //           AutoConstants.kChoreoDrivePID.kP,
  //           AutoConstants.kChoreoDrivePID.kI,
  //           AutoConstants.kChoreoDrivePID.kD);
  //   private final PIDController m_pathThetaController =
  //       new PIDController(
  //           AutoConstants.kChoreoSteerPID.kP,
  //           AutoConstants.kChoreoSteerPID.kI,
  //           AutoConstants.kChoreoSteerPID.kD);
  // End deferred integration.
  // TODO(2027): Re-enable these Choreo trajectory followers when ChoreoLib supports 2027 WPILib.
  // public void choreoController(Pose2d pose, SwerveSample sample) {
  //   var targetSpeeds = sample.getChassisVelocities();
  //   targetSpeeds.vx += m_pathXController.calculate(pose.getX(), sample.x);
  //   targetSpeeds.vy += m_pathYController.calculate(pose.getY(), sample.y);
  //   targetSpeeds.omega +=
  //       m_pathThetaController.calculate(pose.getRotation().getRadians(), sample.heading);
  //
  //   runVelocity(targetSpeeds.toRobotRelative(getHeading()));
  // }
  //
  // public void followTrajectory(SwerveSample sample) {
  //   Pose2d pose = getPose();
  //   ChassisVelocities fieldRelativeSpeeds =
  //       new ChassisVelocities(
  //           sample.vx + m_pathXController.calculate(pose.getX(), sample.x),
  //           sample.vy + m_pathYController.calculate(pose.getY(), sample.y),
  //           sample.omega
  //               + m_pathThetaController.calculate(pose.getRotation().getRadians(),
  // sample.heading));
  //   runVelocity(fieldRelativeSpeeds.toRobotRelative(pose.getRotation()));
  // }
}
