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

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.util.FlippingUtil;
import com.revrobotics.util.StatusLogger;
import frc.robot.Constants.PowerConstants;
import frc.robot.util.RBSIEnum.Mode;
import frc.robot.util.VirtualSubsystem;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.LinkedHashSet;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
  private static final int TIMING_LOG_PERIOD_LOOPS = 5;
  private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/vendor";

  private Command m_autonomousCommand;
  private RobotContainer m_robotContainer;
  private Timer m_disabledTimer;
  private int timingLogLoops = 0;
  private final ArrayList<String> commandEvents = new ArrayList<>();
  private final LinkedHashSet<Command> activeCommands = new LinkedHashSet<>();
  private final IdentityHashMap<Command, Integer> commandIds = new IdentityHashMap<>();
  private int nextCommandId = 1;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    // Record metadata
    Logger.recordMetadata("Robot", Constants.getRobot().toString());
    Logger.recordMetadata("TuningMode", Boolean.toString(Constants.isTuningMode()));
    Logger.recordMetadata("RuntimeType", getRuntimeType().toString());
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata(
        "GitDirty",
        switch (BuildConstants.DIRTY) {
          case 0 -> "All changes committed";
          case 1 -> "Uncommitted changes";
          default -> "Unknown";
        });

    // Set up data receivers & replay source
    switch (Constants.getMode()) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        Logger.setVendorLogDirectory(VENDOR_LOG_DIRECTORY);
        Logger.enablePowerDistributionLogging(
            new PowerDistribution(
                CANPort.CAN_S0, PowerConstants.kPdmCanId, PowerConstants.kPdmType));
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    // Start capture before REV hardware creation starts status logging.
    Logger.start();
    if (Constants.getMode() == Mode.REAL) {
      StatusLogger.setLogDirectory(VENDOR_LOG_DIRECTORY);
    }
    configureCommandLogging();

    // Instantiate our RobotContainer. This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();

    // Create a timer to disable motor brake a few seconds after disable. This will let the robot
    // stop immediately when disabled, but then also let it be pushed more
    m_disabledTimer = new Timer();
  }

  // /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    final long t0 = System.nanoTime();

    // Run all virtual subsystems each time through the loop
    VirtualSubsystem.periodicAll();
    final long t2 = System.nanoTime();

    // Runs the Scheduler. This is responsible for polling buttons, adding
    // newly-scheduled commands, running already-scheduled commands, removing
    // finished or interrupted commands, and running subsystem periodic() methods.
    // This must be called from the robot's periodic block in order for anything in
    // the Command-based framework to work.
    CommandScheduler.getInstance().run();
    Logger.recordOutput(
        "Commands/Active", activeCommands.stream().map(this::commandLabel).toArray(String[]::new));
    Logger.recordOutput("Commands/Events", commandEvents.toArray(String[]::new));
    commandEvents.clear();
    final long t3 = System.nanoTime();

    if (++timingLogLoops >= TIMING_LOG_PERIOD_LOOPS) {
      timingLogLoops = 0;
      Logger.recordOutput("LogPeriodic/CodeLoop/RobotPeriodicMS", (t3 - t0) / 1e6);
      Logger.recordOutput("LogPeriodic/CodeLoop/VirtualMS", (t2 - t0) / 1e6);
      Logger.recordOutput("LogPeriodic/CodeLoop/SchedulerMS", (t3 - t2) / 1e6);
    }
  }

  private void configureCommandLogging() {
    CommandScheduler scheduler = CommandScheduler.getInstance();
    scheduler.onCommandInitialize(command -> {
      activeCommands.add(command);
      commandEvents.add("Initialize " + commandLabel(command));
    });
    scheduler.onCommandFinish(command -> {
      activeCommands.remove(command);
      commandEvents.add("Finish " + commandLabel(command));
    });
    scheduler.onCommandInterrupt((command, interruptor) -> {
      activeCommands.remove(command);
      commandEvents.add(
          "Interrupt "
              + commandLabel(command)
              + interruptor.map(value -> " by " + commandLabel(value)).orElse(""));
    });
  }

  private String commandLabel(Command command) {
    return command.getName()
        + "#"
        + commandIds.computeIfAbsent(command, ignored -> nextCommandId++);
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledStart() {
    // Set the brakes to stop robot motion
    m_robotContainer.getDrivebase().setMotorBrake(true);
    m_robotContainer.getDrivebase().resetHeadingController();
    m_disabledTimer.reset();
    m_disabledTimer.start();
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {
    // After WHEEL_LOCK_TIME has elapsed, release the drive brakes
    if (m_disabledTimer.hasElapsed(Constants.DrivebaseConstants.kWheelLockTimeSecs)) {
      m_robotContainer.getDrivebase().setMotorBrake(false);
      m_disabledTimer.stop();
    }
  }

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousStart() {

    // Just in case, cancel all running commands
    CommandScheduler.getInstance().cancelAll();
    m_robotContainer.getDrivebase().setMotorBrake(true);
    m_robotContainer.getDrivebase().resetHeadingController();

    // Do not zero the gyro here. PathPlanner and Choreo reset through Drive.resetPose(...), which
    // aligns the pose estimator to the selected auto's start while preserving the gyro reference.
    m_autonomousCommand =
        switch (Constants.getAutoType()) {
          case MANUAL -> m_robotContainer.getManualAuto();
          case PATHPLANNER -> m_robotContainer.getAutonomousCommandPathPlanner();
          case CHOREO -> m_robotContainer.getAutonomousCommandChoreo();
          default ->
              throw new RuntimeException(
                  "Incorrect AUTO type selected in Constants: " + Constants.getAutoType());
        };

    if (m_autonomousCommand instanceof PathPlannerAuto pathPlannerAuto) {
      Pose2d startingPose = pathPlannerAuto.getStartingPose();
      if (startingPose != null) {
        if (AutoBuilder.shouldFlip()) {
          startingPose = FlippingUtil.flipFieldPose(startingPose);
        }
        startingPose = FieldConstants.fromBlueWallPose(startingPose);
        Logger.recordOutput("Auto/StartingPose", startingPose);
        if (!m_robotContainer.getDrivebase().validatePathPlannerAutoStart(startingPose)) {
          m_autonomousCommand = null;
        }
      }
    }

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopStart() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
      m_autonomousCommand = null;
    }
    m_robotContainer.getDrivebase().setMotorBrake(true);
    m_robotContainer.getDrivebase().resetHeadingController();

    // In case this got set in sequential practice sessions or whatever
    FieldState.wonAuto = null;
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {

    // For 2026 - REBUILT, the alliance will be provided as a single character
    //   representing the color of the alliance whose goal will go inactive
    //   first (i.e. 'R' = red, 'B' = blue). This alliance's goal will be
    //   active in Shifts 2 and 4.
    //
    // https://docs.wpilib.org/en/stable/docs/yearly-overview/2026-game-data.html
    if (FieldState.wonAuto == null) {
      FieldState.wonAuto = parseAutoWinner(MatchState.getGameData().orElse(""));
    }
  }

  private static Alliance parseAutoWinner(String gameData) {
    if (gameData.isEmpty()) {
      return null;
    }
    return switch (gameData.charAt(0)) {
      case 'B' -> Alliance.BLUE;
      case 'R' -> Alliance.RED;
      default -> null;
    };
  }

  /** This function is called once when utility mode is enabled. */
  @Override
  public void utilityStart() {
    // Cancels all running commands at the start of utility mode.
    CommandScheduler.getInstance().cancelAll();
    m_robotContainer.getDrivebase().resetHeadingController();
  }

  /** This function is called periodically during utility mode. */
  @Override
  public void utilityPeriodic() {}
}
