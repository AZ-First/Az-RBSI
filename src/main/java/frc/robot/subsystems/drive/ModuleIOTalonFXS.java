// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

// IMPORTANT: UNCOMMENT THIS MODULE IF YOU ARE USING FXS instead of FX
//            COMMENT OUT the FX module

// package frc.robot.subsystems.drive;

// import static org.wpilib.units.Units.RotationsPerSecond;

// import com.ctre.phoenix6.BaseStatusSignal;
// import com.ctre.phoenix6.CANBus;
// import com.ctre.phoenix6.StatusSignal;
// import com.ctre.phoenix6.configs.CANdiConfiguration;
// import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
// import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
// import com.ctre.phoenix6.configs.Slot0Configs;
// import com.ctre.phoenix6.configs.TalonFXConfiguration;
// import com.ctre.phoenix6.configs.TalonFXSConfiguration;
// import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
// import com.ctre.phoenix6.controls.PositionVoltage;
// import com.ctre.phoenix6.controls.TorqueCurrentFOC;
// import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
// import com.ctre.phoenix6.controls.VelocityVoltage;
// import com.ctre.phoenix6.controls.VoltageOut;
// import com.ctre.phoenix6.hardware.CANdi;
// import com.ctre.phoenix6.hardware.ParentDevice;
// import com.ctre.phoenix6.hardware.TalonFXS;
// import com.ctre.phoenix6.signals.BrushedMotorWiringValue;
// import com.ctre.phoenix6.signals.ExternalFeedbackSensorSourceValue;
// import com.ctre.phoenix6.signals.InvertedValue;
// import com.ctre.phoenix6.signals.MotorArrangementValue;
// import com.ctre.phoenix6.signals.NeutralModeValue;
// import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
// import com.ctre.phoenix6.swerve.SwerveModuleConstants;
// import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
// import org.wpilib.math.filter.Debouncer;
// import org.wpilib.math.geometry.Rotation2d;
// import org.wpilib.math.util.UnitConversions;
// import org.wpilib.units.measure.Angle;
// import org.wpilib.units.measure.AngularVelocity;
// import org.wpilib.units.measure.Current;
// import org.wpilib.units.measure.Voltage;
// import org.wpilib.system.RobotController;
// import frc.robot.Constants;
// import frc.robot.Constants.DrivebaseConstants;
// import frc.robot.generated.TunerConstants;
// import frc.robot.util.PhoenixUtil;
// import frc.robot.util.RBSICANBusRegistry;
// import java.util.Arrays;
// import java.util.Queue;
// import org.littletonrobotics.junction.Logger;

// /**
//  * Module IO implementation for Talon FXS drive motor controller, Talon FXS turn motor
// controller,
//  * and CANdi (PWM 1). Configured using a set of module constants from Phoenix.
//  *
//  * <p>Device configuration and other behaviors not exposed by TunerConstants can be customized
// here.
//  */
// public class ModuleIOTalonFXS implements ModuleIO {
//   private final SwerveModuleConstants<
//           TalonFXConfiguration, TalonFXConfiguration, CANdiConfiguration>
//       constants;

//   // This module number (for logging)
//   private final int module;

//   // Hardware objects
//   private final TalonFXS driveTalon;
//   private final TalonFXS turnTalon;
//   private final CANdi candi;
//   private final ClosedLoopOutputType m_DriveMotorClosedLoopOutput =
//       switch (Constants.getPhoenixPro()) {
//         case LICENSED -> ClosedLoopOutputType.TorqueCurrentFOC;
//         case UNLICENSED -> ClosedLoopOutputType.Voltage;
//       };
//   private final ClosedLoopOutputType m_SteerMotorClosedLoopOutput =
//       switch (Constants.getPhoenixPro()) {
//         case LICENSED -> ClosedLoopOutputType.TorqueCurrentFOC;
//         case UNLICENSED -> ClosedLoopOutputType.Voltage;
//       };

//   // Voltage control requests
//   private final VoltageOut voltageRequest = new VoltageOut(0);
//   private final PositionVoltage positionVoltageRequest = new PositionVoltage(0.0);
//   private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);

//   // Torque-current control requests
//   private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0);
//   private final PositionTorqueCurrentFOC positionTorqueCurrentRequest =
//       new PositionTorqueCurrentFOC(0.0);
//   private final VelocityTorqueCurrentFOC velocityTorqueCurrentRequest =
//       new VelocityTorqueCurrentFOC(0.0);

//   // Timestamp inputs from Phoenix thread
//   private final Queue<Double> timestampQueue;

//   // Inputs from drive motor
//   private final StatusSignal<Angle> drivePosition;
//   private final StatusSignal<Angle> drivePositionOdom;
//   private final Queue<Double> drivePositionQueue;
//   private final StatusSignal<AngularVelocity> driveVelocity;
//   private final StatusSignal<Voltage> driveAppliedVolts;
//   private final StatusSignal<Current> driveCurrent;

//   // Inputs from turn motor
//   private final StatusSignal<Angle> turnAbsolutePosition;
//   private final StatusSignal<Angle> turnPosition;
//   private final StatusSignal<Angle> turnPositionOdom;
//   private final Queue<Double> turnPositionQueue;
//   private final StatusSignal<AngularVelocity> turnVelocity;
//   private final StatusSignal<Voltage> turnAppliedVolts;
//   private final StatusSignal<Current> turnCurrent;

//   // Connection debouncers
//   private final Debouncer driveConnectedDebounce =
//       new Debouncer(0.5, Debouncer.DebounceType.FALLING);
//   private final Debouncer turnConnectedDebounce =
//       new Debouncer(0.5, Debouncer.DebounceType.FALLING);
//   private final Debouncer turnEncoderConnectedDebounce =
//       new Debouncer(0.5, Debouncer.DebounceType.FALLING);

//   // Config
//   private final TalonFXSConfiguration driveConfig = new TalonFXSConfiguration();
//   private final TalonFXSConfiguration turnConfig = new TalonFXSConfiguration();

//   // Values used for calculating feedforward from kS, kV, and kA
//   private double lastVelocityRotPerSec = 0.0;
//   private long lastTimestampNano = System.nanoTime();

//   /*
//    * TalonFXS I/O
//    */
//   public ModuleIOTalonFXS(int module) {
//     // Record the module number for logging purposes
//     this.module = module;

//     constants =
//         switch (module) {
//           case 0 -> TunerConstants.FrontLeft;
//           case 1 -> TunerConstants.FrontRight;
//           case 2 -> TunerConstants.BackLeft;
//           case 3 -> TunerConstants.BackRight;
//           default -> throw new IllegalArgumentException("Invalid module index");
//         };

//     CANBus canBus = RBSICANBusRegistry.getBus(SwerveConstants.kCANbusName);
//     driveTalon = new TalonFXS(constants.DriveMotorId, canBus);
//     turnTalon = new TalonFXS(constants.SteerMotorId, canBus);
//     candi = new CANdi(constants.EncoderId, canBus);

//     // Configure drive motor
//     driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
//     driveConfig.Slot0 =
//         new Slot0Configs()
//             .withKP(DrivebaseConstants.kDriveP)
//             .withKI(0.0)
//             .withKD(DrivebaseConstants.kDriveD)
//             .withKS(DrivebaseConstants.kDriveS)
//             .withKV(DrivebaseConstants.kDriveV)
//             .withKA(DrivebaseConstants.kDriveA);
//     driveConfig.Commutation.MotorArrangement =
//         switch (constants.DriveMotorType) {
//           case TalonFXS_NEO_JST -> MotorArrangementValue.NEO_JST;
//           case TalonFXS_VORTEX_JST -> MotorArrangementValue.VORTEX_JST;
//           default -> MotorArrangementValue.Disabled;
//         };
//     driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
//     driveConfig.Slot0 = constants.DriveMotorGains;
//     driveConfig.ExternalFeedback.SensorToMechanismRatio = constants.DriveMotorGearRatio;
//     driveConfig.CurrentLimits.StatorCurrentLimit = DrivebaseConstants.kSlipCurrentAmps;
//     driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
//     // Build the OpenLoopRampsConfigs and ClosedLoopRampsConfigs for current smoothing
//     OpenLoopRampsConfigs openRamps = new OpenLoopRampsConfigs();
//     openRamps.DutyCycleOpenLoopRampPeriod = DrivebaseConstants.kDriveOpenLoopRampPeriodSecs;
//     openRamps.VoltageOpenLoopRampPeriod = DrivebaseConstants.kDriveOpenLoopRampPeriodSecs;
//     openRamps.TorqueOpenLoopRampPeriod = DrivebaseConstants.kDriveOpenLoopRampPeriodSecs;
//     ClosedLoopRampsConfigs closedRamps = new ClosedLoopRampsConfigs();
//     closedRamps.DutyCycleClosedLoopRampPeriod =
// DrivebaseConstants.kDriveClosedLoopRampPeriodSecs;
//     closedRamps.VoltageClosedLoopRampPeriod = DrivebaseConstants.kDriveClosedLoopRampPeriodSecs;
//     closedRamps.TorqueClosedLoopRampPeriod = DrivebaseConstants.kDriveClosedLoopRampPeriodSecs;
//     // Apply the open- and closed-loop ramp configuration for current smoothing
//     driveConfig.withClosedLoopRamps(closedRamps).withOpenLoopRamps(openRamps);
//     // Set motor inversions
//     driveConfig.MotorOutput.Inverted =
//         constants.DriveMotorInverted
//             ? InvertedValue.Clockwise_Positive
//             : InvertedValue.CounterClockwise_Positive;
//     // Apply everything to the motor controllers
//     PhoenixUtil.tryUntilOk(5, () -> driveTalon.getConfigurator().apply(driveConfig, 0.25));
//     PhoenixUtil.tryUntilOk(5, () -> driveTalon.setPosition(0.0, 0.25));

//     // Configure turn motor
//     turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
//     turnConfig.Slot0 =
//         new Slot0Configs()
//             .withKP(DrivebaseConstants.kSteerP)
//             .withKI(0.0)
//             .withKD(DrivebaseConstants.kSteerD)
//             .withKS(DrivebaseConstants.kSteerS)
//             .withKV(0.0)
//             .withKA(0.0)
//             .withStaticFeedforwardSign(StaticFeedforwardSignValue.UseClosedLoopSign);
//     turnConfig.Commutation.MotorArrangement =
//         switch (constants.SteerMotorType) {
//           case TalonFXS_Minion_JST -> MotorArrangementValue.Minion_JST;
//           case TalonFXS_NEO_JST -> MotorArrangementValue.NEO_JST;
//           case TalonFXS_VORTEX_JST -> MotorArrangementValue.VORTEX_JST;
//           case TalonFXS_NEO550_JST -> MotorArrangementValue.NEO550_JST;
//           case TalonFXS_Brushed_AB, TalonFXS_Brushed_AC, TalonFXS_Brushed_BC ->
//               MotorArrangementValue.Brushed_DC;
//           default -> MotorArrangementValue.Disabled;
//         };
//     turnConfig.Commutation.BrushedMotorWiring =
//         switch (constants.SteerMotorType) {
//           case TalonFXS_Brushed_AC -> BrushedMotorWiringValue.Leads_A_and_C;
//           case TalonFXS_Brushed_BC -> BrushedMotorWiringValue.Leads_B_and_C;
//           default -> BrushedMotorWiringValue.Leads_A_and_B;
//         };
//     turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
//     turnConfig.Slot0 = constants.SteerMotorGains;
//     turnConfig.ExternalFeedback.FeedbackRemoteSensorID = constants.EncoderId;
//     turnConfig.ExternalFeedback.ExternalFeedbackSensorSource =
//         switch (constants.FeedbackSource) {
//           case RemoteCANdiPWM1 -> ExternalFeedbackSensorSourceValue.RemoteCANdiPWM1;
//           case FusedCANdiPWM1 -> ExternalFeedbackSensorSourceValue.FusedCANdiPWM1;
//           case SyncCANdiPWM1 -> ExternalFeedbackSensorSourceValue.SyncCANdiPWM1;
//           default ->
//               throw new RuntimeException(
//                   "You have selected a turn feedback source that is not supported by the default
// implementation of ModuleIOTalonFXS (CANdi PWM 1). Please check the AdvantageKit documentation for
// more information on alternative configurations:
// https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations");
//         };
//     turnConfig.ExternalFeedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
//     turnConfig.MotionMagic.MotionMagicCruiseVelocity = 100.0 / constants.SteerMotorGearRatio;
//     turnConfig.MotionMagic.MotionMagicAcceleration =
//         turnConfig.MotionMagic.MotionMagicCruiseVelocity / 0.100;
//     turnConfig.MotionMagic.MotionMagicExpo_kV = 0.12 * constants.SteerMotorGearRatio;
//     turnConfig.MotionMagic.MotionMagicExpo_kA = 0.1;
//     turnConfig.ClosedLoopGeneral.ContinuousWrap = true;
//     turnConfig.MotorOutput.Inverted =
//         constants.SteerMotorInverted
//             ? InvertedValue.Clockwise_Positive
//             : InvertedValue.CounterClockwise_Positive;
//     PhoenixUtil.tryUntilOk(5, () -> turnTalon.getConfigurator().apply(turnConfig, 0.25));

//     // Configure CANdi
//     CANdiConfiguration candiConfig = constants.EncoderInitialConfigs;
//     candiConfig.PWM1.AbsoluteSensorOffset = constants.EncoderOffset;
//     candiConfig.PWM1.SensorDirection = constants.EncoderInverted;
//     candi.getConfigurator().apply(candiConfig);

//     // Create timestamp queue
//     timestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();

//     // Create drive status signals
//     drivePosition = driveTalon.getPosition();
//     drivePositionOdom = drivePosition.clone(); // NEW
//     drivePositionQueue = PhoenixOdometryThread.getInstance().registerSignal(drivePositionOdom);

//     driveVelocity = driveTalon.getVelocity();
//     driveAppliedVolts = driveTalon.getMotorVoltage();
//     driveCurrent = driveTalon.getStatorCurrent();

//     // Create turn status signals
//     turnPosition = turnTalon.getPosition();
//     turnPositionOdom = turnPosition.clone(); // NEW
//     turnPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(turnPositionOdom);

//     turnAbsolutePosition = candi.getPWM1Position();
//     turnVelocity = turnTalon.getVelocity();
//     turnAppliedVolts = turnTalon.getMotorVoltage();
//     turnCurrent = turnTalon.getStatorCurrent();

//     // Configure periodic frames (IMPORTANT: apply odometry rate to the *odom clones*)
//     BaseStatusSignal.setUpdateFrequencyForAll(
//         SwerveConstants.kOdometryFrequency, drivePositionOdom, turnPositionOdom);
//     BaseStatusSignal.setUpdateFrequencyForAll(
//         50.0,
//         drivePosition,
//         turnPosition,
//         driveVelocity,
//         driveAppliedVolts,
//         driveCurrent,
//         turnAbsolutePosition,
//         turnVelocity,
//         turnAppliedVolts,
//         turnCurrent);

//     ParentDevice.optimizeBusUtilizationForAll(driveTalon, turnTalon);
//   }

//   @Override
//   public void updateInputs(ModuleIOInputs inputs) {
//     // Refresh Phoenix signals
//     var driveStatus =
//         BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveAppliedVolts,
// driveCurrent);
//     var turnStatus =
//         BaseStatusSignal.refreshAll(turnPosition, turnVelocity, turnAppliedVolts, turnCurrent);
//     var encStatus = BaseStatusSignal.refreshAll(turnAbsolutePosition);

//     // Optional: status logging
//     if (!driveStatus.isOK()) {
//       Logger.recordOutput("CAN/Module" + module + "/DriveRefreshStatus", driveStatus.toString());
//     }
//     if (!turnStatus.isOK()) {
//       Logger.recordOutput("CAN/Module" + module + "/TurnRefreshStatus", turnStatus.toString());
//     }
//     if (!encStatus.isOK()) {
//       Logger.recordOutput("CAN/Module" + module + "/EncRefreshStatus", encStatus.toString());
//     }

//     // Connectivity flags
//     inputs.driveConnected = driveConnectedDebounce.calculate(driveStatus.isOK());
//     inputs.turnConnected = turnConnectedDebounce.calculate(turnStatus.isOK());
//     inputs.turnEncoderConnected = turnEncoderConnectedDebounce.calculate(encStatus.isOK());

//     // Drive inputs
//     inputs.drivePositionRad =
// UnitConversions.rotationsToRadians(drivePosition.getValueAsDouble());
//     inputs.driveVelocityRadPerSec =
// UnitConversions.rotationsToRadians(driveVelocity.getValueAsDouble());
//     inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
//     inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

//     // Turn inputs
//     inputs.turnAbsolutePosition =
// Rotation2d.fromRotations(turnAbsolutePosition.getValueAsDouble());
//     inputs.turnPosition = Rotation2d.fromRotations(turnPosition.getValueAsDouble());
//     inputs.turnVelocityRadPerSec =
// UnitConversions.rotationsToRadians(turnVelocity.getValueAsDouble());
//     inputs.turnAppliedVolts = turnAppliedVolts.getValueAsDouble();
//     inputs.turnCurrentAmps = turnCurrent.getValueAsDouble();

//     // Odometry queue drain (common prefix only)
//     final int tsCount = timestampQueue.size();
//     final int driveCount = drivePositionQueue.size();
//     final int turnCount = turnPositionQueue.size();
//     final int sampleCount = Math.min(tsCount, Math.min(driveCount, turnCount));

//     if (sampleCount <= 0) {
//       inputs.odometryTimestamps = new double[0];
//       inputs.odometryDrivePositionsRad = new double[0];
//       inputs.odometryTurnPositions = new Rotation2d[0];
//       return;
//     }

//     final double[] outTs = new double[sampleCount];
//     final double[] outDriveRad = new double[sampleCount];
//     final Rotation2d[] outTurn = new Rotation2d[sampleCount];

//     for (int i = 0; i < sampleCount; i++) {
//       final Double t = timestampQueue.poll();
//       final Double driveRot = drivePositionQueue.poll();
//       final Double turnRot = turnPositionQueue.poll();

//       if (t == null || driveRot == null || turnRot == null) {
//         inputs.odometryTimestamps = Arrays.copyOf(outTs, i);
//         inputs.odometryDrivePositionsRad = Arrays.copyOf(outDriveRad, i);
//         inputs.odometryTurnPositions = Arrays.copyOf(outTurn, i);
//         return;
//       }

//       outTs[i] = t.doubleValue();
//       outDriveRad[i] = UnitConversions.rotationsToRadians(driveRot.doubleValue());
//       outTurn[i] = Rotation2d.fromRotations(turnRot.doubleValue());
//     }

//     inputs.odometryTimestamps = outTs;
//     inputs.odometryDrivePositionsRad = outDriveRad;
//     inputs.odometryTurnPositions = outTurn;
//   }

//   /** Module Action Functions ********************************************** */
//   /**
//    * Set the drive motor to an open-loop voltage, scaled to battery voltage
//    *
//    * @param output Specified open-loop voltage requested
//    */
//   @Override
//   public void setDriveOpenLoop(double output) {
//     // Scale by actual battery voltage to keep full output consistent
//     double busVoltage = RobotController.getBatteryVoltage();
//     double scaledOutput = output * DrivebaseConstants.kNominalVoltage / busVoltage;

//     driveTalon.setControl(
//         switch (m_DriveMotorClosedLoopOutput) {
//           case Voltage -> voltageRequest.withOutput(scaledOutput);
//           case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(scaledOutput);
//         });

//     // Log output and battery
//     Logger.recordOutput("Swerve/Drive/OpenLoopOutput", scaledOutput);
//     Logger.recordOutput("Swerve/BatteryVoltage", busVoltage);
//   }

//   /**
//    * Set the turn motor to an open-loop voltage, scaled to battery voltage
//    *
//    * @param output Specified open-loop voltage requested
//    */
//   @Override
//   public void setTurnOpenLoop(double output) {
//     double busVoltage = RobotController.getBatteryVoltage();
//     double scaledOutput = output * DrivebaseConstants.kNominalVoltage / busVoltage;

//     turnTalon.setControl(
//         switch (m_SteerMotorClosedLoopOutput) {
//           case Voltage -> voltageRequest.withOutput(scaledOutput);
//           case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(scaledOutput);
//         });

//     // Log output and battery
//     Logger.recordOutput("Swerve/Turn/OpenLoopOutput", scaledOutput);
//     Logger.recordOutput("Swerve/BatteryVoltage", busVoltage);
//   }

//   /**
//    * Set the velocity of the module
//    *
//    * @param velocityRadPerSec Requested module drive velocity in radians per second
//    */
//   @Override
//   public void setDriveVelocity(double velocityRadPerSec) {
//     double velocityRotPerSec = UnitConversions.radiansToRotations(velocityRadPerSec);
//     double busVoltage = RobotController.getBatteryVoltage();

//     // Compute the Feedforward voltage for CTRE UNLICENSED operation *****
//     // Compute acceleration
//     long currentTimeNano = System.nanoTime();
//     double deltaTimeSec = (currentTimeNano - lastTimestampNano) * 1e-9;
//     double accelerationRotPerSec2 =
//         deltaTimeSec > 0 ? (velocityRotPerSec - lastVelocityRotPerSec) / deltaTimeSec : 0.0;
//     // Update last values for next loop
//     lastVelocityRotPerSec = velocityRotPerSec;
//     lastTimestampNano = currentTimeNano;
//     // Compute feedforward voltage: kS + kV*v + kA*a
//     double nominalFFVolts =
//         Math.signum(velocityRotPerSec) * DrivebaseConstants.kDriveS
//             + DrivebaseConstants.kDriveV * velocityRotPerSec
//             + DrivebaseConstants.kDriveA * accelerationRotPerSec2;
//     double scaledFFVolts = nominalFFVolts * DrivebaseConstants.kNominalVoltage / busVoltage;

//     // Set the drive motor control based on CTRE LICENSED status
//     driveTalon.setControl(
//         switch (m_DriveMotorClosedLoopOutput) {
//           case Voltage ->
//
// velocityVoltageRequest.withVelocity(velocityRotPerSec).withFeedForward(scaledFFVolts);
//           case TorqueCurrentFOC ->
//
// velocityTorqueCurrentRequest.withVelocity(RotationsPerSecond.of(velocityRotPerSec));
//         });

//     // AdvantageKit logging
//     Logger.recordOutput("Swerve/Drive/VelocityRadPerSec", velocityRadPerSec);
//     Logger.recordOutput("Swerve/Drive/VelocityRotPerSec", velocityRotPerSec);
//     Logger.recordOutput("Swerve/Drive/AccelerationRotPerSec2", accelerationRotPerSec2);
//     Logger.recordOutput("Swerve/Drive/FeedForwardVolts", scaledFFVolts);
//     Logger.recordOutput("Swerve/BatteryVoltage", busVoltage);
//     Logger.recordOutput("Swerve/Drive/ClosedLoopMode", m_DriveMotorClosedLoopOutput);
//   }

//   /**
//    * Set the turn position of the module
//    *
//    * @param rotation Requested module Rotation2d position
//    */
//   @Override
//   public void setTurnPosition(Rotation2d rotation) {
//     double busVoltage = RobotController.getBatteryVoltage();

//     // Scale feedforward voltage by battery voltage
//     double nominalFFVolts = DrivebaseConstants.kNominalFeedforwardVolts;
//     double scaledFFVolts = nominalFFVolts * DrivebaseConstants.kNominalVoltage / busVoltage;

//     turnTalon.setControl(
//         switch (m_SteerMotorClosedLoopOutput) {
//           case Voltage ->
//               positionVoltageRequest
//                   .withPosition(rotation.getRotations())
//                   .withFeedForward(scaledFFVolts);
//           case TorqueCurrentFOC ->
//               positionTorqueCurrentRequest.withPosition(rotation.getRotations());
//         });

//     Logger.recordOutput("Swerve/Turn/TargetRotations", rotation.getRotations());
//     Logger.recordOutput("Swerve/BatteryVoltage", busVoltage);
//   }

//   @Override
//   public void setDrivePID(double kP, double kI, double kD) {
//     driveConfig.Slot0.kP = kP;
//     driveConfig.Slot0.kI = kI;
//     driveConfig.Slot0.kD = kD;
//     PhoenixUtil.tryUntilOk(5, () -> driveTalon.getConfigurator().apply(driveConfig, 0.25));
//   }

//   @Override
//   public void setTurnPID(double kP, double kI, double kD) {
//     turnConfig.Slot0.kP = kP;
//     turnConfig.Slot0.kI = kI;
//     turnConfig.Slot0.kD = kD;
//     PhoenixUtil.tryUntilOk(5, () -> turnTalon.getConfigurator().apply(turnConfig, 0.25));
//   }
// }
