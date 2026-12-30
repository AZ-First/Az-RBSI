// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import frc.robot.FieldConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.system.RobotController;

/** IO implementation for real Limelight hardware. */
public class VisionIOLimelight implements VisionIO {
  private static final int BOTPOSE_MIN_LENGTH = 11;
  private static final int BOTPOSE_LATENCY_INDEX = 6;
  private static final int BOTPOSE_TAG_COUNT_INDEX = 7;
  private static final int BOTPOSE_AVG_DISTANCE_INDEX = 9;
  private static final int BOTPOSE_FIRST_TAG_ID_INDEX = 11;
  private static final int BOTPOSE_FIRST_TAG_AMBIGUITY_INDEX = 17;
  private static final int BOTPOSE_TAG_STRIDE = 7;
  private static final long ORIENTATION_FLUSH_PERIOD_NS = 20_000_000;
  private static final long HEARTBEAT_TIMEOUT_NS = 250_000_000;
  private static long lastOrientationFlushNs = 0;

  private final Supplier<Rotation2d> rotationSupplier;
  private final DoubleArrayPublisher orientationPublisher;

  private final DoubleSubscriber heartbeatSubscriber;
  private final DoubleSubscriber txSubscriber;
  private final DoubleSubscriber tySubscriber;
  private final DoubleArraySubscriber megatag1Subscriber;
  private final DoubleArraySubscriber megatag2Subscriber;

  /**
   * Creates a new VisionIOLimelight.
   *
   * @param name The configured name of the Limelight.
   * @param rotationSupplier Supplier for the current estimated rotation, used for MegaTag 2.
   */
  public VisionIOLimelight(String name, Supplier<Rotation2d> rotationSupplier) {
    var table = NetworkTableInstance.getDefault().getTable(name);
    this.rotationSupplier = rotationSupplier;
    orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
    heartbeatSubscriber = table.getDoubleTopic("hb").subscribe(0.0);
    txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
    tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
    megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
    megatag2Subscriber =
        table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[] {});
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    // Update connection status based on whether an update has been seen in the last 250ms
    inputs.connected =
        isHeartbeatRecent(RobotController.getTime(), heartbeatSubscriber.getLastChange());

    // Update target observation
    inputs.latestTargetObservation =
        new TargetObservation(
            Rotation2d.fromDegrees(txSubscriber.get()), Rotation2d.fromDegrees(tySubscriber.get()));

    // Update orientation for MegaTag 2
    orientationPublisher.accept(
        new double[] {
          FieldConstants.toBlueWallHeading(rotationSupplier.get()).getDegrees(),
          0.0,
          0.0,
          0.0,
          0.0,
          0.0
        });
    flushOrientationIfDue();

    // Read new pose observations from NetworkTables
    Set<Integer> unionTagIds = new HashSet<>();
    List<PoseObservation> poseObservations = new ArrayList<>();

    var megatag1Samples = megatag1Subscriber.readQueue();
    for (int sampleIndex = megatag1Samples.length - 1; sampleIndex >= 0; sampleIndex--) {
      var rawSample = megatag1Samples[sampleIndex];
      if (!isValidBotPoseSample(rawSample.value)) continue;

      int tagCount = getTagCount(rawSample.value);
      int[] used = extractUsedTagIds(rawSample.value);
      for (int id : used) unionTagIds.add(id);

      poseObservations.add(
          new PoseObservation(
              // Timestamp, based on server timestamp of publish and latency
              timestampSeconds(rawSample),

              // Convert the blue-wall NetworkTables pose to the WPILib field frame.
              parsePose(rawSample.value),

              // Ambiguity, using only the first tag because ambiguity isn't applicable for multitag
              rawSample.value.length > BOTPOSE_FIRST_TAG_AMBIGUITY_INDEX
                  ? rawSample.value[BOTPOSE_FIRST_TAG_AMBIGUITY_INDEX]
                  : 0.0,

              // Tag count
              tagCount,

              // Average tag distance
              rawSample.value[BOTPOSE_AVG_DISTANCE_INDEX],

              // Observation type
              PoseObservationType.MEGATAG_1,

              // Used tag IDs
              used));
      break;
    }

    var megatag2Samples = megatag2Subscriber.readQueue();
    for (int sampleIndex = megatag2Samples.length - 1; sampleIndex >= 0; sampleIndex--) {
      var rawSample = megatag2Samples[sampleIndex];
      if (!isValidBotPoseSample(rawSample.value)) continue;

      int tagCount = getTagCount(rawSample.value);
      int[] used = extractUsedTagIds(rawSample.value);
      for (int id : used) unionTagIds.add(id);

      poseObservations.add(
          new PoseObservation(
              // Timestamp, based on server timestamp of publish and latency
              timestampSeconds(rawSample),

              // Convert the blue-wall NetworkTables pose to the WPILib field frame.
              parsePose(rawSample.value),

              // Ambiguity, zeroed because the pose is already disambiguated
              0.0,

              // Tag count
              tagCount,

              // Average tag distance
              rawSample.value[BOTPOSE_AVG_DISTANCE_INDEX],

              // Observation type
              PoseObservationType.MEGATAG_2,
              used));
      break;
    }

    // Save pose observations to inputs object
    inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);

    inputs.tagIds = new int[unionTagIds.size()];
    int i = 0;
    for (int id : unionTagIds) {
      inputs.tagIds[i++] = id;
    }

    // Sort list by TagID for clarity
    Arrays.sort(inputs.tagIds);
  }

  /** Converts a Limelight blue-wall botpose array to the centered field frame. */
  static Pose3d parsePose(double[] rawLLArray) {
    if (rawLLArray.length < BOTPOSE_MIN_LENGTH) {
      throw new IllegalArgumentException(
          "Limelight botpose array must have at least " + BOTPOSE_MIN_LENGTH + " values.");
    }
    return FieldConstants.fromBlueWallPose(
        new Pose3d(
            rawLLArray[0],
            rawLLArray[1],
            rawLLArray[2],
            new Rotation3d(
                UnitConversions.degreesToRadians(rawLLArray[3]),
                UnitConversions.degreesToRadians(rawLLArray[4]),
                UnitConversions.degreesToRadians(rawLLArray[5]))));
  }

  static boolean isValidBotPoseSample(double[] rawLLArray) {
    return rawLLArray.length >= BOTPOSE_MIN_LENGTH
        && getTagCount(rawLLArray) >= 0
        && Double.isFinite(rawLLArray[BOTPOSE_LATENCY_INDEX])
        && Double.isFinite(rawLLArray[BOTPOSE_AVG_DISTANCE_INDEX]);
  }

  static int[] extractUsedTagIds(double[] rawLLArray) {
    int tagCount = getTagCount(rawLLArray);
    int[] used = new int[Math.max(0, tagCount)];
    int count = 0;

    for (int i = BOTPOSE_FIRST_TAG_ID_INDEX;
        i < rawLLArray.length && count < used.length;
        i += BOTPOSE_TAG_STRIDE) {
      used[count++] = (int) rawLLArray[i];
    }

    return count == used.length ? used : Arrays.copyOf(used, count);
  }

  static double timestampSeconds(TimestampedDoubleArray rawSample) {
    return timestampSeconds(rawSample.timestamp, rawSample.value);
  }

  static double timestampSeconds(long ntTimestampNanos, double[] rawLLArray) {
    return ntTimestampNanos * 1.0e-9 - rawLLArray[BOTPOSE_LATENCY_INDEX] * 1.0e-3;
  }

  static boolean isHeartbeatRecent(long nowNs, long lastChangeNs) {
    return lastChangeNs > 0 && nowNs >= lastChangeNs && nowNs - lastChangeNs < HEARTBEAT_TIMEOUT_NS;
  }

  private static int getTagCount(double[] rawLLArray) {
    return (int) rawLLArray[BOTPOSE_TAG_COUNT_INDEX];
  }

  private static void flushOrientationIfDue() {
    long nowNs = RobotController.getTime();
    if (nowNs >= lastOrientationFlushNs
        && nowNs - lastOrientationFlushNs < ORIENTATION_FLUSH_PERIOD_NS) return;

    NetworkTableInstance.getDefault().flush();
    lastOrientationFlushNs = nowNs;
  }
}
