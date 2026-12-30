package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.FieldConstants;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.util.UnitConversions;

class VisionIOTests {
  private static final double EPSILON = 1e-9;

  @Test
  void limelightPoseParserConvertsBlueWallPoseToCenteredField() {
    double[] sample = {1.2, 2.3, 0.4, 10.0, -20.0, 90.0, 35.0, 2.0, 1.5, 3.0, 0.2};

    Pose3d pose = VisionIOLimelight.parsePose(sample);

    assertEquals(FieldConstants.fieldLength / 2.0 - 1.2, pose.getX(), EPSILON);
    assertEquals(FieldConstants.fieldWidth / 2.0 - 2.3, pose.getY(), EPSILON);
    assertEquals(0.4, pose.getZ(), EPSILON);
    assertEquals(UnitConversions.degreesToRadians(10.0), pose.getRotation().getX(), EPSILON);
    assertEquals(UnitConversions.degreesToRadians(-20.0), pose.getRotation().getY(), EPSILON);
    assertEquals(UnitConversions.degreesToRadians(-90.0), pose.getRotation().getZ(), EPSILON);
  }

  @Test
  void limelightPoseParserRejectsShortArrays() {
    assertThrows(IllegalArgumentException.class, () -> VisionIOLimelight.parsePose(new double[6]));
  }

  @Test
  void limelightSampleValidationRejectsMalformedSamples() {
    assertFalse(VisionIOLimelight.isValidBotPoseSample(new double[0]));

    double[] negativeTagCount = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, -1.0, 0.0, 1.0, 0.0};
    assertFalse(VisionIOLimelight.isValidBotPoseSample(negativeTagCount));

    double[] valid = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 0.0, 0.0, 1.0, 0.0};
    assertTrue(VisionIOLimelight.isValidBotPoseSample(valid));
  }

  @Test
  void limelightUsedTagExtractionTrimsMissingPerTagData() {
    double[] full = {
      0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 2.0, 0.0, 1.0, 0.0, 7.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
      12.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    };
    assertArrayEquals(new int[] {7, 12}, VisionIOLimelight.extractUsedTagIds(full));

    double[] truncated = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 20.0, 2.0, 0.0, 1.0, 0.0, 7.0};
    assertArrayEquals(new int[] {7}, VisionIOLimelight.extractUsedTagIds(truncated));
  }

  @Test
  void limelightTimestampSubtractsTotalLatencyMilliseconds() {
    double[] sample = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 35.0, 1.0, 0.0, 1.0, 0.0};

    assertEquals(9.965, VisionIOLimelight.timestampSeconds(10_000_000_000L, sample), EPSILON);
  }

  @Test
  void limelightHeartbeatUsesNanosecondTimeout() {
    long lastChangeNs = 10_000_000_000L;
    assertFalse(VisionIOLimelight.isHeartbeatRecent(lastChangeNs, 0));
    assertFalse(VisionIOLimelight.isHeartbeatRecent(lastChangeNs - 1, lastChangeNs));
    assertTrue(VisionIOLimelight.isHeartbeatRecent(lastChangeNs + 249_999_999, lastChangeNs));
    assertFalse(VisionIOLimelight.isHeartbeatRecent(lastChangeNs + 250_000_000, lastChangeNs));
  }

  @Test
  void visionLogDistinguishesCenteredPosesFromLegacyPoses() {
    LogTable log = new LogTable(0);
    VisionIOInputs replayed = new VisionIOInputs();
    replayed.fromLog(log);
    assertFalse(replayed.centeredFieldPoses);

    VisionIOInputs live = new VisionIOInputs();
    live.centeredFieldPoses = true;
    live.toLog(log);
    replayed.fromLog(log);
    assertTrue(replayed.centeredFieldPoses);
  }

  @Test
  void visionLogRestoresTagIdsForEachObservation() {
    VisionIOInputs live = new VisionIOInputs();
    live.tagIds = new int[] {2, 4, 7};
    live.poseObservations =
        new PoseObservation[] {
          new PoseObservation(
              1.0, Pose3d.ZERO, 0.1, 2, 3.0, PoseObservationType.MEGATAG_1, new int[] {7, 2}),
          new PoseObservation(
              2.0, Pose3d.ZERO, 0.0, 0, 3.0, PoseObservationType.MEGATAG_2, new int[0]),
          new PoseObservation(
              3.0, Pose3d.ZERO, 0.2, 1, 4.0, PoseObservationType.PHOTONVISION, new int[] {4})
        };
    LogTable log = new LogTable(0);
    live.toLog(log);

    LogTable replayLog = new LogTable(0);
    log.getAll(true).forEach(replayLog::put);
    VisionIOInputs replayed = new VisionIOInputs();
    replayed.fromLog(replayLog);
    assertArrayEquals(live.tagIds, replayed.tagIds);
    assertEquals(3, replayed.poseObservations.length);
    for (int i = 0; i < live.poseObservations.length; i++) {
      assertEquals(live.poseObservations[i].timestamp(), replayed.poseObservations[i].timestamp());
      assertEquals(live.poseObservations[i].type(), replayed.poseObservations[i].type());
      assertArrayEquals(
          live.poseObservations[i].usedTagIds(), replayed.poseObservations[i].usedTagIds());
    }

    live.poseObservations = new PoseObservation[0];
    live.toLog(log);
    replayed.fromLog(log);
    assertEquals(0, replayed.poseObservations.length);
  }

  @Test
  void visionLogReadsLegacyObservationWithoutInventingTagIds() {
    Pose3d pose = new Pose3d(1.2, 2.3, 0.4, Rotation3d.ZERO);
    ByteBuffer legacy =
        ByteBuffer.allocate(Pose3d.struct.getSize() + 32).order(ByteOrder.LITTLE_ENDIAN);
    legacy.putDouble(1.25);
    Pose3d.struct.pack(legacy, pose);
    legacy.putDouble(0.12).putInt(2).putDouble(3.5).putInt(2);

    LogTable log = new LogTable(0);
    log.put("PoseObservations", new LogValue(legacy.array(), "struct:PoseObservation[]"));
    log.put("TagIds", new int[] {1, 2, 3});
    VisionIOInputs replayed = new VisionIOInputs();
    replayed.fromLog(log);

    assertEquals(1, replayed.poseObservations.length);
    PoseObservation observation = replayed.poseObservations[0];
    assertEquals(1.25, observation.timestamp());
    assertEquals(pose, observation.pose());
    assertEquals(0.12, observation.ambiguity());
    assertEquals(2, observation.tagCount());
    assertEquals(3.5, observation.averageTagDistance());
    assertEquals(PoseObservationType.PHOTONVISION, observation.type());
    assertArrayEquals(new int[0], observation.usedTagIds());
    assertArrayEquals(new int[] {1, 2, 3}, replayed.tagIds);
  }

  @Test
  void poseObservationCoalescesNullUsedTagsToEmptyArray() {
    VisionIO.PoseObservation obs =
        new VisionIO.PoseObservation(
            1.0, new Pose3d(), 0.0, 1, 2.0, VisionIO.PoseObservationType.PHOTONVISION, null);

    assertArrayEquals(new int[0], obs.usedTagIds());
  }
}
