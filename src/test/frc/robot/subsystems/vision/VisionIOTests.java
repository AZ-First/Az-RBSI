package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.FieldConstants;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose3d;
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
    VisionIOInputsAutoLogged replayed = new VisionIOInputsAutoLogged();
    replayed.fromLog(log);
    assertFalse(replayed.centeredFieldPoses);

    VisionIOInputsAutoLogged live = new VisionIOInputsAutoLogged();
    live.centeredFieldPoses = true;
    live.toLog(log);
    replayed.fromLog(log);
    assertTrue(replayed.centeredFieldPoses);
  }

  @Test
  void poseObservationCoalescesNullUsedTagsToEmptyArray() {
    VisionIO.PoseObservation obs =
        new VisionIO.PoseObservation(
            1.0, new Pose3d(), 0.0, 1, 2.0, VisionIO.PoseObservationType.PHOTONVISION, null);

    assertArrayEquals(new int[0], obs.usedTagIds());
  }
}
