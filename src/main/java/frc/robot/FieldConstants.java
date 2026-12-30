// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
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

import static org.wpilib.units.Units.*;

import java.io.IOException;
import java.nio.file.Path;
import lombok.Getter;
import org.wpilib.driverstation.Alliance;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.system.Filesystem;

/**
 * Contains various field dimensions and useful reference points. All units are in meters and poses
 * use the 2027 field center, with +X toward the blue alliance wall.
 */
public class FieldConstants {

  /** Specify which type of field your robot is using */
  private static final AprilTagLayoutType fieldType = AprilTagLayoutType.REBUILT_WELDED;

  /** AprilTag Field Layout ************************************************ */
  public static final double aprilTagWidth = Inches.of(6.50).in(Meters);

  public static final String aprilTagFamily = "36h11";

  public static final double fieldLength = fieldType.getLayout().getFieldLength();
  public static final double fieldWidth = fieldType.getLayout().getFieldWidth();

  public static final int aprilTagCount = fieldType.getLayout().getTags().size();
  public static final AprilTagLayoutType defaultAprilTagType = fieldType;

  public static final Field aprilTagLayout = fieldType.getLayout();

  /** Direction into the field from the driver's alliance wall. */
  public static Rotation2d driverForwardHeading(Alliance alliance) {
    return alliance == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO;
  }

  /** Converts legacy blue-wall heading to centered heading, or the reverse. */
  public static Rotation2d toBlueWallHeading(Rotation2d heading) {
    return heading.plus(Rotation2d.k180deg);
  }

  /** Converts a legacy blue-wall pose to the 2027 centered frame. */
  public static Pose2d fromBlueWallPose(Pose2d pose) {
    return new Pose2d(
        fieldLength / 2.0 - pose.getX(),
        fieldWidth / 2.0 - pose.getY(),
        toBlueWallHeading(pose.getRotation()));
  }

  /** Converts a centered pose for vendors that still consume legacy blue-wall coordinates. */
  public static Pose2d toBlueWallPose(Pose2d pose) {
    // The change of frame is its own inverse.
    return fromBlueWallPose(pose);
  }

  /** Converts a legacy blue-wall 3D pose, preserving height and the full orientation. */
  public static Pose3d fromBlueWallPose(Pose3d pose) {
    Pose3d blueWall =
        new Pose3d(fieldLength / 2.0, fieldWidth / 2.0, 0.0, new Rotation3d(0, 0, Math.PI));
    return blueWall.transformBy(new Transform3d(Pose3d.ZERO, pose));
  }

  @Getter
  public enum AprilTagLayoutType {
    REBUILT_WELDED("2026-rebuilt-welded"),
    REBUILT_ANDYMARK("2026-rebuilt-andymark"),
    REEFSCAPE_WELDED("2025-reefscape-welded"),
    REEFSCAPE_ANDYMARK("2025-reefscape-andymark"),
    CRESCENDO("2024-crescendo"),
    NONE_WELDED("none-welded"),
    NONE_ANDYMARK("none-andymark");

    AprilTagLayoutType(String name) {
      Path layoutPath =
          Constants.disableHAL
              ? Path.of("src", "main", "deploy", "apriltags", name + ".json")
              : Path.of(Filesystem.getDeployDirectory().getPath(), "apriltags", name + ".json");

      try {
        layout = Field.loadFromFile(layoutPath);
        layoutString = layout.getJson();
      } catch (IOException e) {
        throw new RuntimeException(
            "Failed to read AprilTag layout JSON " + toString() + " for PhotonVision", e);
      }
    }

    private final Field layout;

    private final String layoutString;
  }
}
