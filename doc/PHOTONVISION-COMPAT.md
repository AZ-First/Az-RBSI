# PhotonVision field layout compatibility

PhotonVision `v2027.0.0-beta-1` uses the native WPILib `Field` API with the
CameraServer and AprilTag vendordeps. RBSI keeps the WPILib 2027 frame throughout
odometry, vision, simulation, and telemetry. The origin is at the center of the field
on the floor. +X points toward the blue alliance wall, +Y points left when facing
+X, and +Z points up.

The deploy AprilTag layouts already use these coordinates. PhotonVision uses them
directly. RBSI converts Limelight's `botpose_wpiblue` and `botpose_orb_wpiblue`
outputs at the NetworkTables boundary and sends MegaTag 2 yaw in the blue-wall
frame expected by that interface. Configure the Limelight for the same field
layout as the robot. Replay converts observations from older RBSI logs that lack
the centered-frame marker.

The alpha import had four temporary classes under `org.wpilib` for PhotonVision
alpha-2. The beta migration removed those classes after updating PhotonVision.

[WPILib 2027 beta 1 release notes](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta)
