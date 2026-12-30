// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2024 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static org.junit.jupiter.api.Assertions.fail;

import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.telemetry.MockTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

public class RobotContainerTest {

  @Test
  public void createManualRobotContainer() {
    // The standalone container needs backends that the robot normally registers at startup.
    TunableRegistry.registerBackend("", new MockTunableBackend());
    TelemetryRegistry.registerBackend("", new MockTelemetryBackend());
    try {
      new RobotContainer();
      Scheduler.getDefault().run();
    } catch (Exception e) {
      fail("Failed to instantiate RobotContainer.", e);
    }
  }
}
