// Copyright (c) 2024-2027 Az-FIRST
// http://github.com/AZ-First
// Copyright (c) 2024-2025 Cross The Road Electronics
// https://github.com/CrossTheRoadElec/Phoenix6-Examples
//
// Use of this source code is governed by a BSD
// license that can be found in the AdvantageKit-License.md file
// at the root directory of this project.
//
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;

public class FusedCANcoderTests {
  final double SET_DELTA = 0.1;
  final int CONFIG_RETRY_COUNT = 5;

  TalonFX talon;
  CANcoder cancoder;

  private void constructDevices(int deviceId) {
    assert HAL.initialize();

    // Keep Phoenix simulator state separate across tests and from CurrentLimitTests (ID 0).
    talon = new TalonFX(deviceId, new CANBus(""));
    cancoder = new CANcoder(deviceId + 10, new CANBus(""));
  }

  @AfterEach
  public void closeDevices() {
    talon.close();
    cancoder.close();
  }

  @Test
  public void testIndividualPos() {
    constructDevices(1);
    final double TALON_POSITION = 0.4;
    final double CANCODER_POSITION = -3.1;

    /* Factory-default Talon and CANcoder */
    retryConfigApply(() -> talon.getConfigurator().apply(new TalonFXConfiguration()));
    retryConfigApply(() -> cancoder.getConfigurator().apply(new CANcoderConfiguration()));

    /* Get sim states */
    var talonSimState = talon.getSimState();
    var cancoderSimState = cancoder.getSimState();

    /* Wait for signal to update and assert they match the set positions */
    var talonPos = talon.getPosition();
    var cancoderPos = cancoder.getPosition();

    /* Make sure both are initially set to 0 before messing with sim state */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(0));
    retryConfigApply(() -> cancoderSimState.setRawPosition(0));
    retryConfigApply(() -> talon.setPosition(0));
    retryConfigApply(() -> cancoder.setPosition(0));
    assertPosition(cancoderPos, 0.0);
    assertPosition(talonPos, 0.0);

    /* Set them to different values */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(TALON_POSITION));
    retryConfigApply(() -> cancoderSimState.setRawPosition(CANCODER_POSITION));

    assertPosition(cancoderPos, CANCODER_POSITION);
    assertPosition(talonPos, TALON_POSITION);
  }

  @Test
  public void testFusedCANcoderPos() {
    constructDevices(2);
    final double TALON_POSITION = 0.4;
    final double CANCODER_POSITION = -3.1;

    /* Configure Talon to use Fused CANcoder, factory default CANcoder */
    var configs = new TalonFXConfiguration();
    configs.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    configs.Feedback.FeedbackRemoteSensorID = cancoder.getDeviceID();
    retryConfigApply(() -> talon.getConfigurator().apply(configs));
    retryConfigApply(() -> cancoder.getConfigurator().apply(new CANcoderConfiguration()));

    /* Get sim states */
    var talonSimState = talon.getSimState();
    var cancoderSimState = cancoder.getSimState();

    /* Wait for signal to update and assert they match the set positions */
    var talonPos = talon.getPosition();
    var cancoderPos = cancoder.getPosition();

    /* Make sure both are initially set to 0 before messing with sim state */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(0));
    retryConfigApply(() -> cancoderSimState.setRawPosition(0));
    retryConfigApply(() -> talon.setPosition(0));
    retryConfigApply(() -> cancoder.setPosition(0));
    assertPosition(cancoderPos, 0.0);
    assertPosition(talonPos, 0.0);

    /* Set them to different values */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(TALON_POSITION));
    retryConfigApply(() -> cancoderSimState.setRawPosition(CANCODER_POSITION));

    // Wait for the source reading first, then for the Talon to receive it.
    assertPosition(cancoderPos, CANCODER_POSITION);
    assertPosition(talonPos, CANCODER_POSITION);
  }

  @Test
  public void testRemoteCANcoderPos() {
    constructDevices(3);
    final double TALON_POSITION = 0.4;
    final double CANCODER_POSITION = -3.1;

    /* Configure Talon to use Remote CANcoder, factory default CANcoder */
    var configs = new TalonFXConfiguration();
    configs.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    configs.Feedback.FeedbackRemoteSensorID = cancoder.getDeviceID();
    retryConfigApply(() -> talon.getConfigurator().apply(configs));
    retryConfigApply(() -> cancoder.getConfigurator().apply(new CANcoderConfiguration()));

    /* Get sim states */
    var talonSimState = talon.getSimState();
    var cancoderSimState = cancoder.getSimState();

    /* Wait for signal to update and assert they match the set positions */
    var talonPos = talon.getPosition();
    var cancoderPos = cancoder.getPosition();

    /* Make sure both are initially set to 0 before messing with sim state */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(0));
    retryConfigApply(() -> cancoderSimState.setRawPosition(0));
    // The remote sensor owns position. Zero it directly before checking both signals.
    retryConfigApply(() -> cancoder.setPosition(0));
    assertPosition(cancoderPos, 0.0);
    assertPosition(talonPos, 0.0);

    /* Set them to different values */
    retryConfigApply(() -> talonSimState.setRawRotorPosition(TALON_POSITION));
    retryConfigApply(() -> cancoderSimState.setRawPosition(CANCODER_POSITION));

    // Wait for the source reading first, then for the Talon to receive it.
    assertPosition(cancoderPos, CANCODER_POSITION);
    assertPosition(talonPos, CANCODER_POSITION);
  }

  private void assertPosition(StatusSignal<Angle> position, double expected) {
    double deadline = Timer.getTimestamp() + 2.0;
    do {
      position.waitForUpdate(0.100);
      if (position.getStatus().isOK()
          && Math.abs(position.getValueAsDouble() - expected) <= SET_DELTA) {
        return;
      }
    } while (Timer.getTimestamp() < deadline);
    assertTrue(position.getStatus().isOK(), "Position update failed: " + position.getStatus());
    assertEquals(expected, position.getValueAsDouble(), SET_DELTA);
  }

  private void retryConfigApply(Supplier<StatusCode> toApply) {
    StatusCode finalCode = StatusCode.StatusCodeNotInitialized;
    for (int attempt = 0; attempt < CONFIG_RETRY_COUNT; attempt++) {
      finalCode = toApply.get();
      if (finalCode.isOK()) {
        return;
      }
      if (attempt + 1 < CONFIG_RETRY_COUNT) {
        Timer.delay(0.100);
      }
    }
    assertTrue(finalCode.isOK(), "Config apply failed: " + finalCode);
  }
}
