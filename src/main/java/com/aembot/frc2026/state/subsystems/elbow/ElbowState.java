package com.aembot.frc2026.state.subsystems.elbow;

import com.aembot.lib.core.logging.AEMLogger;
import com.aembot.lib.core.logging.Loggable;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

public class ElbowState implements Loggable {
  public AtomicReference<Double> elbowPitchDegrees = new AtomicReference<Double>(0.0);

  public AtomicBoolean atTarget = new AtomicBoolean(false);

  @Override
  public void updateLog(String standardPrefix, String inputPrefix) {
    AEMLogger.recordOutput(standardPrefix + "/atTarget", atTarget.get());
    AEMLogger.recordOutput(standardPrefix + "/pitchDegrees", elbowPitchDegrees.get());
  }
}
