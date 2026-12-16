package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.encoders.interfaces.CANCoderIO;
import com.aembot.lib.core.logging.Loggable;
import com.aembot.lib.core.motors.interfaces.MotorIO;

public interface ElbowIO extends Loggable {
  public MotorIO getMotor();

  public CANCoderIO getCANCoder();
}
