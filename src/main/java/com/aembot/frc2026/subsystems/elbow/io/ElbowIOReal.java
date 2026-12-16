package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.encoders.interfaces.CANCoderIO;
import com.aembot.lib.core.encoders.io.CANCoderIOHardware;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOTalonFX;

public class ElbowIOReal implements ElbowIO {
  private final MotorIOTalonFX kMotor;
  private final CANCoderIOHardware kEncoder;

  public ElbowIOReal(MotorIOTalonFX motor, CANCoderIOHardware canCoder) {
    this.kMotor = motor;
    this.kEncoder = canCoder;
  }

  @Override
  public void updateLog(String standardPrefix, String inputPrefix) {}

  @Override
  public MotorIO getMotor() {
    return kMotor;
  }

  @Override
  public CANCoderIO getCANCoder() {
    return this.kEncoder;
  }
}
