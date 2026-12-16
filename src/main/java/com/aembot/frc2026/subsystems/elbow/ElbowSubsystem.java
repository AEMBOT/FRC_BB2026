package com.aembot.frc2026.subsystems.elbow;

import com.aembot.frc2026.config.subsystems.elbow.ElbowConfiguration;
import com.aembot.frc2026.state.subsystems.elbow.ElbowState;
import com.aembot.frc2026.subsystems.elbow.io.ElbowIO;
import com.aembot.lib.config.motors.MotorConfiguration;
import com.aembot.lib.core.motors.MotorInputs;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.subsystems.base.MotorSubsystem;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

public class ElbowSubsystem
    extends MotorSubsystem<MotorInputs, MotorIO, MotorConfiguration<TalonFXConfiguration>> {
  private final ElbowIO kIO;
  private final ElbowConfiguration kConfig;
  private final ElbowState kState;

  public ElbowSubsystem(ElbowConfiguration config, ElbowIO io, ElbowState state) {
    super(new MotorInputs(), io.getMotor(), config.kMotorConfig);

    this.kIO = io;
    this.kConfig = config;
    this.kState = state;

    setEncoderPosition(0);
  }

  private void updateState() {
    kState.elbowPitchDegrees.set(this.getCurrentPosition());
    kState.atTarget.set(
        Math.abs(this.getPositionSetpointUnits() - this.getCurrentPosition())
            <= kConfig.kToleranceUnits);
  }

  @Override
  public void periodic() {
    super.periodic();
    updateState();
  }
}
