package com.aembot.frc2026.subsystems.elevator;

import com.aembot.frc2026.config.subsystems.elevator.ElevatorConfiguration;
import com.aembot.lib.core.motors.MotorInputs;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIO;
import com.aembot.lib.state.subsystems.elevator.ElevatorState;
import com.aembot.lib.subsystems.base.MotorFollowerSubsystem;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import java.util.stream.Stream;

public class ElevatorSubsystem
    extends MotorFollowerSubsystem<MotorInputs, MotorIO, TalonFXConfiguration> {
  private final ElevatorState kState;
  private final ElevatorConfiguration<TalonFXConfiguration> kConfig;

  /**
   * Dual-moter elevator subsystem for bunnybots 2026
   *
   * @param config
   * @param motorIOContainer
   * @param state State object to be populated. Should be from RobotStateYearly.
   */
  public ElevatorSubsystem(
      ElevatorConfiguration<TalonFXConfiguration> config,
      CompoundMotorIO<MotorIO> motorIOContainer,
      ElevatorState state) {
    super(
        Stream.generate(MotorInputs::new)
            .limit(motorIOContainer.kMotors.size())
            .toArray(MotorInputs[]::new),
        motorIOContainer,
        config);

    this.kState = state;
    this.kConfig = config;

    this.setEncoderPosition(config.kStartPosM);
  }

  private void updateState() {
    kState.elevatorHeightMeters.set(this.getCurrentPosition());
    kState.atTarget.set(
        Math.abs(this.getPositionSetpointUnits() - this.getCurrentPosition())
            <= kConfig.kTargetTolerance);
  }

  @Override
  public void periodic() {
    super.periodic();
    updateState();
  }
}
