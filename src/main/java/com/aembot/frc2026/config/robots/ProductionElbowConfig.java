package com.aembot.frc2026.config.robots;

import com.aembot.frc2026.config.subsystems.elbow.ElbowConfiguration;
import com.aembot.frc2026.config.subsystems.elevator.ElevatorConfiguration;
import com.aembot.lib.config.motors.MotorConfiguration;
import com.aembot.lib.config.motors.MotorFollowersConfiguration;
import com.aembot.lib.config.motors.SimulatedMotorConfiguration;
import com.aembot.lib.config.wrappers.ConfigureSlot0Gains;
import com.aembot.lib.core.can.CANDeviceID;
import com.aembot.lib.core.can.CANDeviceID.CANDeviceType;
import com.aembot.lib.core.motors.interfaces.MotorIO.FollowDirection;
import com.aembot.lib.core.motors.interfaces.MotorIO.NeutralMode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.List;

public class ProductionElbowConfig {
  private final String SUBSYSTEM_NAME = "ElbowSubsystem";

  private final double UPPER_STOP_DEG = 2;
  private final double LOWER_STOP_DEG = 0;

  private final double TOLERANCE_DEGREES = 5;

  private final int MOTOR_CAN_ID = -1;

  // FIXME get real number
  private final double GEAR_RATIO = 1;

  // FIXME check
  private final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

  private final double CRUISE_VELOCITY_RPM = 2; // cautious
  private final double ACCELERATION_RPM = 1;

  private final MotionMagicConfigs MOTION_MAGIC_CONFIG =
      new MotionMagicConfigs()
          .withMotionMagicCruiseVelocity(CRUISE_VELOCITY_RPM)
          .withMotionMagicAcceleration(ACCELERATION_RPM);

  private final CurrentLimitsConfigs CURRENT_LIMITS =
      new CurrentLimitsConfigs().withSupplyCurrentLimit(5);

  private final NeutralMode NEUTRAL_MODE = NeutralMode.BRAKE;

  // FIXME tune
  private final Slot0Configs MOTOR_GAINS =
      new ConfigureSlot0Gains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  private final MotorConfiguration<TalonFXConfiguration> MOTOR_CONFIG =
      new MotorConfiguration<TalonFXConfiguration>()
          .withMotorConfig(
              new TalonFXConfiguration()
                  .withMotionMagic(MOTION_MAGIC_CONFIG)
                  .withSlot0(MOTOR_GAINS)
                  .withMotorOutput(
                      new MotorOutputConfigs()
                          .withInverted(INVERSION)
                          .withNeutralMode(NEUTRAL_MODE.toCTRENeutralMode())))
          .withCANDevice(
              new CANDeviceID(
                  MOTOR_CAN_ID,
                  SUBSYSTEM_NAME + "LeadMotor",
                  SUBSYSTEM_NAME,
                  CANDeviceType.TALON_FX))
          .withName(SUBSYSTEM_NAME + "LeadMotor")
          .withUnitToRotorRotationRatio(GEAR_RATIO)
          .withMinPositionUnits(LOWER_STOP_DEG)
          .withMaxPositionUnits(UPPER_STOP_DEG);

  private final SimulatedMotorConfiguration<TalonFXConfiguration> MOTOR_SIM_CONFIG =
      new SimulatedMotorConfiguration<TalonFXConfiguration>()
          .withRealConfiguration(MOTOR_CONFIG)
          .withStartingRotation(LOWER_STOP_DEG)
          .withSimMotorConstants(DCMotor.getKrakenX60(1));

  public final ElbowConfiguration ELBOW_CONFIGURATION = new ElbowConfiguration().withMotorConfig(MOTOR_CONFIG).withSimMotorConfig(MOTOR_SIM_CONFIG).withToleranceUnits(TOLERANCE_DEGREES);
}
