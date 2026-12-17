package com.aembot.frc2026.config.robots;

import com.aembot.lib.config.motors.MotorConfiguration;
import com.aembot.lib.config.motors.SimulatedMotorConfiguration;
import com.aembot.lib.config.subsystems.intake.generic.run.TalonFXIntakeRollerConfiguration;
import com.aembot.lib.core.can.CANDeviceID;
import com.aembot.lib.core.motors.interfaces.MotorIO.NeutralMode;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

public final class ProductionIntakeConfig {
  private final String SUBSYSTEM_NAME = "IntakeRoller";

  private final int CAN_ID = 54;

  private final double ROLLER_GEAR_RATIO = 1.0;

  private final double INTAKE_VOLTAGE = 5;
  private final double SPIT_VOLTAGE = -5;
  private final double HOLD_VOLTAGE = 1;

  private final NeutralMode NEUTRAL_MODE = NeutralMode.BRAKE;

  public final CurrentLimitsConfigs ROLLER_CURRENT_LIMITS =
      new CurrentLimitsConfigs().withSupplyCurrentLimit(30);

  public final MotorConfiguration<TalonFXConfiguration> ROLLER_LEAD_MOTOR_CONFIG =
      new MotorConfiguration<TalonFXConfiguration>()
          .withMotorConfig(
              new TalonFXConfiguration()
                  .withMotorOutput(
                      new MotorOutputConfigs()
                          .withInverted(InvertedValue.CounterClockwise_Positive)
                          .withNeutralMode(NEUTRAL_MODE.toCTRENeutralMode()))
                  .withCurrentLimits(ROLLER_CURRENT_LIMITS))
          .withCANDevice(
              new CANDeviceID(
                  CAN_ID,
                  SUBSYSTEM_NAME + "Motor",
                  SUBSYSTEM_NAME,
                  CANDeviceID.CANDeviceType.TALON_FX))
          .withName(SUBSYSTEM_NAME + "Motor")
          .withUnitToRotorRotationRatio(Units.rotationsToDegrees(1 / ROLLER_GEAR_RATIO))
          .withMomentOfInertia(0.00025);

  public final SimulatedMotorConfiguration<TalonFXConfiguration> ROLLER_LEAD_SIM_MOTOR_CONFIG =
      new SimulatedMotorConfiguration<TalonFXConfiguration>()
          .withRealConfiguration(ROLLER_LEAD_MOTOR_CONFIG)
          .withStartingRotation(0)
          .withSimMotorConstants(DCMotor.getKrakenX60(1));

  public TalonFXIntakeRollerConfiguration ROLLER_CONF =
      new TalonFXIntakeRollerConfiguration(SUBSYSTEM_NAME)
          .withIntakeVoltage(INTAKE_VOLTAGE)
          .withHoldVoltage(HOLD_VOLTAGE)
          .withReverseVoltage(SPIT_VOLTAGE)
          .withRealMotorConfiguration(ROLLER_LEAD_MOTOR_CONFIG)
          .withSimMotorConfiguration(ROLLER_LEAD_SIM_MOTOR_CONFIG);
}
