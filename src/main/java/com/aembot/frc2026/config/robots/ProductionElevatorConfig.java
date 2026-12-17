package com.aembot.frc2026.config.robots;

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
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.List;

public class ProductionElevatorConfig {
  private final String SUBSYSTEM_NAME = "ElevatorSubsystem";

  private final double MAX_HEIGHT_METERS = 1.233359;
  private final double MIN_HEIGHT_METERS = 0;

  private final double SETPOINT_TOLERANCE_METERS = 0.1;

  private final int LEADER_CAN_ID = 50;
  private final int FOLLOWER_CAN_ID = 52;

  private final double ROTOR_TO_METERS_RATIO = 4.866699 / 0.1524;

  //   private final double GEAR_RATIO = (3.5 / 1);

  /**
   * The ratio of pulley rotations to elevator carriage movement in meters. <br>
   * From Will: <code>
   * (num teeth on pulley (42) * belt pitch (0.005)) * cascade multiplier (2, one moving stage + carriage)
   * </code>
   */
  //   private final double MECH_ROTATIONS_TO_METERS_RATIO = (42 * 0.005 * 2);

  /** The ratio of motor rotations to elevator carriage movement in meters. */
  //   private final double ROTATIONS_TO_METERS_RATIO = MECH_ROTATIONS_TO_METERS_RATIO / GEAR_RATIO;

  // FIXME check
  private final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

  private final double CRUISE_VELOCITY_METERS_PER_SEC = 0.1; // cautious
  private final double ACCELERATION_METERS_PER_SEC = 0.05;

  private final MotionMagicConfigs MOTION_MAGIC_CONFIG =
      new MotionMagicConfigs()
          .withMotionMagicCruiseVelocity(CRUISE_VELOCITY_METERS_PER_SEC / ROTOR_TO_METERS_RATIO)
          .withMotionMagicAcceleration(ACCELERATION_METERS_PER_SEC / ROTOR_TO_METERS_RATIO);

  private final CurrentLimitsConfigs CURRENT_LIMITS =
      new CurrentLimitsConfigs().withSupplyCurrentLimit(5);

  private final NeutralMode NEUTRAL_MODE = NeutralMode.BRAKE;

  // FIXME tune
  private final Slot0Configs MOTOR_GAINS =
      new ConfigureSlot0Gains(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
          .withGravityType(GravityTypeValue.Elevator_Static);

  private final MotorConfiguration<TalonFXConfiguration> LEAD_MOTOR_CONFIG =
      new MotorConfiguration<TalonFXConfiguration>()
          .withMotorConfig(
              new TalonFXConfiguration()
                  .withMotionMagic(MOTION_MAGIC_CONFIG)
                  .withSlot0(MOTOR_GAINS)
                  .withCurrentLimits(CURRENT_LIMITS)
                  .withMotorOutput(
                      new MotorOutputConfigs()
                          .withInverted(INVERSION)
                          .withNeutralMode(NEUTRAL_MODE.toCTRENeutralMode())))
          .withCANDevice(
              new CANDeviceID(
                  LEADER_CAN_ID,
                  SUBSYSTEM_NAME + "LeadMotor",
                  SUBSYSTEM_NAME,
                  CANDeviceType.TALON_FX))
          .withName(SUBSYSTEM_NAME + "LeadMotor")
          .withUnitToRotorRotationRatio(1 / ROTOR_TO_METERS_RATIO)
          //   .withUnitToMechanismRotationRatio(MECH_ROTATIONS_TO_METERS_RATIO)
          .withMinPositionUnits(MIN_HEIGHT_METERS)
          .withMaxPositionUnits(MAX_HEIGHT_METERS);

  private final MotorConfiguration<TalonFXConfiguration> FOLLOW_MOTOR_CONFIG =
      new MotorConfiguration<TalonFXConfiguration>()
          .withMotorConfig(
              new TalonFXConfiguration()
                  .withMotionMagic(MOTION_MAGIC_CONFIG)
                  .withSlot0(MOTOR_GAINS)
                  .withCurrentLimits(CURRENT_LIMITS)
                  .withMotorOutput(
                      new MotorOutputConfigs()
                          .withInverted(INVERSION)
                          .withNeutralMode(NEUTRAL_MODE.toCTRENeutralMode())))
          .withCANDevice(
              new CANDeviceID(
                  FOLLOWER_CAN_ID,
                  SUBSYSTEM_NAME + "FollowerMotor",
                  SUBSYSTEM_NAME,
                  CANDeviceType.TALON_FX))
          .withName(SUBSYSTEM_NAME + "FollowerMotor")
          .withUnitToRotorRotationRatio(1 / ROTOR_TO_METERS_RATIO)
          //   .withUnitToMechanismRotationRatio(MECH_ROTATIONS_TO_METERS_RATIO)
          .withMinPositionUnits(MIN_HEIGHT_METERS)
          .withMaxPositionUnits(MAX_HEIGHT_METERS);

  private final SimulatedMotorConfiguration<TalonFXConfiguration> LEAD_SIM_CONFIG =
      new SimulatedMotorConfiguration<TalonFXConfiguration>()
          .withRealConfiguration(LEAD_MOTOR_CONFIG)
          .withStartingRotation(MIN_HEIGHT_METERS)
          .withSimMotorConstants(DCMotor.getKrakenX60(1));

  private final SimulatedMotorConfiguration<TalonFXConfiguration> FOLLOW_SIM_CONFIG =
      new SimulatedMotorConfiguration<TalonFXConfiguration>()
          .withRealConfiguration(FOLLOW_MOTOR_CONFIG)
          .withStartingRotation(MIN_HEIGHT_METERS)
          .withSimMotorConstants(DCMotor.getKrakenX60(1));

  public final ElevatorConfiguration<TalonFXConfiguration> ELEVATOR_CONFIG =
      // this casting is bad and evil and reminded me why we don't override config classes. note to
      // future me: don't do that, stupid
      (ElevatorConfiguration<TalonFXConfiguration>)
          new ElevatorConfiguration<TalonFXConfiguration>()
              .withStartPos(MIN_HEIGHT_METERS)
              .withTolerance(SETPOINT_TOLERANCE_METERS)
              .withLeaderConfig(LEAD_MOTOR_CONFIG)
              .withLeaderSimConfig(LEAD_SIM_CONFIG)
              .withFollowerConfigs(
                  List.of(
                      new MotorFollowersConfiguration.FollowerConfiguration<>(FOLLOW_MOTOR_CONFIG)
                          .withSimConfig(FOLLOW_SIM_CONFIG)
                          .withFollowDirection(FollowDirection.INVERT)))
              .validate();
}
