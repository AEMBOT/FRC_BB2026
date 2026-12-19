package com.aembot.frc2026.config.robots;

import com.aembot.frc2026.config.subsystems.elbow.ElbowConfiguration;
import com.aembot.lib.config.encoders.AEMCANCoderConfiguration;
import com.aembot.lib.config.motors.MotorCANCoderConfiguration;
import com.aembot.lib.config.motors.SimulatedMotorConfiguration;
import com.aembot.lib.config.wrappers.ConfigureSlot0Gains;
import com.aembot.lib.core.can.CANDeviceID;
import com.aembot.lib.core.can.CANDeviceID.CANDeviceType;
import com.aembot.lib.core.motors.interfaces.MotorIO.NeutralMode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

public class ProductionElbowConfig {
  private final String SUBSYSTEM_NAME = "ElbowSubsystem";

  // FIXME check
  private final SensorDirectionValue ENCODER_DIRECTION =
      SensorDirectionValue.CounterClockwise_Positive;

  // FIXME we gotta retune this for whatever new encoder offset we get
  private final double UPPER_STOP_DEG = 54.84375;
  private final double LOWER_STOP_DEG = -144.316406;

  private final double TOLERANCE_DEGREES = 5;

  private final int MOTOR_CAN_ID = 56;
  private final int CANCODER_CAN_ID = 58;

  // see constructor
  private final FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();

  private final double ENCODER_TO_MECHANISM_RATIO = 1 / 1;
  private final double MOTOR_TO_ENCODER_RATIO = 45 / 1;

  /** Encoder offset such that the horizontal angle is about 0 rotations */
  private final double ENCODER_OFFSET =
      Units.degreesToRotations(-118.476563) / ENCODER_TO_MECHANISM_RATIO; // FIXME measure

  private final InvertedValue INVERSION = InvertedValue.CounterClockwise_Positive;

  private final double CRUISE_VELOCITY_RPM = 125; // caution to the wind!!!!!!!!
  private final double ACCELERATION_RPM = 90;

  public ProductionElbowConfig() {
    // Unfortunately the with methods require us to instantiate a CANCoder object,
    // which we probably don't wanna do here.
    FEEDBACK_CONFIG.FeedbackRemoteSensorID = CANCODER_CAN_ID;
    FEEDBACK_CONFIG.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    FEEDBACK_CONFIG.SensorToMechanismRatio = 1 / ENCODER_TO_MECHANISM_RATIO;
    FEEDBACK_CONFIG.RotorToSensorRatio = MOTOR_TO_ENCODER_RATIO;
  }

  private final MotionMagicConfigs MOTION_MAGIC_CONFIG =
      new MotionMagicConfigs()
          .withMotionMagicCruiseVelocity(CRUISE_VELOCITY_RPM / 60)
          .withMotionMagicAcceleration(ACCELERATION_RPM / 60);

  private final CurrentLimitsConfigs CURRENT_LIMITS =
      new CurrentLimitsConfigs().withSupplyCurrentLimit(5);

  private final NeutralMode NEUTRAL_MODE = NeutralMode.BRAKE;

  // FIXME tune
  private final Slot0Configs MOTOR_GAINS =
      new ConfigureSlot0Gains(70.0, 0.0, 0.2, -0.2, 0.0, 0.0, 0.0)
          .withGravityType(GravityTypeValue.Arm_Cosine);

  private final AEMCANCoderConfiguration CANCODER_CONFIG =
      new AEMCANCoderConfiguration()
          .withDevice(
              new CANDeviceID(
                  CANCODER_CAN_ID,
                  SUBSYSTEM_NAME + "CANCoder",
                  SUBSYSTEM_NAME,
                  CANDeviceType.CANCODER))
          .withConfiguration(
              new CANcoderConfiguration()
                  .withMagnetSensor(
                      new MagnetSensorConfigs()
                          .withMagnetOffset(ENCODER_OFFSET)
                          .withSensorDirection(ENCODER_DIRECTION)));

  private final MotorCANCoderConfiguration<TalonFXConfiguration> MOTOR_CONFIG =
      // TODO I should try to find a way around this casting. I wonder if I could somehow
      // integrate it with the validate method... maybe with a typed overload
      // (ie. validate<T extends MotorConfiguration>(Class<T> subType)?
      (MotorCANCoderConfiguration<TalonFXConfiguration>)
          new MotorCANCoderConfiguration<TalonFXConfiguration>()
              .withEncoderToMotorGearRatio(1 / MOTOR_TO_ENCODER_RATIO)
              .withIsFusedCANCoder(true)
              .withCANCoderConfiguration(CANCODER_CONFIG)
              .withMotorConfig(
                  new TalonFXConfiguration()
                      .withMotionMagic(MOTION_MAGIC_CONFIG)
                      .withSlot0(MOTOR_GAINS)
                      .withCurrentLimits(CURRENT_LIMITS)
                      .withFeedback(FEEDBACK_CONFIG)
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
              .withUnitToRotorRotationRatio(
                  Units.rotationsToDegrees(1 / ENCODER_TO_MECHANISM_RATIO))
              .withMinPositionUnits(LOWER_STOP_DEG)
              .withMaxPositionUnits(UPPER_STOP_DEG);

  private final SimulatedMotorConfiguration<TalonFXConfiguration> MOTOR_SIM_CONFIG =
      new SimulatedMotorConfiguration<TalonFXConfiguration>()
          .withRealConfiguration(MOTOR_CONFIG)
          .withStartingRotation(LOWER_STOP_DEG)
          .withSimMotorConstants(DCMotor.getKrakenX60(1));

  public final ElbowConfiguration ELBOW_CONFIGURATION =
      new ElbowConfiguration()
          .withMotorConfig(MOTOR_CONFIG)
          .withSimMotorConfig(MOTOR_SIM_CONFIG)
          .withToleranceUnits(TOLERANCE_DEGREES);
}
