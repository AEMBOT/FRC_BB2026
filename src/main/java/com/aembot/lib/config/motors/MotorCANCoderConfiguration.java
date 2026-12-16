package com.aembot.lib.config.motors;

import com.aembot.lib.config.encoders.AEMCANCoderConfiguration;

/**
 * Configuration for a servo motor with a CANCoder
 *
 * <p>This contains config regarding the motor itself, how the motor should interact with the
 * CANCoder, and config for the CANCoder itself.
 *
 * @param <C> The type of the underlying configuration for the motor
 */
public class MotorCANCoderConfiguration<C> extends MotorConfiguration<C> {

  public AEMCANCoderConfiguration canCoderConfiguration = new AEMCANCoderConfiguration();

  /**
   * Gear ratio between the motor and the encoder; ratio of encoder rotations per motor rotation.
   */
  public Double encoderToMotorGearRatio;

  /** If the CANCoder in use is fused */
  public boolean isFusedCANCoder = false;

  /**
   * Set the CANCoderConfiguration
   *
   * @return This {@link MotorCANConfiguration} for chaining
   */
  public MotorCANCoderConfiguration<C> withCANCoderConfiguration(AEMCANCoderConfiguration config) {
    this.canCoderConfiguration = config;
    return this;
  }

  /**
   * Set the gear ratio between the motor and the encoder; ratio of encoder rotations per motor
   * rotation.
   *
   * @return This {@link MotorCANConfiguration} for chaining
   */
  public MotorCANCoderConfiguration<C> withEncoderToMotorGearRatio(double ratio) {
    this.encoderToMotorGearRatio = ratio;
    return this;
  }

  /**
   * Sets whether this system uses a FusedCANCoder. <b>Also remember to configure this in the CTRE
   * configs (this class won't do it for you)</b>
   *
   * @return This {@link MotorCANConfiguration} for chaining
   */
  public MotorCANCoderConfiguration<C> withIsFusedCANCoder(boolean isFusedCANCoder) {
    this.isFusedCANCoder = isFusedCANCoder;
    return this;
  }

  /**
   * Convert the given number of rotations to the units used for this motor using {@code
   * unitToCANCoderRotationRatio}, or {@code unitToRotationRatio} if not set
   */
  public double getEncoderRotationsToUnits(double rotorRotations) {
    return getRotorRotationsToUnits(rotorRotations * encoderToMotorGearRatio);
  }

  /**
   * Take the given double in the units used for this motor, and convert it to rotations using
   * {@code unitToCANCoderRotationRatio}, or {@code unitToRotationRatio} if not set
   */
  public double getUnitsToEncoderRotations(double units) {
    return getUnitsToRotorRotations(units / encoderToMotorGearRatio);
  }
}
