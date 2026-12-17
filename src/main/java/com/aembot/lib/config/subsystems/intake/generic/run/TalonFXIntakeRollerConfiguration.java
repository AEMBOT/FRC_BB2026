package com.aembot.lib.config.subsystems.intake.generic.run;

import com.aembot.lib.config.motors.MotorConfiguration;
import com.aembot.lib.config.motors.SimulatedMotorConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import java.util.ArrayList;

public class TalonFXIntakeRollerConfiguration {

  public final String kName;

  public MotorConfiguration<TalonFXConfiguration> kRealMotorConfig;

  public SimulatedMotorConfiguration<TalonFXConfiguration> kSimMotorConfig;

  /** REQUIRED: The voltage at which the intake runs for normal intaking */
  public Double kIntakeVoltage;

  /**
   * OPTIONAL: The voltage the intake can be told to run at to hold gamepieces. Exact usage can be
   * season-specific.
   */
  public Double kHoldVoltage;

  /** OPTIONAL: The voltage at which the intake reverses, generally to spit gamepieces */
  public Double kReverseVoltage;

  public TalonFXIntakeRollerConfiguration(String name) {
    this.kName = name;
  }

  /** REQUIRED: The voltage at which the intake runs for normal intaking */
  public TalonFXIntakeRollerConfiguration withIntakeVoltage(double voltage) {
    this.kIntakeVoltage = voltage;
    return this;
  }

  /**
   * OPTIONAL: The voltage the intake can be told to run at to hold gamepieces. Exact usage can be
   * season-specific.
   */
  public TalonFXIntakeRollerConfiguration withHoldVoltage(double voltage) {
    this.kHoldVoltage = voltage;
    return this;
  }

  /** OPTIONAL: The voltage at which the intake reverses, generally to spit gamepieces */
  public TalonFXIntakeRollerConfiguration withReverseVoltage(double voltage) {
    this.kReverseVoltage = voltage;
    return this;
  }

  public TalonFXIntakeRollerConfiguration withRealMotorConfiguration(
      MotorConfiguration<TalonFXConfiguration> realMotorConfig) {
    this.kRealMotorConfig = realMotorConfig;
    return this;
  }

  public TalonFXIntakeRollerConfiguration withSimMotorConfiguration(
      SimulatedMotorConfiguration<TalonFXConfiguration> simMotorConfig) {
    this.kSimMotorConfig = simMotorConfig;
    return this;
  }

  // This may be good as a default method in some kinda config interface maybe
  /**
   * Checks if the given optional option is set.
   *
   * @param option A reference to the option. (ie. {@code config.kReverseVoltage})
   * @param optionName The name of the given option (ie. {@code "kReverseVoltage"})
   * @param caller The name of the method caller (ie. {@code "reverseRollerCommand"})
   */
  public void checkOptional(Object option, String optionName, String caller) {
    if (option == null) {
      String msg =
          "Method `"
              + caller
              + "` called which requires optional value `"
              + optionName
              + "` to be set in "
              + kName
              + ", but it is not set!";
      throw new IllegalStateException(msg);
    }
  }

  /**
   * Checks that all required attributes have been set. Please call this at the end of the chain
   * used to create this configuration.
   *
   * @throws VerifyError if any required attributes have not been set.
   */
  public void validate() {
    ArrayList<String> missing = new ArrayList<>();
    if (this.kIntakeVoltage == null) missing.add("kIntakeVoltage");
    if (this.kRealMotorConfig == null) missing.add("kRealMotorConfig");
    if (this.kSimMotorConfig == null) missing.add("kSimMotorConfig");

    if (missing.size() != 0) {
      String errorMsg = "Config for " + kName + " does not have a set " + String.join(",", missing);
      throw new VerifyError(errorMsg);
    }
  }
}
