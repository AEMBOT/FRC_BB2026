package com.aembot.frc2026.config.subsystems.elbow;

import java.util.ArrayList;
import java.util.List;

import com.aembot.lib.config.motors.MotorConfiguration;
import com.aembot.lib.config.motors.SimulatedMotorConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.hardware.TalonFX;

public class ElbowConfiguration {
    public MotorConfiguration<TalonFXConfiguration> kMotorConfig;
    public SimulatedMotorConfiguration<TalonFXConfiguration> kSimMotorConfig;

    /** +/- tolerance in units fir elbow setpoint */
    public Double kToleranceUnits;

    public ElbowConfiguration() {}

    public ElbowConfiguration withMotorConfig(MotorConfiguration<TalonFXConfiguration> motorConfig) {
        this.kMotorConfig = motorConfig;
        return this;
    }

    public ElbowConfiguration withToleranceUnits(Double toleranceUnits) {
        this.kToleranceUnits = toleranceUnits;
        return this;
    }

    public ElbowConfiguration withSimMotorConfig(SimulatedMotorConfiguration<TalonFXConfiguration> config) {
        this.kSimMotorConfig = config;
        return this;
    }

    public void validate() {
        // TODO make better; i don't have time rn
        List<String> missing = new ArrayList<>();
        if (this.kMotorConfig == null) missing.add("kMotorConfig");
        if (this.kToleranceUnits == null) missing.add("kToleranceUnits");
        if (this.kSimMotorConfig == null) missing.add("kSimMotorConfig");
        if (missing.size() != 0) {
            String errorMsg =
                "Config for "
                    + (kMotorConfig != null ? kMotorConfig.kConfigurationName : "UNNAMED")
                    + " does not have a set "
                    + String.join(",", missing);
            throw new VerifyError(errorMsg);
        }
    }
}
