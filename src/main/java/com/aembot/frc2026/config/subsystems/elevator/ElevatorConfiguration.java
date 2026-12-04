package com.aembot.frc2026.config.subsystems.elevator;

import java.util.ArrayList;
import java.util.List;

import com.aembot.lib.config.motors.MotorFollowersConfiguration;

/**
 * Configuration for the dual-motor elevator used on our 2026 Bunnybots "Cone Zone" bot.
 * @param <C> The type of the underlying configuration object used for each motor. Ex: TalonFXConfiguration
 */
public class ElevatorConfiguration<C> extends MotorFollowersConfiguration<C> {
    public Double kStartPosM;

    /**
     * Sets the position the elevator should assume itself in at init. 
     * @param startPositionMeters The height of starting config in meters.
     * @return This {@link ElevatorConfiguration} for chaining.
     */
    public ElevatorConfiguration<C> withStartPosM(Double startPositionMeters) {
        this.kStartPosM = startPositionMeters;
        return this;
    }

    @Override 
    public ElevatorConfiguration<C> validate() {
        // This could be a lot better if we do some deeper refactoring but that's beyond the scope of bunnybots reference material :p
        String errorMsg = "";
        try {
            super.validate();
        } catch (VerifyError e) {
            errorMsg += e.getMessage();
        }

        List<String> missing = new ArrayList<>();
        if (this.kStartPosM == null) missing.add("kStartPosM");
            if (missing.size() != 0) {
                errorMsg = "Config for " 
                            + (leaderConfig != null ? leaderConfig.kConfigurationName : "UNNAMED")
                            + " does not have a set " + String.join(",", missing)
        }        

        if (errorMsg != "") {
            throw new VerifyError(errorMsg);
        }

        return this;
    }
}
