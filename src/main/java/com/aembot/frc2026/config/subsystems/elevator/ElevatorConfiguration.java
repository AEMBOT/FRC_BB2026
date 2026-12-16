package com.aembot.frc2026.config.subsystems.elevator;

import com.aembot.lib.config.motors.MotorFollowersConfiguration;
import java.util.ArrayList;
import java.util.List;

/**
 * Configuration for the dual-motor elevator used on our 2026 Bunnybots "Cone Zone" bot.
 *
 * @param <C> The type of the underlying configuration object used for each motor. Ex:
 *     TalonFXConfiguration
 */
public class ElevatorConfiguration<C> extends MotorFollowersConfiguration<C> {
  public Double kStartPosM;

  /**
   * +/- tolerance in units for having reached the target. See {@link
   * com.aembot.lib.state.subsystems.elevator.ElevatorState#atTarget}.
   */
  public Double kTargetTolerance;

  /**
   * Sets the position the elevator should assume itself in at init.
   *
   * @param startPositionUnits The height of starting config in units.
   * @return This {@link ElevatorConfiguration} for chaining.
   */
  public ElevatorConfiguration<C> withStartPos(Double startPositionUnits) {
    this.kStartPosM = startPositionUnits;
    return this;
  }

  public ElevatorConfiguration<C> withTolerance(Double toleranceUnits) {
    this.kTargetTolerance = toleranceUnits;
    return this;
  }

  @Override
  public ElevatorConfiguration<C> validate() {
    // This could be a lot better if we do some deeper refactoring but that's beyond the scope of
    // bunnybots reference material :p
    String errorMsg = "";
    try {
      super.validate();
    } catch (VerifyError e) {
      errorMsg += e.getMessage();
    }

    List<String> missing = new ArrayList<>();
    if (this.kStartPosM == null) missing.add("kStartPosM");
    if (this.kTargetTolerance == null) missing.add("kTargetTolerance");
    if (missing.size() != 0) {
      errorMsg =
          "Config for "
              + (leaderConfig != null ? leaderConfig.kConfigurationName : "UNNAMED")
              + " does not have a set "
              + String.join(",", missing);
    }

    if (errorMsg != "") {
      throw new VerifyError(errorMsg);
    }

    return this;
  }
}
