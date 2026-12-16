package com.aembot.frc2026.state;

import com.aembot.frc2026.state.subsystems.elbow.ElbowState;
import com.aembot.lib.core.logging.AEMLogger;
import com.aembot.lib.state.RobotState;
import com.aembot.lib.state.subsystems.elevator.ElevatorState;
import com.aembot.lib.state.subsystems.intake.generic.run.IntakeRollerState;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;

public class RobotStateYearly extends RobotState {
  // Ppl on the interwebs say this is good & thread safe
  private static final RobotStateYearly INSTANCE = new RobotStateYearly();

  public final ElevatorState elevatorState = new ElevatorState();
  public final ElbowState elbowState = new ElbowState();
  public IntakeRollerState intakeState = new IntakeRollerState();

  public static RobotStateYearly get() {
    return INSTANCE;
  }

  public ElevatorState getElevatorState() {
    return elevatorState;
  }

  public ElbowState getElbowState() {
    return elbowState;
  }

  public IntakeRollerState getIntakeState() {
    return intakeState;
  }

  public void setIntakeState(IntakeRollerState state) {
    this.intakeState = state;
  }

  @Override
  public void updateLog(String standardPrefix, String inputPrefix) {
    super.updateLog(standardPrefix, inputPrefix);

    elevatorState.updateLog("SensorRobotState/Elevator", "");
    elbowState.updateLog("SensorRobotState/Elbow", "");

    // Log mechanism positions here. In AScope, this will let us see
    // the positions of things like intakes, turrets, and arms as if
    // we're looking at a real robot!
    Pose3d elevatorPos =
        new Pose3d(0, 0, elevatorState.elevatorHeightMeters.get(), new Rotation3d());
    Pose3d elbowPos =
        new Pose3d(
            elevatorPos.getX(),
            elevatorPos.getY(),
            elevatorPos.getZ(),
            new Rotation3d(0, elbowState.elbowPitchDegrees.get(), 0));

    AEMLogger.recordOutput(
        "SensorRobotState/MechanismPositions", new Pose3d[] {elevatorPos, elbowPos});
  }
}
