package com.aembot.frc2026.commands;

import com.aembot.frc2026.constants.RobotRuntimeConstants;
import com.aembot.frc2026.state.RobotStateYearly;
import com.aembot.frc2026.subsystems.elbow.ElbowSubsystem;
import com.aembot.frc2026.subsystems.elevator.ElevatorSubsystem;
import com.aembot.lib.subsystems.drive.DriveSubsystem;
import com.aembot.lib.subsystems.drive.commands.JoystickDriveCommand;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public final class CommandFactory {
  /**
   * Stores the positions of each mechanism for each position of the arm. I thought this might be
   * slightly nicer than storing individual constants It also might be cursed... i don't really have
   * the spoons to decide that rn
   */
  private enum ArmPosition {
    // FIXME measure
    STOW(0, 0),
    INTAKE(0, 0),
    PLACE_LOW(0, 0),
    PLACE_HIGH(0, 0);

    public final double elevatorHeightM;
    public final double elbowPitchDeg;

    private ArmPosition(double elevatorHeightM, double elbowPitchDeg) {
      this.elevatorHeightM = elevatorHeightM;
      this.elbowPitchDeg = elbowPitchDeg;
    }
  }

  private final DriveSubsystem driveSubsystem;
  private final ElevatorSubsystem elevatorSubsystem;
  private final ElbowSubsystem elbowSubsystem;

  public CommandFactory(
      DriveSubsystem driveSubsystem,
      ElevatorSubsystem elevatorSubsystem,
      ElbowSubsystem elbowSubsystem) {
    this.driveSubsystem = driveSubsystem;
    this.elevatorSubsystem = elevatorSubsystem;
    this.elbowSubsystem = elbowSubsystem;
  }

  public void logCommands() {}

  public JoystickDriveCommand createDriveJoystickCmd(
      CommandXboxController driverController, Trigger slowModeButton) {
    return DriveCommands.createDriveJoystickCmd(
        driveSubsystem, driverController.getHID(), () -> slowModeButton.getAsBoolean());
  }

  public Command resetOdometryHeading() {
    return new InstantCommand(
        () -> {
          Translation2d robotTranslation =
              RobotStateYearly.get().getLatestFieldRobotPose().getTranslation();
          Rotation2d robotRotation =
              RobotRuntimeConstants.isBlueAlliance() ? Rotation2d.kZero : Rotation2d.k180deg;
          driveSubsystem.resetPose(new Pose2d(robotTranslation, robotRotation));
        });
  }

  /** Gets whether or not all the arm joints have reached their setpoints. */
  private boolean getArmAtTargets() {
    return RobotStateYearly.get().getElevatorState().atTarget.get()
        && RobotStateYearly.get().getElbowState().atTarget.get();
  }

  /**
   * Shrimple command to move the arm to the given target pose
   *
   * @param targetPose
   * @return
   */
  public Command armToPose(ArmPosition targetPose) {
    return new ParallelCommandGroup(
        elevatorSubsystem.smartPositionSetpointCommand(() -> targetPose.elevatorHeightM),
        elbowSubsystem.smartPositionSetpointCommand(() -> targetPose.elbowPitchDeg));
  }
}
