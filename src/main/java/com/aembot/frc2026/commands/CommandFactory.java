package com.aembot.frc2026.commands;

import com.aembot.frc2026.constants.RobotRuntimeConstants;
import com.aembot.frc2026.state.RobotStateYearly;
import com.aembot.frc2026.subsystems.elbow.ElbowSubsystem;
import com.aembot.frc2026.subsystems.elevator.ElevatorSubsystem;
import com.aembot.lib.core.logging.AEMLogger;
import com.aembot.lib.core.logging.log_entries.LogEntry;
import com.aembot.lib.subsystems.drive.DriveSubsystem;
import com.aembot.lib.subsystems.drive.commands.JoystickDriveCommand;
import com.aembot.lib.subsystems.intake.generic.run.IntakeRollerSubsystem;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RepeatCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.Set;

public final class CommandFactory {
  /**
   * Stores the positions of each mechanism for each position of the arm. I thought this might be
   * slightly nicer than storing individual constants It also might be cursed... i don't really have
   * the spoons to decide that rn
   */
  private enum ArmPosition {
    // FIXME measure
    STOW(0, -146.25),
    INTAKE(0.2, 16),
    PLACE_LOW(0.4, 0),
    PLACE_HIGH(1.08, 15.820313);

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
  private final IntakeRollerSubsystem intakeSubsystem;

  private ArmPosition placePosition = ArmPosition.PLACE_LOW;

  private double elevatorOffset = 0.0;

  private LogEntry<Double> elevatorOffsetLog =
      new LogEntry<>("CommandFactory/elevatorOffset", Double.class, () -> this.elevatorOffset);

  public CommandFactory(
      DriveSubsystem driveSubsystem,
      ElevatorSubsystem elevatorSubsystem,
      ElbowSubsystem elbowSubsystem,
      IntakeRollerSubsystem intakeSubsystem) {
    this.driveSubsystem = driveSubsystem;
    this.elevatorSubsystem = elevatorSubsystem;
    this.elbowSubsystem = elbowSubsystem;
    this.intakeSubsystem = intakeSubsystem;

    // for test purposes
    new Trigger(DriverStation::isEnabled)
        .onTrue(new InstantCommand(() -> this.elevatorOffset = 0.0));
  }

  public void logCommands() {
    AEMLogger.recordOutput("/CommandFactory/elevatorOffset", elevatorOffset);
    AEMLogger.recordOutput("/CommandFactory/atSetpoints", this.getArmAtTargets());
  }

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
   * Waits for a short time for the setpoints to update before waiting for the arm joints to reach
   * their target poses
   */
  private Command waitForArmAtTargets() {
    return new WaitCommand(2 / 20).andThen(new WaitUntilCommand(this::getArmAtTargets));
  }

  /**
   * Shrimple command to move the arm to the given target pose. Moves the elbow into stow for
   * elevator transit, before moving it back out for the final position
   *
   * @param targetPose
   * @return
   */
  private Command armToPose(ArmPosition targetPose) {
    return new ParallelCommandGroup(
            elevatorSubsystem.smartPositionSetpointCommand(() -> targetPose.elevatorHeightM),
            elbowSubsystem.smartPositionSetpointCommand(() -> targetPose.elbowPitchDeg))
        .withName(targetPose.name());

    // return elbowSubsystem
    //     .smartPositionSetpointCommand(() -> ArmPosition.STOW.elbowPitchDeg)
    //     .withDeadline(waitForArmAtTargets())
    //     .andThen(
    //         elevatorSubsystem
    //             .smartPositionSetpointCommand(() -> targetPose.elevatorHeightM + elevatorOffset)
    //             .withDeadline(waitForArmAtTargets())
    //             .andThen(
    //                 elbowSubsystem.smartPositionSetpointCommand(() -> targetPose.elbowPitchDeg)))
    //     .withName(targetPose.name());
  }

  /**
   * Intended for use as command finallyDo. Moves the arm to stow if there's no other pose intended.
   */
  private void endPose(boolean interrupted) {
    if (!interrupted) {
      CommandScheduler.getInstance().schedule(stow());
    }
  }

  /**
   * @return A command to move the arm to stow
   */
  public Command stow() {
    return armToPose(ArmPosition.STOW);
  }

  public Command intake() {
    return armToPose(ArmPosition.INTAKE)
        .alongWith(waitForArmAtTargets().andThen(intakeSubsystem.runRollerCommand()))
        .finallyDo(this::endPose)
        .withName("intake");
  }

  private Command placeImpl(ArmPosition pose) {
    // if we get vision i can add outtake here
    return armToPose(pose).alongWith(waitForArmAtTargets().finallyDo(this::endPose));
  }

  public Command placeHigh() {
    return placeImpl(ArmPosition.PLACE_HIGH);
  }

  public Command placeLow() {
    return placeImpl(ArmPosition.PLACE_LOW);
  }

  // public Command place() {
  //   return new InstantCommand(() -> prevPosition = placePosition)
  //       .andThen(placeImpl(placePosition).onlyWhile(() -> prevPosition != placePosition))
  //       // hehe recursion go brrrrr
  //       .andThen(new DeferredCommand(this::place, Set.of(elevatorSubsystem, elbowSubsystem)));
  // }

  public Command place() {
    // funni recursion shenanigans so i'll change position if the op changes it while up
    return new DeferredCommand(
        () -> {
          ArmPosition initPose = placePosition;

          return placeImpl(initPose)
              .onlyWhile(() -> initPose != placePosition)
              .andThen(this.place());
        },
        Set.of(elevatorSubsystem, elbowSubsystem));
  }

  public Command setPlaceHigh() {
    return new InstantCommand(() -> this.placePosition = ArmPosition.PLACE_HIGH);
  }

  public Command setPlaceLow() {
    return new InstantCommand(() -> this.placePosition = ArmPosition.PLACE_LOW);
  }

  public Command offsetElevatorUp() {
    return new RepeatCommand(
        new InstantCommand(() -> this.elevatorOffset += 0.1 / 20).andThen(new WaitCommand(1 / 20)));
  }

  public Command offsetElevatorDown() {
    return new RepeatCommand(
        new InstantCommand(() -> this.elevatorOffset -= 0.1 / 20).andThen(new WaitCommand(1 / 20)));
  }
}
