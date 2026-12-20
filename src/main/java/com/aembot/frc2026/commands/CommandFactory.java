package com.aembot.frc2026.commands;

import java.util.ArrayList;
import java.util.function.DoubleSupplier;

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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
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
    STOW(0.1, -90.703125),
    INTAKE(0.2 - 0.062 + 0.038, 16),
    PLACE(0.843957, 15.820313);

    public final double elevatorHeightM;
    public final double elbowPitchDeg;

    private ArmPosition(double elevatorHeightM, double elbowPitchDeg) {
      this.elevatorHeightM = elevatorHeightM;
      this.elbowPitchDeg = elbowPitchDeg;
    }
  }

  private double ELEVATOR_TEMP_OFFSET_DEADZONE = 0.1;
  private double ELEVATOR_TEMP_OFFSET_MULTIPLIER = 0.15;

  private final DriveSubsystem driveSubsystem;
  private final ElevatorSubsystem elevatorSubsystem;
  private final ElbowSubsystem elbowSubsystem;
  private final IntakeRollerSubsystem intakeSubsystem;

  // private ArmPosition armPosition = ArmPosition.STOW;

  private double elevatorOffset = 0.0;
  private double elevatorTempOffset = 0.0;
  private ArrayList<Double> elevatorTempOffsetDebounceArray = new ArrayList<>();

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

    elevatorSubsystem.setDefaultCommand(
        elevatorSubsystem
            .smartPositionSetpointCommand(() -> ArmPosition.STOW.elevatorHeightM + elevatorOffset)
            .withName("ElevatorDefaultStow"));
    elbowSubsystem.setDefaultCommand(
        elbowSubsystem
            .smartPositionSetpointCommand(() -> ArmPosition.STOW.elbowPitchDeg)
            .withName("ElbowDefaultStow"));
  }

  public void logCommands() {
    AEMLogger.recordOutput("/CommandFactory/elevatorOffset", elevatorOffset);
    AEMLogger.recordOutput("/CommandFactory/atSetpoints", this.getArmAtTargets());

    SmartDashboard.putNumber("Elevator Offset (meters)", elevatorOffset);
    SmartDashboard.putNumber(
        "Elevator Pos w/ offset (meters)", elevatorSubsystem.getCurrentPosition() + elevatorOffset);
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
   * Shrimple command to move the arm to the given target pose. Moves the elbow into stow for
   * elevator transit, before moving it back out for the final position
   *
   * @param targetPose
   * @return
   */
  private Command armToPose(ArmPosition targetPose) {
    // return new RunCommand(() -> this.armPosition = targetPose);
    return new ParallelCommandGroup(
            elevatorSubsystem.smartPositionSetpointCommand(
                () -> targetPose.elevatorHeightM + elevatorOffset + elevatorTempOffset),
            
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
   * Shrimple command to move the arm to the given target pose. Moves the elbow into stow for
   * elevator transit, before moving it back out for the final position
   *
   * @param targetPose
   * @return
   */
  private Command armToPoseSafe(ArmPosition targetPose) {
    // return new RunCommand(() -> this.armPosition = targetPose);
    return new ParallelCommandGroup(
            elevatorSubsystem.smartPositionSetpointCommand(
                () -> targetPose.elevatorHeightM + elevatorOffset + elevatorTempOffset),
            new WaitCommand(1)
                .andThen(
                    elbowSubsystem.smartPositionSetpointCommand(() -> targetPose.elbowPitchDeg)))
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
   * @return A command to move the arm to stow
   */
  public Command stow() {
    return armToPose(ArmPosition.STOW);
  }

  public Command intake() {
    return armToPose(ArmPosition.INTAKE)
        .alongWith(intakeSubsystem.runRollerCommand())
        .withName("intake");
  }

  // public Command place() {
  //   return new InstantCommand(() -> prevPosition = placePosition)
  //       .andThen(placeImpl(placePosition).onlyWhile(() -> prevPosition != placePosition))
  //       // hehe recursion go brrrrr
  //       .andThen(new DeferredCommand(this::place, Set.of(elevatorSubsystem, elbowSubsystem)));
  // }

  public Command place() {
    // funni recursion shenanigans so i'll change position if the op changes it while up
    return armToPoseSafe(ArmPosition.PLACE);
  }

  public Command offsetElevatorUp() {
    return new RunCommand(() -> this.elevatorOffset += 0.1 / 50);
  }

  public Command offsetElevatorDown() {
    return new RunCommand(() -> this.elevatorOffset -= 0.1 / 50);
  }

  public Command tempOffsetElevator(DoubleSupplier offsetAxis) {
    return new RunCommand(
        () -> {
          double latestOffset;
          if (Math.abs(offsetAxis.getAsDouble()) > ELEVATOR_TEMP_OFFSET_DEADZONE) {
            latestOffset = offsetAxis.getAsDouble() * ELEVATOR_TEMP_OFFSET_MULTIPLIER;
          } else {
            latestOffset = 0;
          }

          elevatorTempOffsetDebounceArray.add(latestOffset);
          if (elevatorTempOffsetDebounceArray.size() > 50)
            elevatorTempOffsetDebounceArray.remove(0);

          double average = 0;
          for (Double offset : elevatorTempOffsetDebounceArray) {
            average += offset;
          }

          average /= elevatorTempOffsetDebounceArray.size();

          elevatorTempOffset = average;
        });
  }
}
