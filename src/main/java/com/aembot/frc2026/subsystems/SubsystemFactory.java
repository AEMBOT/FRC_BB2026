package com.aembot.frc2026.subsystems;

import com.aembot.frc2026.config.subsystems.elbow.ElbowConfiguration;
import com.aembot.frc2026.config.subsystems.elevator.ElevatorConfiguration;
import com.aembot.frc2026.constants.RobotRuntimeConstants;
import com.aembot.frc2026.constants.field.FieldBB2026;
import com.aembot.frc2026.state.RobotStateYearly;
import com.aembot.frc2026.state.SimulatedRobotStateYearly;
import com.aembot.frc2026.subsystems.elbow.ElbowSubsystem;
import com.aembot.frc2026.subsystems.elbow.io.ElbowIO;
import com.aembot.frc2026.subsystems.elbow.io.ElbowIOReal;
import com.aembot.frc2026.subsystems.elbow.io.ElbowIOReplay;
import com.aembot.frc2026.subsystems.elbow.io.ElbowIOSim;
import com.aembot.frc2026.subsystems.elevator.ElevatorSubsystem;
import com.aembot.lib.config.motors.MotorFollowersConfiguration.FollowerConfiguration;
import com.aembot.lib.config.subsystems.intake.generic.run.TalonFXIntakeRollerConfiguration;
import com.aembot.lib.config.subsystems.vision.CameraConfiguration;
import com.aembot.lib.config.subsystems.vision.SimulatedCameraConfiguration;
import com.aembot.lib.constants.fields.YearFieldConstantable;
import com.aembot.lib.core.encoders.io.CANCoderIOHardware;
import com.aembot.lib.core.encoders.io.CANCoderSimIO;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOReplay;
import com.aembot.lib.core.motors.io.MotorIOTalonFX;
import com.aembot.lib.core.motors.io.MotorIOTalonFXSim;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIO;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIOReal;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIOReplay;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIOSim;
import com.aembot.lib.subsystems.aprilvision.AprilVisionSubsystem;
import com.aembot.lib.subsystems.aprilvision.interfaces.AprilCameraIO;
import com.aembot.lib.subsystems.aprilvision.io.AprilCameraReplayIO;
import com.aembot.lib.subsystems.aprilvision.io.Limelight4IOHardware;
import com.aembot.lib.subsystems.aprilvision.io.Limelight4IOSim;
import com.aembot.lib.subsystems.drive.DriveSubsystem;
import com.aembot.lib.subsystems.drive.io.DrivetrainHardwareIO;
import com.aembot.lib.subsystems.drive.io.DrivetrainIOReplay;
import com.aembot.lib.subsystems.drive.io.DrivetrainSimIO;
import com.aembot.lib.subsystems.intake.generic.run.IntakeRollerSubsystem;
import com.aembot.lib.subsystems.intake.generic.run.io.IntakeRollerIO;
import com.aembot.lib.subsystems.intake.generic.run.io.IntakeRollerReplayIO;
import com.aembot.lib.subsystems.intake.generic.run.io.IntakeRollerSimIO;
import com.aembot.lib.subsystems.intake.generic.run.io.TalonFXIntakeRollerHardwareIO;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.List;
import java.util.function.BiFunction;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.VisionSystemSim;

/** Subsystem factories intended to be called from RobotContainer */
public class SubsystemFactory {
  public static DriveSubsystem createDriveSubsystem() {
    switch (RobotRuntimeConstants.MODE) {
      case SIM:
        var io =
            new DrivetrainSimIO(
                RobotRuntimeConstants.ROBOT_CONFIG.getSimulatedDrivetrainConfiguration(),
                RobotRuntimeConstants.ROBOT_CONFIG.getDrivetrainConfiguration(),
                RobotRuntimeConstants.ROBOT_CONFIG.getSwerveConfigurations());

        return new DriveSubsystem(
                RobotRuntimeConstants.ROBOT_CONFIG.getDrivetrainConfiguration(),
                io,
                RobotStateYearly.get())
            .withSetPose(new Pose2d(FieldBB2026.BLUE_STARTING_LINE_X + 0.5, 1.8, Rotation2d.kZero));
      case REPLAY:
        return new DriveSubsystem(
            RobotRuntimeConstants.ROBOT_CONFIG.getDrivetrainConfiguration(),
            new DrivetrainIOReplay(),
            RobotStateYearly.get());
      case REAL:
      default:
        return new DriveSubsystem(
            RobotRuntimeConstants.ROBOT_CONFIG.getDrivetrainConfiguration(),
            new DrivetrainHardwareIO(
                RobotRuntimeConstants.ROBOT_CONFIG.getDrivetrainConfiguration(),
                RobotRuntimeConstants.ROBOT_CONFIG.getSwerveConfigurations()),
            RobotStateYearly.get());
    }
  }

  public static AprilVisionSubsystem createAprilVisionSubsystem() {
    List<CameraConfiguration> configs =
        RobotRuntimeConstants.ROBOT_CONFIG.getCameraConfigurations();
    List<SimulatedCameraConfiguration> simConfigs =
        RobotRuntimeConstants.ROBOT_CONFIG.getSimulatedCameraConfigurations();

    BiFunction<PhotonCameraSim, Transform3d, VisionSystemSim> simCameraRegistrar =
        (cameraSim, cameraTransform) ->
            SimulatedRobotStateYearly.get().addCameraToVisionSimulation(cameraSim, cameraTransform);

    YearFieldConstantable fieldConstants = RobotRuntimeConstants.FIELD;

    AprilCameraIO[] cameraIOs = new AprilCameraIO[configs.size()];

    for (int i = 0; i < cameraIOs.length; i++) {
      switch (RobotRuntimeConstants.MODE) {
        case SIM:
          cameraIOs[i] =
              new Limelight4IOSim(
                  simConfigs.get(i), fieldConstants, RobotStateYearly.get(), simCameraRegistrar);
          break;
        case REPLAY:
          cameraIOs[i] = new AprilCameraReplayIO(configs.get(i));
          break;
        default:
        case REAL:
          cameraIOs[i] =
              new Limelight4IOHardware(configs.get(i), fieldConstants, RobotStateYearly.get());
          break;
      }
    }

    return new AprilVisionSubsystem(RobotStateYearly.get(), cameraIOs);
  }

  public static ElevatorSubsystem createElevatorSubsystem() {
    ElevatorConfiguration<TalonFXConfiguration> config =
        RobotRuntimeConstants.ROBOT_CONFIG.getElevatorConfiguration();
    FollowerConfiguration<TalonFXConfiguration> followerConf =
        RobotRuntimeConstants.ROBOT_CONFIG.getElevatorConfiguration().followerConfigurations.get(0);

    CompoundMotorIO<MotorIO> compoundIO;

    MotorIO leadMotor;
    MotorIO followerMotor;
    switch (RobotRuntimeConstants.MODE) {
      case SIM:
        leadMotor = new MotorIOTalonFXSim(config.leaderSimConfig);
        followerMotor = new MotorIOTalonFXSim(followerConf.simConfig);
        compoundIO = new CompoundMotorIOSim<>(leadMotor, followerMotor);
        break;
      case REPLAY:
        leadMotor = new MotorIOReplay();
        followerMotor = new MotorIOReplay();
        compoundIO = new CompoundMotorIOReplay<>(leadMotor, followerMotor);
        break;
      case REAL:
      default:
        leadMotor = new MotorIOTalonFX(config.leaderConfig);
        followerMotor = new MotorIOTalonFX(followerConf.config);
        compoundIO = new CompoundMotorIOReal<>(leadMotor, followerMotor);
        break;
    }

    return new ElevatorSubsystem(config, compoundIO, RobotStateYearly.get().getElevatorState());
  }

  public static ElbowSubsystem createElbowSubsystem() {
    ElbowConfiguration config = RobotRuntimeConstants.ROBOT_CONFIG.getElbowConfiguration();

    ElbowIO io;
    switch (RobotRuntimeConstants.MODE) {
      case SIM:
        io =
            new ElbowIOSim(
                new MotorIOTalonFXSim(config.kSimMotorConfig),
                new CANCoderSimIO(config.kMotorConfig.canCoderConfiguration));
        break;
      case REPLAY:
        io = new ElbowIOReplay();
        break;
      case REAL:
      default:
        io =
            new ElbowIOReal(
                new MotorIOTalonFX(config.kMotorConfig),
                new CANCoderIOHardware(config.kMotorConfig.canCoderConfiguration));
        break;
    }

    return new ElbowSubsystem(config, io, RobotStateYearly.get().getElbowState());
  }

  public static IntakeRollerSubsystem createRollerSubsystem() {
    TalonFXIntakeRollerConfiguration config =
        RobotRuntimeConstants.ROBOT_CONFIG.getRollerConfiguration();

    IntakeRollerIO io;
    switch (RobotRuntimeConstants.MODE) {
      case SIM:
        io = new IntakeRollerSimIO(config);
        break;
      case REPLAY:
        io = new IntakeRollerReplayIO();
        break;
      case REAL:
      default:
        io = new TalonFXIntakeRollerHardwareIO(config);
        break;
    }

    return new IntakeRollerSubsystem(config, io, RobotStateYearly.get()::setIntakeState);
  }
}
