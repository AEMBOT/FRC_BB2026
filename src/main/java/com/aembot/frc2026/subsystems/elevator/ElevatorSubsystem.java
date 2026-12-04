package com.aembot.frc2026.subsystems.elevator;

import java.util.stream.Stream;

import com.aembot.frc2026.config.subsystems.elevator.ElevatorConfiguration;
import com.aembot.lib.config.motors.MotorFollowersConfiguration;
import com.aembot.lib.core.motors.MotorInputs;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.containers.CompoundMotorIO;
import com.aembot.lib.subsystems.base.MotorFollowerSubsystem;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

public class ElevatorSubsystem extends MotorFollowerSubsystem<MotorInputs, MotorIO, TalonFXConfiguration> {
    public ElevatorSubsystem(
        ElevatorConfiguration<TalonFXConfiguration> config,
        CompoundMotorIO<MotorIO> motorIOContainer
    ) {
        super(
            Stream.generate(MotorInputs::new)
                .limit(motorIOContainer.kMotors.size())
                .toArray(MotorInputs[]::new),
            motorIOContainer,
            config
        );

        this.setEncoderPosition(config.kStartPosM);
    }
}
