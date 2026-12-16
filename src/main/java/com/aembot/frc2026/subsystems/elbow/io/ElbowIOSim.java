package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOTalonFXSim;

import edu.wpi.first.wpilibj.Notifier;

public class ElbowIOSim implements ElbowIO {
    private final MotorIOTalonFXSim kMotor;

    private final Notifier kSimNotifier;

    public ElbowIOSim(MotorIOTalonFXSim motor) {
        this.kMotor = motor;
        this.kSimNotifier = new Notifier(motor::updateSimState);

        kSimNotifier.setName(kMotor.getName() + "SimNotifier");
        kSimNotifier.startPeriodic(0.005);
    }

    @Override
    public MotorIO getMotor() {
        return kMotor;
    }

    @Override
    public void updateLog(String standardPrefix, String inputPrefix) {}
}
