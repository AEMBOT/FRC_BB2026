package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOReplay;

public class ElbowIOReplay implements ElbowIO {
    private final MotorIOReplay kMotor = new MotorIOReplay();

    @Override
    public void updateLog(String standardPrefix, String inputPrefix) {
    }

    @Override
    public MotorIO getMotor() {
        return kMotor;
    }
    
}
