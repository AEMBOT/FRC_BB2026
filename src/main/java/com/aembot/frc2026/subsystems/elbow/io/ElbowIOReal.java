package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOTalonFX;

public class ElbowIOReal implements ElbowIO {
    private final MotorIOTalonFX kMotor;

    public ElbowIOReal(MotorIOTalonFX motor) {
        this.kMotor = motor;
    }

    @Override
    public void updateLog(String standardPrefix, String inputPrefix) {
    }

    @Override
    public MotorIO getMotor() {
        return kMotor;
    }
    
}
