package com.aembot.frc2026.subsystems.elbow.io;

import com.aembot.lib.core.encoders.interfaces.CANCoderIO;
import com.aembot.lib.core.encoders.io.CANCoderSimIO;
import com.aembot.lib.core.motors.interfaces.MotorIO;
import com.aembot.lib.core.motors.io.MotorIOTalonFXSim;
import edu.wpi.first.wpilibj.Notifier;

public class ElbowIOSim implements ElbowIO {
  private final MotorIOTalonFXSim kMotor;
  private final CANCoderSimIO kEncoder;

  private final Notifier kSimNotifier;

  public ElbowIOSim(MotorIOTalonFXSim motor, CANCoderSimIO canCoder) {
    this.kMotor = motor;
    this.kEncoder = canCoder;
    this.kSimNotifier = new Notifier(this::updateSim);

    kSimNotifier.setName(kMotor.getName() + "And" + kEncoder.getName() + "SimNotifier");
    kSimNotifier.startPeriodic(0.005);
  }

  private void updateSim() {
    kMotor.updateSimState();
    // We _should_ probably be applying gear ratio here but I'm not super confident in the way our
    // config
    // for GRs works (and I'm pretty sure it's not right.)
    // TODO Look into MotorCANCoderSubsystem refactor / fixes
    kEncoder.updateSimState(
        kMotor.getTalon().getPosition().getValueAsDouble(),
        kMotor.getTalon().getVelocity().getValueAsDouble(),
        kMotor.getTalon().getAcceleration().getValueAsDouble());
  }

  @Override
  public MotorIO getMotor() {
    return kMotor;
  }

  @Override
  public CANCoderIO getCANCoder() {
    return kEncoder;
  }

  @Override
  public void updateLog(String standardPrefix, String inputPrefix) {}
}
