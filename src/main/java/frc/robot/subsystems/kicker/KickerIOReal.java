package frc.robot.subsystems.kicker;

import com.ctre.phoenix6.hardware.TalonFX;

public class KickerIOReal implements KickerIO {
  private final TalonFX motor = new TalonFX(13);

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void updateInputs(KickerIOInputs inputs) {
    inputs.velocityRPM = motor.getVelocity().getValueAsDouble() * 60.0;
  }
}
