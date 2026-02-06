package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.hardware.TalonFX;

public class SpindexerIOReal implements SpindexerIO {
  private final TalonFX motor = new TalonFX(12);

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.velocityRPM = motor.getVelocity().getValueAsDouble() * 60.0;
  }
}
