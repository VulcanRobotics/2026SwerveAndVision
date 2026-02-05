package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.Units;

public class SpindexerIOReal implements SpindexerIO {
  private final TalonFX motor = new TalonFX(12);

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public double getVelocity() {
    return motor.getVelocity().getValue().in(Units.RotationsPerSecond);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.velocityRPM = motor.getVelocity().getValueAsDouble() * 60.0;
  }
}
