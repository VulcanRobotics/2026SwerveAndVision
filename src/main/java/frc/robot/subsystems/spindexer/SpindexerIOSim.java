package frc.robot.subsystems.spindexer;


public class SpindexerIOSim implements SpindexerIO {
  private double velocity = 0.0;

  @Override
  public void setVoltage(double volts) {
    velocity = volts * 100;
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.velocityRPM = velocity;
  }
}
