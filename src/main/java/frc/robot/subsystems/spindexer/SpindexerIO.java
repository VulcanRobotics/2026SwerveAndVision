package frc.robot.subsystems.spindexer;

public interface SpindexerIO {
  default void setVoltage(double volts) {}
  default double getVelocity() { 
    return 0.0; 
}
}
