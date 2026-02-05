package frc.robot.subsystems.spindexer;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Spindexer extends SubsystemBase {
  private final SpindexerIO io;

  public Spindexer(SpindexerIO io) {
    this.io = io;
  }

  public void spin() {
    io.setVoltage(6.0);
  }

  public void stop() {
    io.setVoltage(0.0);
  }
}
