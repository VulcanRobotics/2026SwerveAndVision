package frc.robot.subsystems.kicker;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Kicker extends SubsystemBase {
  private final KickerIO io;
  private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();
  private final double targetSpeed = 50.0;

  public Kicker(KickerIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Kicker", inputs);
  }

  public void run() {
    io.setVoltage(12.0);
  }

  public void stop() {
    io.setVoltage(0.0);
  }

  public boolean atSpeed() {
    return inputs.velocityRPM >= targetSpeed;
  }
}
