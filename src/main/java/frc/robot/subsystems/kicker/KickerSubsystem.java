package frc.robot.subsystems.kicker;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class KickerSubsystem extends SubsystemBase {
  private final KickerIO io;
  private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();

  public KickerSubsystem(KickerIO io) {
    this.io = io;
  }

  public void SetKickerVelocity(AngularVelocity velocity) {
    io.SetKickerVelocity(velocity);
  }

  public boolean AtSpeed() {
    return Math.abs(
            inputs.kickerMotorVelocity.magnitude() - inputs.kickerMotorTargetVelocity.magnitude())
        <= Constants.Kicker.kKickerVelocityThreshold;
    // Velocity is in RadPS
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Kicker", inputs);
  }
}
