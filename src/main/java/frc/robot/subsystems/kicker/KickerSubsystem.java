package frc.robot.subsystems.kicker;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.BatteryLogger;
import org.littletonrobotics.junction.Logger;

public class KickerSubsystem extends SubsystemBase {
  private final KickerIO io;
  private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();

  private final BatteryLogger kickerMotorBatLogger = new BatteryLogger("/Kicker/KickerMotor");

  public KickerSubsystem(KickerIO io) {
    this.io = io;
  }

  public boolean SetKickerVelocity(AngularVelocity velocity) {
    return io.SetKickerVelocity(velocity);
  }

  public void StopVelocityCommand() {
    io.StopVelocityCommand();
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Kicker", inputs);

    kickerMotorBatLogger.UpdateCapacityMeasurement(
        inputs.kickerMotorStatorCurrent, inputs.kickerMotorSupplyCurrent);
  }
}
