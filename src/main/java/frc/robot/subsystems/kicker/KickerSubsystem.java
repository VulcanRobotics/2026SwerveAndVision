package frc.robot.subsystems.kicker;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.BatteryLogger;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class KickerSubsystem extends SubsystemBase {
  private final KickerIO io;
  private final KickerIOInputsAutoLogged inputs = new KickerIOInputsAutoLogged();

  private final BatteryLogger kickerMotorBatLogger = new BatteryLogger("/Kicker/KickerMotor");

  public KickerSubsystem(KickerIO io) {
    this.io = io;
  }

  public void SetKickerVelocity(AngularVelocity velocity) {
    io.SetKickerVelocity(velocity);
  }

  public void StopVelocityCommand() {
    io.StopVelocityCommand();
  }

  public boolean AtSpeed() {
    return Math.abs(
            inputs.kickerMotorVelocity.magnitude() - inputs.targetKickerMotorVelocity.magnitude())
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

    kickerMotorBatLogger.UpdateCapacityMeasurement(
        inputs.kickerMotorStatorCurrent, inputs.kickerMotorSupplyCurrent);
  }
}
