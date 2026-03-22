package frc.robot.subsystems.spindexer;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.BatteryLogger;
import org.littletonrobotics.junction.Logger;

public class SpindexerSubsystem extends SubsystemBase {
  private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();
  private final SpindexerIO io;

  private final BatteryLogger spindexerMotorBatLogger =
      new BatteryLogger("/Spindexer/SpindexerMotor");

  public SpindexerSubsystem(SpindexerIO io) {
    this.io = io;
  }

  public void SetSpindexerVelocity(AngularVelocity velocity) {
    io.SetSpindexerVelocity(velocity);
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Spindexer", inputs);

    spindexerMotorBatLogger.UpdateCapacityMeasurement(
        inputs.spindexerMotorStatorCurrent, inputs.spindexerMotorSupplyCurrent);
  }
}
