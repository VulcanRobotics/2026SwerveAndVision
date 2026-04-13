package frc.robot.subsystems.intake;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.BatteryLogger;
import org.littletonrobotics.junction.Logger;

public class IntakeSubsystem extends SubsystemBase {

  IntakeIO io;

  final IntakeIOInputsAutoLogged intakeInputs = new IntakeIOInputsAutoLogged();

  private final BatteryLogger intakeMotorBatLogger = new BatteryLogger("/Intake/IntakeMotor");

  public IntakeSubsystem(IntakeIO newIo) {
    io = newIo;
  }

  public void SetIntakeMotorVelocity(AngularVelocity velocity) {
    io.SetIntakeMotorVelocity(velocity);
  }

  public void StopIntakeMotors() {
    io.StopIntakeMotors();
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  public boolean SetDeployMotorPosition(double position) {
    return io.SetDeployMotorPosition(position);
  }

  @Override
  public void periodic() {
    io.updateInputs(intakeInputs);

    Logger.processInputs("Intake", intakeInputs);

    intakeMotorBatLogger.UpdateCapacityMeasurement(
        intakeInputs.intakeMotorStatorCurrent, intakeInputs.intakeMotorSupplyCurrent);
  }
}
