package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IntakeSubsystem extends SubsystemBase {

  IntakeIO io;

  final IntakeIOInputsAutoLogged intakeInputs = new IntakeIOInputsAutoLogged();

  public IntakeSubsystem(IntakeIO newIo) {
    io = newIo;
  }

  public void SetIntakeMotorSpeed(double speed) {
    io.SetIntakeMotorSpeed(speed);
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
  }
}
