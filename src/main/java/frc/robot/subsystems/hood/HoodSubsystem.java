package frc.robot.subsystems.hood;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class HoodSubsystem extends SubsystemBase {

  HoodIO io;

  final HoodIOInputsAutoLogged hoodInputs = new HoodIOInputsAutoLogged();

  public HoodSubsystem(HoodIO newIo) {
    io = newIo;
  }

  @Override
  public void periodic() {
    io.updateInputs(hoodInputs);
  }

  public void SetHoodSpeed(double speed) {
    io.SetHoodSpeed(speed);
  }

  public boolean SetHoodAngle(Angle angle) {
    return io.SetHoodAngle(angle);
  }

  public void ApplyPID() {
    io.ApplyPID();
  }
}
