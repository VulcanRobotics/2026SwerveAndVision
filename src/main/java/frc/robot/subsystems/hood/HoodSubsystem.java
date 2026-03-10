package frc.robot.subsystems.hood;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class HoodSubsystem extends SubsystemBase {

  private final HoodIO io;

  final HoodIOInputsAutoLogged hoodInputs = new HoodIOInputsAutoLogged();

  public HoodSubsystem(HoodIO newIo) {
    io = newIo;
  }

  public void zeroHood() {
    io.zeroHood();
  }

  @Override
  public void periodic() {
    io.updateInputs(hoodInputs);
  }

  public void SetHoodSpeed(double speed) {
    io.SetHoodSpeed(speed);
  }

  public void SetHoodPosition(double position) {
    io.SetHoodPosition(position);
  }

  public void ApplyPID() {
    io.ApplyPID();
  }

  public void SetHalfHoodPosition(double position) {
    io.SetHoodPosition(Constants.Hood.kHalfHoodPos);
  }
}
