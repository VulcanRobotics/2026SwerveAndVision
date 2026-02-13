package frc.robot.subsystems.turret;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class TurretSubsystem extends SubsystemBase {

  TurretIO io;

  public TurretSubsystem(TurretIO newIo) {
    io = newIo;
  }

  public boolean SetTurretAngle(Angle angle) {
    return io.SetTurretAngle(angle);
  }

  public Angle GetTurretAngle() {
    return io.GetTurretAngle();
  }
}
