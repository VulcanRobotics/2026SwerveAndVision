package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;

public class TurretIOSim implements TurretIO {
  // AngularVelocity shooterMotorVelocity = RPM.of(0);
  Angle targetAngle = Degrees.of(0);
  Angle currentAngle = Degrees.of(0);

  @Override
  public boolean SetTurretAngle(Angle angle) {
    currentAngle = targetAngle;
    targetAngle = angle;
    return true;
  }

  @Override
  public Angle GetTurretAngle() {
    return currentAngle;
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    inputs.targetTurretAngle = targetAngle;
    inputs.currentTurretAngle = currentAngle;
  }
}
