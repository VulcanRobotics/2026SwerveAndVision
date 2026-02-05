package frc.robot.subsystems.turret;

import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {

  @AutoLog
  public static class TurretIOInputs {
    public double turretAngle;
  }

  public default boolean SetTurretAngle(double angle) {
    return false;
  }

  public default void updateInputs(TurretIOInputs inputs) {}
}
