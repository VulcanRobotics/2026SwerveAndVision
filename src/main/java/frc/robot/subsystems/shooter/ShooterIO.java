package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO {

  @AutoLog
  public static class ShooterIOInputs {
    public double shooterMotorSpeed = 0.0;
    public double shooterMotorVelocity = 0.0;
  }

  public default void SetShooterSpeed(double speed) {}

  public default void SetShooterVelocity(double vel) {}

  public default void updateInputs(ShooterIOInputs inputs) {}
}
