package frc.robot.subsystems.shooter;

import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface ShooterIO {

  public LoggedNetworkNumber shooterKP =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KP", Constants.Shooter.shooterKP);
  public LoggedNetworkNumber shooterKI =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KI", Constants.Shooter.shooterKI);
  public LoggedNetworkNumber shooterKD =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KD", Constants.Shooter.shooterKD);
  public LoggedNetworkNumber shooterKS =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KS", Constants.Shooter.shooterKS);
  public LoggedNetworkNumber shooterKV =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KV", Constants.Shooter.shooterKV);
  public LoggedNetworkNumber shooterKA =
      new LoggedNetworkNumber("/Tuning/Shooter/ShooterMotor/KA", Constants.Shooter.shooterKA);

  @AutoLog
  public static class ShooterIOInputs {
    public double shooterMotorSpeed = 0.0;
    public double targetShooterMotorVelocity = 0.0;
    public double shooterMotorVelocity = 0.0;
  }

  public default void SetShooterSpeed(double speed) {}

  public default void SetShooterVelocity(double vel) {}

  public default void ApplyPID() {}

  public default void updateInputs(ShooterIOInputs inputs) {}
}
