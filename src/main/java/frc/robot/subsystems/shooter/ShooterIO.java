package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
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
    public AngularVelocity targetShooterMotorVelocity = RPM.of(0);
    public AngularVelocity shooterMotorVelocity = RPM.of(0);

    public double leaderMotorStatorCurrent = 0.0;
    public double followerMotorStatorCurrent = 0.0;

    public double leaderMotorSupplyCurrent = 0.0;
    public double followerMotorSupplyCurrent = 0.0;
  }

  public default boolean SetShooterVelocity(AngularVelocity velocity) {
    return false;
  }

  public default void StopVelocityCommand() {}

  public default void ApplyPID() {}

  public default void updateInputs(ShooterIOInputs inputs) {}
}
