package frc.robot.subsystems.turret;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.*;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface TurretIO {

  public LoggedNetworkNumber turretKP =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KP", Constants.Turret.kTurretKP);
  public LoggedNetworkNumber turretKI =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KI", Constants.Turret.kTurretKI);
  public LoggedNetworkNumber turretKD =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KD", Constants.Turret.kTurretKD);
  public LoggedNetworkNumber turretKS =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KS", Constants.Turret.kTurretKS);
  public LoggedNetworkNumber turretKV =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KV", Constants.Turret.kTurretKV);
  public LoggedNetworkNumber turretKA =
      new LoggedNetworkNumber("/Tuning/Turret/TurretMotor/KA", Constants.Turret.kTurretKA);

  @AutoLog
  public static class TurretIOInputs {
    public Angle targetTurretAngle = Degrees.of(0);
    public Angle currentTurretAngle = Degrees.of(0);
  }

  public default void SetTurretMotorSpeed(double speed) {}

  public default boolean SetTurretAngle(Angle angle) {
    return false;
  }

  public default void ResetTurretController() {}

  public default Angle GetTurretAngle() {
    return null;
  }

  public default void ApplyPID() {}

  public default void updateInputs(TurretIOInputs inputs) {}
}
