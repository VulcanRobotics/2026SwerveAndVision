package frc.robot.subsystems.hood;

import edu.wpi.first.units.measure.Angle;
import frc.robot.Constants;
import frc.robot.subsystems.hood.HoodIO.HoodIOInputs;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface HoodIO {

  public LoggedNetworkNumber hoodKP =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KP", Constants.Hood.hoodKP);
  public LoggedNetworkNumber hoodKI =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KI", Constants.Hood.hoodKI);
  public LoggedNetworkNumber hoodKD =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KD", Constants.Hood.hoodKD);
  public LoggedNetworkNumber hoodKS =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KS", Constants.Hood.hoodKS);
  public LoggedNetworkNumber hoodKV =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KV", Constants.Hood.hoodKV);
  public LoggedNetworkNumber hoodKA =
      new LoggedNetworkNumber("/Tuning/hood/hoodMotor/KA", Constants.Hood.hoodKA);
  /*public LoggedNetworkNumber targetSpeed =
  new LoggedNetworkNumber("/Tuning/Hood/TargetHoodSpeed", Constants.Hood.hoodSpeed);*/

  @AutoLog
  public static class HoodIOInputs {
    public double hoodMotorSpeed = 0.0;
    public double hoodMotorTargetPostion = 0.0;
    public double hoodMotorActualPosition = 0.0;
  }

  public default void SetHoodSpeed(double speed) {}

  public default void updateInputs(HoodIOInputs inputs) {}

  public default void SetHoodPosition(double position) {}

  public default boolean SetHoodAngle(Angle angle) {
    return false;
  }

  public default Angle GetHoodAngle() {
    return null;
  }

  public default void ApplyPID() {}
}
