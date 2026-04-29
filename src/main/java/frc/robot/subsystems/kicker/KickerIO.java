package frc.robot.subsystems.kicker;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface KickerIO {
  public LoggedNetworkNumber kickerKP =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KP", Constants.Kicker.kKickerKP);
  public LoggedNetworkNumber kickerKI =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KI", Constants.Kicker.kKickerKI);
  public LoggedNetworkNumber kickerKD =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KD", Constants.Kicker.kKickerKD);
  public LoggedNetworkNumber kickerKS =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KS", Constants.Kicker.kKickerKS);
  public LoggedNetworkNumber kickerKV =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KV", Constants.Kicker.kKickerKV);
  public LoggedNetworkNumber kickerKA =
      new LoggedNetworkNumber("/Tuning/Kicker/KickerMotor/KA", Constants.Kicker.kKickerKA);

  @AutoLog
  class KickerIOInputs {
    public AngularVelocity kickerMotorVelocity = RPM.of(0);
    public AngularVelocity targetKickerMotorVelocity = RPM.of(0);

    public double kickerMotorStatorCurrent = 0.0;
    public double kickerMotorSupplyCurrent = 0.0;
  }

  default void ApplyPID() {}

  default void updateInputs(KickerIOInputs inputs) {}

  default boolean SetKickerVelocity(AngularVelocity velocity) {
    return false;
  }

  public default void StopVelocityCommand() {}
}
