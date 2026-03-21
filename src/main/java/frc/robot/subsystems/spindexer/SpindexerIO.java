package frc.robot.subsystems.spindexer;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface SpindexerIO {

  public LoggedNetworkNumber spindexerKP =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KP", Constants.Spindexer.kSpindexerKP);
  public LoggedNetworkNumber spindexerKI =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KI", Constants.Spindexer.kSpindexerKI);
  public LoggedNetworkNumber spindexerKD =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KD", Constants.Spindexer.kSpindexerKD);
  public LoggedNetworkNumber spindexerKS =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KS", Constants.Spindexer.kSpindexerKS);
  public LoggedNetworkNumber spindexerKV =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KV", Constants.Spindexer.kSpindexerKV);
  public LoggedNetworkNumber spindexerKA =
      new LoggedNetworkNumber(
          "/Tuning/Spindexer/SpindexerMotor/KA", Constants.Spindexer.kSpindexerKA);

  @AutoLog
  class SpindexerIOInputs {
    public AngularVelocity spindexerMotorVelocity = RPM.of(0);
    public AngularVelocity targetSpindexerMotorVelocity = RPM.of(0);

    public double spindexerMotorStatorCurrent = 0.0;
    public double spindexerMotorSupplyCurrent = 0.0;
  }

  public default void ApplyPID() {}

  public default void updateInputs(SpindexerIOInputs inputs) {}

  public default void SetSpindexerVelocity(AngularVelocity velocity) {}
}
