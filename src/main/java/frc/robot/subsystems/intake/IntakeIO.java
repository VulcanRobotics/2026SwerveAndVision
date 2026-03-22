package frc.robot.subsystems.intake;

import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public interface IntakeIO {

  public LoggedNetworkNumber deployKP =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KP", Constants.Intake.kDeployKP);
  public LoggedNetworkNumber deployKI =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KI", Constants.Intake.kDeployKI);
  public LoggedNetworkNumber deployKD =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KD", Constants.Intake.kDeployKD);
  public LoggedNetworkNumber deployKS =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KS", Constants.Intake.kDeployKS);
  public LoggedNetworkNumber deployKV =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KV", Constants.Intake.kDeployKV);
  public LoggedNetworkNumber deployKA =
      new LoggedNetworkNumber("/Tuning/Intake/DeployMotor/KA", Constants.Intake.kDeployKA);

  @AutoLog
  public static class IntakeIOInputs {
    public double intakeMotorSpeed = 0.0;
    public double deployMotorTargetPostion = 0.0;
    public double deployMotorActualPosition = 0.0;
    public int numFuel = 0;

    public double intakeMotorStatorCurrent = 0.0;
    public double intakeMotorSupplyCurrent = 0.0;
  }

  public default boolean SetDeployMotorPosition(double position) {
    return false;
  }

  public default void ApplyPID() {}

  public default void SetIntakeMotorSpeed(double speed) {}

  public default void updateInputs(IntakeIOInputs inputs) {}
}
