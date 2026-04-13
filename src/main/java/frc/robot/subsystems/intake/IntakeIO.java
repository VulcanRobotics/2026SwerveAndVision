package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.RPM;

import edu.wpi.first.units.measure.AngularVelocity;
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

  public LoggedNetworkNumber intakeKP =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KP", Constants.Intake.kIntakeKP);
  public LoggedNetworkNumber intakeKI =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KI", Constants.Intake.kIntakeKI);
  public LoggedNetworkNumber intakeKD =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KD", Constants.Intake.kIntakeKD);
  public LoggedNetworkNumber intakeKS =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KS", Constants.Intake.kIntakeKS);
  public LoggedNetworkNumber intakeKV =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KV", Constants.Intake.kIntakeKV);
  public LoggedNetworkNumber intakeKA =
      new LoggedNetworkNumber("/Tuning/Intake/IntakeMotor/KA", Constants.Intake.kIntakeKA);

  @AutoLog
  public static class IntakeIOInputs {
    public AngularVelocity intakeMotorVelocity = RPM.of(0);
    public AngularVelocity intakeMotorTargetVelocity = RPM.of(0);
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

  public default void SetIntakeMotorVelocity(AngularVelocity velocity) {}

  public default void StopIntakeMotors() {}

  public default void updateInputs(IntakeIOInputs inputs) {}
}
