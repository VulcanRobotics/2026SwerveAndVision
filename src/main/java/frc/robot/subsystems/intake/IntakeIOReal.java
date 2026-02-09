package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
  TalonFX deployMotor = new TalonFX(10);
  TalonFX intakeMotor = new TalonFX(11);
  CANcoder deployEncoder = new CANcoder(5);
  TalonFXConfiguration deploymotorConfig = new TalonFXConfiguration();
  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;
  double deployMotorTargetPostion = 0.0;

  public IntakeIOReal() {

    var slot0Configs = deploymotorConfig.Slot0;
    slot0Configs.kS = deployKS.get();
    slot0Configs.kV = deployKV.get();
    slot0Configs.kA = deployKA.get();
    slot0Configs.kP = deployKP.get();
    slot0Configs.kI = deployKI.get();
    slot0Configs.kD = deployKD.get();

    deploymotorConfig.MotionMagic.MotionMagicCruiseVelocity = 300;
    deploymotorConfig.MotionMagic.MotionMagicAcceleration = 500;
    deploymotorConfig.MotionMagic.MotionMagicJerk = 1600;
    // deploymotorConfig.MotorOutput.NeutralMode.Brake;
    deployMotor.setNeutralMode(NeutralModeValue.Brake);

    deployMotor.getConfigurator().apply(deploymotorConfig);

    ZeroEncoder();
  }

  public void ZeroEncoder() {
    var offset =
        deployEncoder.getPosition().getValueAsDouble()
            - Constants.Intake.kDeployEncoderZeroPosition;
    deployMotor.setPosition(offset * Constants.Intake.kDeployEncoderToMotorEncoder);
  }

  @Override
  public boolean SetDeployMotorPosition(double position) {
    // System.out.println(position);
    double actualpos = deployMotor.getPosition().getValueAsDouble();

    if (Math.abs(actualpos - position) <= Constants.Intake.kDeployMotorAccuracy) {
      return true;
    } else {
      deployMotor.setControl(new MotionMagicVoltage(position));
      deployMotorTargetPostion = position;
      return false;
    }
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = deploymotorConfig.Slot0;
    slot0Configs.kS = deployKS.get();
    slot0Configs.kV = deployKV.get();
    slot0Configs.kA = deployKA.get();
    slot0Configs.kP = deployKP.get();
    slot0Configs.kI = deployKI.get();
    slot0Configs.kD = deployKD.get();

    deployMotor.getConfigurator().apply(deploymotorConfig);

    System.out.println("THE COMMAND IS RUNNING ");
  }

  @Override
  public void SetIntakeMotorSpeed(double speed) {
    intakeMotor.set(speed);
    intakeMotorSpeed = speed;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    SmartDashboard.putNumber(
        "Intake Deploy Motor Actual Position:", deployMotor.getPosition().getValueAsDouble());
    SmartDashboard.putNumber(
        "Intake Deploy Encoder Actual Position:", deployEncoder.getPosition().getValueAsDouble());
    inputs.intakeMotorSpeed = intakeMotorSpeed;
    inputs.deployMotorTargetPostion = deployMotorTargetPostion;
    inputs.deployMotorActualPosition = deployMotor.getPosition().getValueAsDouble();
  }
}
