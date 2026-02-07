package frc.robot.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
// ;import com.google.flatbuffers.Constants;
import frc.robot.Constants;
// import frc.robot.subsystems.intake.IntakeIO.IntakeIOInputs;

public class IntakeIOReal implements IntakeIO {
  TalonFX deployMotor = new TalonFX(10);
  TalonFX intakeMotor = new TalonFX(11);
  CANcoder deployEncoder = new CANcoder(5);
  TalonFXConfiguration deploymotorConfig = new TalonFXConfiguration();

  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;

  public IntakeIOReal() {
    var slot0Configs = deploymotorConfig.Slot0;
    slot0Configs.kS = 0;
    slot0Configs.kV = 0;
    slot0Configs.kA = 0;
    slot0Configs.kP = 0;
    slot0Configs.kI = 0;
    slot0Configs.kD = 0;

    deployMotor.getConfigurator().apply(deploymotorConfig);

    ZeroEncoder();
  }

  public void ZeroEncoder() {
    var offset =
        deployEncoder.getPosition().getValueAsDouble()
            - Constants.Intake.kDeployEncoderZeroPosition;
    deployMotor.setPosition(offset * Constants.Intake.kDeployEncoderZeroPosition);
  }

  @Override
  public boolean SetDeployMotorPosition(double position) {

    double actualpos = deployMotor.getPosition().getValueAsDouble();

    if (Math.abs(actualpos - position) <= Constants.Intake.kDeployMotorAccuracy) {
      return true;
    } else {
      deployMotor.setControl(new MotionMagicVoltage(position));
      deployMotorPostion = position;
      return false;
    }
  }

  @Override
  public void SetIntakeMotorSpeed(double speed) {
    intakeMotor.set(speed);
    intakeMotorSpeed = speed;
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.intakeMotorSpeed = intakeMotorSpeed;
    inputs.deployMotorPostion = deployMotorPostion;
  }
}
