package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Amps;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
  TalonFX deployMotor = new TalonFX(10);
  TalonFX intakeMotor = new TalonFX(11);
  CANcoder deployEncoder = new CANcoder(9);

  TalonFXConfiguration deployMotorConfig = new TalonFXConfiguration();
  TalonFXConfiguration intakeMotorConfig = new TalonFXConfiguration();

  double intakeMotorSpeed = 0.0;
  double deployMotorPostion = 0.0;
  double deployMotorTargetPostion = 0.0;

  public IntakeIOReal() {

    var slot0Configs = deployMotorConfig.Slot0;
    slot0Configs.kS = deployKS.get();
    slot0Configs.kV = deployKV.get();
    slot0Configs.kA = deployKA.get();
    slot0Configs.kP = deployKP.get();
    slot0Configs.kI = deployKI.get();
    slot0Configs.kD = deployKD.get();

    deployMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 300;
    deployMotorConfig.MotionMagic.MotionMagicAcceleration = 500;
    deployMotorConfig.MotionMagic.MotionMagicJerk = 1600;
    deployMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    deployMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    deployMotorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    deployMotor.setNeutralMode(NeutralModeValue.Coast);

    deployMotor.getConfigurator().apply(deployMotorConfig);

    intakeMotorConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

    intakeMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    intakeMotorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    intakeMotor.getConfigurator().apply(intakeMotorConfig);

    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();

    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.Clockwise_Positive;

    deployEncoder.getConfigurator().apply(encoderConfig);

    ZeroEncoder();
  }

  public void ZeroEncoder() {
    var offset =
        deployEncoder.getPosition().getValueAsDouble()
            - Constants.Intake.kDeployEncoderZeroPosition;

    SmartDashboard.putNumber("INTAKE OFFSET", offset);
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
    var slot0Configs = deployMotorConfig.Slot0;
    slot0Configs.kS = deployKS.get();
    slot0Configs.kV = deployKV.get();
    slot0Configs.kA = deployKA.get();
    slot0Configs.kP = deployKP.get();
    slot0Configs.kI = deployKI.get();
    slot0Configs.kD = deployKD.get();

    deployMotor.getConfigurator().apply(deployMotorConfig);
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

    inputs.intakeMotorStatorCurrent = intakeMotor.getStatorCurrent().getValue().in(Amps);
    inputs.intakeMotorSupplyCurrent = intakeMotor.getSupplyCurrent().getValue().in(Amps);
  }
}
