package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class ShooterIOReal implements ShooterIO {
  TalonFX shooterMotor = new TalonFX(15);
  TalonFX followerMotor = new TalonFX(16);

  Follower followerControl = new Follower(15, MotorAlignmentValue.Opposed);

  TalonFXConfiguration motorConfig = new TalonFXConfiguration();

  double shooterMotorSpeed = 0.0;
  double targetShooterMotorVelocity = 0.0;

  public ShooterIOReal() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = shooterKS.get();
    slot0Configs.kV = shooterKV.get();
    slot0Configs.kA = shooterKA.get();
    slot0Configs.kP = shooterKP.get();
    slot0Configs.kI = shooterKI.get();
    slot0Configs.kD = shooterKD.get();

    shooterMotor.getConfigurator().apply(motorConfig);
    followerMotor.getConfigurator().apply(motorConfig);
  }

  @Override
  public void SetShooterSpeed(double speed) {
    shooterMotor.set(speed);
    followerMotor.setControl(followerControl);
    shooterMotorSpeed = speed;
  }

  @Override
  public void SetShooterVelocity(double vel) {
    shooterMotor.setControl(
        new VelocityVoltage(-(vel / 60))); // convert to rps and then half because two motors
    followerMotor.setControl(followerControl);
    targetShooterMotorVelocity = vel;
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = shooterKS.get();
    slot0Configs.kV = shooterKV.get();
    slot0Configs.kA = shooterKA.get();
    slot0Configs.kP = shooterKP.get();
    slot0Configs.kI = shooterKI.get();
    slot0Configs.kD = shooterKD.get();

    shooterMotor.getConfigurator().apply(motorConfig);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.shooterMotorSpeed = shooterMotorSpeed;
    inputs.targetShooterMotorVelocity = targetShooterMotorVelocity;
    inputs.shooterMotorVelocity = shooterMotor.getVelocity().getValueAsDouble();
  }
}
