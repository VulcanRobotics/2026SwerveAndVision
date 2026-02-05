package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

public class ShooterIOReal implements ShooterIO {
  TalonFX shooterMotor = new TalonFX(15);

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
  }

  @Override
  public void SetShooterSpeed(double speed) {
    shooterMotor.set(speed);
    shooterMotorSpeed = speed;
  }

  @Override
  public void SetShooterVelocity(double vel) {
    shooterMotor.setControl(new MotionMagicVelocityVoltage(vel / 60));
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
