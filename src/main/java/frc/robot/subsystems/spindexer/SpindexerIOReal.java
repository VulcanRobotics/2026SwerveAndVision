package frc.robot.subsystems.spindexer;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;

public class SpindexerIOReal implements SpindexerIO {
  private final TalonFX spindexerMotor = new TalonFX(12);
  TalonFXConfiguration spindexerMotorConfig = new TalonFXConfiguration();

  public SpindexerIOReal() {
    var slot0Configs = spindexerMotorConfig.Slot0;
    slot0Configs.kP = spindexerKP.get();
    slot0Configs.kI = spindexerKI.get();
    slot0Configs.kD = spindexerKD.get();
    slot0Configs.kS = spindexerKS.get();
    slot0Configs.kV = spindexerKV.get();
    slot0Configs.kA = spindexerKA.get();

    spindexerMotorConfig.MotionMagic.MotionMagicAcceleration = 1500;
    spindexerMotorConfig.MotionMagic.MotionMagicCruiseVelocity = 600;
    spindexerMotorConfig.MotionMagic.MotionMagicJerk = 300;

    spindexerMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    spindexerMotorConfig.CurrentLimits.StatorCurrentLimit = Constants.globalStatorCurrentLimit;

    spindexerMotor.getConfigurator().apply(spindexerMotorConfig);
  }

  @Override
  public void SetSpindexerVelocity(AngularVelocity velocity) {
    spindexerMotor.setControl(new MotionMagicVelocityVoltage(velocity));
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = spindexerMotorConfig.Slot0;
    slot0Configs.kP = spindexerKP.get();
    slot0Configs.kI = spindexerKI.get();
    slot0Configs.kD = spindexerKD.get();
    slot0Configs.kS = spindexerKS.get();
    slot0Configs.kV = spindexerKV.get();
    slot0Configs.kA = spindexerKA.get();

    spindexerMotor.getConfigurator().apply(spindexerMotorConfig);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    inputs.spindexerMotorVelocity = spindexerMotor.getVelocity().getValue();
  }
}
