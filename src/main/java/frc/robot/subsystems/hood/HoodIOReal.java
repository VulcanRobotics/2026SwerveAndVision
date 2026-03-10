package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class HoodIOReal implements HoodIO {

  TalonFXS hoodMotor = new TalonFXS(19);

  TalonFXSConfiguration motorConfig = new TalonFXSConfiguration();

  Angle targetHoodAngle = Degrees.of(0);

  public HoodIOReal() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = hoodKS.get();
    slot0Configs.kV = hoodKV.get();
    slot0Configs.kA = hoodKA.get();
    slot0Configs.kP = hoodKP.get();
    slot0Configs.kI = hoodKI.get();
    slot0Configs.kD = hoodKD.get();
    slot0Configs.kG = Constants.Hood.hoodKG;

    motorConfig.MotionMagic.MotionMagicCruiseVelocity = 20;
    motorConfig.MotionMagic.MotionMagicAcceleration = 40;

    motorConfig.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;

    hoodMotor.getConfigurator().apply(motorConfig);
    hoodMotor.setNeutralMode(NeutralModeValue.Brake);

    hoodMotor.setPosition(Degrees.of(0));
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.currentHoodAngle = GetHoodAngle().in(Degrees);
    inputs.targetHoodAngle = targetHoodAngle.in(Degrees);

    SmartDashboard.putNumber("hood motor angle", hoodMotor.getPosition().getValue().in(Rotations));
  }

  @Override
  public void SetHoodSpeed(double speed) {
    hoodMotor.set(speed);
  }

  @Override
  public boolean SetHoodAngle(Angle angle) {
    Angle currentAngle = GetHoodAngle();

    angle =
        Degrees.of(
            MathUtil.clamp(
                angle.in(Degrees),
                Constants.Hood.minAngle.in(Degrees),
                Constants.Hood.maxAngle.in((Degrees))));

    if (currentAngle.minus(angle).abs(Degrees) < Constants.Hood.hoodAngleThreshold.in(Degrees)) {
      return true;
    }

    hoodMotor.setControl(
        new MotionMagicVoltage(
            angle.minus(Constants.Hood.minAngle).times(Constants.Hood.outputToMotorGearRatio)));

    targetHoodAngle = angle;
    return false;
  }

  @Override
  public Angle GetHoodAngle() {
    return Constants.Hood.minAngle.plus(
        hoodMotor.getPosition().getValue().div(Constants.Hood.outputToMotorGearRatio));
  }

  @Override
  public void ApplyPID() {
    var slot0Configs = motorConfig.Slot0;
    slot0Configs.kS = hoodKS.get();
    slot0Configs.kV = hoodKV.get();
    slot0Configs.kA = hoodKA.get();
    slot0Configs.kP = hoodKP.get();
    slot0Configs.kI = hoodKI.get();
    slot0Configs.kD = hoodKD.get();

    hoodMotor.getConfigurator().apply(motorConfig);
  }
}
