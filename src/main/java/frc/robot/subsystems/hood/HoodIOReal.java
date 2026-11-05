package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class HoodIOReal implements HoodIO {

  SparkMax hoodMotor = new SparkMax(19, MotorType.kBrushless);

  SparkMaxConfig motorConfig = new SparkMaxConfig();

  Angle targetHoodAngle = Degrees.of(0);

  SparkClosedLoopController hoodController;

  public HoodIOReal() {
    hoodController = hoodMotor.getClosedLoopController();

    ClosedLoopConfig closedLoop = motorConfig.closedLoop;

    closedLoop.p(hoodKP.get());
    closedLoop.i(hoodKI.get());
    closedLoop.d(hoodKD.get());

    closedLoop.feedForward.kS(hoodKS.get());
    closedLoop.feedForward.kA(hoodKA.get());
    closedLoop.feedForward.kV(hoodKV.get());
    closedLoop.feedForward.kG(Constants.Hood.hoodKG);

    motorConfig.idleMode(IdleMode.kBrake);

    motorConfig.inverted(false);

    hoodMotor.configure(
        motorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    hoodMotor.getEncoder().setPosition(0); // in rotations
  }

  @Override
  public void updateInputs(HoodIOInputs inputs) {
    inputs.currentHoodAngle = GetHoodAngle().in(Degrees);
    inputs.targetHoodAngle = targetHoodAngle.in(Degrees);

    SmartDashboard.putNumber("hood motor angle (rotations)", GetMotorEncoderPosition());
  }

  @Override
  public void SetHoodSpeed(double speed) {
    hoodMotor.set(speed);
  }

  @Override
  public boolean SetHoodAngle(Angle angle) {
    Angle currentAngle = GetHoodAngle();
    System.out.println(angle);
    angle =
        Degrees.of(
            MathUtil.clamp(
                angle.in(Degrees),
                Constants.Hood.minAngle.in(Degrees),
                Constants.Hood.maxAngle.in((Degrees))));

    hoodController.setSetpoint(
        angle
            .minus(Constants.Hood.minAngle)
            .times(Constants.Hood.outputToMotorGearRatio)
            .in(Rotations),
        ControlType.kPosition);

    targetHoodAngle = angle;
    System.out.println(targetHoodAngle);
    System.out.println("--");

    return currentAngle.minus(angle).abs(Degrees) < Constants.Hood.hoodAngleThreshold.in(Degrees);
  }

  @Override
  public Angle GetHoodAngle() {
    return Constants.Hood.minAngle.plus(
        Rotations.of(GetMotorEncoderPosition() / Constants.Hood.outputToMotorGearRatio));
  }

  private double GetMotorEncoderPosition() {
    return hoodMotor.getEncoder().getPosition();
  }

  @Override
  public void ApplyPID() {
    ClosedLoopConfig closedLoop = motorConfig.closedLoop;

    closedLoop.p(hoodKP.get());
    closedLoop.i(hoodKI.get());
    closedLoop.d(hoodKD.get());

    closedLoop.feedForward.kS(hoodKS.get());
    closedLoop.feedForward.kA(hoodKA.get());
    closedLoop.feedForward.kV(hoodKV.get());

    hoodMotor.configure(
        motorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
  }
}
