package frc.robot.util;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants.ShotParams;
import frc.robot.util.interpolatingMap.InterpolatingDouble;
import frc.robot.util.interpolatingMap.InterpolatingTreeMap;

public class TargetingParameters {
  public Translation2d targetPosition;

  public InterpolatingTreeMap<InterpolatingDouble, ShotParams> dataMap;

  public boolean bypassKickerDelay = false;

  public TargetingParameters(
      Translation2d targetPosition, InterpolatingTreeMap<InterpolatingDouble, ShotParams> dataMap) {

    this.targetPosition = targetPosition;
    this.dataMap = dataMap;
  }

  public TargetingParameters WithKickerDelayBypassValue(boolean bypassKickerDelay) {
    this.bypassKickerDelay = bypassKickerDelay;

    return this;
  }
}
