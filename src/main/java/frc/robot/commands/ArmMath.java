// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import frc.robot.subsystems.arm.ArmConstants;

/** The ArmMath class holds all the math to calculate the arms movement to its next position */
public class ArmMath {

    /**  Constructor for the ArmMath class */
    public ArmMath() {}

    /** calculateArmAngle returns an angle in radians for the arm to go to based off of the distance from the robot to an april tag
     * @param distanceX the distance from the robot to the april tag in the x direction
     * @param distanceY the distance from the robot to the april tag in the y direction
     * @return the angle in radians for the arm to go to
     */
    public Angle calculateArmAngle(Distance distanceX, Distance distanceY) {
        return Radians.of(Math.atan2(distanceY.in(Meters), distanceX.in(Meters)));
    }

    /** calculateArmLength returns a distance in meters for the arm to extend to based off of the distance from the robot to an april tag and the angle of the arm
     * @param distanceX the distance from the robot to the april tag in the x direction
     * @param distanceY the distance from the robot to the april tag in the y direction
     * @param thetaSetpoint the angle of the arm in radians
     * @return the distance in meters for the arm to extend to
     */
    public Distance calculateArmLength(Distance distanceX, Distance distanceY, Angle thetaSetpoint) {
        Distance armLength = 
            Meters.of(Math.sqrt(Math.pow(distanceX.in(Meters), 2) + Math.pow(distanceY.in(Meters), 2)));

        if(thetaSetpoint.lt(ArmConstants.PivotConstants.DangerZoneAngleFront) || thetaSetpoint.gt(ArmConstants.PivotConstants.DangerZoneAngleBack)) {
          if (armLength.gte(ArmConstants.ExtensionConstants.maxExtension)) {
            return ArmConstants.ExtensionConstants.maxExtension.div(ArmConstants.PivotConstants.DangerDivisor);
          } else if (armLength.lte(ArmConstants.ExtensionConstants.minExtension)) {
            return ArmConstants.ExtensionConstants.minExtension.div(ArmConstants.PivotConstants.DangerDivisor);
          } else {
            return armLength.div(ArmConstants.PivotConstants.DangerDivisor);
          }
        } else {
          if (armLength.gte(ArmConstants.ExtensionConstants.maxExtension)) {
            return ArmConstants.ExtensionConstants.maxExtension;
          } else if (armLength.lte(ArmConstants.ExtensionConstants.minExtension)) {
            return ArmConstants.ExtensionConstants.minExtension;
          } else {
            return armLength;
          }
        }
    }
}
