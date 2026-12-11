// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmConstants;
import frc.robot.subsystems.arm.ArmPosition;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoAlignArm extends Command {
  public Arm arm;
  ArmMath armMath;
  public Distance distanceX;
  public Distance distanceY;

  public Angle thetaSetpoint;
  public Distance armLength;
  /**
   * Creates a new AutoAlignArm Command.
   *
   * @param arm The arm subsystem
   * @param xMeters The distance from the center of the robot to the april tag in the x direction
   * @param yMeters The distance from the center of the robot to the april tag in the y direction
   */
  public AutoAlignArm(
      Arm arm,
      double xMeters,
      double yMeters,
      ArmPosition goalOffsets) { // xMeters and yMeters should be from the camera to the april tag

    addRequirements(arm);
    this.arm = arm;
    armMath = new ArmMath();

    distanceX =
        Meters.of(xMeters).plus(ArmConstants.offsetFromCameraX).plus(goalOffsets.getXOffset());
    distanceY =
        Meters.of(yMeters)
            .minus(ArmConstants.offsetFromCameraY)
            .plus(
                goalOffsets
                    .getYOffset()); // Check signs, may need to be plus instead of minus for camera
    // offset
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    thetaSetpoint = armMath.calculateArmAngle(distanceX, distanceY);
    armLength = armMath.calculateArmLength(distanceX, distanceY, thetaSetpoint);

    arm.setPivotPosition(thetaSetpoint);
    arm.setExtensionPosition(armLength);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
