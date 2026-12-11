package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * The ArmConstants class contains constants related to the arm subsystem, including offsets,
 * extension and pivot parameters, and predefined arm positions. These constants are used throughout
 * the arm subsystem for calculations and control.
 */
public class ArmConstants {

  public static final Distance offsetFromCameraX =
      Meters.of(
          0.0); // maybe center of robot, depending on if camera reports center distance or the
  // distance from the camera
  public static final Distance offsetFromCameraY = Meters.of(0.0); // TODO: find values

  public static class ExtensionConstants {
    public static final int extensionID = 1;
    public static final double Kp = 5; // TODO: tune values
    public static final double Ki = 0;
    public static final double Kd = 0;

    public static final double gearRatio = 1;

    public static final Distance maxExtension = Meters.of(1.143);
    public static final Distance minExtension = Meters.of(0.635);

    public static class Sim {
      public static final double massKG =
          Kilograms.convertFrom(6.5, Pounds); // Example mass of the arm
      public static final double lengthMaxMeters = 1.143;
      public static final double lengthMinMeters = .635;
      public static final double drumRadiusMeters = 0.093726;
      public static final double VERTICAL_KG_VOLTS = 0.4;
    }
  }

  public static class PivotConstants {
    public static final int pivotFrontLeft = 2;
    public static final int pivotFrontRight = 3;
    public static final int pivotBackLeft = 4;
    public static final int pivotBackRight = 5;

    public static final double Kp = 5; // TODO: tune values
    public static final double Ki = 0;
    public static final double Kd = 0;

    public static final double gearRatio = 127.5;

    public static final Angle DangerZoneAngleFront = Radians.of(0.5); // TODO: Find values
    public static final Angle DangerZoneAngleBack = Radians.of(2.5);

    public static final double DangerDivisor = 1.5;

    public static class Sim {
      public static final double length = .2286; // Length of the arm
      public static final double MOI =
          SingleJointedArmSim.estimateMOI(
              length, Kilograms.convertFrom(8.5, Pounds)); // Moment of inertia
      public static final double minAngle = 0; // Minimum angle in radians
      public static final double maxAngle = Math.PI; // Maximum angle in radians
    }
  }

  public static class ArmPositions {
    public static final double metersToRotations =
        (2 * Math.PI * ArmConstants.ExtensionConstants.Sim.drumRadiusMeters);

    public static final ArmPosition STOW = new ArmPosition(Radians.of(0), Meters.of(0));

    public static final ArmPosition MAX = new ArmPosition(Radians.of(Math.PI), Meters.of(1.143));
  }
}
