package frc.robot.subsystems.arm;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;

/**
 * The ArmPosition class represents a specific position of the arm, defined by its pivot angle and extension length.
 * It provides methods to retrieve the pivot angle and extension length for use in controlling the arm's movement.
 */
public class ArmPosition {
  Angle pivotAngle;
  Distance extensionLength;

  /**
   * Constructor for the ArmPosition class. Initializes the pivot angle and extension length for a specific arm position.
   * @param pivotAngle The desired pivot angle in radians.
   * @param extensionLength The desired extension length in meters.
   */
  public ArmPosition(Angle pivotAngle, Distance extensionLength) {
    this.pivotAngle = pivotAngle; // Radians
    this.extensionLength = extensionLength; // Meters
  }

  /**
   * Gets the pivot angle of the arm position.
   * @return The pivot angle in radians.
   */
  public Angle getPivotAngle() {
    return pivotAngle;
  }

  /**
   * Gets the extension length of the arm position.
   * @return The extension length in meters.
   */
  public Distance getExtensionLength() {
    return extensionLength;
  }
}
