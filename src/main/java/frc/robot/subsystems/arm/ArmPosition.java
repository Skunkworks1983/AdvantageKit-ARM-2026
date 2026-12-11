package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;

/**
 * The ArmPosition class represents a specific position of the arm, defined by its pivot angle and
 * extension length. It provides methods to retrieve the pivot angle and extension length for use in
 * controlling the arm's movement.
 */
public class ArmPosition { // TODO: Consider deprecating this class and removing it as it has a very
  // limited use case.
  Angle pivotAngle;
  Distance extensionLength;

  Distance yOffset;
  Distance xOffset;

  /**
   * Constructor for the ArmPosition class. Initializes the pivot angle and extension length for a
   * specific arm position.
   *
   * <p>This constructor should ONLY be used for manual arm commands.
   *
   * @param pivotAngle The desired pivot angle in radians.
   * @param extensionLength The desired extension length in meters.
   */
  public ArmPosition(Angle pivotAngle, Distance extensionLength) {
    this.pivotAngle = pivotAngle; // Radians
    this.extensionLength = extensionLength; // Meters

    yOffset = Meters.of(0);
    xOffset = Meters.of(0);
  }

  /**
   * Constructor for the ArmPosition class that holds offsets rather than an angle of position.
   *
   * <p>This constructor should be used for any and all auto alignment commands.
   *
   * <p>Initializes the pivot angle and extension length to 0, only initilizes X and Y offsets.
   *
   * @param yOffset The Y offset in meters.
   * @param xOffset The X offset in meters.
   */
  public ArmPosition(Distance yOffset, Distance xOffset) {
    this.yOffset = yOffset;
    this.xOffset = xOffset;

    pivotAngle = Radians.of(0);
    extensionLength = Meters.of(0);
  }

  /**
   * Gets the pivot angle of the arm position.
   *
   * @return The pivot angle in radians.
   */
  public Angle getPivotAngle() {
    return pivotAngle;
  }

  /**
   * Gets the extension length of the arm position.
   *
   * @return The extension length in meters.
   */
  public Distance getExtensionLength() {
    return extensionLength;
  }

  /**
   * Gets the Y offset of the arm position.
   *
   * @return The Y offset in meters.
   */
  public Distance getYOffset() {
    return yOffset;
  }

  /**
   * Gets the X offset of the arm position.
   *
   * @return The X offset in meters.
   */
  public Distance getXOffset() {
    return xOffset;
  }
}
