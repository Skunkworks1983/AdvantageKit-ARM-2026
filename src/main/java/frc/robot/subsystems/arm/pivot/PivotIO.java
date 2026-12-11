package frc.robot.subsystems.arm.pivot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

/**
 * The PivotIO interface defines the methods that must be implemented by any class that provides
 * input/output functionality for the pivot subsystem. This includes methods for updating inputs,
 * getting the current pose of the pivot, and getting/setting the position of the pivot.
 */
public interface PivotIO {
  /**
   * The PivotIOInputs class is a data structure that holds the input values for the pivot
   * subsystem. It includes the position in radians, velocity in radians per second, applied
   * voltage, and current in amps.
   */
  @AutoLog
  public static class PivotIOInputs {
    public Angle positionRad = Radians.of(0.0);
    public AngularVelocity velocityRadPerSec = RadiansPerSecond.of(0.0);
    public Voltage appliedVolts = Volts.of(0.0);
    public Current currentAmps = Amps.of(0.0);
  }

  public default void updateInputs(PivotIOInputs inputs) {}

  /**
   * Gets the current position of the pivot in radians.
   *
   * @return The current position of the pivot in radians.
   */
  public default Angle getPosition() {
    return Radians.of(0.0);
  }

  /**
   * Gets the current pose of the pivot for visualization purposes.
   *
   * @return A LoggedMechanism2d object representing the current pose of the pivot.
   */
  public default LoggedMechanism2d getPose() {
    return new LoggedMechanism2d(0, 0);
  }

  /**
   * Sets the position of the pivot in radians.
   *
   * @param position The position of the pivot in radians.
   */
  public default void setPosition(Angle position) {}
}
