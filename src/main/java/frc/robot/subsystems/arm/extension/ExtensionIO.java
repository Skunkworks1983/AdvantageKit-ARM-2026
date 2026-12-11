package frc.robot.subsystems.arm.extension;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

/**
 * The ExtensionIO interface defines the methods that must be implemented by any class that provides
 * input/output functionality for the extension subsystem. This includes methods for updating
 * inputs, getting the current pose of the extension, and getting/setting the position of the
 * extension.
 */
public interface ExtensionIO {
  @AutoLog
  public static class ExtensionIOInputs {
    public Distance positionMeters = Meters.of(0.0);
    public AngularVelocity velocityRotaionsPerSec = RotationsPerSecond.of(0.0);
    public Voltage appliedVolts = Volts.of(0.0);
    public Current currentAmps = Amps.of(0.0);
  }

  public default void updateInputs(ExtensionIOInputs inputs) {}

  public default LoggedMechanism2d getPose() {
    return new LoggedMechanism2d(0, 0);
  }

  public default Distance getPosition() {
    return Meters.of(0.0);
  }

  public default void setPosition(Distance length) {}
}
