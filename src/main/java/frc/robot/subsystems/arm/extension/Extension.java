package frc.robot.subsystems.arm.extension;

import edu.wpi.first.units.measure.Distance;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

// 1 motor
/** The main extension class for the arm */
public class Extension {
  ExtensionIO io;
  private final ExtensionIOInputsAutoLogged inputs = new ExtensionIOInputsAutoLogged();

  /**
   * The constructor of the extension class
   *
   * @param io The IO interface for the extension
   */
  public Extension(ExtensionIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm/Extension", inputs);
    Logger.recordOutput("Arm/Extension/Mechanism2d", io.getPose());
  }

  /** Used only for Simulation */
  public LoggedMechanism2d getPose() {
    return new LoggedMechanism2d(0, 0);
  }

  /**
   * Gets the position of the extension in meters
   *
   * @return The position of the extension in meters
   */
  public Distance getPosition() {
    return io.getPosition();
  }

  /**
   * Sets the position of the extension in meters
   *
   * @param length The position of the extension in meters
   */
  public void setPosition(Distance length) {
    io.setPosition(length);
  }
}
