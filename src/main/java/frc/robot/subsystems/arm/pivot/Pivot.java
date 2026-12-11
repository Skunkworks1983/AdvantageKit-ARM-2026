package frc.robot.subsystems.arm.pivot;

import edu.wpi.first.units.measure.Angle;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

// 4 motors
/** The main pivot class for the arm */
public class Pivot {
  PivotIO io;
  private final PivotIOInputsAutoLogged inputs = new PivotIOInputsAutoLogged();

  /**
   * The constructor of the pivot class
   *
   * @param io The IO interface for the pivot
   */
  public Pivot(PivotIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm/Pivot", inputs);
    Logger.recordOutput("Arm/Pivot/Mechanism2d", io.getPose());
  }

  /** Used only for Simulation */
  public LoggedMechanism2d getPose() {
    return io.getPose();
  }

  /**
   * Gets the position of the pivot in radians
   *
   * @return The position of the pivot in radians
   */
  public Angle getPosition() {
    return io.getPosition();
  }

  /**
   * Sets the position of the pivot in radians
   *
   * @param position The position of the pivot in radians
   */
  public void setPosition(Angle position) {
    io.setPosition(position);
  }
}
