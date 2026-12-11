package frc.robot.subsystems.arm.extension;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.subsystems.arm.ArmConstants;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/**
 * The ExtensionIOSim class implements the ExtensionIO interface and provides input/output
 * functionality for the extension subsystem in a simulated environment. It uses an ElevatorSim to
 * simulate the physics of the extension, applies gravity effects based on the pivot angle, and
 * provides methods to update inputs and set the position of the extension.
 */
public class ExtensionIOSim implements ExtensionIO {
  private final ElevatorSim sim;
  private final PIDController controller =
      new PIDController(
          ArmConstants.ExtensionConstants.Kp,
          ArmConstants.ExtensionConstants.Ki,
          ArmConstants.ExtensionConstants.Kd);

  private final LoggedMechanism2d mechanism2d =
      new LoggedMechanism2d(1, ArmConstants.ExtensionConstants.Sim.lengthMinMeters);
  private final LoggedMechanismLigament2d extension;

  private final DoubleSupplier pivotAngleRadSupplier;
  private boolean closedLoop = false;
  private double appliedVolts = 0.0;

  /**
   * Constructor for the ExtensionIOSim class. Initializes the ElevatorSim and sets up the mechanism
   * visualization.
   *
   * @param pivotAngleRadSupplier A DoubleSupplier that provides the current pivot angle in radians,
   *     used to calculate gravity effects on the extension.
   */
  public ExtensionIOSim(DoubleSupplier pivotAngleRadSupplier) {
    sim =
        new ElevatorSim(
            DCMotor.getKrakenX60(1),
            ArmConstants.ExtensionConstants.gearRatio,
            ArmConstants.ExtensionConstants.Sim.massKG,
            ArmConstants.ExtensionConstants.Sim.drumRadiusMeters,
            ArmConstants.ExtensionConstants.Sim.lengthMinMeters,
            ArmConstants.ExtensionConstants.Sim.lengthMaxMeters,
            true,
            0.0);

    this.pivotAngleRadSupplier = pivotAngleRadSupplier;
    LoggedMechanismRoot2d root = mechanism2d.getRoot("ExtensionRoot", 1.0, 0.5);
    extension =
        root.append(
            new LoggedMechanismLigament2d("Extension", 0.8, 0.0, 6.0, new Color8Bit(255, 100, 0)));
  }

  /**
   * Updates the inputs of the extension subsystem by simulating the physics of the extension and
   * applying gravity effects based on the pivot angle.
   *
   * @param inputs The ExtensionIOInputs object to be updated with the current simulated state of
   *     the extension.
   */
  @Override
  public void updateInputs(ExtensionIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = controller.calculate(sim.getPositionMeters());
    }

    // Apply gravity load based on pivot angle (0 rad = horizontal, pi/2 rad = vertical)
    double gravityVolts =
        ArmConstants.ExtensionConstants.Sim.VERTICAL_KG_VOLTS
            * Math.sin(pivotAngleRadSupplier.getAsDouble());
    double netVolts = MathUtil.clamp(appliedVolts - gravityVolts, -12.0, 12.0);

    sim.setInputVoltage(netVolts);
    sim.update(0.02);

    extension.setLength(sim.getPositionMeters());

    inputs.positionMeters = Meters.of(sim.getPositionMeters());
    inputs.velocityRotaionsPerSec =
        RotationsPerSecond.of(
            sim.getVelocityMetersPerSecond() / ArmConstants.ArmPositions.metersToRotations);
    inputs.appliedVolts = Volts.of(appliedVolts);
    inputs.currentAmps = Amps.of(sim.getCurrentDrawAmps());
  }

  /**
   * Sets the position of the extension in meters by enabling closed-loop control using a PID
   * controller.
   *
   * @param length The desired position of the extension in meters.
   */
  @Override
  public void setPosition(Distance length) {
    closedLoop = true;
    controller.setSetpoint(length.magnitude());
  }

  /**
   * Gets the current position of the extension in meters from the simulation.
   *
   * @return The current position of the extension in meters.
   */
  @Override
  public Distance getPosition() {
    return Meters.of(sim.getPositionMeters());
  }

  /**
   * Gets the current pose of the extension for visualization purposes.
   *
   * @return A LoggedMechanism2d object representing the current pose of the extension.
   */
  @Override
  public LoggedMechanism2d getPose() {
    return mechanism2d;
  }
}
