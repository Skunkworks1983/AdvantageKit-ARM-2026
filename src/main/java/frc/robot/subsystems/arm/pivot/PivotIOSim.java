package frc.robot.subsystems.arm.pivot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.subsystems.arm.ArmConstants;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/**
 * The PivotIOSim class implements the PivotIO interface and provides input/output functionality for
 * the pivot subsystem in a simulated environment. It uses a SingleJointedArmSim to simulate the
 * physics of the pivot, and provides methods to update inputs and set the position of the pivot.
 */
public class PivotIOSim implements PivotIO {

  private final SingleJointedArmSim sim;
  private final LoggedMechanism2d mechanism2d = new LoggedMechanism2d(1, 1);
  private final LoggedMechanismLigament2d arm;

  /**
   * Constructor for the PivotIOSim class. Initializes the SingleJointedArmSim and sets up the
   * mechanism visualization.
   */
  public PivotIOSim() {
    sim =
        new SingleJointedArmSim(
            DCMotor.getKrakenX60(4),
            ArmConstants.PivotConstants.gearRatio,
            ArmConstants.PivotConstants.Sim.MOI,
            ArmConstants.PivotConstants.Sim.length,
            ArmConstants.PivotConstants.Sim.minAngle,
            ArmConstants.PivotConstants.Sim.maxAngle,
            true,
            0.0);

    LoggedMechanismRoot2d root = mechanism2d.getRoot("PivotRoot", 0.0, 0.0);
    arm =
        root.append(
            new LoggedMechanismLigament2d("Pivot", 0.8, 0.0, 6.0, new Color8Bit(255, 100, 0)));
  }

  // Sets up the pivor controller and other necessary values for the simulation
  private final PIDController controller =
      new PIDController(
          ArmConstants.PivotConstants.Kp,
          ArmConstants.PivotConstants.Ki,
          ArmConstants.PivotConstants.Kd);
  private boolean closedLoop = false;
  private double appliedVolts = 0.0;

  /**
   * Updates the inputs of the pivot subsystem by simulating the physics of the pivot and applying
   * control logic.
   *
   * @param inputs The PivotIOInputs object to be updated with the current state of the pivot.
   */
  @Override
  public void updateInputs(PivotIOInputs inputs) {
    if (closedLoop) {
      appliedVolts = controller.calculate(sim.getAngleRads());
    }

    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);
    sim.setInputVoltage(appliedVolts);
    sim.update(0.02);

    arm.setAngle(Math.toDegrees(sim.getAngleRads()));

    inputs.positionRad = Radians.of(sim.getAngleRads());
    inputs.velocityRadPerSec = RadiansPerSecond.of(sim.getVelocityRadPerSec());
    inputs.appliedVolts = Volts.of(appliedVolts);
    inputs.currentAmps = Amps.of(sim.getCurrentDrawAmps());
  }

  /**
   * Gets the current position of the pivot in radians.
   *
   * @return The current position of the pivot in radians.
   */
  @Override
  public Angle getPosition() {
    return Radians.of(sim.getAngleRads());
  }

  /**
   * Gets the current pose of the pivot for visualization purposes.
   *
   * @return A LoggedMechanism2d object representing the current pose of the pivot.
   */
  @Override
  public LoggedMechanism2d getPose() {
    return mechanism2d;
  }

  /**
   * Sets the position of the pivot in radians by enabling closed-loop control using a PID
   * controller.
   *
   * @param position The desired position of the pivot in radians.
   */
  @Override
  public void setPosition(Angle position) {
    controller.setSetpoint(position.in(Radians));
    closedLoop = true;
  }
}
