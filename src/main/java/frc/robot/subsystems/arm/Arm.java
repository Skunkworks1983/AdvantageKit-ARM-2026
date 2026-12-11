package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.arm.extension.Extension;
import frc.robot.subsystems.arm.extension.ExtensionIO;
import frc.robot.subsystems.arm.pivot.Pivot;
import frc.robot.subsystems.arm.pivot.PivotIO;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

/**
 * The Arm class represents the entire arm subsystem, which consists of a pivot and an extension. It
 * manages the pivot and extension subsystems, updates their states, and provides methods to control
 * their positions.
 */
public class Arm extends SubsystemBase {
  Pivot pivot;
  Extension extension;
  LoggedMechanism2d armSim;
  LoggedMechanismRoot2d root;
  LoggedMechanismLigament2d pivotSim;
  LoggedMechanismLigament2d extensionSim;

  /**
   * Constructor for the Arm class. Initializes the pivot and extension subsystems and sets up
   * simulation visualization if in simulation mode.
   *
   * @param pivotIO The PivotIO interface for the pivot subsystem.
   * @param extensionIO The ExtensionIO interface for the extension subsystem.
   */
  public Arm(PivotIO pivotIO, ExtensionIO extensionIO) {
    pivot = new Pivot(pivotIO);
    extension = new Extension(extensionIO);

    // Set up simulation visualization if in simulation mode
    if (Constants.currentMode == Constants.Mode.SIM) {
      armSim = new LoggedMechanism2d(1.0, 1.0);
      root = armSim.getRoot("ArmRoot", 0.5, 0.25);

      pivotSim =
          root.append(
              new LoggedMechanismLigament2d(
                  "PivotLigament",
                  0.5,
                  pivot.getPosition().magnitude(),
                  6.0,
                  new Color8Bit(Color.kAntiqueWhite)));

      extensionSim =
          pivotSim.append(
              new LoggedMechanismLigament2d(
                  "ExtensionLigament",
                  0.5,
                  extension.getPosition().magnitude(),
                  6.0,
                  new Color8Bit(Color.kAntiqueWhite)));
    }
  }

  @Override
  public void periodic() {
    pivot.periodic();
    extension.periodic();

    if (Constants.currentMode == Constants.Mode.SIM) {
      pivotSim.setAngle(pivot.getPosition().in(Degrees));
      extensionSim.setLength(extension.getPosition());
      Logger.recordOutput("Arm/FullArmMechanism", armSim);
    }
  }

  /**
   * Sets the position of the pivot in radians.
   *
   * @param position The desired position of the pivot in radians.
   */
  public void setPivotPosition(Angle position) {
    pivot.setPosition(position);
  }

  /**
   * Sets the position of the extension in meters.
   *
   * @param armLength The desired position of the extension in meters.
   */
  public void setExtensionPosition(Distance armLength) {
    extension.setPosition(armLength);
  }
}
