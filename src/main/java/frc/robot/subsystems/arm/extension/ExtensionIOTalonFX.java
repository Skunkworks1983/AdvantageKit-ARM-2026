package frc.robot.subsystems.arm.extension;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Distance;
import frc.robot.subsystems.arm.ArmConstants;

/**
 * The ExtensionIOTalonFX class implements the ExtensionIO interface and provides input/output
 * functionality for the extension subsystem using a TalonFX motor controller. It initializes the
 * TalonFX, configures its PID settings, and provides methods to update inputs and set the position
 * of the extension.
 */
public class ExtensionIOTalonFX implements ExtensionIO {

  TalonFX extensionMotor;

  /**
   * Constructor for the ExtensionIOTalonFX class. Initializes the TalonFX motor controller and
   * configures its PID settings.
   */
  public ExtensionIOTalonFX() {
    extensionMotor = new TalonFX(ArmConstants.ExtensionConstants.extensionID);
    TalonFXConfiguration extensionConfig = new TalonFXConfiguration();
    extensionConfig.Slot0.kP = ArmConstants.ExtensionConstants.Kp;
    extensionConfig.Slot0.kI = ArmConstants.ExtensionConstants.Ki;
    extensionConfig.Slot0.kD = ArmConstants.ExtensionConstants.Kd;
    extensionMotor.getConfigurator().apply(extensionConfig);
  }

  /**
   * Updates the inputs of the extension subsystem by reading the current state of the TalonFX motor
   * controller.
   */
  @Override
  public void updateInputs(ExtensionIOInputs inputs) {
    inputs.velocityRotaionsPerSec = extensionMotor.getVelocity().getValue();
    inputs.positionMeters =
        Meters.of(
            extensionMotor.getPosition().getValue().magnitude()
                * ArmConstants.ArmPositions.metersToRotations);
    inputs.appliedVolts = extensionMotor.getMotorVoltage().getValue();
    inputs.currentAmps = extensionMotor.getSupplyCurrent().getValue();
  }

  /**
   * Sets the position of the extension in meters by controlling the TalonFX motor controller using
   * Motion Magic.
   */
  public void setPosition(Distance length) {
    extensionMotor.setControl(
        new MotionMagicVoltage(
                Rotations.of(length.magnitude() / ArmConstants.ArmPositions.metersToRotations))
            .withSlot(0)
            .withPosition(
                Rotations.of(length.magnitude() / ArmConstants.ArmPositions.metersToRotations)));
  }
}
