package frc.robot.subsystems.arm.pivot;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.units.measure.Angle;
import frc.robot.subsystems.arm.ArmConstants;

public class PivotIOTalonFX implements PivotIO {

  TalonFX pivotFrontLeft;
  TalonFX pivotFrontRight;
  TalonFX pivotBackLeft;
  TalonFX pivotBackRight;

  /**
   * Constructor for the PivotIOTalonFX class. Initializes the TalonFX motor controllers for the
   * pivot subsystem, configures their PID settings, and sets up follower relationships between the
   * motors.
   */
  public PivotIOTalonFX() {
    pivotFrontLeft = new TalonFX(ArmConstants.PivotConstants.pivotFrontLeft);
    TalonFXConfiguration pivotFLConfig = new TalonFXConfiguration();
    pivotFLConfig.Slot0.kP = ArmConstants.PivotConstants.Kp;
    pivotFLConfig.Slot0.kI = ArmConstants.PivotConstants.Ki;
    pivotFLConfig.Slot0.kD = ArmConstants.PivotConstants.Kd;
    pivotFrontLeft.getConfigurator().apply(pivotFLConfig);

    pivotFrontRight = new TalonFX(ArmConstants.PivotConstants.pivotFrontRight);
    TalonFXConfiguration pivotFRConfig = new TalonFXConfiguration();
    pivotFRConfig.MotorOutput.Inverted =
        InvertedValue.CounterClockwise_Positive; // Invert the front right motor
    pivotFrontRight.getConfigurator().apply(pivotFRConfig);

    pivotBackLeft = new TalonFX(ArmConstants.PivotConstants.pivotBackLeft);
    TalonFXConfiguration pivotBLConfig = new TalonFXConfiguration();
    pivotBackLeft.getConfigurator().apply(pivotBLConfig);

    pivotBackRight = new TalonFX(ArmConstants.PivotConstants.pivotBackRight);
    TalonFXConfiguration pivotBRConfig = new TalonFXConfiguration();
    pivotBRConfig.MotorOutput.Inverted =
        InvertedValue.CounterClockwise_Positive; // Invert the back right motor
    pivotBackRight.getConfigurator().apply(pivotBRConfig);

    pivotFrontRight.setControl(new Follower(pivotFrontLeft.getDeviceID(), null));
    pivotBackLeft.setControl(new Follower(pivotFrontLeft.getDeviceID(), null));
    pivotBackRight.setControl(new Follower(pivotFrontLeft.getDeviceID(), null));
  }

  /**
   * Updates the inputs of the pivot subsystem by reading the current state of the TalonFX motor
   * controllers.
   *
   * @param inputs The PivotIOInputs object to be updated with the current state of the pivot.
   */
  @Override
  public void updateInputs(PivotIOInputs inputs) {
    inputs.positionRad =
        pivotFrontLeft.getPosition().getValue().div(ArmConstants.PivotConstants.gearRatio);
    inputs.velocityRadPerSec =
        pivotFrontLeft.getVelocity().getValue().div(ArmConstants.PivotConstants.gearRatio);
    inputs.appliedVolts = pivotFrontLeft.getMotorVoltage().getValue();
    inputs.currentAmps = pivotFrontLeft.getSupplyCurrent().getValue();
  }

  /**
   * Sets the position of the pivot in radians by controlling the TalonFX motor controller using
   * Motion Magic.
   *
   * @param position The desired position of the pivot in radians.
   */
  public void setPosition(Angle position) {
    pivotFrontLeft.setControl(new MotionMagicVoltage(0).withSlot(0).withPosition(position));
  }
}
