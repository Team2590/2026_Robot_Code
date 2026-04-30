package frc.robot.subsystems.hood;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.util.LoggedTunableNumber;
import frc.robot.PhysicalConstants;
import frc.robot.SubsystemConstants;

public class HoodIOTalonFX implements HoodIO {
  private final TalonFX talon;
  private final TalonFXConfiguration cfg;
  private double reduction;
  private StatusSignal<Angle> position;
  private StatusSignal<AngularVelocity> velocity;
  private StatusSignal<Voltage> appliedVoltage;
  private StatusSignal<Current> supplyCurrent;
  private LoggedTunableNumber kS =
      new LoggedTunableNumber("Hood/kS", 0.228);
  private LoggedTunableNumber kV =
      new LoggedTunableNumber("Hood/kV", 0.3);
  private LoggedTunableNumber kG = new LoggedTunableNumber("Hood/kG", 0);
  private LoggedTunableNumber kP = new LoggedTunableNumber("Hood/kP", 3);
  private LoggedTunableNumber kI = new LoggedTunableNumber("Hood/kI", 0);
  private LoggedTunableNumber kD = new LoggedTunableNumber("Hood/kD", 0.1);
  private LoggedTunableNumber cruiseVelocity =
      new LoggedTunableNumber("Hood/cruiseVelocity", 200);
  private LoggedTunableNumber acceleration = new LoggedTunableNumber("Hood/acceleration", 300);
  private LoggedTunableNumber jerk = new LoggedTunableNumber("Hood/jerk", 3000);
  private Slot0Configs slot0Configs;
  private MotionMagicConfigs motionMagicConfigs;
  private MotionMagicVoltage mmv = new MotionMagicVoltage(0);
  private double targetDegrees = 0.0;
  private LoggedTunableNumber hoodSetpoint = new LoggedTunableNumber("Hood/setpoint", 0);

  public HoodIOTalonFX(
      int canId,
      String canBus,
      int currentLimitAmps,
      boolean invert,
      boolean brake,
      double reduction) {
    talon = new TalonFX(canId, canBus);
    cfg = new TalonFXConfiguration();
    slot0Configs = cfg.Slot0;
    motionMagicConfigs = cfg.MotionMagic;

    cfg.MotorOutput.Inverted = invert ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    cfg.MotorOutput.NeutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    cfg.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
    cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
    cfg.ClosedLoopRamps.TorqueClosedLoopRampPeriod = .05;
    cfg.ClosedLoopRamps.VoltageClosedLoopRampPeriod = .05;

    slot0Configs.kS = kS.get();
    slot0Configs.kV = kV.get();
    slot0Configs.kG = kG.get();
    slot0Configs.kP = kP.get();
    slot0Configs.kI = kI.get();
    slot0Configs.kD = kD.get();
    slot0Configs.GravityType = GravityTypeValue.Arm_Cosine;

    motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
    motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
    motionMagicConfigs.MotionMagicJerk = jerk.get();
    talon.getConfigurator().apply(cfg);

    talon.setPosition(Units.degreesToRotations(PhysicalConstants.HOOD_MIN * reduction));

    position = talon.getPosition();
    velocity = talon.getVelocity();
    appliedVoltage = talon.getMotorVoltage();
    supplyCurrent = talon.getSupplyCurrent();
    this.reduction = reduction;

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVoltage, supplyCurrent
    // cancoderPosition,
    // cancoderAbsPosition
    );
    talon.optimizeBusUtilization(0, 1);
  }

  public void updateInputs(HoodIOInputs inputs) {
    inputs.connected =
        BaseStatusSignal.refreshAll(
        position, velocity, appliedVoltage, supplyCurrent)
        .isOK();
    inputs.positionDegrees = Units.rotationsToDegrees(position.getValueAsDouble()) / reduction;
    inputs.velocityDegreesPerSec = Units.rotationsToDegrees(velocity.getValueAsDouble()) / reduction;
    inputs.appliedVoltage = appliedVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.targetDegrees = this.targetDegrees;
    inputs.velocityRotationsPerSec = velocity.getValueAsDouble() / reduction;

    if (DriverStation.isDSAttached() && DriverStation.isEnabled()) {
      if(cfg.MotorOutput.NeutralMode != NeutralModeValue.Brake){
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        talon.getConfigurator().apply(cfg);
      }
    } else {
      if(cfg.MotorOutput.NeutralMode != NeutralModeValue.Coast){
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        talon.getConfigurator().apply(cfg);
      }
    }

    updateTunableNumbers();
  }

  public void updateTunableNumbers() {
    if (!SubsystemConstants.tuningMode) {
      return;
    }

    boolean configChanged = false;

    if (kS.hasChanged(0)) {
      slot0Configs.kS = kS.get();
      configChanged = true;
    }

    if (kV.hasChanged(0)) {
      slot0Configs.kV = kV.get();
      configChanged = true;
    }

    if (kP.hasChanged(0)) {
      slot0Configs.kP = kP.get();
      configChanged = true;
    }

    if (kI.hasChanged(0)) {
      slot0Configs.kI = kI.get();
      configChanged = true;
    }

    if (kD.hasChanged(0)) {
      slot0Configs.kD = kD.get();
      configChanged = true;
    }

    if (cruiseVelocity.hasChanged(0)) {
      motionMagicConfigs.MotionMagicCruiseVelocity = cruiseVelocity.get();
      configChanged = true;
    }

    if (acceleration.hasChanged(0)) {
      motionMagicConfigs.MotionMagicAcceleration = acceleration.get();
      configChanged = true;
    }

    if (jerk.hasChanged(0)) {
      motionMagicConfigs.MotionMagicJerk = jerk.get();
      configChanged = true;
    }

    if (configChanged) {
      talon.getConfigurator().apply(cfg);
    }
  }

  @Override
  public void stop() {
    talon.set(0);
  }

  @Override
  public void resetRotationCount() {
    talon.setPosition(0);
  }

  @Override
  public void setPositionDegrees(double degrees) {
    talon.setControl(mmv.withPosition(Units.degreesToRotations(degrees) * reduction));
    this.targetDegrees = degrees;
  }

  @Override
  public void setPositionDegreesTuning() {
    double limitedSetpoint = hoodSetpoint.get();
    if (hoodSetpoint.get() > PhysicalConstants.HOOD_MAX) {
      limitedSetpoint = PhysicalConstants.HOOD_MAX;
    } else if (hoodSetpoint.get() < PhysicalConstants.HOOD_MIN) {
      limitedSetpoint = PhysicalConstants.HOOD_MIN;
    } else {
      talon.setControl(mmv.withPosition(Units.degreesToRotations(limitedSetpoint) * reduction));
    }
    talon.setControl(mmv.withPosition(Units.degreesToRotations(limitedSetpoint) * reduction));
    this.targetDegrees = limitedSetpoint;
  }

  public void setVoltage(double volts) {
    talon.setVoltage(volts);
  }
}