package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

public class ShooterIOTalonFX implements ShooterIO {
  private final TalonFX flywheelMotor;
  private final TalonFX feederMotor;
  private final double flywheelReduction;
  private final double feederReduction;
  
  // Flywheel status signals
  private StatusSignal<Angle> flywheelPosition;
  private StatusSignal<AngularVelocity> flywheelVelocity;
  private StatusSignal<Voltage> flywheelAppliedVoltage;
  private StatusSignal<Current> flywheelSupplyCurrent;
  private StatusSignal<Current> flywheelTorqueCurrent;
  private StatusSignal<Temperature> flywheelTemp;
  
  // Feeder status signals
  private StatusSignal<Angle> feederPosition;
  private StatusSignal<AngularVelocity> feederVelocity;
  private StatusSignal<Voltage> feederAppliedVoltage;
  private StatusSignal<Current> feederSupplyCurrent;
  private StatusSignal<Current> feederTorqueCurrent;
  private StatusSignal<Temperature> feederTemp;
  
  private int shotCounter = 0;
  private double lastFlywheelVelocity = 0.0;

  /**
   * Creates a new ShooterIOTalonFX for real hardware.
   * 
   * @param flywheelCanId CAN ID for flywheel motor
   * @param feederCanId CAN ID for feeder motor
   * @param canBus CAN bus name
   * @param flywheelReduction Gear reduction for flywheel (e.g., 1.5:1)
   * @param feederReduction Gear reduction for feeder (e.g., 3:1)
   */
  public ShooterIOTalonFX(
      int flywheelCanId,
      int feederCanId,
      String canBus,
      double flywheelReduction,
      double feederReduction) {
    
    this.flywheelReduction = flywheelReduction;
    this.feederReduction = feederReduction;
    
    // Configure flywheel motor
    flywheelMotor = new TalonFX(flywheelCanId, new CANBus(canBus));
    TalonFXConfiguration flywheelConfig = new TalonFXConfiguration();
    flywheelConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    flywheelConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    flywheelConfig.CurrentLimits.SupplyCurrentLimit = 40; // Higher limit for flywheel
    flywheelConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    flywheelConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.1;
    flywheelMotor.getConfigurator().apply(flywheelConfig);
    
    // Configure feeder motor
    feederMotor = new TalonFX(feederCanId, new CANBus(canBus));
    TalonFXConfiguration feederConfig = new TalonFXConfiguration();
    feederConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    feederConfig.CurrentLimits.SupplyCurrentLimit = 30;
    feederConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    feederConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.05;
    feederMotor.getConfigurator().apply(feederConfig);
    
    // Initialize flywheel status signals
    flywheelPosition = flywheelMotor.getPosition();
    flywheelVelocity = flywheelMotor.getVelocity();
    flywheelAppliedVoltage = flywheelMotor.getMotorVoltage();
    flywheelSupplyCurrent = flywheelMotor.getSupplyCurrent();
    flywheelTorqueCurrent = flywheelMotor.getTorqueCurrent();
    flywheelTemp = flywheelMotor.getDeviceTemp();
    
    // Initialize feeder status signals
    feederPosition = feederMotor.getPosition();
    feederVelocity = feederMotor.getVelocity();
    feederAppliedVoltage = feederMotor.getMotorVoltage();
    feederSupplyCurrent = feederMotor.getSupplyCurrent();
    feederTorqueCurrent = feederMotor.getTorqueCurrent();
    feederTemp = feederMotor.getDeviceTemp();
    
    // Set update frequencies
    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, 
        flywheelPosition, flywheelVelocity, flywheelAppliedVoltage, 
        flywheelSupplyCurrent, flywheelTorqueCurrent, flywheelTemp,
        feederPosition, feederVelocity, feederAppliedVoltage,
        feederSupplyCurrent, feederTorqueCurrent, feederTemp);
    
    flywheelMotor.optimizeBusUtilization(0, 1);
    feederMotor.optimizeBusUtilization(0, 1);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    // Refresh flywheel signals
    inputs.flywheelConnected =
        BaseStatusSignal.refreshAll(
            flywheelPosition, flywheelVelocity, flywheelAppliedVoltage,
            flywheelSupplyCurrent, flywheelTorqueCurrent, flywheelTemp)
        .isOK();
    
    inputs.flywheelPositionRads = 
        Units.rotationsToRadians(flywheelPosition.getValueAsDouble()) / flywheelReduction;
    inputs.flywheelVelocityRadsPerSec = 
        Units.rotationsToRadians(flywheelVelocity.getValueAsDouble()) / flywheelReduction;
    inputs.flywheelAppliedVoltage = flywheelAppliedVoltage.getValueAsDouble();
    inputs.flywheelSupplyCurrentAmps = flywheelSupplyCurrent.getValueAsDouble();
    inputs.flywheelTorqueCurrentAmps = flywheelTorqueCurrent.getValueAsDouble();
    inputs.flywheelTempCelsius = flywheelTemp.getValueAsDouble();
    
    // Refresh feeder signals
    inputs.feederConnected =
        BaseStatusSignal.refreshAll(
            feederPosition, feederVelocity, feederAppliedVoltage,
            feederSupplyCurrent, feederTorqueCurrent, feederTemp)
        .isOK();
    
    inputs.feederPositionRads = 
        Units.rotationsToRadians(feederPosition.getValueAsDouble()) / feederReduction;
    inputs.feederVelocityRadsPerSec = 
        Units.rotationsToRadians(feederVelocity.getValueAsDouble()) / feederReduction;
    inputs.feederAppliedVoltage = feederAppliedVoltage.getValueAsDouble();
    inputs.feederSupplyCurrentAmps = feederSupplyCurrent.getValueAsDouble();
    inputs.feederTorqueCurrentAmps = feederTorqueCurrent.getValueAsDouble();
    inputs.feederTempCelsius = feederTemp.getValueAsDouble();
    
    // Detect shots by monitoring feeder current spikes and flywheel velocity dips
    double currentFlywheelVel = inputs.flywheelVelocityRadsPerSec;
    if (inputs.feederSupplyCurrentAmps > 15.0 && 
        Math.abs(currentFlywheelVel - lastFlywheelVelocity) > 5.0) {
      shotCounter++;
    }
    lastFlywheelVelocity = currentFlywheelVel;
    
    inputs.shotsFired = shotCounter;
    // In real hardware, you'd use a beam break sensor for algaeInHopper
    inputs.algaeInHopper = inputs.feederSupplyCurrentAmps > 5.0;
  }

  @Override
  public void setFlywheelVoltage(double voltage) {
    flywheelMotor.setVoltage(voltage);
  }

  @Override
  public void setFeederVoltage(double voltage) {
    feederMotor.setVoltage(voltage);
  }

  @Override
  public void stop() {
    flywheelMotor.set(0);
    feederMotor.set(0);
  }

  @Override
  public void resetShotCounter() {
    shotCounter = 0;
  }
}
