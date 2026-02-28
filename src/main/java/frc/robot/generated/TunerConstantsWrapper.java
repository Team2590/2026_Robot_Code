package frc.robot.generated;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.SubsystemConstants;
import lombok.Getter;

public class TunerConstantsWrapper {
  @Getter
  public CANBus kCANBus;
  @Getter
  public CANBus pigeonCanbusName;
  @Getter
  public LinearVelocity kSpeedAt12Volts;
  @Getter
  public SwerveDrivetrainConstants DrivetrainConstants;

  @Getter
  public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> FrontLeft;

  @Getter
  public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> FrontRight;

  @Getter
  public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> BackLeft;

  @Getter
  public SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> BackRight;

  @Getter
  public double driveBaseRadius;
  @Getter
  public double odometryFrequency;

  public TunerConstantsWrapper() {
    switch (SubsystemConstants.currentMode) {
      case SIM:
        kCANBus = TunerConstantsLeonidas.kCANBus;
        kSpeedAt12Volts = TunerConstantsLeonidas.kSpeedAt12Volts;
        DrivetrainConstants = TunerConstantsLeonidas.DrivetrainConstants;
        FrontLeft = TunerConstantsLeonidas.FrontLeft;
        FrontRight = TunerConstantsLeonidas.FrontRight;
        BackLeft = TunerConstantsLeonidas.BackLeft;
        BackRight = TunerConstantsLeonidas.BackRight;
        odometryFrequency = new CANBus(kCANBus.getName()).isNetworkFD() ? 250.0 : 100.0;
        driveBaseRadius = Math.max(
            Math.max(
                Math.hypot(FrontLeft.LocationX, FrontLeft.LocationY),
                Math.hypot(FrontRight.LocationX, FrontRight.LocationY)),
            Math.max(
                Math.hypot(BackLeft.LocationX, BackLeft.LocationY),
                Math.hypot(BackRight.LocationX, BackRight.LocationY)));
        break;
      case MARVIN:
        kCANBus = TunerConstantsMarvin.kCANBus;
        kSpeedAt12Volts = TunerConstantsMarvin.kSpeedAt12Volts;
        DrivetrainConstants = TunerConstantsMarvin.DrivetrainConstants;
        FrontLeft = TunerConstantsMarvin.FrontLeft;
        FrontRight = TunerConstantsMarvin.FrontRight;
        BackLeft = TunerConstantsMarvin.BackLeft;
        BackRight = TunerConstantsMarvin.BackRight;
        odometryFrequency = new CANBus(kCANBus.getName()).isNetworkFD() ? 250.0 : 100.0;
        driveBaseRadius = Math.max(
            Math.max(
                Math.hypot(FrontLeft.LocationX, FrontLeft.LocationY),
                Math.hypot(FrontRight.LocationX, FrontRight.LocationY)),
            Math.max(
                Math.hypot(BackLeft.LocationX, BackLeft.LocationY),
                Math.hypot(BackRight.LocationX, BackRight.LocationY)));
        break;
      case MILANO:
        kCANBus = TunerConstantsMilano.kCANBus;
        kSpeedAt12Volts = TunerConstantsMilano.kSpeedAt12Volts;
        DrivetrainConstants = TunerConstantsMilano.DrivetrainConstants;
        FrontLeft = TunerConstantsMilano.FrontLeft;
        FrontRight = TunerConstantsMilano.FrontRight;
        BackLeft = TunerConstantsMilano.BackLeft;
        BackRight = TunerConstantsMilano.BackRight;
        odometryFrequency = new CANBus(kCANBus.getName()).isNetworkFD() ? 250.0 : 100.0;
        driveBaseRadius = Math.max(
            Math.max(
                Math.hypot(FrontLeft.LocationX, FrontLeft.LocationY),
                Math.hypot(FrontRight.LocationX, FrontRight.LocationY)),
            Math.max(
                Math.hypot(BackLeft.LocationX, BackLeft.LocationY),
                Math.hypot(BackRight.LocationX, BackRight.LocationY)));
        break;
      case MEDUSA:
        kCANBus = TunerConstantsMedusa.kCANBus;
        kSpeedAt12Volts = TunerConstantsMedusa.kSpeedAt12Volts;
        DrivetrainConstants = TunerConstantsMedusa.DrivetrainConstants;
        FrontLeft = TunerConstantsMedusa.FrontLeft;
        FrontRight = TunerConstantsMedusa.FrontRight;
        BackLeft = TunerConstantsMedusa.BackLeft;
        BackRight = TunerConstantsMedusa.BackRight;
        odometryFrequency = new CANBus(kCANBus.getName()).isNetworkFD() ? 250.0 : 100.0;
        driveBaseRadius = Math.max(
            Math.max(
                Math.hypot(FrontLeft.LocationX, FrontLeft.LocationY),
                Math.hypot(FrontRight.LocationX, FrontRight.LocationY)),
            Math.max(
                Math.hypot(BackLeft.LocationX, BackLeft.LocationY),
                Math.hypot(BackRight.LocationX, BackRight.LocationY)));
        break;
      default:
        kCANBus = TunerConstantsMilano.kCANBus;
        kSpeedAt12Volts = TunerConstantsMilano.kSpeedAt12Volts;
        DrivetrainConstants = TunerConstantsMilano.DrivetrainConstants;
        FrontLeft = TunerConstantsMilano.FrontLeft;
        FrontRight = TunerConstantsMilano.FrontRight;
        BackLeft = TunerConstantsMilano.BackLeft;
        BackRight = TunerConstantsMilano.BackRight;
        odometryFrequency = new CANBus(kCANBus.getName()).isNetworkFD() ? 250.0 : 100.0;
        driveBaseRadius = Math.max(
            Math.max(
                Math.hypot(FrontLeft.LocationX, FrontLeft.LocationY),
                Math.hypot(FrontRight.LocationX, FrontRight.LocationY)),
            Math.max(
                Math.hypot(BackLeft.LocationX, BackLeft.LocationY),
                Math.hypot(BackRight.LocationX, BackRight.LocationY)));
        break;
    }
  }
}
