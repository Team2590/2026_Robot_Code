package frc.robot.subsystems.fuel_detection;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class FuelDetection extends SubsystemBase {
    private final FuelDetectionIO[] io;
    private final FuelDetectionIOInputsAutoLogged[] inputs;

    public FuelDetection(FuelDetectionIO... fuelDetectionIOs) {
        this.io = new FuelDetectionIO[fuelDetectionIOs.length];
        this.inputs = new FuelDetectionIOInputsAutoLogged[io.length];
        int ioIndex = 0;

        // Add camera IOs to the array
        for (FuelDetectionIO cameraIO : fuelDetectionIOs) {
            this.io[ioIndex] = cameraIO;
            this.inputs[ioIndex] = new FuelDetectionIOInputsAutoLogged();
            ioIndex++;
        }
    }

    @Override
    public void periodic() {
        for (int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("FuelDetection/Camera" + i, inputs[i]);
            if (inputs[i].numTargets != null) {
                for (int j = 0; j < inputs[i].numTargets.length; j++) {
                    Logger.recordOutput("FuelDetection/Camera" + i + "/NumFuel" + j, inputs[i].numTargets[j]);
                }
            }
            Logger.recordOutput("FuelDetection/Camera" + i + "/BestFuelPose", inputs[i].bestFuelPose);
        }
    }
}
