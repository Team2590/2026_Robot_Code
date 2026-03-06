package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.util.PolynomialRegression;
import org.littletonrobotics.junction.Logger;

import java.util.LinkedList;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class FeedForwardCharacterization extends Command {
    private static final double START_DELAY_SECS = 0.5;
    private static final double RAMP_VOLTS_PER_SEC = 0.1;

    private FeedForwardCharacterizationData data;
    private final Consumer<Double> voltageConsumer;
    private final Supplier<Double> velocitySupplier;
    private final Timer timer = new Timer();

    private double kS = 0.0;
    private double kV = 0.0;
    private double kA = 0.0;
    private boolean characterized = false;

    public FeedForwardCharacterization(
            Subsystem subsystem, Consumer<Double> voltageConsumer, Supplier<Double> velocitySupplier) {
        addRequirements(subsystem);
        this.voltageConsumer = voltageConsumer;
        this.velocitySupplier = velocitySupplier;
    }

    @Override
    public void initialize() {
        data = new FeedForwardCharacterizationData();
        characterized = false;
        timer.reset();
        timer.start();
    }

    @Override
    public void execute() {
        if (timer.get() < START_DELAY_SECS) {
            voltageConsumer.accept(0.0);
        } else {
            double voltage = (timer.get() - START_DELAY_SECS) * RAMP_VOLTS_PER_SEC;
            voltageConsumer.accept(voltage);
            data.add(velocitySupplier.get(), voltage);
        }
    }

    @Override
    public void end(boolean interrupted) {
        voltageConsumer.accept(0.0);
        timer.stop();

        if (data.hasData()) {
            data.computeResults();
            kS = data.getKS();
            kV = data.getKV();
            kA = data.getKA();
            characterized = true;

            System.out.println("=== Flywheel FF Characterization Results ===");
            System.out.println(String.format("  kS = %.5f", kS));
            System.out.println(String.format("  kV = %.5f", kV));
            System.out.println(String.format("  kA = %.5f", kA));
            System.out.println(String.format("  R2 = %.5f", data.getR2()));
            System.out.println(String.format("  Data points: %d", data.getCount()));
            System.out.println("============================================");

            Logger.recordOutput("Flywheel/FF_kS", kS);
            Logger.recordOutput("Flywheel/FF_kV", kV);
            Logger.recordOutput("Flywheel/FF_kA", kA);
            Logger.recordOutput("Flywheel/FF_R2", data.getR2());
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    public double calculate(double velocityRadPerSec) {
        if (!characterized)
            return 0.0;
        return kS * Math.signum(velocityRadPerSec) + kV * velocityRadPerSec;
    }

    public boolean isCharacterized() {
        return characterized;
    }

    public double getKS() {
        return kS;
    }

    public double getKV() {
        return kV;
    }

    public double getKA() {
        return kA;
    }

    public static class FeedForwardCharacterizationData {
        private final List<Double> velocityData = new LinkedList<>();
        private final List<Double> voltageData = new LinkedList<>();
        private final List<Double> timestampData = new LinkedList<>();
        private double kS = 0.0;
        private double kV = 0.0;
        private double kA = 0.0;
        private double r2 = 0.0;

        public void add(double velocity, double voltage) {
            if (Math.abs(velocity) > 1E-4) {
                velocityData.add(Math.abs(velocity));
                voltageData.add(Math.abs(voltage));
                timestampData.add(Timer.getFPGATimestamp());
            }
        }

        public boolean hasData() {
            return velocityData.size() > 2;
        }

        public int getCount() {
            return velocityData.size();
        }

        public void computeResults() {
            if (!hasData())
                return;

            // kS and kV from linear regression: voltage = kS + kV * velocity
            PolynomialRegression regression = new PolynomialRegression(
                    velocityData.stream().mapToDouble(Double::doubleValue).toArray(),
                    voltageData.stream().mapToDouble(Double::doubleValue).toArray(),
                    1);

            kS = regression.beta(0);
            kV = regression.beta(1);
            r2 = regression.R2();

            // kA from acceleration analysis
            // Compute acceleration as finite difference of velocity, then
            // kA = average of (voltage - kS - kV * velocity) / acceleration
            // for points where acceleration is significant
            List<Double> kAEstimates = new LinkedList<>();
            for (int i = 1; i < velocityData.size(); i++) {
                double dt = timestampData.get(i) - timestampData.get(i - 1);
                if (dt < 1E-6)
                    continue;

                double accel = (velocityData.get(i) - velocityData.get(i - 1)) / dt;
                if (Math.abs(accel) < 1E-2)
                    continue;

                double residualVoltage = voltageData.get(i) - kS - kV * velocityData.get(i);
                double kAPoint = residualVoltage / accel;

                // Filter out obviously bad estimates
                if (kAPoint > 0 && kAPoint < 10) {
                    kAEstimates.add(kAPoint);
                }
            }

            if (!kAEstimates.isEmpty()) {
                kA = kAEstimates.stream().mapToDouble(Double::doubleValue).average().orElse(0.0);
            }
        }

        public double getKS() {
            return kS;
        }

        public double getKV() {
            return kV;
        }

        public double getKA() {
            return kA;
        }

        public double getR2() {
            return r2;
        }
    }
}
