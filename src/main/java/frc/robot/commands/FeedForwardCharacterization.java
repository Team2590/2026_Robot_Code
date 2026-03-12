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
    private static final double START_DELAY_SECS = 1.0;
    private static final double RAMP_RATE_PER_SEC = 0.25;
    private static final double MAX_VELOCITY_RPS = 100.0;
    private static final double MIN_VELOCITY_RPS = 0.5;

    private FeedForwardCharacterizationData data;
    private final Consumer<Double> outputConsumer;
    private final Supplier<Double> velocitySupplier;
    private final Timer timer = new Timer();

    private double kS = 0.0;
    private double kV = 0.0;
    private double kA = 0.0;
    private boolean characterized = false;

    public FeedForwardCharacterization(
            Subsystem subsystem, Consumer<Double> outputConsumer, Supplier<Double> velocitySupplier) {
        addRequirements(subsystem);
        this.outputConsumer = outputConsumer;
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
            outputConsumer.accept(0.0);
        } else {
            double output = (timer.get() - START_DELAY_SECS) * RAMP_RATE_PER_SEC;
            outputConsumer.accept(output);
            double velocity = velocitySupplier.get();
            if (velocity >= MIN_VELOCITY_RPS) {
                data.add(velocity, output);
            }
        }
    }

    @Override
    public void end(boolean interrupted) {
        outputConsumer.accept(0.0);
        timer.stop();

        if (data.hasData()) {
            data.computeResults();
            kS = data.getKS();
            kV = data.getKV();
            kA = data.getKA();
            characterized = true;

            System.out.println("Flywheel FF Characterization Result");
            System.out.println(String.format("  kS=%.5f  kV=%.5f  kA=%.5f", kS, kV, kA));
            System.out.println(String.format("  R2=%.5f  Points=%d", data.getR2(), data.getCount()));

            Logger.recordOutput("Flywheel/FF_kS", kS);
            Logger.recordOutput("Flywheel/FF_kV", kV);
            Logger.recordOutput("Flywheel/FF_kA", kA);
            Logger.recordOutput("Flywheel/FF_R2", data.getR2());
        }
    }

    @Override
    public boolean isFinished() {
        return velocitySupplier.get() >= MAX_VELOCITY_RPS;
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
        private final List<Double> outputData = new LinkedList<>();
        private final List<Double> timestampData = new LinkedList<>();
        private double kS = 0.0;
        private double kV = 0.0;
        private double kA = 0.0;
        private double r2 = 0.0;

        public void add(double velocity, double output) {
            velocityData.add(Math.abs(velocity));
            outputData.add(Math.abs(output));
            timestampData.add(Timer.getFPGATimestamp());
        }

        public boolean hasData() {
            return velocityData.size() > 10;
        }

        public int getCount() {
            return velocityData.size();
        }

        public void computeResults() {
            if (!hasData())
                return;

            PolynomialRegression regression = new PolynomialRegression(
                    velocityData.stream().mapToDouble(Double::doubleValue).toArray(),
                    outputData.stream().mapToDouble(Double::doubleValue).toArray(),
                    1);

            kS = regression.beta(0);
            kV = regression.beta(1);
            r2 = regression.R2();

            // Estimate kA using a sliding window for smoother acceleration estimates
            int windowSize = 5;
            List<Double> kAEstimates = new LinkedList<>();
            for (int i = windowSize; i < velocityData.size(); i++) {
                double dt = timestampData.get(i) - timestampData.get(i - windowSize);
                if (dt < 1E-4)
                    continue;

                double accel = (velocityData.get(i) - velocityData.get(i - windowSize)) / dt;
                if (Math.abs(accel) < 0.1)
                    continue;

                double residual = outputData.get(i) - kS - kV * velocityData.get(i);
                double kAPoint = residual / accel;

                if (kAPoint > 0 && kAPoint < 5) {
                    kAEstimates.add(kAPoint);
                }
            }

            if (!kAEstimates.isEmpty()) {
                kAEstimates.sort(Double::compareTo);
                int mid = kAEstimates.size() / 2;
                kA = kAEstimates.size() % 2 == 0
                        ? (kAEstimates.get(mid - 1) + kAEstimates.get(mid)) / 2.0
                        : kAEstimates.get(mid);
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
