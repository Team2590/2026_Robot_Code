package frc.robot.util;

public class PolynomialRegression {
    private final double[] beta;
    private final int degree;
    private final double r2;

    public PolynomialRegression(double[] x, double[] y, int degree) {
        this.degree = degree;
        int n = x.length;
        int p = degree + 1;

        double[][] vandermonde = new double[n][p];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < p; j++) {
                vandermonde[i][j] = Math.pow(x[i], j);
            }
        }

        double[][] vTv = new double[p][p];
        double[] vTy = new double[p];
        for (int i = 0; i < p; i++) {
            for (int j = 0; j < p; j++) {
                for (int k = 0; k < n; k++) {
                    vTv[i][j] += vandermonde[k][i] * vandermonde[k][j];
                }
            }
            for (int k = 0; k < n; k++) {
                vTy[i] += vandermonde[k][i] * y[k];
            }
        }

        beta = solve(vTv, vTy, p);

        double yMean = 0;
        for (double v : y)
            yMean += v;
        yMean /= n;

        double ssTotal = 0, ssResidual = 0;
        for (int i = 0; i < n; i++) {
            double predicted = predict(x[i]);
            ssTotal += (y[i] - yMean) * (y[i] - yMean);
            ssResidual += (y[i] - predicted) * (y[i] - predicted);
        }
        r2 = (ssTotal == 0) ? 1.0 : 1.0 - ssResidual / ssTotal;
    }

    private double[] solve(double[][] a, double[] b, int n) {
        for (int col = 0; col < n; col++) {
            int maxRow = col;
            for (int row = col + 1; row < n; row++) {
                if (Math.abs(a[row][col]) > Math.abs(a[maxRow][col])) {
                    maxRow = row;
                }
            }
            double[] tempRow = a[col];
            a[col] = a[maxRow];
            a[maxRow] = tempRow;
            double tempVal = b[col];
            b[col] = b[maxRow];
            b[maxRow] = tempVal;

            for (int row = col + 1; row < n; row++) {
                double factor = a[row][col] / a[col][col];
                b[row] -= factor * b[col];
                for (int j = col; j < n; j++) {
                    a[row][j] -= factor * a[col][j];
                }
            }
        }

        double[] result = new double[n];
        for (int i = n - 1; i >= 0; i--) {
            double sum = 0;
            for (int j = i + 1; j < n; j++) {
                sum += a[i][j] * result[j];
            }
            result[i] = (b[i] - sum) / a[i][i];
        }
        return result;
    }

    public double beta(int i) {
        return beta[i];
    }

    public double R2() {
        return r2;
    }

    public double predict(double x) {
        double y = 0;
        for (int j = degree; j >= 0; j--) {
            y = beta[j] + (j > 0 ? x * y : y);
        }
        y = 0;
        for (int j = degree; j >= 0; j--) {
            y = y * x + beta[j];
        }
        return y;
    }
}
