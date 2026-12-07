package org.firstinspires.ftc.teamcode.util;

import java.util.ArrayList;
import java.util.List;

public class WheelCalibrator {
    private static final double[] KX = {0.25, 0.25, 0.25, 0.25};
    private static final double[] KY = {-0.25, 0.25, 0.25, -0.25};
    private static final double[] KW = {-0.25, 0.25, -0.25, 0.25};
    private static final int N = 6;

    private final double radius;
    private final List<double[]> records = new ArrayList<>();
    private double[] params;

    public WheelCalibrator(double radiusMm, double eta) {
        radius = radiusMm;
        params = new double[] {1, 1, 1, 1, 0, eta};
    }

    public void add(double[] trims, double[] wheelMmPerS, double vx, double vy, double omega) {
        double[] r = new double[11];
        for (int i = 0; i < 4; i++) {
            r[i] = trims[i];
            r[4 + i] = wheelMmPerS[i];
        }
        r[8] = vx;
        r[9] = vy;
        r[10] = radius * omega;
        records.add(r);
    }

    public int count() {
        return records.size();
    }

    public double[] predict(double[] wheelMmPerS, double[] trims) {
        double[] rec = new double[11];
        for (int i = 0; i < 4; i++) {
            rec[i] = trims[i];
            rec[4 + i] = wheelMmPerS[i];
        }
        return model(params, rec);
    }

    private static double[] model(double[] p, double[] rec) {
        double vx = 0;
        double vy = 0;
        double rw = 0;
        for (int i = 0; i < 4; i++) {
            double u = p[i] * rec[i] * rec[4 + i];
            vx += KX[i] * u;
            vy += KY[i] * u;
            rw += KW[i] * u;
        }
        vy *= p[5];
        double c = Math.cos(p[4]);
        double s = Math.sin(p[4]);
        return new double[] {c * vx - s * vy, s * vx + c * vy, rw};
    }

    public void fit() {
        for (int iter = 0; iter < 5; iter++) {
            double[][] ata = new double[N][N];
            double[] atb = new double[N];
            for (double[] rec : records) {
                double[] base = model(params, rec);
                double[][] jac = new double[3][N];
                for (int j = 0; j < N; j++) {
                    double h = j == 4 ? 1e-6 : 1e-5;
                    double[] q = params.clone();
                    q[j] += h;
                    double[] moved = model(q, rec);
                    for (int k = 0; k < 3; k++) {
                        jac[k][j] = (moved[k] - base[k]) / h;
                    }
                }
                double[] meas = {rec[8], rec[9], rec[10]};
                for (int k = 0; k < 3; k++) {
                    double res = meas[k] - base[k];
                    for (int a = 0; a < N; a++) {
                        atb[a] += jac[k][a] * res;
                        for (int b = 0; b < N; b++) {
                            ata[a][b] += jac[k][a] * jac[k][b];
                        }
                    }
                }
            }
            for (int a = 0; a < N; a++) {
                ata[a][a] += 1e-3;
            }
            double[] step = solve(ata, atb);
            if (step == null) {
                return;
            }
            for (int a = 0; a < N; a++) {
                params[a] += step[a];
            }
        }
    }

    public double[] effectiveness() {
        double g = geometricMean();
        double[] out = new double[4];
        for (int i = 0; i < 4; i++) {
            out[i] = params[i] / g;
        }
        return out;
    }

    public double[] trims() {
        double g = geometricMean();
        double[] out = new double[4];
        for (int i = 0; i < 4; i++) {
            out[i] = g / params[i];
        }
        return out;
    }

    public double speedScale() {
        return geometricMean();
    }

    public double alphaOffsetRad() {
        return params[4];
    }

    public double eta() {
        return params[5];
    }

    private double geometricMean() {
        double sum = 0;
        for (int i = 0; i < 4; i++) {
            sum += Math.log(Math.max(1e-6, params[i]));
        }
        return Math.exp(sum / 4);
    }

    private static double[] solve(double[][] a, double[] b) {
        int n = b.length;
        double[][] m = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(a[i], 0, m[i], 0, n);
            m[i][n] = b[i];
        }
        for (int col = 0; col < n; col++) {
            int piv = col;
            for (int r = col + 1; r < n; r++) {
                if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) {
                    piv = r;
                }
            }
            if (Math.abs(m[piv][col]) < 1e-12) {
                return null;
            }
            double[] tmp = m[col];
            m[col] = m[piv];
            m[piv] = tmp;
            for (int r = 0; r < n; r++) {
                if (r != col) {
                    double f = m[r][col] / m[col][col];
                    for (int c = col; c <= n; c++) {
                        m[r][c] -= f * m[col][c];
                    }
                }
            }
        }
        double[] x = new double[n];
        for (int i = 0; i < n; i++) {
            x[i] = m[i][n] / m[i][i];
        }
        return x;
    }
}
