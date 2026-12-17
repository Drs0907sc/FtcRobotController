package org.firstinspires.ftc.teamcode.math;

/**
 * Fritsch-Carlson Monotone Cubic Hermite Spline (PCHIP) interpolator.
 * Guarantees C1 continuity and zero artificial overshoot between calibrated shot points.
 */
public class MonotoneCubicSpline {

    private final double[] x;
    private final double[] y;
    private final double[] m;

    public MonotoneCubicSpline(double[] xs, double[] ys) {
        if (xs == null || ys == null || xs.length == 0 || xs.length != ys.length) {
            throw new IllegalArgumentException("Spline requires non-empty equal-length arrays.");
        }
        int n = xs.length;
        this.x = xs.clone();
        this.y = ys.clone();
        this.m = new double[n];

        if (n == 1) {
            m[0] = 0.0;
            return;
        }
        if (n == 2) {
            double slope = (y[1] - y[0]) / Math.max(1e-9, x[1] - x[0]);
            m[0] = slope;
            m[1] = slope;
            return;
        }

        double[] d = new double[n - 1];
        for (int i = 0; i < n - 1; i++) {
            double h = Math.max(1e-9, x[i + 1] - x[i]);
            d[i] = (y[i + 1] - y[i]) / h;
        }

        m[0] = d[0];
        m[n - 1] = d[n - 2];
        for (int i = 1; i < n - 1; i++) {
            if (d[i - 1] * d[i] <= 0.0) {
                m[i] = 0.0;
            } else {
                double hPrev = x[i] - x[i - 1];
                double hNext = x[i + 1] - x[i];
                double w1 = 2.0 * hNext + hPrev;
                double w2 = hNext + 2.0 * hPrev;
                m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i]);
            }
        }

        // Fritsch-Carlson monotonicity clamp
        for (int i = 0; i < n - 1; i++) {
            if (Math.abs(d[i]) < 1e-12) {
                m[i] = 0.0;
                m[i + 1] = 0.0;
            } else {
                double alpha = m[i] / d[i];
                double beta = m[i + 1] / d[i];
                double sq = alpha * alpha + beta * beta;
                if (sq > 9.0) {
                    double tau = 3.0 / Math.sqrt(sq);
                    m[i] = tau * alpha * d[i];
                    m[i + 1] = tau * beta * d[i];
                }
            }
        }
    }

    public double evaluate(double queryX) {
        int n = x.length;
        if (n == 1) {
            return y[0];
        }
        if (queryX <= x[0]) {
            return y[0];
        }
        if (queryX >= x[n - 1]) {
            return y[n - 1];
        }

        // Binary search for segment [i, i+1]
        int low = 0;
        int high = n - 1;
        while (high - low > 1) {
            int mid = (low + high) >>> 1;
            if (x[mid] <= queryX) {
                low = mid;
            } else {
                high = mid;
            }
        }

        double h = Math.max(1e-9, x[low + 1] - x[low]);
        double t = (queryX - x[low]) / h;
        double t2 = t * t;
        double t3 = t2 * t;

        double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
        double h10 = t3 - 2.0 * t2 + t;
        double h01 = -2.0 * t3 + 3.0 * t2;
        double h11 = t3 - t2;

        return h00 * y[low] + h10 * h * m[low] + h01 * y[low + 1] + h11 * h * m[low + 1];
    }
}
