package org.firstinspires.ftc.teamcode.subsystem.model;

import org.firstinspires.ftc.teamcode.util.data.ValueHistory;

public final class TurretModel {
    private static final double MAX_STEP_SEC = 0.002;

    private final ValueHistory sent = new ValueHistory(256);
    private double timeSec = 0, angle = Double.NaN, rate = 0;

    public void reset() {
        sent.clear();
        timeSec = 0;
        angle = Double.NaN;
        rate = 0;
    }

    public void update(double dtSec, double sentDeg, double delaySec, double freqHz, double damping) {
        if (Double.isNaN(angle) || !(dtSec > 0) || dtSec > 0.5) { // first call, or a gap too long to follow
            timeSec += dtSec > 0 ? dtSec : 0;
            sent.add(timeSec, sentDeg);
            angle = sentDeg;
            rate = 0;
            return;
        }
        double from = timeSec;
        timeSec += dtSec;
        sent.add(timeSec, sentDeg);
        if (delaySec < 0) delaySec = 0;
        if (!(freqHz > 0)) {
            angle = sent.held(timeSec - delaySec);
            rate = 0;
            return;
        }
        double w = 2 * Math.PI * freqHz, pull = w * w, drag = 2 * Math.max(0, damping) * w;
        int steps = Math.max(1, (int) Math.ceil(dtSec / MAX_STEP_SEC - 1e-9));
        double h = dtSec / steps;
        for (int i = 1; i <= steps; i++) {
            double command = sent.held(from + i * h - delaySec);
            rate += (pull * (command - angle) - drag * rate) * h;
            angle += rate * h;
        }
    }

    public double angleDeg() { return angle; }
    public double rateDegPerSec() { return rate; }
}
