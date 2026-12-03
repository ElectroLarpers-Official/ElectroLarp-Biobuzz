package org.firstinspires.ftc.teamcode.subsystem.aim.turret;

/**
 * Where the real turret is, worked out from the commands it has been sent. Pure math, no hardware.
 *
 * <p>Measured with TurretFeedbackTest (2026-11-29, turretFbLog_20261129_214422): after a command the turret does
 * nothing for about 40 ms, then goes to it like a weight on a spring: it swings at about 3.1 Hz, overshoots and
 * takes a few tenths of a second to stop (damping 0.37). The same three numbers fitted the raw jumps, the constant
 * speed sweeps and TeleOp's own moves (delay 37-44 ms, 3.1-3.2 Hz, damping 0.32-0.41), to within 1 to 5 degrees.
 * Following a steadily moving command it runs delay + damping / (pi * frequency) behind (about 80 ms).
 *
 * <p>The feedback wire can't be used for this while the turret is moving: its reading is off by up to 35 degrees
 * for 50-100 ms whenever the servos pull hard.
 */
public final class TurretModel {
    /** Longest step the swing is worked out in, s (a loop is split into steps this long). */
    private static final double MAX_STEP_SEC = 0.002;

    private final DelayLine sent = new DelayLine(256);
    private double timeSec = 0, angle = Double.NaN, rate = 0;

    public void reset() {
        sent.clear();
        timeSec = 0;
        angle = Double.NaN;
        rate = 0;
    }

    /**
     * Every loop, with the command just sent to the servos.
     *
     * @param dtSec     time since the last call
     * @param sentDeg   turret angle just sent, degrees
     * @param delaySec  time before the turret reacts to a command
     * @param freqHz    how fast it swings (0 or less: no swing, it is simply delaySec behind)
     * @param damping   how quickly the swing dies (0 = never, 1 = no overshoot)
     */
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

    /** Where the turret is now, degrees (NaN before the first command). */
    public double angleDeg() { return angle; }
    /** How fast it is turning now, deg/s. */
    public double rateDegPerSec() { return rate; }
}
