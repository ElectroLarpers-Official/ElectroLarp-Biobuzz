package org.firstinspires.ftc.teamcode.subsystem.aim.turret;

/**
 * The recent values of something with the times they were recorded, so the value from a moment ago can be looked
 * up. Fixed size: the oldest sample is dropped when it is full. Pure math, no hardware.
 */
public final class DelayLine {
    private final double[] times, values;
    private int next = 0, count = 0;

    public DelayLine(int size) {
        times = new double[size];
        values = new double[size];
    }

    public void clear() {
        next = 0;
        count = 0;
    }

    /** Records a value. Times must not go backwards. */
    public void add(double timeSec, double value) {
        times[next] = timeSec;
        values[next] = value;
        next = (next + 1) % times.length;
        if (count < times.length) count++;
    }

    private int index(int back) { // back = 0 is the newest sample
        return ((next - 1 - back) % times.length + times.length) % times.length;
    }

    /** The value at a time: on the straight line between the samples around it; the oldest sample before the
     *  first one and the newest after the last. NaN if nothing has been recorded. */
    public double at(double timeSec) {
        if (count == 0) return Double.NaN;
        int newer = index(0);
        if (timeSec >= times[newer]) return values[newer];
        for (int back = 1; back < count; back++) {
            int older = index(back);
            if (timeSec >= times[older]) {
                double span = times[newer] - times[older];
                if (span <= 0) return values[newer];
                return values[older] + (values[newer] - values[older]) * (timeSec - times[older]) / span;
            }
            newer = older;
        }
        return values[newer];
    }

    /** The value that was in force at a time: the latest sample at or before it (the oldest sample before the
     *  first one). NaN if nothing has been recorded. */
    public double held(double timeSec) {
        if (count == 0) return Double.NaN;
        for (int back = 0; back < count; back++) {
            int i = index(back);
            if (timeSec >= times[i]) return values[i];
        }
        return values[index(count - 1)];
    }
}
