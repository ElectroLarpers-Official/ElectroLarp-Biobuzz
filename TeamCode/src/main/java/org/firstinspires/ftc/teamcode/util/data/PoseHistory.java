package org.firstinspires.ftc.teamcode.util.data;

import com.pedropathing.math.Pose;

public class PoseHistory {
    private final Pose[] poses;
    private final long[] times; // ns
    private int next = 0, size = 0;

    public PoseHistory(int capacity) {
        poses = new Pose[capacity];
        times = new long[capacity];
    }

    public synchronized void add(Pose pose, long nanos) {
        poses[next] = pose;
        times[next] = nanos;
        next = (next + 1) % poses.length;
        size = Math.min(size + 1, poses.length);
    }

    public synchronized Pose at(long nanos) {
        if (size == 0) return null;
        int after = Math.floorMod(next - 1, poses.length);
        if (nanos >= times[after]) return poses[after];
        for (int i = 2; i <= size; i++) {
            int before = Math.floorMod(next - i, poses.length);
            if (times[before] <= nanos) return between(poses[before], poses[after], (double) (nanos - times[before]) / (times[after] - times[before]));
            after = before;
        }
        return poses[after];
    }

    private static Pose between(Pose a, Pose b, double t) {
        double turn = Math.IEEEremainder(b.heading() - a.heading(), 2 * Math.PI);
        return new Pose(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()), a.heading() + t * turn);
    }

    public synchronized void clear() { size = 0; }
}
