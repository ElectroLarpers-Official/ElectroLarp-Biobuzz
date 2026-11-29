package org.firstinspires.ftc.teamcode.subsystem.aim.drive;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Drive model (TeleOp only): works out where the robot will be, and how fast it will be going, a short time from
 * now, from its measured velocity and the command the drivetrain just sent to the wheels. Robot uses it so the
 * turret aims for the velocity the robot will have when the ball leaves, and so the feed starts at the right
 * moment (Robot.FEED_GATE). It replaced the stick blend (StickLead) on 2026-11-29.
 *
 * <p>The model, per axis in the robot's own frame (forward, strafe):
 * <pre>
 *   sticks held:      acceleration = PUSH * command - DRAG * speed - FRICTION
 *   sticks released:  acceleration =                - BRAKE_DRAG * speed - BRAKE_FRICTION   (motors in BRAKE)
 * </pre>
 * It assumes the driver keeps the sticks where they are now for the time it looks ahead. Field-centric: the
 * command is held in field directions, so a spinning robot keeps driving the same way across the field.
 *
 * <p>The numbers were fitted to driveLog_20261129_010449.csv (147 s of TeleOp, 37 brakes, 6 straight reversals).
 * Checked against that log, 0.2 s ahead: 9.5 in/s average error over all driving (19.6 in/s assuming the speed
 * stays the same), 2.1 in/s while braking with the sticks released (23 in/s). What is left is the driver moving
 * the sticks inside the time looked ahead. Strafe braking had the least data (2 clean events).
 *
 * <p>Robot feeds it: setCommand() in the TeleOp loop after the drivetrain has driven, then predict(). Autos never
 * call setCommand(), so predict() hands back the measured velocity unchanged there. No hardware and no FTC
 * classes in here.
 */
@Configurable
public final class DriveModel {
    // ---- Sticks held: acceleration = PUSH * command - DRAG * speed - FRICTION ------------------------------
    /** Forward acceleration at full forward command from rest, in/s^2. */
    public static double FORWARD_PUSH = 257;
    /** Forward speed lost per second per in/s of speed, 1/s. */
    public static double FORWARD_DRAG = 2.35;
    /** Constant forward friction, in/s^2. */
    public static double FORWARD_FRICTION = 31;
    public static double STRAFE_PUSH = 222;
    public static double STRAFE_DRAG = 3.27;
    public static double STRAFE_FRICTION = 15;

    // ---- Sticks released (drive motors at zero power, BRAKE): acceleration = -BRAKE_DRAG * speed - BRAKE_FRICTION
    /** From 63 in/s these two give 43 in/s after 0.1 s, 28 after 0.2 s, 7 after 0.4 s (measured: 44, 27, 6). */
    public static double FORWARD_BRAKE_DRAG = 2.69;
    public static double FORWARD_BRAKE_FRICTION = 57;
    public static double STRAFE_BRAKE_DRAG = 4.83;
    public static double STRAFE_BRAKE_FRICTION = 25;

    // ---- Turning: turn acceleration = TURN_PUSH * command - TURN_DRAG * turn rate (rad/s) --------------------
    /** Only used to turn the velocity and the field-centric command while looking ahead. The turret's own lead
     *  for turning (TurretCalc) still uses the measured turn rate: the model was no better at that. */
    public static double TURN_PUSH = 57;
    public static double TURN_DRAG = 7.3;

    /** The sticks count as released when forward + strafe + turn command (each 0..1) add up to less than this. */
    public static double RELEASED_BELOW = 0.03;

    // ---- Steady driving (Robot's feed gate: "any speed if steady") ---------------------------------------------
    /** The driving counts as steady while the measured velocity is within this of its own average over about the
     *  last 0.1 s, in/s (5 = speeding up or slowing down by less than about 50 in/s^2), and ...
     *  In the 2026-11-29 log (all short hops, never a steady pass) 5 was never held for 0.3 s above 35 in/s. If
     *  a real steady pass never counts as steady, the velocity is noisier than this: raise it. */
    public static double STEADY_MAX_SPEED_CHANGE_IN_S = 5;
    /** ... the drive command is within this of its own average over the same time (fraction of full power). So
     *  letting go of the sticks, or flipping them, ends "steady" on that loop, before the robot has slowed. */
    public static double STEADY_MAX_COMMAND_CHANGE = 0.1;

    /** Friction fades out below about this speed, in/s, so the model settles at zero and doesn't flip sign. */
    private static final double FRICTION_FADE_IN_S = 3.0;
    /** The look-ahead is worked out in steps of about this long, seconds. */
    private static final double STEP_SEC = 0.01;
    /** Longest look-ahead allowed, seconds. */
    private static final double MAX_LEAD_SEC = 0.5;
    /** Time constant of the slow averages "steady" is measured against, seconds. */
    private static final double STEADY_FILTER_SEC = 0.1;

    // This loop's drive command: robot frame, fraction of full power (forward +, left +, counter-clockwise +).
    private boolean hasCommand = false;
    private double forward, left, turn;
    private boolean fieldCentric;

    // Outputs of predict().
    private double outVx, outVy, outDx, outDy, outDHeading;

    // Steady driving: slow averages of the velocity and of the command (in the driver's frame), how far the
    // current values are from them, and how long both have been inside the limits.
    private boolean steadyReady = false;
    private double slowVx, slowVy, slowA, slowB, slowTurn;
    private double speedChange, commandChange, steadySec;

    /** TeleOp, every loop after the drivetrain has driven: the command it sent (Drivetrain.commandForward() /
     *  commandLeft() / commandTurn()), and whether it is driving field-centric. */
    public void setCommand(double forward, double left, double turn, boolean fieldCentric) {
        this.forward = forward;
        this.left = left;
        this.turn = turn;
        this.fieldCentric = fieldCentric;
        hasCommand = true;
    }

    /** End of the loop: the command is used once. If TeleOp stops sending it (or it's an auto), predict() hands
     *  back the measured velocity. */
    public void clearCommand() {
        hasCommand = false;
    }

    /** True in the TeleOp loop (between setCommand() and clearCommand()). */
    public boolean hasCommand() { return hasCommand; }

    /**
     * Looks ahead by leadSec. Read the result with vx() / vy() / speed() / dx() / dy() / dHeading().
     *
     * @param heading robot heading now, radians
     * @param vx      measured field velocity now, in/s
     * @param vy      measured field velocity now, in/s
     * @param omega   measured turn rate now, rad/s (CCW +)
     * @param leadSec how far ahead, seconds (0 or less, or no command this loop: the result is "no change")
     */
    public void predict(double heading, double vx, double vy, double omega, double leadSec) {
        outVx = vx;
        outVy = vy;
        outDx = 0.0;
        outDy = 0.0;
        outDHeading = 0.0;
        if (!hasCommand || !(leadSec > 0.0)) return;
        if (Double.isNaN(heading) || Double.isNaN(vx) || Double.isNaN(vy) || Double.isInfinite(vx)
                || Double.isInfinite(vy)) return;
        if (Double.isNaN(omega) || Double.isInfinite(omega)) omega = 0.0;
        if (leadSec > MAX_LEAD_SEC) leadSec = MAX_LEAD_SEC;

        double cos = Math.cos(heading), sin = Math.sin(heading);
        // Robot-frame velocity (forward +, left +).
        double f = vx * cos + vy * sin;
        double l = -vx * sin + vy * cos;
        double w = omega;
        double h = heading;

        // The command, held: in field directions when driving field-centric.
        double holdA = forward, holdB = left;
        if (fieldCentric) {
            holdA = forward * cos - left * sin;
            holdB = forward * sin + left * cos;
        }
        boolean released = Math.abs(forward) + Math.abs(left) + Math.abs(turn) < RELEASED_BELOW;

        int steps = Math.max(1, (int) Math.ceil(leadSec / STEP_SEC - 1e-9));
        double dt = leadSec / steps;
        double dx = 0.0, dy = 0.0;
        for (int i = 0; i < steps; i++) {
            cos = Math.cos(h);
            sin = Math.sin(h);
            double af, al, aw;
            if (released) {
                af = -FORWARD_BRAKE_DRAG * f - FORWARD_BRAKE_FRICTION * Math.tanh(f / FRICTION_FADE_IN_S);
                al = -STRAFE_BRAKE_DRAG * l - STRAFE_BRAKE_FRICTION * Math.tanh(l / FRICTION_FADE_IN_S);
                aw = -TURN_DRAG * w;
            } else {
                double cf = holdA, cl = holdB;
                if (fieldCentric) {
                    cf = holdA * cos + holdB * sin;
                    cl = -holdA * sin + holdB * cos;
                }
                double ct = turn;
                // The drivetrain scales the wheel powers so none is over 1.
                double scale = Math.max(1.0, Math.abs(cf) + Math.abs(cl) + Math.abs(ct));
                cf /= scale;
                cl /= scale;
                ct /= scale;
                af = FORWARD_PUSH * cf - FORWARD_DRAG * f - FORWARD_FRICTION * Math.tanh(f / FRICTION_FADE_IN_S);
                al = STRAFE_PUSH * cl - STRAFE_DRAG * l - STRAFE_FRICTION * Math.tanh(l / FRICTION_FADE_IN_S);
                aw = TURN_PUSH * ct - TURN_DRAG * w;
            }
            // The robot frame turns with the robot: a velocity that is steady on the field swings round in it.
            af += w * l;
            al -= w * f;

            f += af * dt;
            l += al * dt;
            w += aw * dt;
            h += w * dt;
            cos = Math.cos(h);
            sin = Math.sin(h);
            dx += (f * cos - l * sin) * dt;
            dy += (f * sin + l * cos) * dt;
        }
        outVx = f * cos - l * sin;
        outVy = f * sin + l * cos;
        outDx = dx;
        outDy = dy;
        outDHeading = h - heading;
    }

    /**
     * Every loop, after setCommand(): updates how long the driving has been steady. dtSec = time since the last
     * call. With no command this loop (autos) nothing is steady.
     */
    public void trackSteady(double dtSec, double heading, double vx, double vy) {
        if (!hasCommand || Double.isNaN(heading) || Double.isNaN(vx) || Double.isNaN(vy)) {
            steadyReady = false;
            speedChange = 0.0;
            commandChange = 0.0;
            steadySec = 0.0;
            return;
        }
        // The command in the driver's frame, so a held stick stays "the same" while the robot turns.
        double a = forward, b = left;
        if (fieldCentric) {
            a = forward * Math.cos(heading) - left * Math.sin(heading);
            b = forward * Math.sin(heading) + left * Math.cos(heading);
        }
        if (!steadyReady) {
            slowVx = vx;
            slowVy = vy;
            slowA = a;
            slowB = b;
            slowTurn = turn;
            steadyReady = true;
            steadySec = 0.0;
        }
        if (!(dtSec > 0.0)) dtSec = 0.0;
        if (dtSec > 0.1) dtSec = 0.1;
        speedChange = Math.hypot(vx - slowVx, vy - slowVy);
        commandChange = Math.sqrt((a - slowA) * (a - slowA) + (b - slowB) * (b - slowB)
                + (turn - slowTurn) * (turn - slowTurn));
        if (steady(1.0)) steadySec += dtSec;
        else steadySec = 0.0;

        double alpha = 1.0 - Math.exp(-dtSec / STEADY_FILTER_SEC);
        slowVx += alpha * (vx - slowVx);
        slowVy += alpha * (vy - slowVy);
        slowA += alpha * (a - slowA);
        slowB += alpha * (b - slowB);
        slowTurn += alpha * (turn - slowTurn);
    }

    /** True while the velocity and the command are inside the steady limits times slack (1 = the limits). */
    public boolean steady(double slack) {
        return steadyReady && speedChange <= STEADY_MAX_SPEED_CHANGE_IN_S * slack
                && commandChange <= STEADY_MAX_COMMAND_CHANGE * slack;
    }
    /** How long the driving has been steady without a break, seconds. 0 = not steady. */
    public double steadySec() { return steadySec; }
    /** How far the velocity is from its recent average, in/s (telemetry / logs). */
    public double speedChange() { return speedChange; }

    /** Field velocity after the look-ahead, in/s. */
    public double vx() { return outVx; }
    public double vy() { return outVy; }
    /** Speed after the look-ahead, in/s. */
    public double speed() { return Math.hypot(outVx, outVy); }
    /** How far the robot moves over the look-ahead, field inches. */
    public double dx() { return outDx; }
    public double dy() { return outDy; }
    /** How far the robot turns over the look-ahead, radians (CCW +). */
    public double dHeading() { return outDHeading; }
}
