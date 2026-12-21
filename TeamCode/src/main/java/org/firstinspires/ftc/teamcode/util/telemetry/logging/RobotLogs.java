package org.firstinspires.ftc.teamcode.util.telemetry.logging;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.AimPrediction;
import org.firstinspires.ftc.teamcode.subsystem.aim.drive.DriveModel;
import org.firstinspires.ftc.teamcode.subsystem.aim.shot.ShooterCalc;
import org.firstinspires.ftc.teamcode.subsystem.aim.turret.TurretCalc;

public final class RobotLogs {
    private final ShotLogger shotLog = new ShotLogger();
    private final DriveLogger driveLog = new DriveLogger();
    public final PredictionScore prediction = new PredictionScore();

    public void update(long nowNanos, double loopMs, Gamepad driver, Robot robot, AimPrediction aim,
                       DriveModel driveModel, boolean feedWanted) {
        if (ShotLogger.SHOT_LOG) logShot(nowNanos, loopMs, robot, aim, driveModel, feedWanted);
        if (driver != null) scorePrediction(nowNanos, robot, aim);
        if (DriveLogger.DRIVE_LOG && driver != null) {
            logDrive(nowNanos, loopMs, driver, robot, aim, driveModel, feedWanted);
        }
    }

    public int driveLogRows() { return driveLog.rowCount(); }

    public void save() {
        shotLog.save();
        driveLog.save();
        prediction.save();
    }

    // TeleOp only (driver is null in auto). Uses the same filtered velocity and stick commands the aiming used.
    private void scorePrediction(long nowNanos, Robot robot, AimPrediction aim) {
        Pose pose = robot.follower.pose();
        Vector2D v = aim.velocity();
        prediction.update(nowNanos * 1e-9, pose.x(), pose.y(), pose.heading(), v.x(), v.y(), aim.omega(),
                robot.drivetrain.commandForward(), robot.drivetrain.commandLeft(), robot.drivetrain.commandTurn(),
                robot.drivetrain.isFieldCentric(), ShooterCalc.lastFlightTime);
    }

    private void logDrive(long nowNanos, double loopMs, Gamepad driver, Robot robot, AimPrediction aim,
                          DriveModel driveModel, boolean feedWanted) {
        Pose pose = robot.follower.pose();
        Velocity vel = robot.follower.velocity();
        Vector2D v = vel.toVector2D();
        double speed = v.magnitude();
        double vx = speed * Math.cos(v.theta()), vy = speed * Math.sin(v.theta());
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double[] row = driveLog.row();
        row[DriveLogger.T] = nowNanos * 1e-9;
        row[DriveLogger.LOOP_MS] = loopMs;
        row[DriveLogger.STICK_LX] = driver.left_stick_x;
        row[DriveLogger.STICK_LY] = driver.left_stick_y;
        row[DriveLogger.STICK_RX] = driver.right_stick_x;
        row[DriveLogger.CMD_FORWARD] = robot.drivetrain.commandForward();
        row[DriveLogger.CMD_LEFT] = robot.drivetrain.commandLeft();
        row[DriveLogger.CMD_TURN] = robot.drivetrain.commandTurn();
        row[DriveLogger.WHEEL_LF] = robot.drivetrain.wheelPower(0);
        row[DriveLogger.WHEEL_LR] = robot.drivetrain.wheelPower(1);
        row[DriveLogger.WHEEL_RF] = robot.drivetrain.wheelPower(2);
        row[DriveLogger.WHEEL_RR] = robot.drivetrain.wheelPower(3);
        row[DriveLogger.X] = pose.x();
        row[DriveLogger.Y] = pose.y();
        row[DriveLogger.HEADING_DEG] = Math.toDegrees(pose.heading());
        row[DriveLogger.VX] = vx;
        row[DriveLogger.VY] = vy;
        row[DriveLogger.V_FORWARD] = vx * cos + vy * sin;
        row[DriveLogger.V_LEFT] = -vx * sin + vy * cos;
        row[DriveLogger.SPEED] = speed;
        row[DriveLogger.OMEGA] = vel.omega;
        row[DriveLogger.BATTERY_V] = robot.shooter.rawVoltage();
        row[DriveLogger.RPM_TARGET] = robot.shooter.targetRpm();
        row[DriveLogger.RPM_ACTUAL] = robot.shooter.rpm();
        row[DriveLogger.SHOOTER_POWER] = robot.shooter.power();
        row[DriveLogger.SHOOTING] = robot.isShooting() ? 1 : 0;
        row[DriveLogger.TURRET_CMD_DEG] = TurretCalc.commandDeg();
        row[DriveLogger.RANGE] = ShooterCalc.lastRange;
        row[DriveLogger.VIRTUAL_RANGE] = ShooterCalc.lastVirtualRange;
        row[DriveLogger.FLIGHT_TIME] = ShooterCalc.lastFlightTime;
        row[DriveLogger.AIM_VX] = aim.aimVx();
        row[DriveLogger.AIM_VY] = aim.aimVy();
        row[DriveLogger.GATE_SPEED] = aim.gateSpeed();
        row[DriveLogger.AIM_ERR_DEG] = TurretCalc.aimErrorDeg();
        row[DriveLogger.FEED_WANTED] = feedWanted ? 1 : 0;
        row[DriveLogger.RPM_CAPPED] = ShooterCalc.rpmCapped() ? 1 : 0;
        row[DriveLogger.STEADY_SEC] = driveModel.steadySec();
        row[DriveLogger.LATCH_OPEN] = robot.latch.isOpen() ? 1 : 0;
        row[DriveLogger.NOT_RESPONDING] = driveModel.notResponding() ? 1 : 0;
        row[DriveLogger.BRAKING] = TurretCalc.braking() ? 1 : 0;
        row[DriveLogger.FIELD_CENTRIC] = robot.drivetrain.isFieldCentric() ? 1 : 0;
        row[DriveLogger.TURRET_FB_V] = robot.turret.feedbackVolts();
        row[DriveLogger.TURRET_MODEL_DEG] = TurretCalc.modelDeg();
        row[DriveLogger.TURRET_GATE_DEG] = TurretCalc.gateErrorDeg();
        row[DriveLogger.TURRET_LEAD_SEC] = TurretCalc.leadSec();
        row[DriveLogger.PRE_AIM_SEC] = aim.preAimSec();
        row[DriveLogger.PRED_HORIZON_SEC] = prediction.horizonThisLoop();
        row[DriveLogger.PRED_STATE] = prediction.stateThisLoop();
        row[DriveLogger.PRED_MISS] = prediction.missThisLoop();
        row[DriveLogger.CV_MISS] = prediction.cvMissThisLoop();
        row[DriveLogger.PRED_POS_ERR] = prediction.posErrThisLoop();
        row[DriveLogger.CV_POS_ERR] = prediction.cvPosErrThisLoop();
        row[DriveLogger.PRED_VEL_ERR] = prediction.velErrThisLoop();
        row[DriveLogger.CV_VEL_ERR] = prediction.cvVelErrThisLoop();
        row[DriveLogger.PRED_HEAD_ERR] = prediction.headErrThisLoop();
        row[DriveLogger.CV_HEAD_ERR] = prediction.cvHeadErrThisLoop();
        driveLog.commit();
    }

    private void logShot(long nowNanos, double loopMs, Robot robot, AimPrediction aim, DriveModel driveModel,
                         boolean feedWanted) {
        Pose pose = robot.follower.pose();
        Velocity vel = robot.follower.velocity();
        Vector2D v = vel.toVector2D();
        double speed = v.magnitude();
        double[] row = shotLog.row();
        row[ShotLogger.T] = nowNanos * 1e-9;
        row[ShotLogger.LOOP_MS] = loopMs;
        row[ShotLogger.X] = pose.x();
        row[ShotLogger.Y] = pose.y();
        row[ShotLogger.HEADING_DEG] = Math.toDegrees(pose.heading());
        row[ShotLogger.VX] = speed * Math.cos(v.theta());
        row[ShotLogger.VY] = speed * Math.sin(v.theta());
        row[ShotLogger.SPEED] = speed;
        row[ShotLogger.OMEGA] = vel.omega;
        row[ShotLogger.RANGE] = ShooterCalc.lastRange;
        row[ShotLogger.VIRTUAL_RANGE] = ShooterCalc.lastVirtualRange;
        row[ShotLogger.FLIGHT_TIME] = ShooterCalc.lastFlightTime;
        row[ShotLogger.TURRET_CMD_DEG] = TurretCalc.commandDeg();
        row[ShotLogger.RPM_TARGET] = robot.shooter.targetRpm();
        row[ShotLogger.RPM_ACTUAL] = robot.shooter.rpm();
        row[ShotLogger.META_MODE] = ShooterCalc.USE_META_SOTM ? 1 : 0;
        row[ShotLogger.SHOOTING] = robot.isShooting() ? 1 : 0;
        row[ShotLogger.AIM_VX] = aim.aimVx();
        row[ShotLogger.AIM_VY] = aim.aimVy();
        row[ShotLogger.GATE_SPEED] = aim.gateSpeed();
        row[ShotLogger.AIM_ERR_DEG] = TurretCalc.aimErrorDeg();
        row[ShotLogger.FEED_WANTED] = feedWanted ? 1 : 0;
        row[ShotLogger.STEADY_SEC] = driveModel.steadySec();
        row[ShotLogger.TURRET_FB_V] = robot.turret.feedbackVolts();
        row[ShotLogger.TURRET_MODEL_DEG] = TurretCalc.modelDeg();
        row[ShotLogger.TURRET_GATE_DEG] = TurretCalc.gateErrorDeg();
        shotLog.commit(robot.isShooting());
    }
}
