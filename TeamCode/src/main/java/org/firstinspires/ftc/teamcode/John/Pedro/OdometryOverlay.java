package org.firstinspires.ftc.teamcode.John.Pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

/**
 * The Pinpoint with the vision correction laid OVER it instead of written into it (2026-12-28).
 *
 * pose() = the Pinpoint's pose + a shift. shift() moves only that sum: nothing is written to the Pinpoint, so it
 * keeps counting undisturbed. Until now each vision step was a follower.setPose(pose + step): the pose written was
 * read one loop earlier, so what John drove and turned in that loop was erased. While driving that added up:
 * r4191 lost about 32 deg of heading in 8 min (339 steps; 96% of the turning in each of those loops).
 *
 * odometryOnly(): the pose with no vision at all since markStart(), also across a Back re-position (setPose).
 * Always there to log, to compare with, and to go back to (dropShift()).
 *
 * setPose() still writes to the Pinpoint (the start pose, a Back re-position): only standing still.
 */
public class OdometryOverlay implements Localizer {

    private final Localizer pinpoint;
    private double shiftX, shiftY;
    /** odometryOnly = this frame change applied to the Pinpoint's pose; identity until a setPose after the start. */
    private double baseX, baseY, baseH;

    public OdometryOverlay(Localizer pinpoint) {
        this.pinpoint = pinpoint;
    }

    /** The overlay of a follower built by Constants.create(). */
    public static OdometryOverlay of(Follower follower) {
        return (OdometryOverlay) follower.localizer;
    }

    /** Moves the pose by (dx, dy) inches in the field, without touching the Pinpoint: safe while driving. */
    public void shift(double dx, double dy) {
        shiftX += dx;
        shiftY += dy;
    }

    /** Back to the Pinpoint's own pose. */
    public void dropShift() {
        shiftX = shiftY = 0.0;
    }

    /** The odometry-only pose starts here: call after the start pose is set. */
    public void markStart() {
        baseX = baseY = baseH = 0.0;
    }

    /** Where the Pinpoint alone says John is, from the start pose, without any vision (heading not normalized). */
    public Pose odometryOnly() {
        Pose p = pinpoint.state().pose();
        double c = Math.cos(baseH), s = Math.sin(baseH);
        return new Pose(baseX + c * p.x() - s * p.y(), baseY + s * p.x() + c * p.y(), baseH + p.heading());
    }

    @Override
    public void setPose(Pose pose) {
        Pose odometry = odometryOnly();
        pinpoint.setPose(pose);
        dropShift();
        // Keep odometryOnly() where it was: base = odometry o pose^-1
        baseH = odometry.heading() - pose.heading();
        double c = Math.cos(baseH), s = Math.sin(baseH);
        baseX = odometry.x() - (c * pose.x() - s * pose.y());
        baseY = odometry.y() - (s * pose.x() + c * pose.y());
    }

    @Override
    public MotionState state() {
        MotionState m = pinpoint.state();
        Pose p = m.pose();
        return shiftX == 0.0 && shiftY == 0.0 ? m
                : MotionState.ofVelocity(new Pose(p.x() + shiftX, p.y() + shiftY, p.heading()), m.velocity());
    }

    @Override
    public void update() {
        pinpoint.update();
    }

    @Override
    public void reset() {
        pinpoint.reset();
        dropShift();
    }
}
