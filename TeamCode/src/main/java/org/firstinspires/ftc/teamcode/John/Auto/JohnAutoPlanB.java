package org.firstinspires.ftc.teamcode.John.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Plan B (2026-12-07, for a stronger partner): John starts at the FAR wall on the Game Setup tile's
 * column (red names C6 / B6; blue: the same spot rotated), waits without moving until the HIVE has
 * tipped and is all the way up, takes his position along the wall from the tags, shoots the preloaded
 * balls as the regular volley 1 does, and parks with the regular park. No tip: he keeps the balls and
 * parks. Alliance, tile (B / C), delay and park end come from [John] Game Setup, as for [John] Auto.
 *
 * All the code is [John] Auto's (JohnAuto); see "PLAN B" there. Logged as r<run>_john_auto_planb_<time>.csv.
 */
@Autonomous(name = "[John] Auto Plan B", group = "John", preselectTeleOp = "[John] TeleOp")
public class JohnAutoPlanB extends JohnAuto {

    @Override
    protected boolean planB() {
        return true;
    }
}
