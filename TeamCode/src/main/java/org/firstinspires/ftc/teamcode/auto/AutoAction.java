package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.subsystems.RobotSuperstructure;

/**
 * Single composable autonomous behavior block (sequential, parallel, path, shooter, lift).
 */
public interface AutoAction {
    void start(RobotSuperstructure robot);

    /**
     * @return true when finished, false while still executing.
     */
    boolean update(RobotSuperstructure robot, double dtSec);

    void stop(RobotSuperstructure robot);

    String getName();
}
