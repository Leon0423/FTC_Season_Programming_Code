package org.firstinspires.ftc.teamcode.Swerve.SolversLib.purepursuit.actions;

import org.firstinspires.ftc.teamcode.Swerve.SolversLib.purepursuit.waypoints.InterruptWaypoint;

/**
 * This interface represents an action that InterruptWaypoint perform when
 * they reach their interrupt point.
 *
 * @author Michael Baljet, Team 14470
 * @version 1.0
 * @see InterruptWaypoint
 */
public interface InterruptAction {

    /**
     * Performs the action.
     */
    public void doAction();

}
