package org.firstinspires.ftc.teamcode.opmodes.utils;

import java.util.ArrayList;
import java.util.List;

/** Field coordinates in inches. Keep headings continuous through both full turns. */
final class TurretTestPlan {
    static final double CENTER = 24;
    final List<Phase> phases = new ArrayList<>();

    TurretTestPlan() {
        add("startup", 5, 0, 0, 0);
        sweep("slow", 10);
        sweep("medium", 60);
        sweep("fast", 120);
        turn("step_left", 30, 120);
        turn("step_right", -30, 120);
        turn("step_center", 0, 120);
        turn("full_cw", -360, 30);
        turn("full_ccw", 0, 30);
        move("left", 0, 6, 0);
        move("right", 0, -6, 0);
        move("strafe_return", 0, 0, 0);
        move("forward", 6, 0, 0);
        move("back", -6, 0, 0);
        move("forward_return", 0, 0, 0);
        move("combined_left", 4, 4, 45);
        move("combined_right", -4, -4, -45);
        move("return", 0, 0, 0);
        add("final_hold", 5, 0, 0, 0);
    }

    private void sweep(String name, double speed) {
        turn(name + "_cw", -90, speed);
        turn(name + "_ccw", 90, speed);
        turn(name + "_return", 0, speed);
    }

    private void turn(String name, double degrees, double speed) {
        double previous = Math.toDegrees(phases.get(phases.size() - 1).heading);
        add(name, Math.abs(degrees - previous) / speed, 0, 0, degrees);
        add(name + "_hold", 3, 0, 0, degrees);
    }

    private void move(String name, double x, double y, double degrees) {
        add(name, 2, x, y, degrees);
        add(name + "_hold", 2, x, y, degrees);
    }

    private void add(String name, double seconds, double x, double y, double degrees) {
        phases.add(new Phase(name, seconds, CENTER + x, CENTER + y, Math.toRadians(degrees)));
    }

    static final class Phase {
        final String name;
        final double seconds, x, y, heading;

        Phase(String name, double seconds, double x, double y, double heading) {
            this.name = name;
            this.seconds = seconds;
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }
}
