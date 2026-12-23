package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.AutoAimSettings;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.Controls;
import org.firstinspires.ftc.teamcode.config.GameRules;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.Binding;
import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.Page;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;

import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.buttonName;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.esc;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.inlineSvg;
import static org.firstinspires.ftc.teamcode.logic.booklet.DriveTeamBooklet.tick;

/** The match-day pages: checklist, controller, Driver Station messages, troubleshooting and light. */
final class MatchPages {
    private MatchPages() {
    }

    static Page checklist() {
        String shoot = buttonName(Controls.SHOOT_BUTTON);
        String park = buttonName(Controls.PARK_BUTTON);
        String red = buttonName(Controls.ALLIANCE_RED_BUTTON);
        String blue = buttonName(Controls.ALLIANCE_BLUE_BUTTON);
        String jam = ControllerBindings.jamButtons();
        StringBuilder b = new StringBuilder("<div class=\"cols3\">\n");
        card(b, "Before the Match",
                "Pit test in **\"BioBuzzRobot\"**, POLLEN out: drive, **" + buttonName(Controls.INTAKE_BUTTON) + "**, **Y B A**, **"
                        + buttonName(Controls.FLOWER_BUTTON) + "** (shovel out), hold **" + buttonName(Controls.HAND_SHOOT_BUTTON)
                        + "**, robot still: gate opens; let go: flywheel stops, gate closes",
                "Fresh battery",
                "INIT **\"BioBuzzRobot\"**: no error, no `WARN`, `NO GATE SERVO` or `NO SHOVEL SERVO` line",
                "`Drive: Pedro + Pinpoint` is shown",
                "Exactly **" + GameRules.PRELOAD_POLLEN + " POLLEN** loaded",
                "Gamepad 1: **Menu + A**. Optional gamepad 2: **Menu + B** (" + padTwoButtons() + " only)",
                "STOP, then pick the auto (the Choosing the Auto page)");
        b.append("<div class=\"card\"><h2>Auto</h2>\n<ul class=\"ticks\">\n");
        tick(b, "INIT **\"Auto Route Picker\"** (30 s timer ON)");
        // the picker starts RED every time: the BioBuzzRobot alliance does not carry over
        tick(b, "Alliance: **" + red + "** RED, **" + blue + "** BLUE (starts RED)");
        tick(b, "Pick the route");
        tick(b, "`Park` line: the end of the zone your partner leaves free (**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** = other end)");
        tick(b, "Place the robot as the `Start` line says, then **hands off**");
        tick(b, "Wait for `Gyro: OK` and `>>> READY`, stand back, PLAY");
        b.append("</ul>\n<h2>After the Auto</h2>\n<ul class=\"ticks\">\n");
        // PROBLEM lines are only on the auto's screen: INIT of BioBuzzRobot clears them
        tick(b, "`PROBLEM` line? Photo the screen first (the hub log keeps it too)");
        tick(b, "INIT **\"BioBuzzRobot\"** (already picked)");
        tick(b, "Check the alliance light");
        tick(b, "`Start` line says AUTO (**" + shoot + "** to change), then PLAY");
        b.append("</ul>\n</div>\n");
        b.append("<div class=\"card\"><h2>TeleOp</h2>\n<ul class=\"keys\">\n");
        key(b, shoot, "hold: auto-score until you let go");
        key(b, buttonName(Controls.FLOWER_BUTTON), "hold at a FLOWER, robot EMPTY: shovel collect");
        key(b, park, "hold: park");
        key(b, buttonName(Controls.HIVE_FLIP_BUTTON), "HIVE up line is wrong: the other cell");
        key(b, buttonName(Controls.HAND_SHOOT_BUTTON), "hold, robot still: shoot by hand");
        key(b, buttonName(Controls.INTAKE_BUTTON), "hold: intake");
        key(b, jam.replace(" or ", " / "), "cancel auto-score, clear a jam");
        key(b, "A", "push a stuck POLLEN out the front");
        b.append("</ul>\n<h2>After the Match</h2>\n<ul class=\"ticks\">\n");
        tick(b, "Robot off, battery on the charger");
        tick(b, "Look over wheels, roller, shovel, flywheel, gate arm, camera cable");
        b.append("</ul>\n</div>\n</div>\n");
        // Manual TeleOp buttons are listed here: its controller page is not printed
        b.append("<p class=\"if\"><b>Backup:</b> <span class=\"ds\">NO ODOMETRY</span> or no camera? Use <b>\"Manual TeleOp\"</b> for this match: <b>")
                .append(esc(buttonName(Controls.MANUAL_SHOOT_BUTTON))).append("</b> shoot, <b>").append(esc(buttonName(Controls.SHOVEL_BUTTON)))
                .append("</b> shovel + intake, <b>").append(esc(buttonName(Controls.SPEED_UP_BUTTON) + " / " + buttonName(Controls.SPEED_DOWN_BUTTON)
                        .replace("D-pad ", ""))).append("</b> speed + / −, <b>").append(esc(buttonName(Controls.SPEED_RESET_BUTTON)))
                .append("</b> speed reset. <b>").append(esc(buttonName(Controls.INTAKE_BUTTON))).append(", Y, B, A</b> as in BioBuzzRobot.</p>\n");
        return new Page("checklist-match", "Match Checklist", "Checklist", b.toString());
    }

    /** The BioBuzzRobot buttons gamepad 2 can use after PLAY: "D-pad up, RB, Y, B, A". */
    private static String padTwoButtons() {
        List<String> names = new ArrayList<String>();
        for (Binding r : ControllerBindings.forPad(OpMode.BIOBUZZ_ROBOT, 2)) {
            if (r.phase != ControllerBindings.Phase.INIT && !names.contains(r.control.shortName)) {
                names.add(r.control.shortName);
            }
        }
        return String.join(", ", names);
    }

    /** A card: a heading and short tick lines (Markdown: **bold**, `screen words`). */
    private static void card(StringBuilder b, String title, String... lines) {
        b.append("<div class=\"card\"><h2>").append(esc(title)).append("</h2>\n<ul class=\"ticks\">\n");
        for (String l : lines) {
            tick(b, l);
        }
        b.append("</ul>\n</div>\n");
    }

    /** A button and what it does, the button in a key cap. */
    private static void key(StringBuilder b, String button, String what) {
        b.append("<li><span class=\"cap\">").append(esc(button)).append("</span>").append(esc(what)).append("</li>\n");
    }

    static Page controller() {
        OpMode opMode = OpMode.BIOBUZZ_ROBOT;
        List<Binding> rows = ControllerBindings.forPad(opMode, 1);
        StringBuilder b = new StringBuilder();
        b.append("<div class=\"controller\">").append(inlineSvg(ControllerSvg.draw(rows, null), "pad-biobuzz_robot-1")).append("</div>\n");
        b.append("<div class=\"keyline\"><span><b>Hold</b> keep it pressed</span><span><b>Press</b> one quick press</span>")
                .append("<span><b>INIT</b> after INIT, before PLAY</span><span><b>Connect</b> Menu + A</span></div>\n");
        List<String> notes = new ArrayList<String>();
        List<String> names = new ArrayList<String>();
        for (Binding r : rows) {
            if (r.note.isEmpty()) {
                continue;
            }
            String name = r.control.shortName + (r.phase == ControllerBindings.Phase.INIT ? " in INIT" : "");
            int same = notes.indexOf(r.note);
            if (same >= 0) {
                // "D-pad left in INIT" + "D-pad right in INIT" -> "D-pad left / right in INIT"
                String other = names.get(same);
                String common = r.phase == ControllerBindings.Phase.INIT && other.endsWith(" in INIT") ? " in INIT" : "";
                String a = other.substring(0, other.length() - common.length());
                String c = name.substring(0, name.length() - common.length());
                if (a.startsWith("D-pad ") && c.startsWith("D-pad ")) {
                    c = c.substring("D-pad ".length());
                }
                names.set(same, a + " / " + c + common);
            } else {
                notes.add(r.note);
                names.add(name);
            }
        }
        if (!notes.isEmpty()) {
            b.append("<ul class=\"notes\">\n");
            for (int i = 0; i < notes.size(); i++) {
                // a note may name screen words in `backticks`
                b.append("<li><b>").append(esc(names.get(i))).append("</b> ").append(MarkdownText.inline(notes.get(i))).append("</li>\n");
            }
            b.append("</ul>\n");
        }
        return new Page("controller-biobuzz-1", opMode.driverStationName + ": Gamepad 1 (Driver)", "Controllers: " + opMode.role,
                b.toString());
    }

    static Page driverStation(String readme) {
        StringBuilder b = new StringBuilder("<div class=\"cols2\">\n<div>\n<h2>Auto Route Picker</h2>\n<table class=\"md msg\">\n");
        msg(b, "`>>> READY`", "Place the robot, stand back, PLAY.");
        msg(b, "`>>> REFUSED ...`", "It will not move. In INIT: fix the reason or pick another route. After PLAY: it sits out AUTO; photo the reason.");
        msg(b, "`Camera ...` line", "Fix the camera before PLAY.");
        msg(b, "`Set 1/4: ...`", "**LB / RB** change the set, **D-pad up / down** the route.");
        msg(b, "`Park: ...`", "**" + buttonName(Controls.MENU_PARK_SIDE_BUTTON) + "** switches the park end (LEFT / RIGHT as you see it). "
                + "`not offered` = that end fails the route check. `fixed` = a TEAM ROUTE.");
        msg(b, "`CAMERA SAYS BLUE START, MENU SAYS RED`", "Wrong alliance or start? Check both.");
        msg(b, "`PROBLEM` during the run", "One step went wrong; the route goes on (the line says how). Photo the screen after AUTO (the hub log keeps it too). "
                + "STOP only if unsafe.");
        msg(b, "`STOPPED: ...`", "The route ended early; the robot stays still. Normal for `AUTO clock`. Else photo it, tell a mentor.");
        b.append("</table>\n</div>\n<div>\n<h2>BioBuzzRobot: Waiting and Stopped</h2>\n");
        b.append("<p class=\"lead\"><span class=\"ds\">Waiting:</span> the feeder pauses until it clears. <span class=\"ds\">Stopped:</span> ")
                .append("you drive; let go of <b>").append(esc(buttonName(Controls.SHOOT_BUTTON))).append("</b>, then press it again to retry.</p>\n");
        b.append("<table class=\"md msg\">\n");
        // the README table, its first (words) and last (what to do) columns
        for (String line : MarkdownText.section(readme, "Waiting and Stopped").split("\n")) {
            String[] c = line.split("\\|");
            if (line.startsWith("|") && c.length >= 4 && !c[1].trim().equals("Word") && !c[1].trim().startsWith("---")) {
                String what = c[c.length - 1].trim().isEmpty() ? c[c.length - 2].trim() : c[c.length - 1].trim();
                // the shooting distance (in) from the code, the same number as the partner page
                what = what.replaceAll("about \\d+(\\.\\d+)? in from the HIVE", "about " + Math.round(AutoAimSettings.AutoShoot.PREFERRED_RANGE_IN) + " in from the HIVE");
                msg(b, c[1].trim(), what);
            }
        }
        // TeleOp lines from the park cue and the HIVE fill count (BioBuzzRobot)
        msg(b, "`PARK: leave in X s`", "Last " + ControllerBindings.num(GameRules.TELEOP_DURATION_SEC - BioBuzzConstants.Light.END_GAME_FROM_SEC)
                + " s. `leave NOW` + rumble: hold **" + buttonName(Controls.PARK_BUTTON) + "**. `no time yet`: show tags or let go.");
        msg(b, "`SHOVEL OUT from AUTO`", "Drive straight back about 8 in: then it stows.");
        msg(b, "`HIVE up: ... ~1 more to tip`", "Our POLLEN still needed to tip the UP cell. `?` = not known. `~0`: look at the HIVE.");
        b.append("</table>\n</div>\n</div>\n");
        return new Page("driver-station", "Driver Station Messages", "At the field", b.toString());
    }

    /** A table row: what the screen says, what to do (both Markdown). */
    private static void msg(StringBuilder b, String seenMd, String doMd) {
        b.append("<tr><td>").append(MarkdownText.inline(seenMd)).append("</td><td>").append(MarkdownText.inline(doMd)).append("</td></tr>\n");
    }

    static Page troubleshooting() {
        StringBuilder b = new StringBuilder("<div class=\"cols2 wide-left\">\n<div>\n<h2>If You See This</h2>\n<table class=\"md msg\">\n");
        String jam = ControllerBindings.jamButtons();
        msg(b, "An OpMode refuses INIT (`... has errors`)", "Fix the setting it names, or **Revert** it on Kinetic.");
        msg(b, "No OpModes listed", "Build and deploy again.");
        msg(b, "`NO ODOMETRY`", "Check the Pinpoint cable (I2C bus 3). Use \"Manual TeleOp\".");
        msg(b, "`NO CAMERA`, `Camera: no link`, or `Camera` not `OK`", "Blue USB 3 port. Wait 20 s after power-on. Name must be `limelight`.");
        msg(b, "Will not shoot", "Read the `Waiting:` or `Stopped:` line.");
        msg(b, "Flywheel slow", "Fresh battery. Check the flywheel encoder cable.");
        msg(b, "Light dark", "Servo `light`, Control Hub servo port 5.");
        msg(b, "`NO GATE SERVO`, gate arm still", "Servo `gate`, Control Hub servo port 4, servo mode. Run \"Gate Servo Setup\".");
        msg(b, "`NO SHOVEL SERVO`, shovel still", "Servo `shovel`, Control Hub servo port 3, servo mode. Run \"Shovel Servo Setup\".");
        msg(b, "POLLEN jammed", "Hold **" + jam.replace(" or ", "** or **") + "**. At the intake: **A**.");
        msg(b, "Shots high or short in \"Manual TeleOp\"", "**" + buttonName(Controls.SPEED_UP_BUTTON) + " / " + buttonName(Controls.SPEED_DOWN_BUTTON)
                + "** until it scores (in BioBuzzRobot **" + buttonName(Controls.PARK_BUTTON) + "** parks). Write the speed down.");
        msg(b, "`IMU LOST` in \"Manual TeleOp\" (long buzz)", "Drive is robot-centric by itself. On `IMU back`: robot faces away, hold **"
                + buttonName(Controls.HEADING_RESET_BUTTON) + "**, press **" + buttonName(Controls.DRIVE_MODE_BUTTON) + "**. Tell a mentor.");
        msg(b, "`GYROS DISAGREE`", "Keep driving. After the match check the Pinpoint cable (I2C bus 3). Tell a mentor.");
        b.append("</table>\n</div>\n<div>\n<h2>Camera and Position</h2>\n<table class=\"md msg\">\n");
        msg(b, "Camera sees no tags", "A mentor redoes the Limelight exposure under the field lights. Then the camera check.");
        msg(b, "`Position` stays `UNKNOWN`", "Back of the robot toward the HIVE (2+ tags).");
        msg(b, "`Park refused`", "Position not known: show HIVE tags. `no safe route`: move to open floor. Then hold **"
                + buttonName(Controls.PARK_BUTTON) + "** again.");
        msg(b, "Wrong side after a tip", "Let go of **" + buttonName(Controls.SHOOT_BUTTON) + "**, press **" + buttonName(Controls.HIVE_FLIP_BUTTON)
                + "**, hold **" + buttonName(Controls.SHOOT_BUTTON) + "** again.");
        b.append("</table>\n<h2>Camera Check</h2>\n<ol class=\"flow\">\n");
        AutoPages.flow(b, "Robot at the start: RED tile C1, front on the audience wall (BLUE: D6, rear wall).");
        AutoPages.flow(b, "TeleOp <b>\"Limelight Diagnostic\"</b>. INIT, alliance, PLAY. It does not drive.");
        AutoPages.flow(b, "<span class=\"ds\">Frame: OK</span>, tags above 0, and <span class=\"ds\">Cell ...: UP  4 tags</span>.");
        AutoPages.flow(b, "<span class=\"ds\">dx / dy</span> each within about 1 in. <span class=\"ds\">range</span> = tape from the shooter exit "
                + "to the HIVE foot line, + 3 in.");
        b.append("</ol>\n<p class=\"if\">Still wrong? Tell a mentor.</p>\n</div>\n</div>\n");
        return new Page("troubleshooting", "Quick Troubleshooting", "At the field", b.toString());
    }

    /** One row of the light page: a color dot, how it shows, what it means in TELEOP and in AUTO. */
    private static void lightRow(StringBuilder b, String css, String look, String teleOp, String auto) {
        b.append("<tr><td><span class=\"dot\" style=\"background:").append(css).append("\"></span> ").append(esc(look))
                .append("</td><td>").append(esc(teleOp)).append("</td><td>").append(esc(auto)).append("</td></tr>\n");
    }

    /** The goBILDA RGB indicator light: what each color means (LightPattern picks them; the most important state wins). */
    static Page light() {
        StringBuilder b = new StringBuilder("<h2>Read the Light</h2>\n<div class=\"legend light-key\">\n<table class=\"md light\">\n<tr><th>Light</th><th>BIOBUZZROBOT</th><th>AUTO</th></tr>\n");
        lightRow(b, "#d32f2f", "Red, fast flash", "An assist gave up: let go of the button. Or Loop error on the screen: sticks only, tell a mentor.",
                "Stopped, or refused at PLAY: read the STOPPED / REFUSED line.");
        // same order as LightPattern.teleOp(): the end-game alert shows over everything but a fault
        String lastSec = String.valueOf(Math.round(GameRules.TELEOP_DURATION_SEC - BioBuzzConstants.Light.END_GAME_FROM_SEC));
        lightRow(b, "#ffffff", "White, flashing (first " + Math.round(BioBuzzConstants.Light.END_GAME_ALERT_SEC) + " s)",
                "Last " + lastSec + " s start: go park.", "");
        lightRow(b, "#43a047", "Green, fast flash", "Shooting.", "Shooting.");
        lightRow(b, "#43a047", "Green, slow flash", "Auto-score aiming and spinning up.", "");
        lightRow(b, "#fdd835", "Yellow, flashing", "", "Waiting for the camera to see the HIVE tip (ours or the partner's).");
        lightRow(b, "#8e24aa", "Violet", "FLOWER collect (flashing: shovel by hand).", "Taking GARDEN POLLEN, or FLOWER collect.");
        lightRow(b, "#29b6f6", "Azure", "Park assist: flashing while driving, solid when parked.", "Parking (flashing).");
        lightRow(b, "#ffffff", "White", "Flashing: last " + lastSec + " s, go park. Solid: ready (position known), nothing running.",
                "Solid: driving the route, or route done.");
        lightRow(b, "#fb8c00", "Orange", "Position not known: assists refuse. Let the camera see HIVE tags.", "INIT, fast flash: REFUSED. Slow: wrong alliance's start?");
        lightRow(b, "linear-gradient(90deg, #d32f2f 50%, #1e88e5 50%)", "Red or blue, solid (INIT only)", "Our alliance color: ready.", "Our alliance color: ready.");
        b.append("</table>\n</div>\n<p class=\"if\">The highest row that is true wins. Dark light: see Quick Troubleshooting.</p>\n");
        return new Page("light", "Indicator Light", "At the field", b.toString());
    }
}
