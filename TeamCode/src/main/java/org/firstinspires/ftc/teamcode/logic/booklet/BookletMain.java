package org.firstinspires.ftc.teamcode.logic.booklet;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.booklet.ControllerBindings.OpMode;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;

/**
 * Writes the drive team booklet ({@link #HTML_FILE}) and the controller drawings to docs/booklet (or the folder given), reading
 * README.md, docs/AUTOS.md and docs/CONTROLS.md from the repository root (the working folder). Run {@code tools/render-booklet.sh},
 * which also prints the HTML to PDF. Argument: {@code [output folder]}.
 */
public final class BookletMain {
    /** Default output folder, relative to the repository root. */
    public static final String DEFAULT_DIR = "docs/booklet";
    /** The booklet page. */
    public static final String HTML_FILE = "booklet.html";

    private BookletMain() {
    }

    public static void main(String[] args) throws IOException {
        String out = DEFAULT_DIR;
        for (String a : args) {
            out = a;
        }
        DriveTeamBooklet.Sources src = new DriveTeamBooklet.Sources(read("README.md"), read("docs/AUTOS.md"), read("docs/CONTROLS.md"));
        List<DriveTeamBooklet.Page> pages = DriveTeamBooklet.pages(src, new TimingModel());
        File dir = new File(out);
        if (!dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("cannot make " + dir);
        }
        write(new File(dir, HTML_FILE), DriveTeamBooklet.html(pages));
        for (String[] f : controllerFiles()) {
            OpMode m = OpMode.valueOf(f[1]);
            int pad = Integer.parseInt(f[2]);
            write(new File(dir, f[0]), ControllerSvg.draw(m, pad, m.driverStationName + " (" + upperFirst(m.role) + "): Gamepad " + pad));
        }
        System.out.println("Wrote " + new File(dir, HTML_FILE).getPath() + " (" + pages.size() + " pages) and " + controllerFiles().length
                + " controller drawings.");
        System.out.println("PAGES=" + pages.size());
    }

    /** {file name, OpMode, gamepad} of the stand-alone controller drawings. */
    static String[][] controllerFiles() {
        return new String[][] {
                {"controller-biobuzzrobot-gamepad1.svg", OpMode.BIOBUZZ_ROBOT.name(), "1"},
                {"controller-biobuzzrobot-gamepad2.svg", OpMode.BIOBUZZ_ROBOT.name(), "2"},
                {"controller-manual-teleop-gamepad1.svg", OpMode.MANUAL_TELEOP.name(), "1"},
                {"controller-manual-teleop-gamepad2.svg", OpMode.MANUAL_TELEOP.name(), "2"},
        };
    }

    private static String upperFirst(String s) {
        return s.isEmpty() ? s : Character.toUpperCase(s.charAt(0)) + s.substring(1);
    }

    private static String read(String path) throws IOException {
        File f = new File(path);
        if (!f.isFile()) {
            throw new IOException("Cannot find " + path + " from " + new File(".").getAbsolutePath() + ": run from the repository root.");
        }
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    private static void write(File f, String text) throws IOException {
        Files.write(f.toPath(), text.getBytes(StandardCharsets.UTF_8));
    }
}
