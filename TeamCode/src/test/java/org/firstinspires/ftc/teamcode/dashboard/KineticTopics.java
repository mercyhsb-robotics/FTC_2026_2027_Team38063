package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Map;

import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

/** Test helper: reads what was published to Kinetic, and main source files as text. */
final class KineticTopics {
    private KineticTopics() {
    }

    static Topic topic(String name) {
        Topic t = KineticCore.get().topics().get(name);
        assertNotNull(name + " was published", t);
        return t;
    }

    static Object value(String name) {
        return topic(name).value();
    }

    static double number(String name) {
        return ((Number) value(name)).doubleValue();
    }

    static Object meta(String name, String key) {
        Map<String, Object> m = topic(name).meta();
        return m == null ? null : m.get(key);
    }

    /** A main source file (path below the teamcode package). Tests may start in TeamCode or the repo root. */
    static String source(String relative) throws IOException {
        String path = "src/main/java/org/firstinspires/ftc/teamcode/" + relative;
        File f = new File(path);
        if (!f.isFile()) {
            f = new File("TeamCode/" + path);
        }
        assertTrue("Cannot find " + relative + " from " + new File(".").getAbsolutePath(), f.isFile());
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8).replace("\r\n", "\n");
    }
}
