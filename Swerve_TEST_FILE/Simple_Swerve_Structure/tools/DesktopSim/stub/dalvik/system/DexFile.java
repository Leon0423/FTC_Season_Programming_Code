package dalvik.system;

import java.io.IOException;
import java.net.URISyntaxException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** 電腦模擬用的假 Android 類別：列出這次編譯出來的所有類別（真正的 OpObject 用它找全域機構，DriverHub 用它找 OpMode） */
public final class DexFile {
    private final List<String> names;

    public DexFile(String ignoredPath) throws IOException {
        Path root;
        try {
            root = Path.of(DexFile.class.getProtectionDomain().getCodeSource().getLocation().toURI());
        } catch (URISyntaxException e) {
            throw new IOException(e);
        }
        try (Stream<Path> files = Files.walk(root)) {
            names = files.map(file -> root.relativize(file).toString()).filter(name -> name.endsWith(".class"))
                    .map(name -> name.substring(0, name.length() - 6).replace('\\', '.').replace('/', '.'))
                    .sorted().collect(Collectors.toList());
        }
    }

    public Enumeration<String> entries() {
        return Collections.enumeration(names);
    }

    public void close() {
    }
}
