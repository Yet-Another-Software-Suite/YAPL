// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.UUID;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * Release governance checks over repository files: vendordep JSON, merge markers, relative links in
 * Markdown, and 7-bit ASCII in Java sources.
 *
 * <p>Lives in {@code yapl.core.config} to reuse the package-private {@link SimpleJsonCodec}.
 */
class ReleaseMetadataAndAsciiHygieneTest {
  private static final Path ROOT = findRepositoryRoot();
  private static final List<String> MODULES =
      List.of("yapl-core", "yapl-commands2", "yapl-commands3");
  private static final List<String> VENDORDEPS =
      List.of("yapl_core.json", "yapl_commands2.json", "yapl_commands3.json");

  private static final Pattern MERGE_MARKER =
      Pattern.compile("^(<{7}( .*)?|\\|{7}( .*)?|={7}|>{7}( .*)?)$");
  private static final Pattern LINK =
      Pattern.compile("\\]\\(([^)]*)\\)|(?:src|href|url)=\"([^\"]*)\"");
  private static final Pattern URI_SCHEME = Pattern.compile("^[A-Za-z][A-Za-z0-9+.-]*:.*");
  private static final Pattern HEADING = Pattern.compile("^#+ +(.*)$");

  @Test
  void vendordepJsonFilesHaveValidSchemaFields() {
    String wpilibVersion = string(parse(ROOT.resolve("yapl.json")), "wpilibVersion");
    Set<String> uuids = new HashSet<>();
    Set<String> versions = new HashSet<>();

    for (String name : VENDORDEPS) {
      Map<String, Object> json = parse(ROOT.resolve("vendordeps").resolve(name));
      assertEquals(name, string(json, "fileName"), name);
      assertFalse(json.containsKey("frcYear"), name + " must not use frcYear");
      assertFalse(json.containsKey("wpilibYear"), name + " must not use wpilibYear");
      assertEquals(wpilibVersion, string(json, "wpilibVersion"), name);

      String uuid = string(json, "uuid");
      assertEquals(uuid, UUID.fromString(uuid).toString(), name + " uuid");
      assertTrue(uuids.add(uuid), name + " reuses uuid " + uuid);

      String version = string(json, "version");
      versions.add(version);

      List<?> dependencies = (List<?>) json.get("javaDependencies");
      assertNotNull(dependencies, name + " javaDependencies");
      assertFalse(dependencies.isEmpty(), name + " javaDependencies");
      for (Object entry : dependencies) {
        Map<?, ?> dependency = (Map<?, ?>) entry;
        assertEquals("yapl", dependency.get("groupId"), name);
        assertTrue(MODULES.contains(dependency.get("artifactId")), name + " artifactId");
        assertEquals(version, dependency.get("version"), name + " dependency version");
      }
    }
    assertEquals(1, versions.size(), "vendordeps disagree on version: " + versions);
  }

  @Test
  void repositoryTextHasNoMergeMarkers() {
    List<Path> files = new ArrayList<>(markdownFiles());
    files.addAll(javaFiles());
    VENDORDEPS.forEach(name -> files.add(ROOT.resolve("vendordeps").resolve(name)));
    files.add(ROOT.resolve("yapl.json"));

    List<String> problems = new ArrayList<>();
    for (Path file : files) {
      List<String> lines = lines(file);
      for (int i = 0; i < lines.size(); i++) {
        if (MERGE_MARKER.matcher(lines.get(i)).matches()) {
          problems.add(location(file, i) + " " + lines.get(i));
        }
      }
    }
    assertTrue(problems.isEmpty(), "Unresolved merge markers:\n" + String.join("\n", problems));
  }

  @Test
  void javaSourcesAreSevenBitAscii() {
    List<String> problems = new ArrayList<>();
    for (Path file : javaFiles()) {
      List<String> lines = lines(file);
      for (int i = 0; i < lines.size(); i++) {
        if (lines.get(i).chars().anyMatch(c -> c > 0x7F)) {
          problems.add(location(file, i));
        }
      }
    }
    assertTrue(problems.isEmpty(), "Non-ASCII characters:\n" + String.join("\n", problems));
  }

  @Test
  void relativeMarkdownLinksAndAnchorsResolve() {
    List<String> problems = new ArrayList<>();
    for (Path file : markdownFiles()) {
      List<String> lines = lines(file);
      boolean fenced = false;
      for (int i = 0; i < lines.size(); i++) {
        if (lines.get(i).strip().startsWith("```")) {
          fenced = !fenced;
          continue;
        }
        if (fenced) {
          continue;
        }
        Matcher link = LINK.matcher(lines.get(i).replaceAll("`[^`]*`", ""));
        while (link.find()) {
          String target = link.group(1) != null ? link.group(1) : link.group(2);
          if (!resolves(file, target.split("[ \t]", 2)[0])) {
            problems.add(location(file, i) + " " + target);
          }
        }
      }
    }
    assertTrue(problems.isEmpty(), "Broken links:\n" + String.join("\n", problems));
  }

  private static boolean resolves(Path source, String target) {
    if (target.isEmpty() || URI_SCHEME.matcher(target).matches()) {
      return true;
    }
    int hash = target.indexOf('#');
    String path = hash < 0 ? target : target.substring(0, hash);
    Path page = path.isEmpty() ? source : source.resolveSibling(path);
    if (!Files.exists(page)) {
      return false;
    }
    if (hash < 0 || !page.toString().endsWith(".md")) {
      return true;
    }
    return anchors(page).contains(target.substring(hash + 1));
  }

  private static Set<String> anchors(Path page) {
    Set<String> anchors = new HashSet<>();
    boolean fenced = false;
    for (String line : lines(page)) {
      if (line.strip().startsWith("```")) {
        fenced = !fenced;
        continue;
      }
      Matcher heading = HEADING.matcher(line);
      if (!fenced && heading.matches()) {
        anchors.add(
            heading
                .group(1)
                .toLowerCase(Locale.ROOT)
                .replace("&", "and")
                .replaceAll("[^a-z0-9 _-]", "")
                .replaceAll(" +", "-"));
      }
    }
    return anchors;
  }

  private static List<Path> markdownFiles() {
    List<Path> files = filesUnder(ROOT.resolve("docs"), ".md");
    for (String name : List.of("README.md", "CONTRIBUTING.md", "AGENTS.md", "studio/README.md")) {
      files.add(ROOT.resolve(name));
    }
    return files;
  }

  private static List<Path> javaFiles() {
    List<Path> files = new ArrayList<>();
    for (String module : MODULES) {
      files.addAll(filesUnder(ROOT.resolve(module).resolve("src"), ".java"));
    }
    return files;
  }

  private static List<Path> filesUnder(Path directory, String suffix) {
    try (Stream<Path> paths = Files.walk(directory)) {
      List<Path> files =
          new ArrayList<>(paths.filter(p -> p.toString().endsWith(suffix)).sorted().toList());
      // An empty list would let every check pass without reading anything.
      assertFalse(files.isEmpty(), "No " + suffix + " files under " + directory);
      return files;
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private static List<String> lines(Path file) {
    try {
      // ISO-8859-1 maps every byte to one char, so non-ASCII bytes are reported instead of
      // throwing.
      return Files.readAllLines(file, StandardCharsets.ISO_8859_1);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private static Map<String, Object> parse(Path file) {
    try {
      return SimpleJsonCodec.parseObject(Files.readString(file));
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private static String string(Map<String, Object> json, String key) {
    Object value = json.get(key);
    assertTrue(value instanceof String s && !s.isBlank(), "Missing string field: " + key);
    return (String) value;
  }

  private static String location(Path file, int lineIndex) {
    return ROOT.relativize(file) + ":" + (lineIndex + 1);
  }

  private static Path findRepositoryRoot() {
    Path directory = Path.of("").toAbsolutePath();
    while (directory != null && !Files.exists(directory.resolve("settings.gradle"))) {
      directory = directory.getParent();
    }
    if (directory == null) {
      throw new IllegalStateException("Could not find settings.gradle above the working directory");
    }
    return directory;
  }
}
