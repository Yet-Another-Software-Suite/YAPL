// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/** Every payload also has importable waypoints, so a missed graph would be silently dropped. */
final class PathPlannerAutoGraphGuardTest {
  private static final String WAYPOINTS =
      "\"waypoints\": [{\"x\": 1.0, \"y\": 2.0}, {\"x\": 3.0, \"y\": 2.0}]";

  private static String payload(String fields) {
    return "{\"name\": \"myAuto\", " + fields + ", " + WAYPOINTS + "}";
  }

  private static String rejection(String fields) {
    return assertThrows(
            IllegalArgumentException.class,
            () -> PathImporter.importPathJson(payload(fields), "fallback"))
        .getMessage();
  }

  private static void assertContains(String message, String expected) {
    assertTrue(message.contains(expected), message);
  }

  @ParameterizedTest
  @ValueSource(strings = {"2027.1", "\"2027.1\"", "\" 2027.1.3 \""})
  void rejectsDraftVersionWrittenAsNumberOrString(String version) {
    assertContains(rejection("\"version\": " + version), "version \"2027.1");
  }

  @Test
  void rejectsNodesWrittenAsAnObject() {
    assertContains(rejection("\"nodes\": {\"a\": {}, \"b\": {}}"), "\"nodes\"");
  }

  @Test
  void reportsTheCycleWithoutTheNodesLeadingIntoIt() {
    String message =
        rejection(
            "\"edges\": [{\"from\": \"start\", \"to\": \"a\"}, {\"from\": \"a\", \"to\": \"b\"},"
                + " {\"from\": \"b\", \"to\": \"c\"}, {\"from\": \"c\", \"to\": \"a\"},"
                + " {\"from\": \"c\", \"to\": \"end\"}]");
    assertContains(message, "cycle a -> b -> c -> a");
  }

  @Test
  void reportsSelfLoop() {
    assertContains(rejection("\"edges\": [{\"from\": 2, \"to\": 2}]"), "cycle 2 -> 2");
  }

  @Test
  void reportsBranchPointFromEdgesAndBranches() {
    assertContains(
        rejection("\"edges\": [{\"from\": 0, \"to\": 1}, {\"from\": 0, \"to\": 2}]"),
        "node 0 branches to 1, 2");
    assertContains(
        rejection(
            "\"branches\": [{\"from\": \"s\", \"to\": \"l\"}, {\"from\": \"s\", \"to\": \"r\"}]"),
        "node s branches to l, r");
  }

  @Test
  void reportsMergePoint() {
    assertContains(
        rejection(
            "\"edges\": [{\"from\": \"a\", \"to\": \"c\"}, {\"from\": \"b\", \"to\": \"c\"}]"),
        "node c is reached from a, b");
  }

  @Test
  void rejectsGraphsWhoseLinksItCannotRead() {
    for (String links : new String[] {"[]", "{}", "[null, 3, {\"from\": \"a\"}]", "true"}) {
      assertContains(rejection("\"branches\": " + links), "\"branches\"");
    }
  }

  @Test
  void messageIsDeterministicAndSaysWhatToDo() {
    String fields =
        "\"version\": \"2027.1\", \"edges\": [{\"from\": \"s\", \"to\": \"l\"},"
            + " {\"from\": \"s\", \"to\": \"r\"}]";
    String message = rejection(fields);
    assertContains(message, "myAuto");
    assertContains(message, "2027.1");
    assertContains(message, "Save each route as its own linear .path file");
    for (int i = 0; i < 20; i++) {
      assertEquals(message, rejection(fields));
    }
  }

  @Test
  void longGraphDoesNotOverflowTheStackOrFloodTheMessage() {
    int n = 20_000;
    StringBuilder edges = new StringBuilder("\"edges\": [");
    for (int i = 0; i < n; i++) {
      edges.append(i == 0 ? "" : ",");
      edges.append("{\"from\": ").append(i).append(", \"to\": ").append((i + 1) % n).append("}");
    }
    String message = rejection(edges.append("]").toString());
    assertContains(message, "cycle 0 -> 1 -> ");
    assertTrue(message.length() < 600, "length " + message.length());
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "\"version\": \"2025.0\"",
        "\"version\": 2026.0",
        "\"version\": \"2027.10\"",
        "\"nodes\": null, \"edges\": null, \"branches\": null",
        "\"format\": \"yapl-path\", \"version\": \"2027.1.0\""
      })
  void linearPathsStillImport(String fields) {
    AutoPath path = PathImporter.importPathJson(payload(fields), "fallback");
    assertEquals(2, path.waypoints().size());
  }
}
