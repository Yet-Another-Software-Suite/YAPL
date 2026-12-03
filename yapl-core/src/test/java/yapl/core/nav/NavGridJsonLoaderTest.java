// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

final class NavGridJsonLoaderTest {

  @Test
  void loadsexternal path generatorsBooleanMatrixAndYacsObstacleRects(@TempDir Path tempDir) throws IOException {
    String json =
        """
        {
          "field_size": { "x": 4.0, "y": 2.0 },
          "nodeSizeMeters": 0.5,
          "grid": [
            [false, true, false, false, false, false, false, false],
            [false, false, false, false, false, false, false, false]
          ],
          "obstacles": [
            { "minX": 2.1, "minY": 1.1, "maxX": 2.9, "maxY": 1.9, "inflationMeters": 0.0 }
          ]
        }
        """;
    Path file = tempDir.resolve("navgrid.json");
    Files.writeString(file, json, StandardCharsets.UTF_8);

    NavGrid grid = NavGridJsonLoader.fromPath(file);
    assertEquals(8, grid.getCols());
    assertEquals(4, grid.getRows());
    assertFalse(grid.isBlocked(0, 0));
    assertTrue(grid.isBlocked(1, 0));
    assertTrue(grid.isStaticBlocked(1, 0));
    assertTrue(grid.isBlocked(grid.worldToCol(2.5), grid.worldToRow(1.5)));
  }

  @Test
  void rejectsMalformedOrIncompleteNavGridJson() {
    assertThrows(IllegalArgumentException.class, () -> NavGridJsonLoader.fromString("{}"));
    assertThrows(IllegalArgumentException.class, () -> NavGridJsonLoader.fromString("[]"));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            NavGridJsonLoader.fromString(
                "{\"field_size\":{\"x\":4.0,\"y\":2.0},\"nodeSizeMeters\":0.5,\"grid\":[[123]]}"));
  }

  @Test
  void fuzzRandomBooleanGridMatricesPreserveExactOccupancy() {
    SplittableRandom rng = new SplittableRandom(20270301L);
    int rows = 12;
    int cols = 20;
    boolean[][] expected = new boolean[rows][cols];
    StringBuilder sb = new StringBuilder();
    sb.append("{\"field_size\":{\"x\":10.0,\"y\":6.0},\"nodeSizeMeters\":0.5,\"grid\":[");
    for (int r = 0; r < rows; r++) {
      if (r > 0) sb.append(',');
      sb.append('[');
      for (int c = 0; c < cols; c++) {
        if (c > 0) sb.append(',');
        boolean blocked = rng.nextDouble() < 0.25;
        expected[r][c] = blocked;
        sb.append(blocked ? "true" : "false");
      }
      sb.append(']');
    }
    sb.append("]}");

    NavGrid grid = NavGridJsonLoader.fromString(sb.toString());
    for (int r = 0; r < rows; r++) {
      for (int c = 0; c < cols; c++) {
        assertEquals(expected[r][c], grid.isBlocked(c, r));
      }
    }
  }
}
