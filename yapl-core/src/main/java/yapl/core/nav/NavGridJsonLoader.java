// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import yapl.core.FieldCoordinateSystem;

/**
 * Zero-dependency JSON loader for {@link NavGrid} supporting {@code navgrid.json}
 * boolean matrices and YACS {@code onshape-field-exporter} rectangular obstacle lists.
 *
 * <p>The returned grid is always {@link FieldCoordinateSystem#CENTER_RED}. A file can name its own
 * coordinate system in a root-level {@code fieldCoordinateSystem} field. A file without that field
 * is read as {@link FieldCoordinateSystem#BLUE_WALL} and converted.
 */
public final class NavGridJsonLoader {
  private static final String KEY_FIELD_SIZE = "field_size";
  private static final String KEY_NODE_SIZE = "nodeSizeMeters";
  private static final String KEY_GRID = "grid";
  private static final String KEY_OBSTACLES = "obstacles";

  private NavGridJsonLoader() {}

  public static NavGrid fromPath(Path path) throws IOException {
    return parse(readFile(path), null);
  }

  /**
   * Loads a grid from a file written in {@code fileSystem}.
   *
   * @throws IllegalArgumentException if the file names a different coordinate system
   */
  public static NavGrid fromPath(Path path, FieldCoordinateSystem fileSystem) throws IOException {
    Objects.requireNonNull(fileSystem, "fileSystem must not be null");
    return parse(readFile(path), fileSystem);
  }

  public static NavGrid fromString(String json) {
    return parse(json, null);
  }

  /**
   * Parses a grid from JSON written in {@code fileSystem}.
   *
   * @throws IllegalArgumentException if the JSON names a different coordinate system
   */
  public static NavGrid fromString(String json, FieldCoordinateSystem fileSystem) {
    Objects.requireNonNull(fileSystem, "fileSystem must not be null");
    return parse(json, fileSystem);
  }

  private static String readFile(Path path) throws IOException {
    Objects.requireNonNull(path, "path must not be null");
    return Files.readString(path, StandardCharsets.UTF_8);
  }

  @SuppressWarnings("unchecked")
  private static NavGrid parse(String json, FieldCoordinateSystem statedSystem) {
    Objects.requireNonNull(json, "json must not be null");
    Object parsed = new MiniJsonParser(json).parseValue();
    if (!(parsed instanceof Map<?, ?> rawRoot)) {
      throw new IllegalArgumentException("navgrid JSON root must be an object");
    }
    Map<String, Object> root = (Map<String, Object>) rawRoot;

    Object fieldSizeObj = root.get(KEY_FIELD_SIZE);
    if (!(fieldSizeObj instanceof Map<?, ?> rawFieldSize)) {
      throw new IllegalArgumentException("Missing required 'field_size' object");
    }
    Map<String, Object> fieldSize = (Map<String, Object>) rawFieldSize;
    double lengthM = requireNumber(fieldSize, "x");
    double widthM = requireNumber(fieldSize, "y");
    double nodeSizeM = requireNumber(root, KEY_NODE_SIZE);

    FieldCoordinateSystem fileSystem =
        FieldCoordinateSystem.resolveFileSystem(
            root.get(FieldCoordinateSystem.JSON_KEY), statedSystem);
    NavGrid navGrid = new NavGrid(lengthM, widthM, nodeSizeM, fileSystem);

    Object gridObj = root.get(KEY_GRID);
    if (gridObj instanceof List<?> rowList) {
      for (int r = 0; r < rowList.size() && r < navGrid.getRows(); r++) {
        Object rowItem = rowList.get(r);
        if (!(rowItem instanceof List<?> colList)) {
          throw new IllegalArgumentException("grid row " + r + " must be an array");
        }
        for (int c = 0; c < colList.size() && c < navGrid.getCols(); c++) {
          Object cell = colList.get(c);
          if (!(cell instanceof Boolean blocked)) {
            throw new IllegalArgumentException("grid cell [" + r + "][" + c + "] must be boolean");
          }
          if (blocked) {
            navGrid.setStaticCell(c, r, true);
          }
        }
      }
    }

    Object obstaclesObj = root.get(KEY_OBSTACLES);
    if (obstaclesObj instanceof List<?> obstacleList) {
      for (int i = 0; i < obstacleList.size(); i++) {
        Object item = obstacleList.get(i);
        if (!(item instanceof Map<?, ?> rawRect)) {
          throw new IllegalArgumentException("obstacle[" + i + "] must be an object");
        }
        Map<String, Object> rect = (Map<String, Object>) rawRect;
        double minX = requireNumber(rect, "minX");
        double minY = requireNumber(rect, "minY");
        double maxX = requireNumber(rect, "maxX");
        double maxY = requireNumber(rect, "maxY");
        double inflation = optionalNumber(rect, "inflationMeters", 0.0);
        navGrid.addStaticRect(minX, minY, maxX, maxY, inflation);
      }
    }

    return fileSystem == FieldCoordinateSystem.BLUE_WALL ? navGrid.blueWallToCenterRed() : navGrid;
  }

  private static double requireNumber(Map<String, Object> obj, String key) {
    Object val = obj.get(key);
    if (!(val instanceof Number num)) {
      throw new IllegalArgumentException("Missing or non-numeric field: " + key);
    }
    return num.doubleValue();
  }

  private static double optionalNumber(Map<String, Object> obj, String key, double fallback) {
    Object val = obj.get(key);
    if (val == null) {
      return fallback;
    }
    if (!(val instanceof Number num)) {
      throw new IllegalArgumentException("Non-numeric field: " + key);
    }
    return num.doubleValue();
  }

  /** Minimal RFC-8259 JSON parser so yapl-core carries zero third-party JSON dependencies. */
  private static final class MiniJsonParser {
    private final String src;
    private int pos;

    MiniJsonParser(String src) {
      this.src = src;
    }

    Object parseValue() {
      skipWs();
      if (pos >= src.length()) {
        throw new IllegalArgumentException("Unexpected end of JSON input");
      }
      char c = src.charAt(pos);
      return switch (c) {
        case '{' -> parseObject();
        case '[' -> parseArray();
        case '"' -> parseString();
        case 't', 'f' -> parseBoolean();
        case 'n' -> parseNull();
        default -> parseNumber();
      };
    }

    private Map<String, Object> parseObject() {
      expect('{');
      Map<String, Object> map = new LinkedHashMap<>();
      skipWs();
      if (peek('}')) {
        pos++;
        return map;
      }
      while (true) {
        skipWs();
        String key = parseString();
        skipWs();
        expect(':');
        Object val = parseValue();
        map.put(key, val);
        skipWs();
        if (peek(',')) {
          pos++;
        } else if (peek('}')) {
          pos++;
          return map;
        } else {
          throw new IllegalArgumentException("Expected ',' or '}' at index " + pos);
        }
      }
    }

    private List<Object> parseArray() {
      expect('[');
      List<Object> list = new ArrayList<>();
      skipWs();
      if (peek(']')) {
        pos++;
        return list;
      }
      while (true) {
        list.add(parseValue());
        skipWs();
        if (peek(',')) {
          pos++;
        } else if (peek(']')) {
          pos++;
          return list;
        } else {
          throw new IllegalArgumentException("Expected ',' or ']' at index " + pos);
        }
      }
    }

    private String parseString() {
      expect('"');
      StringBuilder sb = new StringBuilder();
      while (pos < src.length()) {
        char c = src.charAt(pos++);
        if (c == '"') {
          return sb.toString();
        }
        if (c == '\\') {
          if (pos >= src.length()) {
            throw new IllegalArgumentException("Unterminated escape sequence");
          }
          char esc = src.charAt(pos++);
          switch (esc) {
            case '"', '\\', '/' -> sb.append(esc);
            case 'b' -> sb.append('\b');
            case 'f' -> sb.append('\f');
            case 'n' -> sb.append('\n');
            case 'r' -> sb.append('\r');
            case 't' -> sb.append('\t');
            case 'u' -> {
              if (pos + 4 > src.length()) {
                throw new IllegalArgumentException("Invalid unicode escape");
              }
              int code = Integer.parseInt(src.substring(pos, pos + 4), 16);
              sb.append((char) code);
              pos += 4;
            }
            default -> throw new IllegalArgumentException("Invalid escape: \\" + esc);
          }
        } else {
          sb.append(c);
        }
      }
      throw new IllegalArgumentException("Unterminated JSON string");
    }

    private Boolean parseBoolean() {
      if (src.startsWith("true", pos)) {
        pos += 4;
        return Boolean.TRUE;
      }
      if (src.startsWith("false", pos)) {
        pos += 5;
        return Boolean.FALSE;
      }
      throw new IllegalArgumentException("Invalid boolean token at index " + pos);
    }

    private Object parseNull() {
      if (src.startsWith("null", pos)) {
        pos += 4;
        return null;
      }
      throw new IllegalArgumentException("Invalid null token at index " + pos);
    }

    private Double parseNumber() {
      int start = pos;
      if (pos < src.length() && src.charAt(pos) == '-') {
        pos++;
      }
      while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
        pos++;
      }
      if (pos < src.length() && src.charAt(pos) == '.') {
        pos++;
        while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
          pos++;
        }
      }
      if (pos < src.length() && (src.charAt(pos) == 'e' || src.charAt(pos) == 'E')) {
        pos++;
        if (pos < src.length() && (src.charAt(pos) == '+' || src.charAt(pos) == '-')) {
          pos++;
        }
        while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
          pos++;
        }
      }
      String token = src.substring(start, pos);
      try {
        return Double.parseDouble(token);
      } catch (NumberFormatException ex) {
        throw new IllegalArgumentException("Invalid number '" + token + "' at index " + start, ex);
      }
    }

    private void skipWs() {
      while (pos < src.length() && Character.isWhitespace(src.charAt(pos))) {
        pos++;
      }
    }

    private boolean peek(char expected) {
      return pos < src.length() && src.charAt(pos) == expected;
    }

    private void expect(char expected) {
      if (pos >= src.length() || src.charAt(pos) != expected) {
        throw new IllegalArgumentException("Expected '" + expected + "' at index " + pos);
      }
      pos++;
    }
  }
}
