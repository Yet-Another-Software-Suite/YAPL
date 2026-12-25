// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.config;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Package-private zero-dependency JSON parser and deterministic pretty-printer used by {@link
 * PathingConfig} and {@link yapl.core.trajectory.PathImporter} for read-modify-write config merges.
 */
final class SimpleJsonCodec {

  private SimpleJsonCodec() {}

  @SuppressWarnings("unchecked")
  static Map<String, Object> parseObject(String json) {
    if (json == null || json.isBlank()) {
      return new LinkedHashMap<>();
    }
    Parser parser = new Parser(json);
    Object parsed = parser.parseValue();
    parser.skipWhitespace();
    if (parser.pos != parser.src.length()) {
      throw new IllegalArgumentException("Trailing characters in JSON at index " + parser.pos);
    }
    if (!(parsed instanceof Map<?, ?>)) {
      throw new IllegalArgumentException("Expected top-level JSON object");
    }
    return (Map<String, Object>) parsed;
  }

  static String toPrettyJson(Map<String, Object> obj) {
    StringBuilder sb = new StringBuilder();
    writeValue(sb, obj, 0);
    sb.append('\n');
    return sb.toString();
  }

  @SuppressWarnings("unchecked")
  private static void writeValue(StringBuilder sb, Object value, int indent) {
    if (value == null) {
      sb.append("null");
    } else if (value instanceof Boolean b) {
      sb.append(b ? "true" : "false");
    } else if (value instanceof Number n) {
      double d = n.doubleValue();
      if (!Double.isFinite(d)) {
        throw new IllegalArgumentException("Cannot serialize non-finite JSON number: " + d);
      }
      if (value instanceof Integer || value instanceof Long) {
        sb.append(n.longValue());
      } else if (d == Math.rint(d) && Math.abs(d) < 1e15) {
        sb.append(String.format(Locale.ROOT, "%.1f", d));
      } else {
        sb.append(Double.toString(d));
      }
    } else if (value instanceof String s) {
      writeString(sb, s);
    } else if (value instanceof Map<?, ?> rawMap) {
      Map<String, Object> map = (Map<String, Object>) rawMap;
      if (map.isEmpty()) {
        sb.append("{}");
        return;
      }
      sb.append("{\n");
      int i = 0;
      for (Map.Entry<String, Object> entry : map.entrySet()) {
        appendIndent(sb, indent + 2);
        writeString(sb, entry.getKey());
        sb.append(": ");
        writeValue(sb, entry.getValue(), indent + 2);
        if (++i < map.size()) {
          sb.append(',');
        }
        sb.append('\n');
      }
      appendIndent(sb, indent);
      sb.append('}');
    } else if (value instanceof List<?> list) {
      if (list.isEmpty()) {
        sb.append("[]");
        return;
      }
      boolean allPrimitives = true;
      for (Object item : list) {
        if (item instanceof Map<?, ?> || item instanceof List<?>) {
          allPrimitives = false;
          break;
        }
      }
      if (allPrimitives && list.size() <= 16) {
        sb.append('[');
        for (int i = 0; i < list.size(); i++) {
          if (i > 0) {
            sb.append(", ");
          }
          writeValue(sb, list.get(i), indent);
        }
        sb.append(']');
        return;
      }
      sb.append("[\n");
      for (int i = 0; i < list.size(); i++) {
        appendIndent(sb, indent + 2);
        writeValue(sb, list.get(i), indent + 2);
        if (i + 1 < list.size()) {
          sb.append(',');
        }
        sb.append('\n');
      }
      appendIndent(sb, indent);
      sb.append(']');
    } else {
      throw new IllegalArgumentException("Unsupported JSON value type: " + value.getClass());
    }
  }

  private static void appendIndent(StringBuilder sb, int spaces) {
    for (int i = 0; i < spaces; i++) {
      sb.append(' ');
    }
  }

  private static void writeString(StringBuilder sb, String s) {
    sb.append('"');
    for (int i = 0; i < s.length(); i++) {
      char c = s.charAt(i);
      switch (c) {
        case '"' -> sb.append("\\\"");
        case '\\' -> sb.append("\\\\");
        case '\n' -> sb.append("\\n");
        case '\r' -> sb.append("\\r");
        case '\t' -> sb.append("\\t");
        default -> {
          if (c < 0x20) {
            sb.append(String.format(Locale.ROOT, "\\u%04x", (int) c));
          } else {
            sb.append(c);
          }
        }
      }
    }
    sb.append('"');
  }

  private static final class Parser {
    final String src;
    int pos = 0;

    Parser(String src) {
      this.src = src;
    }

    void skipWhitespace() {
      while (pos < src.length() && Character.isWhitespace(src.charAt(pos))) {
        pos++;
      }
    }

    Object parseValue() {
      skipWhitespace();
      if (pos >= src.length()) {
        throw new IllegalArgumentException("Unexpected end of JSON");
      }
      char c = src.charAt(pos);
      return switch (c) {
        case '{' -> parseObject();
        case '[' -> parseArray();
        case '"' -> parseString();
        case 't' -> parseLiteral("true", Boolean.TRUE);
        case 'f' -> parseLiteral("false", Boolean.FALSE);
        case 'n' -> parseLiteral("null", null);
        default -> parseNumber();
      };
    }

    Map<String, Object> parseObject() {
      pos++; // '{'
      Map<String, Object> map = new LinkedHashMap<>();
      skipWhitespace();
      if (pos < src.length() && src.charAt(pos) == '}') {
        pos++;
        return map;
      }
      while (true) {
        skipWhitespace();
        String key = parseString();
        skipWhitespace();
        expect(':');
        Object val = parseValue();
        map.put(key, val);
        skipWhitespace();
        if (pos < src.length() && src.charAt(pos) == ',') {
          pos++;
          continue;
        }
        expect('}');
        return map;
      }
    }

    List<Object> parseArray() {
      pos++; // '['
      List<Object> list = new ArrayList<>();
      skipWhitespace();
      if (pos < src.length() && src.charAt(pos) == ']') {
        pos++;
        return list;
      }
      while (true) {
        list.add(parseValue());
        skipWhitespace();
        if (pos < src.length() && src.charAt(pos) == ',') {
          pos++;
          continue;
        }
        expect(']');
        return list;
      }
    }

    String parseString() {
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
          char e = src.charAt(pos++);
          switch (e) {
            case '"', '\\', '/' -> sb.append(e);
            case 'b' -> sb.append('\b');
            case 'f' -> sb.append('\f');
            case 'n' -> sb.append('\n');
            case 'r' -> sb.append('\r');
            case 't' -> sb.append('\t');
            case 'u' -> {
              if (pos + 4 > src.length()) {
                throw new IllegalArgumentException("Incomplete unicode escape");
              }
              sb.append((char) Integer.parseInt(src.substring(pos, pos + 4), 16));
              pos += 4;
            }
            default -> throw new IllegalArgumentException("Invalid escape: \\" + e);
          }
        } else {
          sb.append(c);
        }
      }
      throw new IllegalArgumentException("Unterminated string literal");
    }

    Object parseLiteral(String literal, Object value) {
      if (!src.startsWith(literal, pos)) {
        throw new IllegalArgumentException("Expected " + literal + " at index " + pos);
      }
      pos += literal.length();
      return value;
    }

    Number parseNumber() {
      int start = pos;
      if (pos < src.length() && src.charAt(pos) == '-') {
        pos++;
      }
      while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
        pos++;
      }
      boolean isFloat = false;
      if (pos < src.length() && src.charAt(pos) == '.') {
        isFloat = true;
        pos++;
        while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
          pos++;
        }
      }
      if (pos < src.length() && (src.charAt(pos) == 'e' || src.charAt(pos) == 'E')) {
        isFloat = true;
        pos++;
        if (pos < src.length() && (src.charAt(pos) == '+' || src.charAt(pos) == '-')) {
          pos++;
        }
        while (pos < src.length() && Character.isDigit(src.charAt(pos))) {
          pos++;
        }
      }
      String token = src.substring(start, pos);
      if (token.isEmpty()) {
        throw new IllegalArgumentException("Expected number at index " + start);
      }
      if (isFloat) {
        return Double.parseDouble(token);
      }
      // Not "isFloat ? ... : ...": Java would turn the long into a double, and 2 into 2.0.
      return Long.parseLong(token);
    }

    void expect(char expected) {
      if (pos >= src.length() || src.charAt(pos) != expected) {
        throw new IllegalArgumentException("Expected '" + expected + "' at index " + pos);
      }
      pos++;
    }
  }
}
