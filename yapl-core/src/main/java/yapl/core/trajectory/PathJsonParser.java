// Copyright (c) 2026 Yet Another Pathing Library (YAPL) Contributors
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/** Minimal zero-dependency RFC 8259 JSON parser for generic path import. */
final class PathJsonParser {
  private final String input;
  private int pos;

  private PathJsonParser(String input) {
    this.input = Objects.requireNonNull(input, "json must not be null");
    this.pos = 0;
  }

  static Object parse(String json) {
    PathJsonParser parser = new PathJsonParser(json);
    parser.skipWhitespace();
    Object value = parser.parseValue();
    parser.skipWhitespace();
    if (parser.pos != parser.input.length()) {
      throw new IllegalArgumentException(
          "Unexpected trailing JSON content at index " + parser.pos);
    }
    return value;
  }

  private Object parseValue() {
    skipWhitespace();
    if (pos >= input.length()) {
      throw new IllegalArgumentException("Unexpected end of JSON input");
    }
    char c = input.charAt(pos);
    return switch (c) {
      case '{' -> parseObject();
      case '[' -> parseArray();
      case '"' -> parseString();
      case 't' -> parseLiteral("true", Boolean.TRUE);
      case 'f' -> parseLiteral("false", Boolean.FALSE);
      case 'n' -> parseLiteral("null", null);
      default -> {
        if (c == '-' || (c >= '0' && c <= '9')) {
          yield parseNumber();
        }
        throw new IllegalArgumentException(
            "Unexpected character '" + c + "' at index " + pos);
      }
    };
  }

  private Map<String, Object> parseObject() {
    expect('{');
    skipWhitespace();
    Map<String, Object> map = new LinkedHashMap<>();
    if (peek('}')) {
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
      if (peek(',')) {
        pos++;
      } else if (peek('}')) {
        pos++;
        return map;
      } else {
        throw new IllegalArgumentException(
            "Expected ',' or '}' in JSON object at index " + pos);
      }
    }
  }

  private List<Object> parseArray() {
    expect('[');
    skipWhitespace();
    List<Object> list = new ArrayList<>();
    if (peek(']')) {
      pos++;
      return list;
    }
    while (true) {
      list.add(parseValue());
      skipWhitespace();
      if (peek(',')) {
        pos++;
      } else if (peek(']')) {
        pos++;
        return list;
      } else {
        throw new IllegalArgumentException(
            "Expected ',' or ']' in JSON array at index " + pos);
      }
    }
  }

  private String parseString() {
    expect('"');
    StringBuilder sb = new StringBuilder();
    while (pos < input.length()) {
      char c = input.charAt(pos++);
      if (c == '"') {
        return sb.toString();
      }
      if (c == '\\') {
        if (pos >= input.length()) {
          throw new IllegalArgumentException("Unterminated JSON string escape");
        }
        char esc = input.charAt(pos++);
        switch (esc) {
          case '"', '\\', '/' -> sb.append(esc);
          case 'b' -> sb.append('\b');
          case 'f' -> sb.append('\f');
          case 'n' -> sb.append('\n');
          case 'r' -> sb.append('\r');
          case 't' -> sb.append('\t');
          case 'u' -> {
            if (pos + 4 > input.length()) {
              throw new IllegalArgumentException("Incomplete unicode escape at " + pos);
            }
            int code = Integer.parseInt(input.substring(pos, pos + 4), 16);
            sb.append((char) code);
            pos += 4;
          }
          default -> throw new IllegalArgumentException("Invalid escape character: " + esc);
        }
      } else {
        sb.append(c);
      }
    }
    throw new IllegalArgumentException("Unterminated JSON string");
  }

  private Double parseNumber() {
    int start = pos;
    if (peek('-')) {
      pos++;
    }
    while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
      pos++;
    }
    if (peek('.')) {
      pos++;
      while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
        pos++;
      }
    }
    if (pos < input.length() && (input.charAt(pos) == 'e' || input.charAt(pos) == 'E')) {
      pos++;
      if (pos < input.length() && (input.charAt(pos) == '+' || input.charAt(pos) == '-')) {
        pos++;
      }
      while (pos < input.length() && Character.isDigit(input.charAt(pos))) {
        pos++;
      }
    }
    String token = input.substring(start, pos);
    try {
      double parsed = Double.parseDouble(token);
      if (!Double.isFinite(parsed)) {
        throw new IllegalArgumentException("Non-finite JSON number: " + token);
      }
      return parsed;
    } catch (NumberFormatException ex) {
      throw new IllegalArgumentException("Invalid JSON number: " + token, ex);
    }
  }

  private Object parseLiteral(String literal, Object value) {
    if (!input.startsWith(literal, pos)) {
      throw new IllegalArgumentException(
          "Expected '" + literal + "' at index " + pos);
    }
    pos += literal.length();
    return value;
  }

  private void skipWhitespace() {
    while (pos < input.length()) {
      char c = input.charAt(pos);
      if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
        pos++;
      } else {
        break;
      }
    }
  }

  private boolean peek(char expected) {
    return pos < input.length() && input.charAt(pos) == expected;
  }

  private void expect(char expected) {
    if (pos >= input.length() || input.charAt(pos) != expected) {
      throw new IllegalArgumentException(
          "Expected '" + expected + "' at index " + pos);
    }
    pos++;
  }
}
