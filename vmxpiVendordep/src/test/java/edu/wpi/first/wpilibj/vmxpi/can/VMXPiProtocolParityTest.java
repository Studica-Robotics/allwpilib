// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package edu.wpi.first.wpilibj.vmxpi.can;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;

/**
 * Checks that the Java CAN protocol constants stay in sync with the C++ headers that the native
 * drivers use.
 */
class VMXPiProtocolParityTest {
  private static final Pattern DEFINE_PATTERN =
      Pattern.compile("^#define\\s+([A-Za-z_][A-Za-z0-9_]*)\\s+(.+)$");
  private static final Pattern IDENTIFIER_PATTERN =
      Pattern.compile("(?<![0-9A-Za-z_])[A-Za-z_][A-Za-z0-9_]*");
  private static final Set<String> JAVA_MISSING_BY_DESIGN = Set.of("COLORE_CMD_SET_CAN_ID");

  @Test
  void coloreConstantsMatchCppHeader() throws Exception {
    assertConstantsMatch(VMXPiColore.class, "VMXPiColore.h");
  }

  @Test
  void parsecConstantsMatchCppHeader() throws Exception {
    assertConstantsMatch(VMXPiParsec.class, "VMXPiParsec.h");
  }

  @Test
  void navx3ConstantsMatchCppHeader() throws Exception {
    assertConstantsMatch(VMXPiNavx3.class, "VMXPiNavx3.h");
  }

  @Test
  void titanBaseOffsetAndKeepAliveMatchCppHeader() throws Exception {
    Map<String, Long> header = parseHeader("VMXPiTitan.h");
    assertEquals(
        header.get("VMXPI_TITAN_BASE").longValue(), staticField(VMXPiTitan.class, "kBase"));
    assertEquals(
        header.get("VMXPI_TITAN_OFFSET").longValue(), staticField(VMXPiTitan.class, "kOffset"));
    assertEquals(
        header.get("VMXPI_TITAN_TITAN_CAN_KEEPALIVE_MS").longValue(),
        staticField(VMXPiTitan.class, "kKeepAlivePeriodMs"));
  }

  @SuppressWarnings({"PMD.SignatureDeclareThrowsException", "PMD.AvoidAccessibilityAlteration"})
  private static void assertConstantsMatch(Class<?> javaClass, String headerName) throws Exception {
    Map<String, Long> header = parseHeader(headerName);
    for (Map.Entry<String, Long> entry : header.entrySet()) {
      String name = entry.getKey();
      if (JAVA_MISSING_BY_DESIGN.contains(name)) {
        continue;
      }
      Field field;
      try {
        field = javaClass.getDeclaredField(name);
      } catch (NoSuchFieldException e) {
        fail(javaClass.getSimpleName() + " has no constant " + name + " defined in " + headerName);
        return;
      }
      field.setAccessible(true);
      Object value = field.get(null);
      if (!(value instanceof Number)) {
        fail(javaClass.getSimpleName() + "." + name + " is not a numeric constant");
        return;
      }
      assertEquals(
          entry.getValue().longValue(),
          ((Number) value).longValue(),
          javaClass.getSimpleName() + "." + name);
    }
  }

  @SuppressWarnings({"PMD.SignatureDeclareThrowsException", "PMD.AvoidAccessibilityAlteration"})
  private static long staticField(Class<?> javaClass, String name) throws Exception {
    Field field = javaClass.getDeclaredField(name);
    field.setAccessible(true);
    return ((Number) field.get(null)).longValue();
  }

  private static Map<String, Long> parseHeader(String name) throws IOException {
    Path path = findHeader(name);
    Map<String, Long> values = new LinkedHashMap<>();
    for (String rawLine : Files.readAllLines(path)) {
      String line = rawLine.replaceAll("/\\*.*?\\*/", "").replaceAll("//.*", "").strip();
      Matcher matcher = DEFINE_PATTERN.matcher(line);
      if (!matcher.matches()) {
        continue;
      }
      values.put(matcher.group(1), evaluate(matcher.group(2).strip(), values));
    }
    return values;
  }

  private static Path findHeader(String name) {
    String relative = "src/main/native/include/frc/vmxpi/can/" + name;
    Path dir = Path.of("").toAbsolutePath();
    for (int i = 0; i < 4 && dir != null; i++, dir = dir.getParent()) {
      Path direct = dir.resolve(relative);
      if (Files.isRegularFile(direct)) {
        return direct;
      }
      Path module = dir.resolve("vmxpiVendordep").resolve(relative);
      if (Files.isRegularFile(module)) {
        return module;
      }
    }
    throw new IllegalStateException(
        "Could not locate " + relative + " from " + Path.of("").toAbsolutePath());
  }

  private static long evaluate(String expression, Map<String, Long> known) {
    StringBuilder substituted = new StringBuilder();
    Matcher matcher = IDENTIFIER_PATTERN.matcher(expression);
    int last = 0;
    while (matcher.find()) {
      substituted.append(expression, last, matcher.start());
      Long value = known.get(matcher.group());
      if (value == null) {
        throw new IllegalArgumentException(
            "Unknown identifier '" + matcher.group() + "' in '" + expression + "'");
      }
      substituted.append(value).append('L');
      last = matcher.end();
    }
    substituted.append(expression.substring(last));
    return new ExpressionParser(substituted.toString()).parse();
  }

  private static final class ExpressionParser {
    private final String m_input;
    private int m_pos;

    ExpressionParser(String input) {
      m_input = input;
    }

    long parse() {
      long value = parseOr();
      skipWhitespace();
      if (m_pos != m_input.length()) {
        throw new IllegalArgumentException(
            "Unexpected trailing input: " + m_input.substring(m_pos));
      }
      return value;
    }

    private long parseOr() {
      long value = parseAnd();
      while (consume("|")) {
        value |= parseAnd();
      }
      return value;
    }

    private long parseAnd() {
      long value = parseShift();
      while (consume("&")) {
        value &= parseShift();
      }
      return value;
    }

    private long parseShift() {
      long value = parseAdditive();
      while (true) {
        if (consume("<<")) {
          value <<= parseAdditive();
        } else if (consume(">>")) {
          value >>= parseAdditive();
        } else {
          return value;
        }
      }
    }

    private long parseAdditive() {
      long value = parseMultiplicative();
      while (true) {
        if (consume("+")) {
          value += parseMultiplicative();
        } else if (consume("-")) {
          value -= parseMultiplicative();
        } else {
          return value;
        }
      }
    }

    private long parseMultiplicative() {
      long value = parseUnary();
      while (true) {
        if (consume("*")) {
          value *= parseUnary();
        } else if (consume("/")) {
          value /= parseUnary();
        } else {
          return value;
        }
      }
    }

    private long parseUnary() {
      if (consume("-")) {
        return -parseUnary();
      }
      if (consume("+")) {
        return parseUnary();
      }
      return parsePrimary();
    }

    private long parsePrimary() {
      skipWhitespace();
      if (consume("(")) {
        long value = parseOr();
        if (!consume(")")) {
          throw new IllegalArgumentException("Missing ')' in " + m_input);
        }
        return value;
      }
      skipWhitespace();
      int start = m_pos;
      boolean hex = false;
      if (m_pos + 1 < m_input.length()
          && m_input.charAt(m_pos) == '0'
          && (m_input.charAt(m_pos + 1) == 'x' || m_input.charAt(m_pos + 1) == 'X')) {
        hex = true;
        m_pos += 2;
      }
      while (m_pos < m_input.length()
          && (hex
              ? Character.digit(m_input.charAt(m_pos), 16) >= 0
              : Character.isDigit(m_input.charAt(m_pos)))) {
        m_pos++;
      }
      if (m_pos == start || hex && m_pos == start + 2) {
        throw new IllegalArgumentException("Expected number at " + start + " in " + m_input);
      }
      String number = m_input.substring(hex ? start + 2 : start, m_pos);
      long value = Long.parseLong(number, hex ? 16 : 10);
      while (m_pos < m_input.length() && "uUlL".indexOf(m_input.charAt(m_pos)) >= 0) {
        m_pos++;
      }
      return value;
    }

    private boolean consume(String token) {
      skipWhitespace();
      if (m_input.startsWith(token, m_pos)) {
        m_pos += token.length();
        return true;
      }
      return false;
    }

    private void skipWhitespace() {
      while (m_pos < m_input.length() && Character.isWhitespace(m_input.charAt(m_pos))) {
        m_pos++;
      }
    }
  }
}
