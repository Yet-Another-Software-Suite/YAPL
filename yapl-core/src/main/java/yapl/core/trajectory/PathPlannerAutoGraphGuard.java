// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.stream.Collectors;

/**
 * Refuses PathPlanner {@code 2027.1} auto graphs, which {@link PathImporter} cannot put in order.
 *
 * <p>The format is still a draft (mjansen4857/pathplanner#1193), so every graph is refused, even
 * one that is a plain chain. Where links can be read as {@code from}/{@code to} or {@code
 * source}/{@code target} pairs, the message also names the cycle, branch or merge. Nodes are
 * checked in file order, so the same file always gives the same message.
 */
final class PathPlannerAutoGraphGuard {
  private static final String DRAFT_VERSION = "2027.1";
  private static final List<String> LINK_KEYS = List.of("edges", "branches");
  private static final List<String> OTHER_GRAPH_KEYS = List.of("dag", "branchPoints");
  private static final int MAX_LISTED_NODES = 8;

  private PathPlannerAutoGraphGuard() {}

  /**
   * Throws if {@code root} is a PathPlanner 2027.1 file or contains a graph.
   *
   * @param root parsed top-level JSON object
   * @param pathName name used in the message
   * @throws IllegalArgumentException if the file is not a linear path
   */
  static void requireLinear(Map<String, Object> root, String pathName) {
    String draftVersion = draftVersion(root);
    List<String> graphKeys = graphKeys(root);
    if (draftVersion == null && graphKeys.isEmpty()) {
      return;
    }
    StringBuilder message = new StringBuilder("Cannot import \"").append(pathName).append("\": ");
    if (draftVersion != null) {
      message
          .append("unsupported PathPlanner schema version \"")
          .append(draftVersion)
          .append("\" (draft auto DAG format). ");
    }
    if (!graphKeys.isEmpty()) {
      message
          .append("It contains an auto DAG (")
          .append(graphKeys.stream().map(k -> '"' + k + '"').collect(Collectors.joining(", ")))
          .append(")");
      String problem = describe(readLinks(root));
      if (problem != null) {
        message.append(": ").append(problem);
      }
      message.append(". ");
    }
    message.append(
        "PathImporter only reads linear paths. Save each route as its own linear .path file and"
            + " choose between them in robot code.");
    throw new IllegalArgumentException(message.toString());
  }

  /** Returns the draft PathPlanner version of the file, or null. YAPL Studio files have none. */
  private static String draftVersion(Map<String, Object> root) {
    if ("yapl-path".equals(root.get("format"))) {
      return null;
    }
    Object raw = root.get("version");
    if (!(raw instanceof String) && !(raw instanceof Number)) {
      return null;
    }
    String version = raw.toString().trim();
    return version.equals(DRAFT_VERSION) || version.startsWith(DRAFT_VERSION + ".")
        ? version
        : null;
  }

  private static List<String> graphKeys(Map<String, Object> root) {
    List<String> found = new ArrayList<>();
    Object nodes = root.get("nodes");
    if (nodes instanceof List<?> || nodes instanceof Map<?, ?>) {
      found.add("nodes");
    }
    LINK_KEYS.stream().filter(k -> root.get(k) != null).forEach(found::add);
    OTHER_GRAPH_KEYS.stream().filter(k -> root.get(k) != null).forEach(found::add);
    return found;
  }

  /** Reads links as node to successors, in file order. Links it cannot read are skipped. */
  private static Map<String, Set<String>> readLinks(Map<String, Object> root) {
    Map<String, Set<String>> successors = new LinkedHashMap<>();
    for (String key : LINK_KEYS) {
      if (!(root.get(key) instanceof List<?> links)) {
        continue;
      }
      for (Object item : links) {
        if (!(item instanceof Map<?, ?> link)) {
          continue;
        }
        String from = nodeId(link, "from", "source");
        String to = nodeId(link, "to", "target");
        if (from != null && to != null) {
          successors.computeIfAbsent(from, k -> new LinkedHashSet<>()).add(to);
          successors.computeIfAbsent(to, k -> new LinkedHashSet<>());
        }
      }
    }
    return successors;
  }

  private static String nodeId(Map<?, ?> link, String... keys) {
    for (String key : keys) {
      Object id = link.get(key);
      if (id instanceof String s) {
        return s;
      }
      if (id instanceof Number n) {
        double d = n.doubleValue();
        return d == Math.rint(d) && Math.abs(d) < 1e15 ? Long.toString((long) d) : n.toString();
      }
    }
    return null;
  }

  /** Describes the first cycle, else the first branch, else the first merge, or returns null. */
  private static String describe(Map<String, Set<String>> successors) {
    Map<String, Set<String>> predecessors = new LinkedHashMap<>();
    successors.keySet().forEach(node -> predecessors.put(node, new LinkedHashSet<>()));
    successors.forEach((from, tos) -> tos.forEach(to -> predecessors.get(to).add(from)));

    List<String> cycle = findCycle(successors, predecessors);
    if (!cycle.isEmpty()) {
      return "cycle " + join(cycle, " -> ") + " -> " + cycle.get(0);
    }
    for (Map.Entry<String, Set<String>> e : successors.entrySet()) {
      if (e.getValue().size() > 1) {
        return "node " + e.getKey() + " branches to " + join(List.copyOf(e.getValue()), ", ");
      }
    }
    for (Map.Entry<String, Set<String>> e : predecessors.entrySet()) {
      if (e.getValue().size() > 1) {
        return "node " + e.getKey() + " is reached from " + join(List.copyOf(e.getValue()), ", ");
      }
    }
    return null;
  }

  /**
   * Finds one cycle, starting at its earliest node in the file, or returns an empty list. It does
   * not recurse, so a long graph cannot overflow the stack.
   */
  private static List<String> findCycle(
      Map<String, Set<String>> successors, Map<String, Set<String>> predecessors) {
    // Remove nodes that nothing leads to until only cycles and the nodes after them remain.
    Map<String, Integer> remaining = new LinkedHashMap<>();
    ArrayDeque<String> ready = new ArrayDeque<>();
    predecessors.forEach(
        (node, before) -> {
          remaining.put(node, before.size());
          if (before.isEmpty()) {
            ready.add(node);
          }
        });
    while (!ready.isEmpty()) {
      String node = ready.remove();
      remaining.remove(node);
      for (String next : successors.get(node)) {
        if (remaining.merge(next, -1, Integer::sum) == 0) {
          ready.add(next);
        }
      }
    }
    if (remaining.isEmpty()) {
      return List.of();
    }

    // Every node left has a predecessor that is also left, so walking backward must repeat one.
    LinkedHashSet<String> walked = new LinkedHashSet<>();
    String node = remaining.keySet().iterator().next();
    while (walked.add(node)) {
      node =
          predecessors.get(node).stream().filter(remaining::containsKey).findFirst().orElseThrow();
    }
    List<String> backward = new ArrayList<>(walked);
    List<String> cycle = backward.subList(backward.indexOf(node), backward.size()).reversed();
    Set<String> members = new LinkedHashSet<>(cycle);
    String first = remaining.keySet().stream().filter(members::contains).findFirst().orElseThrow();
    int split = cycle.indexOf(first);
    List<String> rotated = new ArrayList<>(cycle.subList(split, cycle.size()));
    rotated.addAll(cycle.subList(0, split));
    return rotated;
  }

  private static String join(List<String> nodes, String separator) {
    if (nodes.size() <= MAX_LISTED_NODES) {
      return String.join(separator, nodes);
    }
    return String.join(separator, nodes.subList(0, MAX_LISTED_NODES))
        + separator
        + "... ("
        + (nodes.size() - MAX_LISTED_NODES)
        + " more)";
  }
}
