// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.nav;

import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Translation2d;

/** Pluggable global obstacle pathfinder SPI (BitSet Theta*, external path generators LocalADStar, etc.). */
public interface Pathfinder {
  Optional<List<Translation2d>> findPath(Translation2d start, Translation2d goal);

  default void warmup() {}
}
