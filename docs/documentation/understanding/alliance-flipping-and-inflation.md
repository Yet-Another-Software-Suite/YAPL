---
icon: arrows-left-right
---

# Alliance Flipping & NavGrid Inflation

Every FRC game uses one of two field symmetries. Always write all poses in **Blue-origin coordinates** and let `AllianceFlipper` transform them automatically:

* **`FlipMode.ROTATIONAL_180`** (180° point-symmetric fields like 2025/2026): `(x, y, θ) → (L - x, W - y, θ + 180°)`.
* **`FlipMode.MIRROR_X`** (left-right mirrored fields): `(x, y, θ) → (L - x, y, 180° - θ)`.

<figure><img src="../.gitbook/assets/yapl-alliance-flipping.png" alt="Comparison of ROTATIONAL_180 vs MIRROR_X field flipping"><figcaption><p>Verify your season's field symmetry once at kickoff, mixing up ROTATIONAL_180 and MIRROR_X will drive Red autos to the wrong side of the field.</p></figcaption></figure>

### Why inflate your `NavGrid`?

`BitSetThetaStarPathfinder` plans for the **center point** of your robot. Inflating every static obstacle rectangle by `robotHalfDiagonal + safetyMargin` (typically `0.55 m` for a 35-inch bumper robot) guarantees your corners never clip a stage post or truss even while rotating.
