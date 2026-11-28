---
icon: crosshair
---

# How do I aim while driving with rotation overrides?

**Goal:** Let YAPL drive your robot along the path while your vision or shoot-on-the-move solver controls the chassis heading.

```java
import java.util.OptionalDouble;

// Aim toward the speaker/target while YAPL handles X/Y translation
controller.setRotationOverride(() -> {
    if (visionHasTarget()) {
        return OptionalDouble.of(aimPid.calculate(getYawErrorRad()));
    }
    return OptionalDouble.empty(); // Fall back to YAPL's normal path heading
});

// Clear the override when done shooting
controller.clearRotationOverride();
```

{% hint style="info" %}
Returning `OptionalDouble.empty()` hands heading control right back to YAPL on the very next tick, great for toggling between "aim at target" and "face direction of travel."
{% endhint %}
