# Changelog

## 2.2.0
**Not fully backwards-compatible: some patches made with 2.1.0 or older will sound different.**

What changes in existing patches:
- CV into **Dist** or **Duty** moves through the new knob curves, so the modulation has a different shape and depth.
- **Formant** knob settings above 1666 Hz drop to 1666 Hz.

What stays the same:
- Dist and Duty knob settings are converted when an old patch or preset is loaded, so they keep their sound.
- Sync: old patches load with **Classic sync (2.1.0)** switched on in the right-click menu. New modules use the new sync.
- Formant knob settings at or below 1666 Hz, Mix, and all cable connections.

Changes:
- Added bipolar CV amount knobs for Formant, Dist, Mix and Duty (default +100 %).
- Formant knob range is now 200-1666 Hz (was 200-4000 Hz). CV and Track still reach 4000 Hz.
- Duty knob is now exponential, and Dist follows a mild curve, for a more even response.
- New sync: one restart per cycle even with noisy or complex sources, exact timing between samples, no
  hard cut when a grain is interrupted, and full level when Pitch is below the sync rate.
- Panel: CV jacks regrouped under their amount knobs; V/OCT moved to the bottom row.

## 2.1.0
- Added the Track switch and duty-dependent level compensation.
