# Liminal_Intent

VCV Rack 2 plugin with one module, **Pulsaret PD**: a polyphonic hybrid phase-distortion /
pulsaret oscillator with a formant-locked secondary carrier.

## Controls
- **Pitch**, **V/OCT**: 1 V/octave around C4.
- **Formant** (knob 200–1666 Hz), **FORM** CV: 1 V/octave at +100 %. CV and Track can take the formant up to 4000 Hz.
- **Dist** (phase-distortion knee), **Mix** (formant carrier mix), **Duty** (pulsaret duty): 10 V CV sweeps the full knob travel at +100 %.
- **CV amounts** (small knobs above the FORM, DIST, MIX and DUTY jacks): bipolar, −100 % to +100 %, default +100 %.
- **Window**: Hann, Blackman-Harris, Tukey.
- **Oversample**: 1x, 2x, 4x (half-band decimation).
- **Sync**: restarts the waveform once per cycle of the sync signal; unpatched, the oscillator runs free.
  When sync is faster than Pitch, the grain is shortened to fit, so Pitch has no effect until it is above the sync rate.
  Right-click **Classic sync (2.1.0)** restores the older, glitchier behaviour.
- **Out**: up to 16 channels (follows V/OCT), strictly within ±5 V.
- **Track**: Formant will be pitch-tracked instead of fixed with this switch set to on

## Upgrading from 2.1.0
**2.2.0 is not fully backwards-compatible.** Some patches made with 2.1.0 or older will sound different.
See [CHANGELOG.md](CHANGELOG.md).

## Building
From the MSYS2 MinGW 64-bit shell (Windows) or a normal shell (Linux/macOS), with the
[Rack SDK](https://vcvrack.com/manual/Building):

    make RACK_DIR=<path to Rack-SDK>
    make install RACK_DIR=<path to Rack-SDK>

## License
MIT — see LICENSE.txt.
