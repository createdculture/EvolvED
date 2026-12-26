# Calibration: what is known (0.1.3; the sound engine is 0.1.2's)

Reference: [Bluebox](https://github.com/zerosize-audio/bluebox) running the instrument's own firmware (Main 3.0, DSP 3.5) into its
component-level model of the voice board, set to nominal parts and stock converter headroom. The firmware side is the real thing. The analog
side is a model, not a recording of an instrument.

## Measured

| Item | Law |
|---|---|
| Cutoff knob | 1 semitone a step; self-oscillates at MIDI note (knob - 12). Ours is within 0.3 semitone of the reference at settings 60 to 108, full resonance |
| Filter envelope amount | 1.786 semitones a step up to 72, twice that above |
| Sustains, velocity amounts, resonance | the same two-slope table: s/128 up to 72, then twice as steep |
| Resonance | oscillates from about 87 |
| Velocity | adds to the envelope amounts |
| LFOs | only the triangle is bipolar |
| Oscillator 1/2 level | the chip's S-curve: 50 is 16 dB down, 59 is half |
| After the VCA | clean up to the converter's full scale (two full oscillators just fit), then clips |
| Tuned feedback | unity in the DSP at 50; the whole loop needs about 80; the converters add 0.34 ms to the loop, so it tunes flat of the setting |

## Checks (24 factory programs, random pick; LFOs, sequencer, delays, noise and oscillators 3/4 off; spectrum in third octaves over time)

| | Median error | Mean error | Brightness off by |
|---|---|---|---|
| Morpho-PE 1.0.4 | 6.1 dB | 6.5 dB | 0.33 octave |
| 0.1.1 | 7.6 dB | 8.2 dB | 0.48 octave |
| 0.1.2 | 2.4 dB | 3.2 dB | 0.13 octave |

Part of what is left is the test's own: glide into the first note, and the phase of free-running oscillators and LFOs.
One saw through the filter: within 1 dB, except at full level with resonance above about 60 (2 to 3 dB). Feedback at 100: about 4 dB.

## Not verified

- Oscillators 3/4: Bluebox has no wave memory, so their sound was not compared; without your own wave files they play stand-in waves
- Depth and direction of filter audio modulation are Bluebox's assumptions (ours agrees with them)
- Distortion keeps Morpho-PE's level compensation; the instrument gets louder
- The Classic filter model keeps Morpho-PE's own cutoff, envelope and resonance scales
