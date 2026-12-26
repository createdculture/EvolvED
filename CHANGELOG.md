# Changelog

EvolvED was forked from Morpho-PE 1.0.4 in December 2026.

## 0.2.0 (2026-12-26)
- First public version. Renamed from the working title; the sound is 0.1.3's
- Your files now go in `MPC Documents/EvolvED`; the old folder is still read if the new one has none

## 0.1.3 (2026-12-26)
- Single-cycle WAV files load as waves, by the number in the file name or into the next free user slot
- The wave dial shows names. Empty user slots repeat waves 1-32

## 0.1.2 (2026-12-26)
- Cutoff, resonance, envelope amounts and sustains, velocity, split, LFO polarity, oscillator, noise and feedback levels, converter clipping and
  tuned feedback pitch follow the instrument's firmware
- The status line says when a program has its keyboard switched off

## 0.1.1 (2026-12-25)
- Filter rebuilt after the voice chip's circuit: level bass at any resonance, mild 2-pole resonance

## 0.1.0 (2026-12-25)
- New analog section, four voices at once; High (2x) is the default quality; 32-bit float output
- FILTER page: Model (Curtis / Classic), Tune, Env Depth, Drive
- Oscillators without drift (Osc Slop still adds it), small left/right filter differences, the instrument's own pan table
- Fixed: a voice could go silent for good when modulation took Distortion to zero
- Fixed: a read past the end of the delay memory
- Fixed: Quality, Voices, Output Trim, Seq Run and Clock were not saved with a project
