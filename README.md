# EvolvED DSI 0.1.3 (test build), by Granular Drift

A fork of **[Morpho-PE](https://github.com/sd88me/mpc-vst-morpho-PE) by sd88me**, whose work this is built on: the program format, the
firmware measurements, the DSP section, the sequencer and the screens. Licence: GPL-3.0-or-later, as the original (see LICENSE). If you
publish the plugin, publish this source with it. Plugin wrapper and screen tools: open-mpc/mpc-vst-plugins (MIT).
Not affiliated with or endorsed by Dave Smith Instruments or Sequential.

Changed on 2026-12-25 and 26 from Morpho-PE 1.0.4:
- New analog section (src/curtis.h), four voices at once in NEON; High 2x is the default quality
- 0.1.1: filter rebuilt after the voice chip's circuit as documented by [Bluebox](https://github.com/zerosize-audio/bluebox) (Nikita
  Griaznov, MIT/Apache-2.0): level bass at any resonance, mild 2-pole resonance. 0.1.0's own 2-pole design was wrong and is gone
- 0.1.3: single-cycle WAV files load as waves: `097-Name.wav` goes to slot 97, a file without a number to the next free slot of 97-128.
  The wave dial shows a name (from the file, or a word for the tone). Empty user slots repeat waves 1-32, as on a new instrument
- 0.1.2: settings follow the instrument's own firmware (Main 3.0 with DSP 3.5, run in Bluebox): cutoff, resonance, envelope amounts and
  sustains, velocity, split, LFO polarity, oscillator, noise and feedback levels, converter clipping, tuned feedback pitch
- Small left/right filter differences
- FILTER tab: Model (Curtis / Classic), Tune, Env Depth, Drive
- Digitally clocked oscillators without drift (Osc Slop still adds it)
- Output pan uses the instrument's own gain table; 32-bit float output
- Fixed: a voice going silent for good when modulation took Distortion to zero
- Fixed: a read past the end of the delay memory
- Fixed: Quality, Voices, Output Trim, Seq Run and Clock were not saved with a project

Your own files (.syx banks, wave files) go in `MPC Documents/EvolvED DSI` on the drive that holds the plugin. If that is empty, Morpho-PE's
SYSEX folder on the same drive is read. Filter status: docs/CALIBRATION.md. Original documentation: docs/README-Morpho-PE.md.
