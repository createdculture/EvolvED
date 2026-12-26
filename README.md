# EvolvED DSI 0.1.0 (test build), by Granular Drift

A fork of **[Morpho-PE](https://github.com/sd88me/mpc-vst-morpho-PE) by sd88me**, whose work this is built on: the program format, the
firmware measurements, the DSP section, the sequencer and the screens. Licence: GPL-3.0-or-later, as the original (see LICENSE). If you
publish the plugin, publish this source with it. Plugin wrapper and screen tools: open-mpc/mpc-vst-plugins (MIT).
Not affiliated with or endorsed by Dave Smith Instruments or Sequential.

Changed on 2026-12-25 from Morpho-PE 1.0.4:
- New analog section (src/curtis.h), four voices at once in NEON; High 2x is the default quality
- Rebuilt 2-pole filter; 4-pole resonance in tune; small left/right filter differences
- FILTER tab: Model (Curtis / Classic), Tune, Env Depth, Drive
- Digitally clocked oscillators without drift (Osc Slop still adds it)
- Output pan uses the instrument's own gain table; 32-bit float output
- Fixed: a voice going silent for good when modulation took Distortion to zero
- Fixed: a read past the end of the delay memory
- Fixed: Quality, Voices, Output Trim, Seq Run and Clock were not saved with a project

Your own files (.syx banks, wave files) go in `MPC Documents/EvolvED DSI` on the drive that holds the plugin. If that is empty, Morpho-PE's
SYSEX folder on the same drive is read. Filter status: docs/CALIBRATION.md. Original documentation: docs/README-Morpho-PE.md.
