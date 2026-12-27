**EvolvED** is a four-voice analog/digital hybrid synth for Akai Force and standalone MPC: two analog-style oscillators, two digital wave oscillators, a stereo filter, tuned feedback, three delays and a 4 x 16 step sequencer. This is its first public release.

It is a fork of [Morpho-PE](https://github.com/sd88me/mpc-vst-morpho-PE) 1.0.4 by **sd88me**, who created the plugin. EvolvED rebuilds the analog section and calibrates it against the original instrument's own firmware.

## What's new compared with Morpho-PE

### Sound
- **New filter**, modelled on the voice chip's circuit. The low end stays full as resonance goes up. Prefer the original? FILTER page, Model, **Classic**
- **Controls that respond like the instrument:** cutoff, resonance, envelope amounts and sustains, velocity, oscillator and noise levels, LFO polarity and filter split
- **Clean, then it bites:** loud voices stay clean up to the converters' limit and then clip, instead of softening early
- **Tuned feedback at the right pitch**, including the small delay the hardware adds to the loop
- **Closer overall:** across 24 random factory programs, the typical tone difference from the firmware reference fell from 6.1 dB to 2.4 dB ([method and limits](https://github.com/createdculture/mpc-vst-morpho-PE/blob/main/docs/CALIBRATION.md))
- New filter controls: Tune, Env Depth and Drive

### Waves
- **Load your own single-cycle WAVs.** `097-Name.wav` goes to slot 97; a file without a number takes the next free slot from 97 to 128
- **Names on the wave dial**, from your file names or a word for the tone
- Empty user slots repeat waves 1-32, which some programs expect

### Playing and projects
- About half the CPU of Morpho-PE in a desktop test (not measured on a device), with High (2x) quality as the default
- The status line now says "Keys off: turn on Seq Run" when a program is made for the sequencer
- Quality, Voices, Output Trim, Seq Run and Clock are now saved with your project

### Fixes
- A voice could go silent for good when modulation took Distortion to zero
- The delay could read past the end of its memory

## Install

1. Turn on external plugins: Preferences > Enhancements
2. Download `EvolvED-0.2.0.zip` below and save your project
3. With [Akai's plugin SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk) on your computer:

```
python3 tools/mpc_remote.py <device address> update EvolvED-0.2.0.zip
```

Add `--drive N` for an external drive.

**No factory programs, waves or firmware are included.** Without your own files, you get eight built-in sounds and a set of open stand-in waves. To add banks or waves you own, put them in `MPC Documents/EvolvED` and reload the project. The [README](https://github.com/createdculture/mpc-vst-morpho-PE#your-own-sounds-and-waves) lists the supported files.

## Good to know
- Installed and played on an Akai Force with MPC OS 3.11. The zip also contains a 64-bit version for newer MPCs, which **has not been tried on a device**
- It installs next to Morpho-PE and does not replace it. The same settings sound different in the two
- The filter was matched to the real firmware running into a circuit model, not to a recording of an instrument
- Please open an issue for crackles, stuck notes or programs that sound wrong. Include your device, MPC OS version and the Voices and Quality settings

## Credits
**sd88me** (Morpho-PE), **Nikita Griaznov** ([Bluebox](https://github.com/zerosize-audio/bluebox)), the **[open-mpc](https://github.com/open-mpc/mpc-vst-plugins)** contributors, and **Granular Drift** (EvolvED). Made with the help of Claude. Full list: [CREDITS.md](https://github.com/createdculture/mpc-vst-morpho-PE/blob/main/CREDITS.md). Licence: GPL-3.0-or-later.

EvolvED is an independent project, not affiliated with or endorsed by Sequential, Dave Smith Instruments, Focusrite, Akai Professional or inMusic.
