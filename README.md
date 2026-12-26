# EvolvED

A four-voice analog/digital hybrid synthesizer for Akai Force and standalone MPC, by **Granular Drift**.
Two analog-style oscillators, two digital wave oscillators, a stereo filter, tuned feedback, three delays and a 4 x 16 step sequencer.

**EvolvED is a fork of [Morpho-PE](https://github.com/sd88me/mpc-vst-morpho-PE) by [sd88me](https://github.com/sd88me)**, who created the
plugin: the program format, the firmware research, the sequencer, the effects and the screens. EvolvED adds a new analog section and
calibrates it. Everyone whose work is in here is listed in [CREDITS.md](CREDITS.md).

![The oscillator page (offline preview)](docs/img/evolved.png)

## Install

You need the zip from this repository's Releases page and external plugins turned on (Preferences > Enhancements).
With [Akai's plugin SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk) on your computer:

```
python3 tools/mpc_remote.py <device address> update EvolvED-0.2.0.zip
```

Add `--drive N` to install to an external drive. Save your project first: this restarts the MPC software.

Coming from a test version called "EvolvED DSI"? Remove that one first. Projects should find the new one, because its plugin id is the same.
Banks and waves in the old `MPC Documents/EvolvED DSI` folder are still read as long as the new `EvolvED` folder has none.

## Your own sounds and waves

EvolvED comes with eight sounds of its own and an open set of waves. **It contains no factory programs, waves or firmware.** If you own the
instruments, put your files in `MPC Documents/EvolvED` on the drive that holds the plugin, then reload the project:

| File | Result |
|---|---|
| `.syx` program banks | appear on the BANKS page |
| the two Prophet VS program ROM images (`.bin`, 32 KB each) | waves 1-95, exact |
| a single-cycle `.wav` named with a number (`097-Name.wav`) | that wave slot, with its name on the dial |
| a single-cycle `.wav` without a number | the next free slot of 97-128 |
| `.syx` waveshape dumps | the slots they were dumped from |

The PROGRAM page's status line shows what was found, for example "9 banks, 95 waves loaded". Some programs are made for the sequencer and
have the keyboard switched off; the status line then says "Keys off: turn on Seq Run".

## What is different from Morpho-PE

- A new oscillator, filter and amplifier section, modelled on the voice chip's circuit as documented by Bluebox. The original filter is still
  there: FILTER page, Model, Classic
- Cutoff, resonance, envelopes, velocity, levels, converter clipping and feedback pitch measured against the instrument's own firmware.
  Method, numbers and what is still unverified: [docs/CALIBRATION.md](docs/CALIBRATION.md)
- About half of Morpho-PE's CPU use in a desktop test (not measured on a device)
- Wave names, single-cycle WAV loading, and several fixes ([CHANGELOG.md](CHANGELOG.md))

## Build

`tools/build.sh` builds both processors' versions and the zip. It needs Python 3, `pip install ziglang`, Chromium for the skin, and a checkout of
[open-mpc/mpc-vst-plugins](https://github.com/open-mpc/mpc-vst-plugins). Tests: `tools/build.sh test`.

## Licence

GPL-3.0-or-later ([LICENSE](LICENSE)), as Morpho-PE. The shared code in `analog/` and `kit/` is MIT.

EvolvED is an independent project. It is not affiliated with, endorsed by or sponsored by Sequential, Dave Smith Instruments, Focusrite,
Akai Professional or inMusic. Product names are used only to say what the software works with or was measured against, and belong to their owners.
