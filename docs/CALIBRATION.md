# Filter calibration: what is known (2026-12-25, build 0.1.0)

| Item | Value | Basis |
|---|---|---|
| 4-pole structure (four cascaded poles, resonance from the last) | as modelled | Checked: harmonic fit to Tempest samples (a related DSI instrument with a Curtis filter). LEAD 08: 1.2 dB error against 1.7 (2-pole state-variable) and 2.6 (2-pole cascade) |
| 4-pole self-oscillation pitch | within 8 cents of the cutoff setting | Measured in this engine (Morpho-PE: up to 105 cents flat) |
| 2-pole mode | state-variable: peak stays at the cutoff, bass level kept | Design choice. The old one moved the peak about 1.5 octaves up and lost 15 dB of bass at full resonance. The amount of peak (+18 dB at 100) is a guess |
| Env Depth 99 semitones at amount 99 | one semitone a step | Guess. Morpho-PE used 164; both are unverified. On the FILTER tab |
| Cutoff 0 = 16.35 Hz | kept from Morpho-PE | Unverified; Revolver uses 8.18 Hz (Filter Tune -12). On the FILTER tab |
| Bass loss with resonance, input drive, left/right spread | see CAL_CURTIS in src/curtis.h | Guesses |

Needed to settle the guesses: recordings of an Evolver playing programs whose settings are known (a factory program by name, and the note).
The Tempest, OB-6 and Pro 2 packs do not give knob settings, and the OB-6 and Pro 2 filters are different designs (SEM and Prophet-5 style).
