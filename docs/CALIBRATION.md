# Filter calibration: what is known (0.1.1)

Reference: Bluebox's component-level model of the CEM3396/3397 filter on the Evolver board. Run here, it self-oscillates at 1048 Hz at the
control voltage where the Evolver's factory calibration target is 1046.5 Hz. It is a model, not a recording of an instrument.

| Item | Status |
|---|---|
| Shape, both modes, against resonance | Matched to Bluebox for quiet signals: within about 1 dB below self-oscillation. Loud signals: peak within about 1 dB up to RES 3.8 V, about 4 dB low at 4.4 V, 7 dB low at 5 V |
| Bass level | Constant with resonance (the chip compensates it). 0.1.0 lost it in 4-pole: wrong |
| 2-pole mode | The 4-pole loop round two cells: small peak (under 3 dB), corner rises. 0.1.0's sharp fixed peak: wrong |
| Resonance knob to volts | Assumed straight, 100 = 5 V (oscillation from about 80). Needs the firmware |
| Cutoff knob to pitch (Filter Tune) | Unverified. Needs the firmware |
| Env Depth | Unverified. Needs the firmware |

The last three come from the instrument's own firmware: run in Bluebox with Sequential's OS files, they can be read off.
