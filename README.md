This repository contains EXPERIMENTAL code for interfacing with
Decimator Designs products. BUYER BEWARE! It has only received cursory
testing on the MD-HX converter. It's entirely possible for your device
to be BRICKED.

To install, use the standard pip tools (e.g. `pip install .`) and run
the "decimctl" command.

## Supported devices

The model is taken from the first three characters of the serial number.

| Serial prefix | Model | Firmware of the register layout |
|---|---|---|
| CLA, CLB, CLC | MD-HX | 1.7 |
| CLD, CLE, CLF | MD-HX (later hardware) | 2.0 |
| CPA, CPB, CPC | MD-CROSS, MD-CROSS V2 | 1.7 |
| CPE | MD-CROSS V2 | 1.8 |
| LXA, LXB, LXC, LXD | MD-LX | 1.1 |
| KPA, KPB | 12G-CROSS | 1.5 |
| MQC | MD-QUAD 3 | 2.0 |
| MQD | DMON-QUAD | 1.0 |
| MDA, MDB | DMON-4S | 2.3 |
| VFA, VFB | DMON-6S | 1.5 |
| VLA, VLB | DMON-12S | 1.5 |
| VPA, VPB | DMON-16S | 1.6 |
| MPA, MPB | DMON-16SL | 1.4 |
| OAA | MC-DMON-9S | 1.2 |
| OBA | MC-DMON-QUAD | 1.0 |

`decimctl status` warns when a device reports a different firmware version,
in which case check the values it shows before changing anything.

KPB and CLF units use a different, four bit wide bus. It is implemented but
has only been run against a simulation.

The settings structures are shared between related models, so they include
settings that a particular model does not have.

## Tests

No hardware is needed:

    python -m unittest discover -s tests

