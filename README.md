This repository contains EXPERIMENTAL code for interfacing with
Decimator Designs products. BUYER BEWARE! It has only received cursory
testing on the MD-HX converter. It's entirely possible for your device
to be BRICKED.

To install, use the standard pip tools (e.g. `pip install .`) and run
the "decimctl" command.

### Model-specific helpers (experimental)

`decimctl.status_snapshot(device)` returns a decoded snapshot from a register
read; configured routing/format does not establish the active video signal.
The new `Device.set_hx_v2_*`, `set_lx_*`, `set_12g_cross_control` and
`set_dmon_quad_control` helpers validate their intended device type, known
values and readback. These are intended for off-air testing; not every
firmware revision or control has been verified on physical hardware.
Existing low-level register/CLI writes remain experimental and are not
subject to the new high-level allowlists.

The added helpers do not imply support for all serial prefixes in the UCP
3.0.6 catalog. In particular the new four-bit USB transport proposed in #6
is not included here. No firmware update or factory reset is added.

### Offline tests

With the package dependencies installed, no attached device is required:

    python -m unittest discover -s tests
