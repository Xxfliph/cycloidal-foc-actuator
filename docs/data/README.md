# Test data

Raw CAN heartbeat logs from the host scripts (UTF-16 text; open with any editor or `iconv -f UTF-16`). Each line is one 100 ms heartbeat: counter, state, velocity (rad/s), target, Iq (mA). In the heating and back-EMF runs the target field carried the averaged Vq (V) instead.

| Folder | Runs |
|---|---|
| `can_runs_dec1/` | First CAN velocity runs and the gearbox bind isolation (Dec 1) |
| `load_tests_dec2-4/scale_*` | Static torque: arm pushing on a kitchen scale. Only runs where Iq reached a flat plateau are used. The 1.0 A and 1.2 A results come from the 14 s `*_long_*` pushes; the earlier, shorter 1.0 A and 1.2 A pushes never reached their target current and are not used |
| `load_tests_dec2-4/lift_*` | Lifting hanging masses at 80 mm; file name = current limit and mass |
| `load_tests_dec2-4/heat_06A.txt` | 5 min stall at 0.6 A; temperature from winding resistance |
| `load_tests_dec2-4/backemf*.txt`, `maxspeed.txt` | Back-EMF constant and top speed |
| `gearbox_drag_dec2/` | No-load current at 10 rad/s for each assembly stage, screw setting and disc set |
| `final_build/` | The final assembly (`final_buildv3.txt` is the build all results use) and the demo-video run |
