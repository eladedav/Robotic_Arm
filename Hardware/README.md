# NEMA 17 joint driver

KiCad project for one joint-driver board. Open `Driver NEMA 17.kicad_pro`.

The root sheet is titled **Joint driver**. Each circuit is its own sheet. The title block notes that parts are not placed yet.

| Sheet | File |
|---|---|
| Motor | `motor_port.kicad_sch` |
| Driver | `driver_stage.kicad_sch` |
| Controller | `esp_controller.kicad_sch` |
| Encoder | `encoder_port.kicad_sch` |
| CAN module | `can_transceiver.kicad_sch` |
| Housekeeping | `housekeeping.kicad_sch` |
| 48 V to 3.3 V supply | `supply_48_to_3v3.kicad_sch` |

The board layout is `Driver NEMA 17.kicad_pcb`. KiCad backups, the local `.history` folder, and exported netlists are gitignored.
