# NEMA 17 joint driver

KiCad project for one joint-driver board. Open `Driver NEMA 17.kicad_pro`.

The root sheet is titled **Joint driver**. Each circuit is its own sheet. The supply, the driver, the CAN transceiver, and the encoder have parts. The motor, controller, and housekeeping sheets are still empty. The cable and motor plugs are drawn on the joint sheet.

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

## 48 V to 3.3 V

`supply_48_to_3v3.kicad_sch` is the first circuit with parts. The cable plugs are on the joint sheet. J1 is the inlet and J2 is the outlet. Pin 1 is ground, pin 2 is the raw 48 V before the fuse, pin 3 is CANH, and pin 4 is CANL. A 5 A slow-blow fuse after the pass-through feeds only this board. A 100 V P-channel MOSFET blocks a reversed plug, an SMBJ51A clamps spikes to 82.4 V, and an LMR38010FSDDAR buck makes the only 3.3 V rail.

The bus has to stay at or below 51 V in normal use, because that is the TVS standoff and the buck's absolute maximum is 85 V. At 3 A the reverse-protection FET dissipates about 2.2 W, so the copper under it has to be settled before layout. The 100 µF on this sheet is the local bulk for the buck. The bead has no manufacturer part yet.

## Bipolar driver

`driver_stage.kicad_sch` is one TMC5160A-TA channel in standalone STEP/DIR. SPI_MODE is grounded and SD_MODE is tied to +3V3. CFG1 low and CFG0 high select 16 microsteps. CFG4, CFG3, and CFG2 high select full-scale run current. CFG5 and CFG6 are both grounded, so the chopper is SpreadCycle and the hold current stays at the run current. EN is active low: a high level turns the bridges off. CLK is grounded, so the chip uses its internal clock.

The sense resistors are 0.075 ohm, the datasheet value for 3.1 A RMS (4.4 A peak) at IRUN = 31. The package is the datasheet's 2512 example. The MOSFET part is not chosen. The gate resistors are 47 ohm and the bootstrap capacitors are 220 nF until that part is known, and the FETs are marked 100 V. The bridge bulk is three 100 µF capacitors, the datasheet minimum of 100 µF per ampere at 3 A.

The TMC5160A absolute maximum on VS is 60 V. The SMBJ51A on the supply sheet clamps the shared +48 V rail at 82.4 V, which is above that. The bus has to be kept inside the driver's 60 V rating; the clamp value does not protect this IC.

The motor plug is J4 on the joint sheet. Pin 1 is black and pin 2 is green, one winding. Pin 3 is red and pin 4 is blue, the other winding. The housing is not chosen.

## CAN

`can_transceiver.kicad_sch` is an SN65HVD230 on the 3.3 V rail. TXD and RXD go to the controller. CANH and CANL are the same nets the cable passes through. RS is tied to ground, which is the datasheet high-speed mode, and VCC has the datasheet 100 nF. Vref is left open.

The 120 ohm resistor across the pair is on the sheet and not fitted. Fit it only on the two boards at the ends of the cable. A joint in the middle has to leave it off. No CAN TVS is chosen yet. The datasheet says the on-chip ESD protection is not enough for industrial transients at the connector.

## Encoder

`encoder_port.kicad_sch` is an AS5048A on this board. It uses the datasheet 3.3 V connection: VDD3V is shorted to VDD5V and tied to the board 3.3 V rail, with the 100 nF and 10 µF capacitors shown for that connection. In this mode the datasheet limits the ambient temperature to 125 °C.

CSn, CLK, and MOSI come from the controller. MISO and PWM go back. IC pins 5, 6, and 7 go to ground. Pins 8, 9, and 10 stay open. The SPI lines have no datasheet pull-up. The magnet is not chosen. The field at the die has to be ±30 mT to ±70 mT. The test firmware's GPIO numbers are not assigned on this sheet.
