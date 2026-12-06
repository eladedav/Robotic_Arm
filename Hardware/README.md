# NEMA 17 joint driver

KiCad project for one joint-driver board. Open `Driver NEMA 17.kicad_pro`.

The root sheet is titled **Joint driver**. Each circuit is its own sheet. The supply, the driver, the CAN transceiver, the encoder, and the controller have parts. The housekeeping sheet is still empty. The cable, motor, and programming plugs are drawn on the joint sheet.

| Sheet | File |
|---|---|
| Driver | `driver_stage.kicad_sch` |
| Controller | `esp_controller.kicad_sch` |
| Encoder | `encoder_port.kicad_sch` |
| CAN module | `can_transceiver.kicad_sch` |
| Housekeeping | `housekeeping.kicad_sch` |
| 48 V to 3.3 V supply | `supply_48_to_3v3.kicad_sch` |

The board layout is `Driver NEMA 17.kicad_pcb`. KiCad backups, the local `.history` folder, and exported netlists are gitignored.

## 48 V to 3.3 V

`supply_48_to_3v3.kicad_sch` starts at the protected 48 V rail. The cable plugs, the 5 A slow-blow fuse, and the reverse-protection FET are on the joint sheet. The fuse is on the raw cable net, and the FET's source is the protected +48 V rail. D4, a red lamp with 47 kΩ in series, sits on that protected rail, so it lights only after the fuse and the FET. At 48 V the current is about 1 mA and the resistor dissipates about 0.05 W. An SMBJ51A on that rail clamps spikes to 82.4 V, and an LMR38010FSDDAR buck makes the only 3.3 V rail. D3, a red lamp with 1 kΩ in series, sits on the 3.3 V output and draws about 1 mA. The lamp part is not chosen.

The bus has to stay at or below 51 V in normal use, because that is the TVS standoff and the buck's absolute maximum is 85 V. At 3 A the reverse-protection FET dissipates about 2.2 W, so the copper under it has to be settled before layout. The 100 µF on the supply sheet is the local bulk for the buck. The bead has no manufacturer part yet.

## Bipolar driver

`driver_stage.kicad_sch` is one TMC5160A-TA channel in standalone STEP/DIR. SPI_MODE is grounded and SD_MODE is tied to +3V3. CFG1 low and CFG0 high select 16 microsteps. CFG4, CFG3, and CFG2 high select full-scale run current. CFG5 and CFG6 are both grounded, so the chopper is SpreadCycle and the hold current stays at the run current. EN is active low: a high level turns the bridges off. CLK is grounded, so the chip uses its internal clock.

The sense resistors are 0.075 ohm, the datasheet value for 3.1 A RMS (4.4 A peak) at IRUN = 31. The package is the datasheet's 2512 example. The MOSFET part is not chosen. The gate resistors are 47 ohm and the bootstrap capacitors are 220 nF until that part is known, and the FETs are marked 100 V. The bridge bulk is three 100 µF capacitors, the datasheet minimum of 100 µF per ampere at 3 A.

The TMC5160A absolute maximum on VS is 60 V. The SMBJ51A on the supply sheet clamps the shared +48 V rail at 82.4 V, which is above that. The bus has to be kept inside the driver's 60 V rating; the clamp value does not protect this IC.

The motor plug is J4 on the joint sheet. Pin 1 is A+ black and pin 2 is A− green, one winding. Pin 3 is B+ red and pin 4 is B− blue, the other winding. The housing is not chosen.

## CAN

`can_transceiver.kicad_sch` is an SN65HVD230 on the 3.3 V rail. TXD and RXD go to the controller. CANH and CANL are the same nets the cable passes through. RS is tied to ground, which is the datasheet high-speed mode, and VCC has the datasheet 100 nF. Vref is left open.

The 120 ohm resistor across the pair is on the sheet and not fitted. Fit it only on the two boards at the ends of the cable. A joint in the middle has to leave it off. No CAN TVS is chosen yet. The datasheet says the on-chip ESD protection is not enough for industrial transients at the connector.

## Encoder

`encoder_port.kicad_sch` is an AS5048A on this board. It uses the datasheet 3.3 V connection: VDD3V is shorted to VDD5V and tied to the board 3.3 V rail, with the 100 nF and 10 µF capacitors shown for that connection. In this mode the datasheet limits the ambient temperature to 125 °C.

CSn, CLK, and MOSI come from the controller. MISO and PWM go back. IC pins 5, 6, and 7 go to ground. Pins 8, 9, and 10 stay open. The SPI lines have no datasheet pull-up. The magnet is not chosen. The field at the die has to be ±30 mT to ±70 mT.

## Controller

`esp_controller.kicad_sch` is an ESP32-WROOM-32E on the board 3.3 V rail. The module supply has to be able to deliver 500 mA; the LMR38010 is rated 1 A. VDD has 22 µF and 100 nF. EN is held up by 10 kΩ to 3.3 V with 1 µF to ground, and the reset button shorts EN to ground. That RC is the hardware-guidelines delay, and it may need to change once the supply is measured.

GPIO0 uses its internal pull-up. The guidelines mention an external pull-up and do not give a value, so none is fitted. The boot button shorts GPIO0 to ground for download. GPIO12 is tied to ground so it is low at power-up. GPIO2, GPIO5, and GPIO15 are left open. UART0 TX has the guidelines 499 Ω series resistor.

The pins on this sheet are this board's wiring, not an older firmware map:

| Signal | GPIO |
|---|---|
| STEP | 25 |
| DIR | 26 |
| EN | 27 |
| CAN TX | 16 |
| CAN RX | 17 |
| Encoder CSn | 4 |
| Encoder CLK | 18 |
| Encoder MOSI | 23 |
| Encoder MISO | 19 |
| Encoder PWM | 14 |

EN on the driver is active low. GPIO27 is high impedance until the program starts, so a 10 kΩ pull-up on that net holds the bridges off. The TMC5160A datasheet does not specify that resistor.

J5 is the burn plug on the joint sheet. Pin 1 is ground, pin 2 is the module RX, pin 3 is the module TX (after the 499 Ω), pin 4 is GPIO0, and pin 5 is the module EN. Pull pin 4 low and pulse pin 5 low to enter download. Pin 5 is the module reset, not the motor EN on GPIO27. The housing is not chosen, and neither is the button part.
