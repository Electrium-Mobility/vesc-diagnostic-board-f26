# VESC Diagnostic Board Firmware

`main.c` is the application for an STM32CubeMX/HAL project. It receives VESC status frames over CAN, samples the IMU and thermistors, and logs everything to a CSV file on the SD card.

> **Current target: the breakout prototype, not the custom PCB.** The code uses the Nucleo's user button and ST-LINK virtual COM port (`BSP_PB_Init`, `BSP_COM_Init`), and the IMU driver is written for an **MPU-6050**, not the LSM6DSOX on the schematic. See [Porting to the custom board](#porting-to-the-custom-board).

### What it does

| Feature | Detail |
|---|---|
| Clock | Internal 16 MHz oscillator (HSI) through the PLL to 170 MHz. APB2 runs at 85 MHz |
| CAN receive | FDCAN1, classic CAN, normal mode, 500 kbit/s (prescaler 17, 15 + 4 time quanta, 80% sample point, assuming a 170 MHz FDCAN clock). Accepts all frames into RX FIFO 0, rejects remote frames |
| CAN pipeline | Interrupt, then a 128-entry ring buffer, then the main loop. The interrupt only copies frames in; the main loop decodes them. A counter tracks frames dropped when the ring is full |
| VESC decoding | Two frames, hard-coded for **VESC ID 77**: `0x094D` (STATUS, packet 9) gives ERPM; `0x104D` (STATUS_4, packet 16) gives FET and motor temperature, scaled x10 |
| IMU | MPU-6050 at I2C address 0x68. Wakes the chip at boot, checks WHO_AM_I once, then reads the 3 accelerometer axes (raw counts) each log cycle |
| Thermistors | ADC1, 2 channels, 12-bit, polled. Logged as raw ADC counts, not temperatures |
| SD card | Own SPI-mode driver (init at about 332 kHz, then about 5.3 MHz), with FatFs on top. Appends to `LOG.CSV` |
| Serial output | 115200 baud over the ST-LINK virtual COM port: boot diagnostics, then one status line per second |

### Boot sequence

1. Read and clear the reset-cause flags, then initialize the peripherals
2. Print the reset cause
3. Configure the CAN filter and interrupt, then start CAN
4. Read the IMU WHO_AM_I register
5. Initialize the SD card (`sd_init`), read sector 0, mount FAT, open `LOG.CSV` for append, write the CSV header if the file is new
6. Enter the main loop

### Main loop

Every pass it empties the CAN ring. Every `LOG_PERIOD_MS` (100 ms, so 10 Hz) it samples the ADC and IMU and writes one CSV row. Every 1 s it flushes the file to the card (`f_sync`) so a power cut loses little, and prints a status line.

### Log format (`LOG.CSV`)

```
tick_ms,th1,th2,imu_ok,ax,ay,az,erpm,fet_x10,motor_x10,can_drop,can_age_ms
```

| Column | Meaning |
|---|---|
| `tick_ms` | Milliseconds since boot (HAL tick). There is no real-time clock, so no wall-clock time |
| `th1`, `th2` | Raw 12-bit ADC counts. `th1` is ADC1_IN1 (PA0) and `th2` is ADC1_IN2 (PA1) |
| `imu_ok` | 1 if the IMU read succeeded |
| `ax`, `ay`, `az` | Raw accelerometer counts (signed 16-bit) |
| `erpm` | Latest electrical RPM from the VESC |
| `fet_x10`, `motor_x10` | Latest FET and motor temperature in tenths of a degree C |
| `can_drop` | Total CAN frames dropped because the ring buffer was full |
| `can_age_ms` | Time since any CAN frame arrived. A growing value means the bus has gone quiet |

Note that the schematic wires **PA0 to Thermistor 2 and PA1 to Thermistor 1**, so in the log `th1` is TH2 and `th2` is TH1. Rename one side so they match.

### Configuration (`#define`s at the top of `main.c`)

| Macro | Default | Purpose |
|---|---|---|
| `SD_DEBUG` | 1 | Print every SD init step on the serial port |
| `LOG_PERIOD_MS` | 100 | CSV row interval |
| `SYNC_PERIOD_MS` | 1000 | Flush-to-card interval |
| `PRINT_PERIOD_MS` | 1000 | Serial status line interval |
| `CAN_RING_SIZE` | 128 | Ring buffer length (must be a power of 2) |
| `VESC_ID_STATUS1`, `VESC_ID_STATUS4` | `0x094D`, `0x104D` | Frame IDs to decode. The low byte is the VESC ID (77 = 0x4D) |
| `SD_FAST_PRESCALER` | `/16` | SPI speed after init. Try `/8` if wiring is short |

### Running it

1. Format the SD card as **FAT32** on a PC (the code prints a message if no filesystem is found)
2. Build and flash from STM32CubeIDE onto the NUCLEO-G474RE wired as in the [prototype setup](#prototype-phase-breakout-boards)
3. Open a serial terminal at 115200, 8N1 on the ST-LINK port
4. In VESC Tool, enable CAN status messages 1 and 4 and make sure the VESC ID matches the `#define`s
5. Healthy boot output looks like this:

```
can start = 0
imu status = 0, who_am_i = 0x68
sd_init = 0 (...), hc = 1
f_mount = 0
f_open = 0
header/sync = 0
sd logging = ON
```

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| `sd_init` returns 2 | No reply to CMD0: card missing, bad wiring, or CS not on the right pin |
| `sd_init` returns 3 or 4 | Card not responding to the init sequence: check power and SPI wiring |
| `f_mount = 13` (`FR_NO_FILESYSTEM`) | Card is not FAT32 |
| `imu_ok = 0` / WHO_AM_I not 0x68 | I2C wiring or address (AD0 pin), or the wrong IMU for this driver |
| `can_rx` stays 0 | Bit rate mismatch, wiring, termination, or the VESC is not sending status messages |
| `can_drop` rising | Main loop is too slow (SD writes block) or the bus is busy. Raise `CAN_RING_SIZE` |
| `SD write failed ... logging OFF` | See limitations: logging does not restart |

### Known limitations and TODO

- [ ] Port the IMU driver from MPU-6050 to the LSM6DSOX (see below)
- [ ] Gyroscope data is not read, only the accelerometer
- [ ] ADC values are raw counts. Convert to temperature (Beta or Steinhart-Hart) in firmware or in the analysis script
- [ ] Only ERPM and the two temperatures are decoded. Motor current, duty, input voltage and other VESC frames are ignored
- [ ] VESC ID 77 is hard-coded
- [ ] No real-time clock, so timestamps are time since boot
- [ ] One ever-growing `LOG.CSV`. There is no new file per run
- [ ] After an SD write or sync failure, logging stays off until reset. There is no remount or retry
- [ ] No card-detect handling and no watchdog (the boot message can report an IWDG reset, but none is configured)
- [ ] No USB command line. Output is serial only (the original proposal included USB)
- [ ] The SD block functions (`sd_read_block`, `sd_write_block`, `sd_sync`) are written for FatFs, but the glue layer that connects them to FatFs is in a file not covered here
- [ ] Companion script to convert and plot the CSV logs

### Porting to the custom board

- **IMU:** the LSM6DSOX uses a different I2C address (0x6A or 0x6B depending on SA0), a different WHO_AM_I register (0x0F, expected value 0x6C) and different output and configuration registers. The MPU-6050 wake-up write and register reads in `main.c` must be replaced. The LSM6DSOX also powers up with its sensors off, so the accelerometer and gyroscope must be enabled.
- **Pins:** pin assignments live in the CubeMX `.ioc` file. Keep them in sync with the [pin map](#pin-map), and resolve the I2C and BOOT0 items in [Known issues](#known-issues-and-todo) first.
- **Programming and debug:** the custom board has no SWD header or ST-LINK yet, and the ST-LINK serial port used for printf does not exist on it. Add SWD and a UART header (or USB) before relying on this output.
- **Clock:** the code runs from the internal oscillator. Revisit this if CAN timing proves marginal on the custom board.
- **Build:** remove the Nucleo BSP calls (`BSP_PB_Init`, `BSP_COM_Init`) and redirect `printf` to a UART you do have.
