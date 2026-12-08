# Fix Prompt — Bug 2 (Option B, OPTIONAL): EEPROM Persistence for All Live-Tunable Settings

> Paste this whole file to the AI agent that has `lab2_stage6_track.ino`.
> Self-contained. **This is the OPTIONAL "polished" fix** — Option A
> (`fix_bug2_global_defaults.md`, compile-time defaults) is sufficient for the
> next session. Apply this only when there is time; it supersedes Option A's
> necessity (the defaults remain as fallbacks).

## ROLE

You are extending the EEPROM persistence in my Arduino sketch
`lab2_stage6_track.ino` (PID line-following robot, Waveshare AlphaBot + UNO).
EEPROM persistence for the CALIBRATION already exists in the sketch — read it
first: `#include <EEPROM.h>`, `_crc8_update()` (CRC8 poly 0x07),
`CALIB_EEPROM_MAGIC = 0xA5`, `CALIB_EEPROM_ADDR = 0`, layout comment block
(23 bytes: magic @0, white_line @1, calibratedMin[5] @2–11,
calibratedMax[5] @12–21, CRC @22), and the three functions
`calibrationLoadFromEEPROM()` / `calibrationSaveToEEPROM()` /
`calibrationClearEEPROM()`, plus the `E`/`L`/`X` commands. Follow the same
patterns and style.

## THE BUG (why)

All live-tunable globals revert to compile-time defaults on every Arduino reset
(manual button, USB replug, auto-reset): `kp, ki, kd, baseSpeed, iLimit,
smoothError, searchEnabled, searchSpinSpeed, searchTimeoutMs,
foundReadingsNeeded, crossingHandling`. After each reset the robot refuses to
drive (`baseSpeed=0 < PWM_MIN=85` guard) and the gains must be re-entered by
hand — this wasted ~10 minutes per reset at school (hit 3+ times).

## REQUIRED DESIGN (pick this, it is already decided)

**One design: a second EEPROM region for the settings block, separate `EG`/`LG`/`XG`
commands. Justification: the calibration block (0..22) and its `E`/`L`/`X`
semantics are already tested at school; overloading `E` to save both would
change tested behaviour mid-project and risk an accidental full-block write
(~2× the flash wear per save). Separate commands = separate concerns, and
`XG` lets you reset gains without losing a good calibration.**

### EEPROM layout for the settings block

```
Address  Size  Content
-------  ----  ---------------------------------
32       1     GAIN_MAGIC = 0xA6  (valid settings marker; 0xA6 != 0xA5 so the
               two blocks can never be confused)
33       4     kp   (float, little-endian)
37       4     ki   (float)
41       4     kd   (float)
45       2     baseSpeed      (int)
47       4     iLimit         (float)
51       1     smoothError    (bool as 0/1)
52       1     searchEnabled  (bool as 0/1)
53       2     searchSpinSpeed (int)
55       4     searchTimeoutMs (unsigned long)
59       2     foundReadingsNeeded (unsigned int)
61       1     crossingHandling (bool as 0/1)
62       1     CRC8 (over bytes 33..61 = 29 bytes, same _crc8_update as calibration)
-------------------------------
Total: 31 bytes used at offset 32 (address 63), 961 bytes still free.
```

### New functions (place next to the calibration EEPROM functions)

- `bool gainsLoadFromEEPROM()` — mirror of `calibrationLoadFromEEPROM()`:
  check magic 0xA6, read all fields into temporaries, CRC over bytes 33..61,
  commit to the globals ONLY if valid, return true/false. Do NOT touch the
  calibration block or `white_line` (that belongs to the calibration block).
- `void gainsSaveToEEPROM()` — mirror of `calibrationSaveToEEPROM()`: write
  magic + all fields + CRC. Explicit command only.
- `void gainsClearEEPROM()` — write 0xFF to address 32.

### Command changes (extend, do not replace)

| Command | Action | Print |
|---|---|---|
| `EG` | `gainsSaveToEEPROM()` | `GAINS SAVED TO EEPROM` |
| `LG` | `gainsLoadFromEEPROM()` — success: print the restored values via a compact `C`-style config line; failure: `EEPROM: no saved gains` | |
| `XG` | `gainsClearEEPROM()` | `EEPROM GAINS CLEARED` |

`E`/`L`/`X` (calibration) keep their exact current behaviour. Update the `h`
help line and the startup help prints.

Note on parsing: `EG`/`LG`/`XG` are two-character commands. The existing parser
dispatches on the first char (`E`, `L`, `X` are currently single-char cases) —
look at the second character: if it is `G` it is the gains command, otherwise
the existing single-char behaviour. Read `handleLine()` first; keep the
`d`/`d<val>` disambiguation style consistent.

### Auto-load on startup (in `setup()`)

After the existing calibration auto-load block:
1. Call `gainsLoadFromEEPROM()`.
2. Success → print `EEPROM: gains loaded` + one compact config line.
3. Failure → print `EEPROM: no saved gains - using compile-time defaults`
   (which, after Option A, are `kp=0.3, baseSpeed=90, searchEnabled=true`).
4. NEVER write to EEPROM in `setup()` — load only. Writes happen exclusively
   on the explicit `EG` command (EEPROM ~100k cycle limit, constraint).

### Safety invariant (must hold)

`driving` and `dryRun` are NEVER persisted and NEVER auto-loaded — every boot
starts with `driving=false, dryRun=true` (dead-man's switch intact). If the
saved `searchEnabled` is true, that is fine (search motion is separately gated
by `driving && !dryRun`).

## CONSTRAINTS

- Do NOT change the PID, state machine, crossing logic, trace buffer, motor
  layer, or the calibration EEPROM block (bytes 0..22 stay exactly as they are).
- EEPROM writes ONLY inside `gainsSaveToEEPROM()` / `gainsClearEEPROM()`,
  called only from the explicit `EG` / `XG` commands. No writes in `loop()`,
  `tickController()`, `stateMachineStep()`, or `setup()`.
- CRC check mandatory: invalid CRC → treat as empty → compile-time defaults.
- Keep all existing commands working unchanged (`E`/`L`/`X` included).
- RAM budget: current usage is ~1517 B (74%); the addition is code + ~31 B of
  temporaries — must stay under 80% (1638 B). Verify by compile.

## PROCEDURE FOR YOU (the agent)

1. Read `lab2_stage6_track.ino` in full: the existing EEPROM section, `handleLine()`,
   `setup()`.
2. Implement the layout comment, constants (`GAINS_MAGIC 0xA6`, `GAINS_EEPROM_ADDR 32`),
   the three functions, the `EG`/`LG`/`XG` commands (two-char dispatch), and the
   `setup()` auto-load.
3. Produce: (a) a unified diff, (b) the full text of each new/modified function,
   (c) recompile via arduino-cli (`arduino-cli compile --fqbn arduino:avr:uno
   <sketch dir>`) — zero errors/warnings, report flash/RAM.
4. Save the modified sketch to its existing location.

## BENCH TEST PROCEDURE (after upload)

1. Upload, Serial Monitor 9600. First boot after this change: expect
   `EEPROM: no saved gains - using compile-time defaults` (magic 0xA6 not yet
   written) + the default config line.
2. Set some recognisable values: `k0.42`, `d1.5`, `b100`. Send `C`, note them.
3. Send `EG` → `GAINS SAVED TO EEPROM`.
4. Press reset. After the banner expect `EEPROM: calibration loaded` (if saved)
   AND `EEPROM: gains loaded` + `C` showing `kp=0.420 kd=1.500 baseSpeed=100`.
5. Send `XG` → `EEPROM GAINS CLEARED`. Press reset → `EEPROM: no saved gains`
   and the compile-time defaults are back (`kp=0.300 baseSpeed=90`).
6. Confirm `E`/`L`/`X` (calibration) still behave exactly as before, and that
   after a reset the robot still does not move until `g` + `y`.
