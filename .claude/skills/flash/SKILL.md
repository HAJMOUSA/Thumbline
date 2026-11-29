---
name: flash
description: Build ThumpLine and flash it to the board in one go. Use when asked to flash, program the board, or build-and-flash.
---

# Flash

Build the project, then program the MSPM0 through the LaunchPad's XDS110 and verify. Run every step; each ends on its done-condition.

1. **Free the probe.** Call `getDebugSessions` (ccs-debug MCP). For any session listed, call `terminate`; DSLite cannot open the probe while CCS holds it. Done when the list is empty.
2. **Build.** Call `buildProject` (ccs-project MCP) with `projectName: "ThumpLine"`. Done when `success` is true and no `errors` entry has severity `ERROR`. Three warnings are standing and expected: compiler version substitution, SysConfig version substitution, and the PA23/VREF resource conflict. On a failed build, stop and report the errors, leaving the board on its previous image.
3. **Flash.** From the project root run `bash .claude/skills/flash/flash.sh`. Done when it prints `FLASH OK`. On `FLASH FAILED`, report the tail it printed; the usual causes are board power off, the J101 SWD jumpers still fitted, or a CCS window holding the probe.
4. **Report** the loaded size (`PT_LOAD` line) and the verification line, and tell the user to press reset or power-cycle if the firmware does not start on its own.

## Board notes

- The target config is `targetConfigs/MSPM0G3105.ccxml`, while the fitted chip is an MSPM0G3107. Flashing works across the two; changing the device belongs to a separate migration task.
- After a good flash with no light on the sensor, the green LED fades in and out (~1.5 s) once every 5 s.
