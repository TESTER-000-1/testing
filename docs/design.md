# Control design

## I/O map suggestion

### Outputs

- `M1_STEP`, `M1_DIR`, `M1_EN`
- `M2_STEP`, `M2_DIR`, `M2_EN`
- `M3_STEP`, `M3_DIR`, `M3_EN`
- `M4_STEP`, `M4_DIR`, `M4_EN`
- `SPINDLE_ON`

### Inputs

- `LS_M3_LEFT`
- `LS_M4_UP`
- `START_CMD`
- `STOP_CMD`
- `ESTOP`

## State machine

Suggested states:

1. `STATE_IDLE`
2. `STATE_HOME_M3_LEFT`
3. `STATE_HOME_M4_UP`
4. `STATE_READY`
5. `STATE_M2_ONE_REV`
6. `STATE_M3_TO_RIGHT`
7. `STATE_SPINDLE_RUN`
8. `STATE_M3_TO_LEFT`
9. `STATE_WAIT_M3_LEFT_SW`
10. `STATE_M4_TO_DOWN`
11. `STATE_CYCLE_DONE`
12. `STATE_FAULT`

## State transitions

### Homing

- On power-up, go to `STATE_HOME_M3_LEFT`.
- Drive M3 left until `LS_M3_LEFT = ON`.
- Then go to `STATE_HOME_M4_UP`.
- Drive M4 up until `LS_M4_UP = ON`.
- Then go to `STATE_READY`.

### Automatic cycle

- `STATE_READY` -> wait for `START_CMD`.
- `STATE_M2_ONE_REV` -> output exactly 6400 pulses.
- When finished -> `STATE_M3_TO_RIGHT`.
- When right travel target is finished -> `STATE_SPINDLE_RUN`.
- After 400 ms spindle ON time -> `STATE_M3_TO_LEFT`.
- While returning left, either:
  - stop at left sensor directly, or
  - switch to `STATE_WAIT_M3_LEFT_SW` if a slow approach is required.
- After left sensor -> `STATE_M4_TO_DOWN`.
- When M4 downward target finishes -> `STATE_CYCLE_DONE`.
- `STATE_CYCLE_DONE` immediately restarts from `STATE_M2_ONE_REV` if auto-run remains enabled.

## Safety recommendations

- Add a timeout for each motion state.
- If a limit switch is not reached in time, enter `STATE_FAULT`.
- Spindle and all step outputs should stop on `ESTOP`.
- Debounce mechanical limit switches in software or hardware.
- Use opto-isolated inputs if the machine is noisy.

## Practical notes

- `M2`: fixed move length = 6400 pulses.
- `M3`: if right end has no sensor, use a known pulse count for right travel and sensor for left re-home.
- `M4`: if only the upper sensor exists, track the down travel by pulse count and re-home upward at next reset.
- `M1`: start once after homing and keep running continuously unless stop/fault occurs.
