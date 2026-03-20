#ifndef DIVA_VAT_CONTROLLER_H
#define DIVA_VAT_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATE_IDLE = 0,
    STATE_HOME_M3_LEFT,
    STATE_HOME_M4_UP,
    STATE_READY,
    STATE_M2_ONE_REV,
    STATE_M3_TO_RIGHT,
    STATE_SPINDLE_RUN,
    STATE_M3_TO_LEFT,
    STATE_WAIT_M3_LEFT_SW,
    STATE_M4_TO_DOWN,
    STATE_CYCLE_DONE,
    STATE_FAULT
} MachineState;

typedef struct {
    bool m3_left_limit;
    bool m4_up_limit;
    bool start_cmd;
    bool stop_cmd;
    bool estop;
} MachineInputs;

typedef struct {
    MachineState state;
    uint32_t state_timer_ms;
    bool auto_run;
    bool spindle_on;
    bool m1_run;
    bool m3_homed;
    bool m4_homed;
} MachineContext;

void diva_machine_init(MachineContext *ctx);
void diva_machine_tick_1ms(MachineContext *ctx);
void diva_machine_process(MachineContext *ctx, const MachineInputs *in);

#endif
