#include "diva_vat_controller.h"

#define M2_ONE_REV_PULSES      6400U
#define M2_PULSE_RATE_HZ       38000U
#define SPINDLE_RUN_TIME_MS    400U
#define MOVE_TIMEOUT_MS        5000U
#define M3_RIGHT_TRAVEL_PULSES 12000U
#define M4_DOWN_TRAVEL_PULSES  3200U

static bool axis_start_fixed_move(uint8_t axis_id, bool dir_positive, uint32_t pulses);
static bool axis_start_run_to_switch(uint8_t axis_id, bool dir_positive);
static bool axis_motion_done(uint8_t axis_id);
static void axis_stop(uint8_t axis_id);
static void spindle_set(bool enable);
static void machine_enter_state(MachineContext *ctx, MachineState next);

void diva_machine_init(MachineContext *ctx)
{
    ctx->state = STATE_HOME_M3_LEFT;
    ctx->state_timer_ms = 0U;
    ctx->auto_run = false;
    ctx->spindle_on = false;
    ctx->m1_run = false;
    ctx->m3_homed = false;
    ctx->m4_homed = false;
}

void diva_machine_tick_1ms(MachineContext *ctx)
{
    if (ctx->state_timer_ms < UINT32_MAX) {
        ctx->state_timer_ms++;
    }
}

void diva_machine_process(MachineContext *ctx, const MachineInputs *in)
{
    if (in->estop) {
        axis_stop(2U);
        axis_stop(3U);
        axis_stop(4U);
        spindle_set(false);
        ctx->m1_run = false;
        machine_enter_state(ctx, STATE_FAULT);
        return;
    }

    if (in->stop_cmd) {
        ctx->auto_run = false;
    }

    switch (ctx->state) {
    case STATE_IDLE:
        machine_enter_state(ctx, STATE_HOME_M3_LEFT);
        break;

    case STATE_HOME_M3_LEFT:
        if (!ctx->m3_homed && ctx->state_timer_ms == 0U) {
            (void)axis_start_run_to_switch(3U, false);
        }
        if (in->m3_left_limit) {
            axis_stop(3U);
            ctx->m3_homed = true;
            machine_enter_state(ctx, STATE_HOME_M4_UP);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_HOME_M4_UP:
        if (!ctx->m4_homed && ctx->state_timer_ms == 0U) {
            (void)axis_start_run_to_switch(4U, false);
        }
        if (in->m4_up_limit) {
            axis_stop(4U);
            ctx->m4_homed = true;
            ctx->m1_run = true;
            machine_enter_state(ctx, STATE_READY);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_READY:
        if (in->start_cmd) {
            ctx->auto_run = true;
            (void)axis_start_fixed_move(2U, true, M2_ONE_REV_PULSES);
            machine_enter_state(ctx, STATE_M2_ONE_REV);
        }
        break;

    case STATE_M2_ONE_REV:
        if (axis_motion_done(2U)) {
            (void)axis_start_fixed_move(3U, true, M3_RIGHT_TRAVEL_PULSES);
            machine_enter_state(ctx, STATE_M3_TO_RIGHT);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_M3_TO_RIGHT:
        if (axis_motion_done(3U)) {
            spindle_set(true);
            ctx->spindle_on = true;
            machine_enter_state(ctx, STATE_SPINDLE_RUN);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_SPINDLE_RUN:
        if (ctx->state_timer_ms >= SPINDLE_RUN_TIME_MS) {
            spindle_set(false);
            ctx->spindle_on = false;
            (void)axis_start_run_to_switch(3U, false);
            machine_enter_state(ctx, STATE_M3_TO_LEFT);
        }
        break;

    case STATE_M3_TO_LEFT:
        if (in->m3_left_limit) {
            axis_stop(3U);
            (void)axis_start_fixed_move(4U, true, M4_DOWN_TRAVEL_PULSES);
            machine_enter_state(ctx, STATE_M4_TO_DOWN);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_WAIT_M3_LEFT_SW:
        if (in->m3_left_limit) {
            axis_stop(3U);
            (void)axis_start_fixed_move(4U, true, M4_DOWN_TRAVEL_PULSES);
            machine_enter_state(ctx, STATE_M4_TO_DOWN);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_M4_TO_DOWN:
        if (axis_motion_done(4U)) {
            machine_enter_state(ctx, STATE_CYCLE_DONE);
        } else if (ctx->state_timer_ms > MOVE_TIMEOUT_MS) {
            machine_enter_state(ctx, STATE_FAULT);
        }
        break;

    case STATE_CYCLE_DONE:
        if (ctx->auto_run) {
            (void)axis_start_fixed_move(2U, true, M2_ONE_REV_PULSES);
            machine_enter_state(ctx, STATE_M2_ONE_REV);
        } else {
            machine_enter_state(ctx, STATE_READY);
        }
        break;

    case STATE_FAULT:
    default:
        spindle_set(false);
        ctx->spindle_on = false;
        ctx->m1_run = false;
        break;
    }
}

static void machine_enter_state(MachineContext *ctx, MachineState next)
{
    ctx->state = next;
    ctx->state_timer_ms = 0U;
}

static bool axis_start_fixed_move(uint8_t axis_id, bool dir_positive, uint32_t pulses)
{
    (void)axis_id;
    (void)dir_positive;
    (void)pulses;
    return true;
}

static bool axis_start_run_to_switch(uint8_t axis_id, bool dir_positive)
{
    (void)axis_id;
    (void)dir_positive;
    return true;
}

static bool axis_motion_done(uint8_t axis_id)
{
    (void)axis_id;
    return false;
}

static void axis_stop(uint8_t axis_id)
{
    (void)axis_id;
}

static void spindle_set(bool enable)
{
    (void)enable;
}
