// Copyright 2019 - 2022 Mitch Lustig
// Copyright 2022 Benjamin Vedder <benjamin@vedder.se>
// Copyright 2024 Lukas Hrazky
//
// This file is part of the Refloat VESC package.
//
// Refloat VESC package is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by the
// Free Software Foundation, either version 3 of the License, or (at your
// option) any later version.
//
// Refloat VESC package is distributed in the hope that it will be useful, but
// WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
// or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along with
// this program. If not, see <http://www.gnu.org/licenses/>.

#include "balance_filter.h"

#include "vesc_c_if.h"

#include "atr.h"
#include "bms.h"
#include "booster.h"
#include "brake_tilt.h"
#include "charging.h"
#include "data.h"
#include "data_recorder.h"
#include "footpad_sensor.h"
#include "haptic_feedback.h"
#include "imu.h"
#include "lcm.h"
#include "leds.h"
#include "lib/utils.h"
#include "motor_control.h"
#include "motor_data.h"
#include "pid.h"
#include "remote.h"
#include "rt_data.h"
#include "state.h"
#include "time.h"
#include "torque_tilt.h"
#include "turn_tilt.h"

#include "conf/buffer.h"
#include "conf/conf_general.h"
#include "conf/confparser.h"
#include "conf/confxml.h"
#include "conf/datatypes.h"

#include "konami.h"
#include "latency_tracker.h"

#include <math.h>
#include <string.h>

HEADER

#define MAIN_THREAD_FREQ 500

typedef enum {
    BEEP_NONE = 0,
    BEEP_LV = 1,
    BEEP_HV = 2,
    BEEP_TEMPFET = 3,
    BEEP_TEMPMOT = 4,
    BEEP_CURRENT = 5,
    BEEP_DUTY = 6,
    BEEP_SENSORS = 7,
    BEEP_LOWBATT = 8,
    BEEP_IDLE = 9,
    BEEP_ERROR = 10,
    BEEP_SPEED = 11,
    BEEP_TEMP_CELL_UNDER = 12,
    BEEP_TEMP_CELL_OVER = 13,
    BEEP_CELL_LV = 14,
    BEEP_CELL_HV = 15,
    BEEP_CELL_BALANCE = 16,
    BEEP_BMS_CONNECTION = 17,
    BEEP_BMS_TEMP_OVER = 18,
    BEEP_FW_FAULT = 19
} BeepReason;

static const FootpadSensorState flywheel_konami_sequence[] = {
    FS_LEFT, FS_NONE, FS_RIGHT, FS_NONE, FS_LEFT, FS_NONE, FS_RIGHT, FS_NONE
};

static const FootpadSensorState headlights_on_konami_sequence[] = {
    FS_LEFT, FS_NONE, FS_LEFT, FS_NONE, FS_RIGHT
};

static const FootpadSensorState headlights_off_konami_sequence[] = {
    FS_RIGHT, FS_NONE, FS_RIGHT, FS_NONE, FS_LEFT
};

static void flywheel_stop(Data *d);
static void cmd_flywheel_toggle(Data *d, unsigned char *cfg, int len);

const VESC_PIN beeper_pin = VESC_PIN_PPM;

#define EXT_BEEPER_ON() VESC_IF->io_write(beeper_pin, 1)
#define EXT_BEEPER_OFF() VESC_IF->io_write(beeper_pin, 0)

void beeper_init() {
    VESC_IF->io_set_mode(beeper_pin, VESC_PIN_MODE_OUTPUT);
    VESC_IF->io_write(beeper_pin, 0);
}

void beeper_update(Data *d) {
    if (d->beeper_enabled && (d->beep_num_left > 0)) {
        if (timer_older(&d->time, d->beeper_timer, d->beep_duration)) {
            timer_refresh(&d->time, &d->beeper_timer);
            d->beep_num_left--;
            if (d->beep_num_left & 0x1) {
                EXT_BEEPER_ON();
            } else {
                EXT_BEEPER_OFF();
            }
        }
    }
}

void beep_alert(Data *d, int num_beeps, bool longbeep) {
    if (!d->beeper_enabled) {
        return;
    }
    if (d->beep_num_left == 0) {
        d->beep_num_left = num_beeps * 2 + 1;
        d->beep_duration = longbeep ? 0.25f : 0.05f;
        timer_refresh(&d->time, &d->beeper_timer);
    }
}

void beep_off(Data *d, bool force) {
    // don't mess with the beeper if we're in the process of doing a multi-beep
    if (force || (d->beep_num_left == 0)) {
        EXT_BEEPER_OFF();
    }
}

void beep_on(Data *d, bool force) {
    if (!d->beeper_enabled) {
        return;
    }
    // don't mess with the beeper if we're in the process of doing a multi-beep
    if (force || (d->beep_num_left == 0)) {
        EXT_BEEPER_ON();
    }
}

// Reconfigures all components dependent on the main loop frequency.
static void main_freq_update_reconfigure(float frequency) {
    Data *d = (Data *) ARG;

    motor_data_configure(&d->motor, d->float_conf.atr_filter, frequency);

    torque_tilt_configure(&d->torque_tilt, &d->float_conf, frequency);
    atr_configure(&d->atr, &d->float_conf, frequency);
    brake_tilt_configure(&d->brake_tilt, &d->float_conf, frequency);
    turn_tilt_configure(&d->turn_tilt, &d->float_conf, frequency);
    remote_configure(&d->remote, &d->float_conf, frequency);

    reverse_stop_configure(&d->reverse_stop, frequency);
}

// Reconfigures all components dependent on the IMU loop frequency.
static void imu_freq_update_reconfigure(float frequency) {
    Data *d = (Data *) ARG;

    balance_filter_configure(&d->balance_filter, &d->float_conf, frequency);
    motor_control_configure(&d->motor_control, &d->float_conf, frequency);
    pid_configure(&d->pid, frequency);
    booster_configure(&d->booster, frequency);
    ema_configure(&d->balance_current, 25.0f, frequency);

    data_recorder_set_sample_rate(&d->data_record, frequency);
}

static void reconfigure(Data *d) {
    main_freq_update_reconfigure(d->main_freq_tracker.filter_frequency);
    imu_freq_update_reconfigure(d->imu_freq_tracker.filter_frequency);

    haptic_feedback_configure(&d->haptic_feedback, &d->float_conf);
    alert_tracker_configure(&d->alert_tracker, &d->float_conf);

    leds_configure(&d->leds, &d->float_conf.leds);

    d->startup_pitch_trickmargin = d->float_conf.startup_dirtylandings_enabled ? 10 : 0;
    d->tiltback_variable =
        d->float_conf.tiltback_variable / 1000 * sign(d->float_conf.tiltback_variable_max);
    // TODO handle division by zero
    d->tiltback_variable_max_erpm =
        fabsf(d->float_conf.tiltback_variable_max / d->tiltback_variable);

    time_refresh_idle(&d->time);
}

static void configure(Data *d) {
    state_set_disabled(&d->state, d->float_conf.disabled);

    d->main_loop_ticks = SYSTEM_TICK_RATE_HZ / MAIN_THREAD_FREQ;

    // Backwards compatibility hack:
    // If mahony kp from the firmware internal filter is higher than 1, it's
    // the old setup with it being the main balancing filter. In that case, set
    // the kp and acc confidence decay to hardcoded defaults of the former true
    // pitch filter, to preserve the behavior of the old setup in the new one.
    if (VESC_IF->get_cfg_float(CFG_PARAM_IMU_mahony_kp) > 1) {
        VESC_IF->set_cfg_float(CFG_PARAM_IMU_mahony_kp, 0.2);
        VESC_IF->set_cfg_float(CFG_PARAM_IMU_mahony_ki, 0);
        VESC_IF->set_cfg_float(CFG_PARAM_IMU_accel_confidence_decay, 0.1);
    }

    // Speed above which to warn users about an impending full switch fault
    d->switch_warn_beep_erpm = d->float_conf.is_footbeep_enabled ? 2000 : 100000;

    d->beeper_enabled = d->float_conf.is_beeper_enabled;

    reconfigure(d);

    lcm_configure(&d->lcm, &d->leds);

    if (d->state.state == STATE_DISABLED) {
        beep_alert(d, 3, false);
    } else if (d->state.state != STATE_STARTUP) {
        beep_alert(d, 1, false);
    }
}

static void leds_headlights_switch(Leds *leds, LcmData *lcm, bool headlights_on) {
    leds_set_headlights_enabled(leds, headlights_on);
    lcm_configure(lcm, leds);
}

static void reset_runtime_vars(Data *d) {
    motor_data_reset(&d->motor);
    pid_reset(&d->pid);

    torque_tilt_reset(&d->torque_tilt);
    atr_reset(&d->atr);
    brake_tilt_reset(&d->brake_tilt);
    turn_tilt_reset(&d->turn_tilt);
    remote_reset(&d->remote, &d->time);
    booster_reset(&d->booster);
    reverse_stop_reset(&d->reverse_stop, d->motor.distance);

    ema_reset(&d->balance_current, 0.0f);

    // Set values for startup
    d->setpoint = d->imu.balance_pitch;
    d->setpoint_target_interpolated = d->imu.balance_pitch;
    d->setpoint_target = 0;
    d->noseangling_interpolated = 0;
    d->traction_control = false;
    d->softstart_pid_limit = 0;
    d->startup_pitch_tolerance = d->float_conf.startup_pitch_tolerance;
}

static void engage(Data *d) {
    reset_runtime_vars(d);
    motor_control_play_click(&d->motor_control);

    state_engage(&d->state);
    timer_refresh(&d->time, &d->time.engage_timer);
    timer_refresh(&d->time, &d->fault_switch_timer);
    timer_refresh(&d->time, &d->fault_switch_half_timer);
    data_recorder_trigger(&d->data_record, true);
}

static float get_setpoint_adjustment_speed(Data *d) {
    switch (d->state.sat) {
    case (SAT_NONE):
        return d->float_conf.tiltback_return_speed;
    case (SAT_CENTERING):
        return d->float_conf.startup_speed;
    case (SAT_REVERSESTOP):
        return 100.0f;
    case (SAT_PB_SPEED):
    case (SAT_PB_DUTY):
        return d->float_conf.tiltback_duty_speed;
    case (SAT_PB_HIGH_VOLTAGE):
    case (SAT_PB_TEMPERATURE):
    case (SAT_PB_ERROR):
        return d->float_conf.tiltback_hv_speed;
    case (SAT_PB_LOW_VOLTAGE):
        return d->float_conf.tiltback_lv_speed;
    }

    return 0;
}

bool can_engage(const Data *d) {
    if (d->state.charging) {
        return false;
    }

    if (!imu_data_settled(&d->imu, &d->time)) {
        return false;
    }

    if (d->footpad.state == FS_BOTH) {
        return true;
    }

    if (d->footpad.state == FS_LEFT || d->footpad.state == FS_RIGHT) {
        // When simple start is enabled:
        // 2 seconds after stopping we allow starting with a single sensor (e.g. for jump starts)
        // Then up to 1 second after engaging only a single sensor is required even at low speed
        bool is_simple_start = d->float_conf.startup_simplestart_enabled &&
            (time_elapsed(&d->time, disengage, 2) || !time_elapsed(&d->time, engage, 1));

        if (d->float_conf.fault_is_dual_switch || is_simple_start) {
            return true;
        }
    }

    // Keep the board engaged in flywheel mode
    if (d->state.mode == MODE_FLYWHEEL) {
        return true;
    }

    return false;
}

// Fault checking order does not really matter. From a UX perspective, switch should be before
// angle.
static bool check_faults(Data *d) {
    // Aggressive reverse stop in case the board runs off when upside down
    if (d->state.darkride) {
        if (d->motor.erpm > 1000) {
            // erpms are also reversed when upside down!
            if (timer_older(&d->time, d->fault_switch_timer, 0.1) || d->motor.erpm > 2000 ||
                (d->state.wheelslip && timer_older(&d->time, d->upside_down_fault_timer, 1) &&
                 timer_older(&d->time, d->fault_switch_timer, 0.03))) {

                // Trigger Reverse Stop when board is going reverse and
                // going > 2mph for more than 100ms
                // going > 4mph
                // detecting wheelslip (aka excorcist wiggle) after the first second
                state_stop(&d->state, STOP_REVERSE_STOP);
                return true;
            }
        } else {
            timer_refresh(&d->time, &d->fault_switch_timer);
            if (d->motor.erpm > 300) {
                // erpms are also reversed when upside down!
                if (timer_older(&d->time, d->fault_angle_roll_timer, 0.5)) {
                    state_stop(&d->state, STOP_REVERSE_STOP);
                    return true;
                }
            } else {
                timer_refresh(&d->time, &d->fault_angle_roll_timer);
            }
        }
        if (can_engage(d)) {
            // allow turning it off by engaging foot sensors
            state_stop(&d->state, STOP_SWITCH_HALF);
            return true;
        }
    } else {
        bool disable_switch_faults = d->float_conf.fault_moving_fault_disabled &&
            // Rolling forward (not backwards!)
            d->motor.erpm > (d->float_conf.fault_adc_half_erpm * 2) &&
            // Not tipped over
            fabsf(d->imu.roll) < 40;

        // Check switch
        // Switch fully open
        if (d->footpad.state == FS_NONE && d->state.mode != MODE_FLYWHEEL) {
            if (!disable_switch_faults) {
                if (timer_older_ms(
                        &d->time, d->fault_switch_timer, d->float_conf.fault_delay_switch_full
                    )) {
                    state_stop(&d->state, STOP_SWITCH_FULL);
                    return true;
                }
                // low speed (below 6 x half-fault threshold speed):
                else if (
                    (d->motor.abs_erpm < d->float_conf.fault_adc_half_erpm * 6) &&
                    timer_older_ms(
                        &d->time, d->fault_switch_timer, d->float_conf.fault_delay_switch_half
                    )
                ) {
                    state_stop(&d->state, STOP_SWITCH_FULL);
                    return true;
                }
            }

            if (d->float_conf.enable_quickstop && d->motor.abs_erpm < 200 &&
                fabsf(d->imu.pitch) > 14 && fabsf(d->remote.setpoint.value) < 30 &&
                sign(d->imu.pitch) == d->motor.erpm_sign) {
                state_stop(&d->state, STOP_QUICKSTOP);
                return true;
            }
        } else {
            timer_refresh(&d->time, &d->fault_switch_timer);
        }

        if (d->state.sat == SAT_REVERSESTOP) {
            // ignore delays if sensor is completely disengaged while reversing
            if (d->footpad.state == FS_NONE) {
                state_stop(&d->state, STOP_SWITCH_FULL);
                return true;
            }

            if (reverse_stop_stop(&d->reverse_stop, &d->time)) {
                state_stop(&d->state, STOP_REVERSE_STOP);
                return true;
            }
        }

        // Switch partially open and stopped
        if (!d->float_conf.fault_is_dual_switch) {
            if (!can_engage(d) && d->motor.abs_erpm < d->float_conf.fault_adc_half_erpm) {
                if (timer_older_ms(
                        &d->time, d->fault_switch_half_timer, d->float_conf.fault_delay_switch_half
                    )) {
                    state_stop(&d->state, STOP_SWITCH_HALF);
                    return true;
                }
            } else {
                timer_refresh(&d->time, &d->fault_switch_half_timer);
            }
        }

        // Check roll angle
        if (fabsf(d->imu.roll) > d->float_conf.fault_roll) {
            if (timer_older_ms(
                    &d->time, d->fault_angle_roll_timer, d->float_conf.fault_delay_roll
                )) {
                state_stop(&d->state, STOP_ROLL);
                return true;
            }
        } else {
            timer_refresh(&d->time, &d->fault_angle_roll_timer);

            if (d->float_conf.fault_darkride_enabled) {
                if (fabsf(d->imu.roll) > 100 && fabsf(d->imu.roll) < 135) {
                    state_stop(&d->state, STOP_ROLL);
                    return true;
                }
            }
        }

        if (d->state.mode == MODE_FLYWHEEL && d->footpad.state != FS_NONE) {
            state_flywheel_off(&d->state);
            d->flywheel_abort = true;
            return true;
        }
    }

    // Check pitch angle
    if (fabsf(d->imu.pitch) > d->float_conf.fault_pitch && fabsf(d->remote.setpoint.value) < 30) {
        if (timer_older_ms(&d->time, d->fault_angle_pitch_timer, d->float_conf.fault_delay_pitch)) {
            state_stop(&d->state, STOP_PITCH);
            return true;
        }
    } else {
        timer_refresh(&d->time, &d->fault_angle_pitch_timer);
    }

    return false;
}

static void calculate_setpoint_target(Data *d) {
    if (d->motor.batt_voltage < d->motor.hv_threshold &&
        !bms_is_fault(&d->bms, BMSF_CELL_OVER_VOLTAGE)) {
        timer_refresh(&d->time, &d->tb_highvoltage_timer);
    }

    if (d->state.sat == SAT_CENTERING) {
        if (d->setpoint_target_interpolated == d->setpoint_target) {
            d->state.sat = SAT_NONE;
        }
    } else if (d->state.sat == SAT_REVERSESTOP) {
        if (reverse_stop_active(&d->reverse_stop)) {
            d->setpoint_target = reverse_stop_setpoint(&d->reverse_stop);
        } else {
            d->state.sat = SAT_NONE;
        }
    } else if (
        d->float_conf.fault_reversestop_enabled && reverse_stop_active(&d->reverse_stop) &&
        !d->state.darkride
    ) {
        d->setpoint_target = reverse_stop_setpoint(&d->reverse_stop);
        d->state.sat = SAT_REVERSESTOP;
    } else if (
        d->state.mode != MODE_FLYWHEEL &&
        // not normal, either wheelslip or wheel getting stuck
        fabsf(d->motor.acceleration.value) > 10000 &&
        sign(d->motor.acceleration.value) == d->motor.erpm_sign &&
        d->motor.duty_cycle.value > 0.3 &&
        // acceleration can jump a lot at very low speeds
        d->motor.abs_erpm > 2000
    ) {
        d->state.wheelslip = true;
        d->state.sat = SAT_NONE;
        timer_refresh(&d->time, &d->wheelslip_timer);
        if (d->state.darkride) {
            d->traction_control = true;
        }
    } else if (d->state.wheelslip) {
        if (fabsf(d->motor.acceleration.value) < 7000) {
            // acceleration is slowing down, traction control seems to have worked
            d->traction_control = false;
        }
        // Remain in wheelslip state for a bit to avoid any overreactions
        if (d->motor.duty_cycle.value > d->motor.duty_max_with_margin) {
            timer_refresh(&d->time, &d->wheelslip_timer);
        } else if (timer_older(&d->time, d->wheelslip_timer, 0.2)) {
            if (d->motor.duty_raw < 0.85) {
                d->traction_control = false;
                d->state.wheelslip = false;
            }
        }
    } else if (d->motor.duty_cycle.value > d->float_conf.tiltback_duty) {
        if (d->motor.erpm > 0) {
            d->setpoint_target = d->float_conf.tiltback_duty_angle;
        } else {
            d->setpoint_target = -d->float_conf.tiltback_duty_angle;
        }

        // FLYWHEEL relies on the duty pushback mechanism, but we don't
        // want to show the pushback alert.
        //
        // TODO: Move FLYWHEEL checks out of this function and instead
        // implement a custom simple control loop for it, which won't need most
        // of the normal balancing features.
        if (d->state.mode != MODE_FLYWHEEL) {
            d->state.sat = SAT_PB_DUTY;
        }
    } else if (
        d->motor.duty_cycle.value > 0.05 &&
        (d->motor.batt_voltage > d->motor.hv_threshold ||
         bms_is_fault(&d->bms, BMSF_CELL_OVER_VOLTAGE))
    ) {
        if (bms_is_fault(&d->bms, BMSF_CELL_OVER_VOLTAGE)) {
            d->beep_reason = BEEP_CELL_HV;
        } else {
            d->beep_reason = BEEP_HV;
        }
        beep_alert(d, 3, false);
        if (timer_older(&d->time, d->tb_highvoltage_timer, 0.5) ||
            d->motor.batt_voltage > d->motor.hv_threshold + 1 ||
            bms_is_fault(&d->bms, BMSF_CELL_OVER_VOLTAGE)) {
            // 500ms have passed or voltage is another volt higher, time for some tiltback
            if (d->motor.erpm > 0) {
                d->setpoint_target = d->float_conf.tiltback_hv_angle;
            } else {
                d->setpoint_target = -d->float_conf.tiltback_hv_angle;
            }

            d->state.sat = SAT_PB_HIGH_VOLTAGE;
        } else {
            // The rider has 500ms to react to the triple-beep, or maybe it was just a short spike
            d->state.sat = SAT_NONE;
        }
    } else if (bms_is_fault(&d->bms, BMSF_CONNECTION)) {
        beep_alert(d, 3, true);
        d->beep_reason = BEEP_BMS_CONNECTION;

        if (d->motor.erpm > 0) {
            d->setpoint_target = d->float_conf.tiltback_hv_angle;
        } else {
            d->setpoint_target = -d->float_conf.tiltback_hv_angle;
        }
        d->state.sat = SAT_PB_ERROR;
    } else if (d->motor.mosfet_temp > d->motor.mosfet_temp_max) {
        // Use the angle from Low-Voltage tiltback, but slower speed from High-Voltage tiltback
        beep_alert(d, 3, true);
        d->beep_reason = BEEP_TEMPFET;
        if (d->motor.mosfet_temp > d->motor.mosfet_temp_max + 1) {
            if (d->motor.erpm > 0) {
                d->setpoint_target = d->float_conf.tiltback_lv_angle;
            } else {
                d->setpoint_target = -d->float_conf.tiltback_lv_angle;
            }
            d->state.sat = SAT_PB_TEMPERATURE;
        } else {
            // The rider has 1 degree Celsius left before we start tilting back
            d->state.sat = SAT_NONE;
        }
    } else if (d->motor.motor_temp > d->motor.motor_temp_max) {
        // Use the angle from Low-Voltage tiltback, but slower speed from High-Voltage tiltback
        beep_alert(d, 3, true);
        d->beep_reason = BEEP_TEMPMOT;
        if (d->motor.motor_temp > d->motor.motor_temp_max + 1) {
            if (d->motor.erpm > 0) {
                d->setpoint_target = d->float_conf.tiltback_lv_angle;
            } else {
                d->setpoint_target = -d->float_conf.tiltback_lv_angle;
            }
            d->state.sat = SAT_PB_TEMPERATURE;
        } else {
            // The rider has 1 degree Celsius left before we start tilting back
            d->state.sat = SAT_NONE;
        }
    } else if (
        bms_is_fault(&d->bms, BMSF_CELL_OVER_TEMP) || bms_is_fault(&d->bms, BMSF_CELL_UNDER_TEMP) ||
        bms_is_fault(&d->bms, BMSF_OVER_TEMP)
    ) {
        // Use the angle from Low-Voltage tiltback, but slower speed from High-Voltage tiltback
        beep_alert(d, 3, true);
        if (bms_is_fault(&d->bms, BMSF_CELL_OVER_TEMP)) {
            d->beep_reason = BEEP_TEMP_CELL_OVER;
        } else if (bms_is_fault(&d->bms, BMSF_CELL_UNDER_TEMP)) {
            d->beep_reason = BEEP_TEMP_CELL_UNDER;
        } else {
            d->beep_reason = BEEP_BMS_TEMP_OVER;
        }
        if (d->motor.erpm > 0) {
            d->setpoint_target = d->float_conf.tiltback_lv_angle;
        } else {
            d->setpoint_target = -d->float_conf.tiltback_lv_angle;
        }
        d->state.sat = SAT_PB_TEMPERATURE;
    } else if (
        d->motor.duty_cycle.value > 0.05 &&
        (d->motor.batt_voltage < d->motor.lv_threshold ||
         bms_is_fault(&d->bms, BMSF_CELL_UNDER_VOLTAGE))
    ) {
        beep_alert(d, 3, false);
        if (bms_is_fault(&d->bms, BMSF_CELL_UNDER_VOLTAGE)) {
            d->beep_reason = BEEP_CELL_LV;
        } else {
            d->beep_reason = BEEP_LV;
        }
        float abs_motor_current = fabsf(d->motor.dir_current);
        float vdelta = d->motor.lv_threshold - d->motor.batt_voltage;
        float ratio = vdelta * 20 / abs_motor_current;
        // When to do LV tiltback:
        // a) we're 2V below lv threshold
        // b) motor current is small (we cannot assume vsag)
        // c) we have more than 20A per Volt of difference (we tolerate some amount of vsag)
        if ((vdelta > 2) || (abs_motor_current < 5) || (ratio > 1) ||
            bms_is_fault(&d->bms, BMSF_CELL_UNDER_VOLTAGE)) {
            if (d->motor.erpm > 0) {
                d->setpoint_target = d->float_conf.tiltback_lv_angle;
            } else {
                d->setpoint_target = -d->float_conf.tiltback_lv_angle;
            }

            d->state.sat = SAT_PB_LOW_VOLTAGE;
        } else {
            d->state.sat = SAT_NONE;
            d->setpoint_target = 0;
        }
    } else if (
        d->float_conf.tiltback_speed > 0.0 && fabsf(d->motor.speed) > d->float_conf.tiltback_speed
    ) {
        if (d->motor.speed > 0) {
            d->setpoint_target = d->float_conf.tiltback_duty_angle;
        } else {
            d->setpoint_target = -d->float_conf.tiltback_duty_angle;
        }
        d->beep_reason = BEEP_SPEED;
        d->state.sat = SAT_PB_SPEED;
    } else {
        // Normal running
        d->state.sat = SAT_NONE;
        d->setpoint_target = 0;
    }

    if (d->state.wheelslip && d->motor.duty_cycle.value > d->motor.duty_max_with_margin) {
        d->setpoint_target = 0;
    }
    if (d->state.darkride) {
        if (!d->is_upside_down_started) {
            // right after flipping when first engaging dark ride we add a 1 second grace period
            // before aggressively checking for board wiggle (based on acceleration)
            d->is_upside_down_started = true;
            timer_refresh(&d->time, &d->upside_down_fault_timer);
        }
    }

    if (d->state.mode != MODE_FLYWHEEL) {
        if (d->state.sat == SAT_PB_DUTY) {
            if (d->float_conf.is_dutybeep_enabled || (d->float_conf.tiltback_duty_angle == 0)) {
                beep_on(d, true);
                d->beep_reason = BEEP_DUTY;
                d->duty_beeping = true;
            }
        } else {
            if (d->duty_beeping) {
                beep_off(d, false);
            }
        }
    }
}

static void apply_noseangling(Data *d, float dt) {
    // Variable Tiltback: looks at ERPM from the reference point of the set minimum ERPM
    float variable_erpm = clampf(
        d->motor.abs_erpm - d->float_conf.tiltback_variable_erpm, 0, d->tiltback_variable_max_erpm
    );
    float noseangling_target = d->tiltback_variable * variable_erpm * d->motor.erpm_sign;

    if (d->motor.abs_erpm > d->float_conf.tiltback_constant_erpm) {
        noseangling_target += d->float_conf.tiltback_constant * d->motor.erpm_sign;
    }

    rate_limitf(
        &d->noseangling_interpolated, noseangling_target, d->float_conf.noseangling_speed * dt
    );
}

static void pid_control(Data *d, float dt) {
    pid_update(&d->pid, d->setpoint, &d->motor, &d->imu, &d->float_conf, dt);

    float booster_proportional = d->setpoint - d->brake_tilt.setpoint.value - d->imu.pitch;
    booster_update(&d->booster, &d->motor, &d->float_conf, booster_proportional);

    // Rate P and Booster are pitch-based (as opposed to balance pitch based)
    // They require to be filtered in, otherwise they'd cause a jerk
    float pitch_based =
        motor_data_torque_to_current(&d->motor, d->pid.rate_p + d->booster.torque.value);
    if (d->softstart_pid_limit < d->motor.current_max) {
        pitch_based = fminf(fabs(pitch_based), d->softstart_pid_limit) * sign(pitch_based);
        d->softstart_pid_limit += 100.0f * dt;
    }

    float new_current = motor_data_torque_to_current(&d->motor, d->pid.p + d->pid.i) + pitch_based;
    float current_limit;
    if (d->state.mode == MODE_HANDTEST) {
        current_limit = 7;
    } else if (d->state.mode == MODE_FLYWHEEL) {
        current_limit = 40;
    } else {
        current_limit = d->motor.braking ? d->motor.current_min : d->motor.current_max;
    }
    if (fabsf(new_current) > current_limit) {
        new_current = sign(new_current) * current_limit;
    }

    if (d->state.darkride) {
        new_current = -new_current;
    }

    if (d->traction_control) {
        // freewheel while traction loss is detected
        ema_reset(&d->balance_current, 0.0f);
    } else {
        ema_update(&d->balance_current, new_current);
    }

    motor_control_request_current(&d->motor_control, d->balance_current.value);
}

static void imu_ref_callback(float *acc, float *gyro, float *mag, float dt) {
    unused(mag);
    Data *d = (Data *) ARG;

    latency_tracker_update(&d->imu_latency_tracker, dt);

    time_t time = vesc_system_time_ticks();

    balance_filter_update(&d->balance_filter, gyro, acc, dt);

    frequency_tracker_update(&d->imu_freq_tracker, dt);

    imu_update(&d->imu, &d->balance_filter, &d->state, &d->time);

    if (d->state.state == STATE_RUNNING) {
        pid_control(d, dt);
    }

    if (d->state.state == STATE_READY) {
        // returned torque is NAN if no control move is going on, meaning no current reqested
        float move_torque = remote_get_move_torque(&d->remote, d->motor.speed, dt);
        motor_control_request_current(
            &d->motor_control, motor_data_torque_to_current(&d->motor, move_torque)
        );
    }

    motor_control_apply(
        &d->motor_control, d->motor.abs_erpm_smooth.value, d->state.state, &d->time
    );

    data_recorder_sample(&d->data_record, d, time);
}

static void refloat_thd(void *arg) {
    Data *d = (Data *) arg;

    uint32_t sleep_ticks = d->main_loop_ticks;

    uint32_t loop_timer = VESC_IF->timer_time_now();
    float dt = 0.0f;

    while (!VESC_IF->should_terminate()) {
        // sleep first to have a correct dt on the first iteration
        VESC_IF->sleep_us(sleep_ticks * 1000000 / SYSTEM_TICK_RATE_HZ);

        dt = VESC_IF->timer_seconds_elapsed_since(loop_timer);
        loop_timer = VESC_IF->timer_time_now();

        frequency_tracker_update(&d->main_freq_tracker, dt);

        time_update(&d->time, d->state.state);

        beeper_update(d);

        charging_timeout(&d->charging, &d->state);

        // Darkride:
        if (d->float_conf.fault_darkride_enabled) {
            float abs_roll = fabsf(d->imu.roll);
            if (d->state.darkride) {
                if (abs_roll < 120) {
                    d->state.darkride = false;
                }
            } else if (d->enable_upside_down) {
                if (abs_roll > 150) {
                    d->state.darkride = true;
                    d->is_upside_down_started = false;
                }
            }
        }

        motor_data_update(&d->motor, dt);

        remote_input(&d->remote, &d->time, &d->float_conf);

        turn_tilt_aggregate(&d->turn_tilt, &d->imu, dt);

        footpad_sensor_update(&d->footpad, &d->float_conf);

        if (d->footpad.state == FS_NONE && d->state.state == STATE_RUNNING &&
            d->state.mode != MODE_FLYWHEEL && d->motor.abs_erpm > d->switch_warn_beep_erpm) {
            // If we're at riding speed and the switch is off => ALERT the user
            // set force=true since this could indicate an imminent shutdown/nosedive
            beep_on(d, true);
            d->beep_reason = BEEP_SENSORS;
        } else {
            // if the switch comes back on we stop beeping
            beep_off(d, false);
        }

        haptic_feedback_update(
            &d->haptic_feedback,
            &d->motor_control,
            &d->state,
            &d->motor,
            &d->alert_tracker,
            &d->time
        );

        bms_update(&d->bms, &d->float_conf.bms, &d->time);

        motor_data_evaluate_alerts(&d->motor, &d->alert_tracker, &d->time);

        if (imu_check_timeout(&d->imu, &d->time)) {
            if (d->state.state == STATE_RUNNING) {
                state_stop(&d->state, STOP_IMU_TIMEOUT);
                data_recorder_trigger(&d->data_record, false);
            }
            // The IMU callback which normally applies motor control is dead,
            // apply it from here. When the callback resumes, both threads may
            // call this concurrently for up to one loop tick (benign).
            motor_control_apply(
                &d->motor_control, d->motor.abs_erpm_smooth.value, d->state.state, &d->time
            );
            alert_tracker_add(&d->alert_tracker, &d->time, ALERT_IMU_TIMEOUT, 0);
        }

        alert_tracker_finalize(&d->alert_tracker, &d->time);
        if (alert_tracker_is_alert_active(&d->alert_tracker, ALERT_FW_FAULT)) {
            d->beep_reason = BEEP_FW_FAULT;
        } else if (alert_tracker_is_alert_active(&d->alert_tracker, ALERT_IMU_TIMEOUT)) {
            d->beep_reason = BEEP_ERROR;
        }

        // Control Loop State Logic
        switch (d->state.state) {
        case (STATE_STARTUP):
            if (VESC_IF->imu_startup_done()) {
                reset_runtime_vars(d);
                // set state to READY so we need to meet start conditions to start
                d->state.state = STATE_READY;

                // if within 5V of LV tiltback threshold, issue 1 beep for each volt below that
                float threshold = d->motor.lv_threshold + 5;
                if (d->motor.batt_voltage < threshold) {
                    int beeps = (int) fminf(6, threshold - d->motor.batt_voltage);
                    beep_alert(d, beeps + 1, true);
                    d->beep_reason = BEEP_LOWBATT;
                } else {
                    // Let the rider know that the board is ready (one long beep)
                    beep_alert(d, 1, true);
                }
            }
            break;

        case (STATE_RUNNING):
            // Only update reverse stop after centering, as the centering angle
            // change registers as negative distance, which progresses Reverse
            // Stop and causes a jolt right after centering is finished.
            if (d->state.sat != SAT_CENTERING) {
                reverse_stop_update(
                    &d->reverse_stop,
                    d->motor.distance,
                    d->motor.erpm,
                    d->setpoint_target_interpolated,
                    &d->time,
                    d->float_conf.fault_reversestop_enabled
                );
            }

            // Check for faults
            if (check_faults(d)) {
                if (d->state.stop_condition == STOP_SWITCH_FULL && !d->state.darkride) {
                    // dirty landings: add extra margin when rightside up
                    d->startup_pitch_tolerance =
                        d->float_conf.startup_pitch_tolerance + d->startup_pitch_trickmargin;
                    timer_refresh(&d->time, &d->fault_angle_pitch_timer);
                }
                motor_control_play_click(&d->motor_control);
                data_recorder_trigger(&d->data_record, false);
                break;
            }

            d->enable_upside_down = true;

            // Calculate setpoint and interpolation
            calculate_setpoint_target(d);
            rate_limitf(
                &d->setpoint_target_interpolated,
                d->setpoint_target,
                get_setpoint_adjustment_speed(d) * dt
            );

            float setpoint = d->setpoint_target_interpolated;

            remote_update(&d->remote, &d->state, &d->float_conf, dt);
            setpoint += d->remote.setpoint.value;

            if (!d->state.darkride) {
                if (!d->state.wheelslip) {
                    apply_noseangling(d, dt);
                }

                torque_tilt_update(
                    &d->torque_tilt, &d->motor, &d->float_conf, d->state.wheelslip, dt
                );
                atr_update(&d->atr, &d->motor, &d->float_conf, d->state.wheelslip, dt);
                brake_tilt_update(
                    &d->brake_tilt,
                    &d->motor,
                    &d->atr,
                    d->state.wheelslip,
                    setpoint - d->imu.balance_pitch,
                    dt
                );
                turn_tilt_update(&d->turn_tilt, &d->motor, &d->float_conf, d->state.wheelslip, dt);

                setpoint += d->noseangling_interpolated;
                setpoint += d->turn_tilt.setpoint.value;

                // aggregated torque tilts:
                // if signs match between torque tilt and ATR + brake tilt, use the more significant
                // one if signs do not match, they are simply added together
                float ab_offset = d->atr.setpoint.value + d->brake_tilt.setpoint.value;
                if (sign(ab_offset) == sign(d->torque_tilt.setpoint.value)) {
                    setpoint += sign(ab_offset) *
                        fmaxf(fabsf(ab_offset), fabsf(d->torque_tilt.setpoint.value));
                } else {
                    setpoint += ab_offset + d->torque_tilt.setpoint.value;
                }
            }

            // The setpoint is used in the IMU callback and therefore needs to
            // be set only once, otherwise it'll race
            d->setpoint = setpoint;

            break;
        case (STATE_READY):
            if (d->state.mode == MODE_FLYWHEEL) {
                if (d->flywheel_abort || d->footpad.state != FS_NONE) {
                    flywheel_stop(d);
                    break;
                }
            }

            if (d->state.mode != MODE_FLYWHEEL && d->imu.pitch > 75 && d->imu.pitch < 105) {
                if (konami_check(&d->flywheel_konami, &d->leds, &d->footpad, &d->time)) {
                    unsigned char enabled[6] = {0x82, 0, 0, 0, 0, 1};
                    cmd_flywheel_toggle(d, enabled, 6);
                }
            }

            if (d->float_conf.hardware.leds.mode != LED_MODE_OFF) {
                const LedsRuntimeStatus *led_status = leds_get_runtime_status(&d->leds);
                if (!led_status->headlights_enabled &&
                    konami_check(&d->headlights_on_konami, &d->leds, &d->footpad, &d->time)) {
                    leds_headlights_switch(&d->leds, &d->lcm, true);
                }

                if (led_status->headlights_enabled &&
                    konami_check(&d->headlights_off_konami, &d->leds, &d->footpad, &d->time)) {
                    leds_headlights_switch(&d->leds, &d->lcm, false);
                }
            }

            if (time_elapsed(&d->time, disengage, 10)) {
                // 10 seconds of grace period between flipping the board over and allowing darkride
                // mode
                if (d->state.darkride) {
                    beep_alert(d, 1, true);
                }
                d->enable_upside_down = false;
                d->state.darkride = false;
            }

            // alert if cells are out of balance or bms connection failed
            if (bms_is_fault(&d->bms, BMSF_CONNECTION) ||
                (bms_is_fault(&d->bms, BMSF_CELL_BALANCE) &&
                 time_elapsed(&d->time, disengage, 5))) {
                if (timer_older(&d->time, d->alert_timer, 15)) {
                    timer_refresh(&d->time, &d->alert_timer);
                    beep_alert(d, 4, false);

                    if (bms_is_fault(&d->bms, BMSF_CONNECTION)) {
                        d->beep_reason = BEEP_BMS_CONNECTION;
                    } else {
                        d->beep_reason = BEEP_CELL_BALANCE;
                    }
                }
            }

            if (time_elapsed(&d->time, idle, 1800)) {  // alert user after 30 minutes
                if (timer_older(&d->time, d->nag_timer, 60)) {  // beep every 60 seconds
                    timer_refresh(&d->time, &d->nag_timer);
                    if (d->motor.batt_voltage > d->idle_voltage) {
                        // don't beep if the voltage keeps increasing (board is charging)
                        d->idle_voltage = d->motor.batt_voltage;
                    } else {
                        d->beep_reason = BEEP_IDLE;
                        beep_alert(d, 2, 1);
                    }
                }
            } else {
                timer_refresh(&d->time, &d->nag_timer);
                d->idle_voltage = 0;
            }

            if (timer_older(&d->time, d->fault_angle_pitch_timer, 1)) {
                // 1 second after disengaging - set startup tolerance back to normal (aka tighter)
                d->startup_pitch_tolerance = d->float_conf.startup_pitch_tolerance;
            }

            // Gate both normal and push starts here. can_engage() is also used for running faults.
            if (d->float_conf.startup_delay_switch_half > 0 &&
                !state_rearm_ready(
                    &d->state,
                    timer_older_ms(
                        &d->time, d->time.disengage_timer, d->float_conf.startup_delay_switch_half
                    ),
                    d->footpad.state == FS_BOTH
                )) {
                break;
            }

            // Check for valid startup position and switch state
            if (fabsf(d->imu.balance_pitch) < d->startup_pitch_tolerance &&
                fabsf(d->imu.roll) < d->float_conf.startup_roll_tolerance && can_engage(d)) {
                engage(d);
                break;
            }
            // Ignore roll for the first second while it's upside down
            if (d->state.darkride && (fabsf(d->imu.balance_pitch) < d->startup_pitch_tolerance)) {
                if (time_elapsed(&d->time, disengage, 1)) {
                    // after 1 second:
                    if (fabsf(fabsf(d->imu.roll) - 180) < d->float_conf.startup_roll_tolerance) {
                        engage(d);
                        break;
                    }
                } else {
                    // 1 second or less, ignore roll-faults to allow for kick flips etc.
                    if (d->state.stop_condition != STOP_REVERSE_STOP) {
                        // don't instantly re-engage after a reverse fault!
                        engage(d);
                        break;
                    }
                }
            }
            // Push-start aka dirty landing Part II
            if (d->float_conf.startup_pushstart_enabled && d->motor.abs_erpm > 1000 &&
                can_engage(d)) {
                if ((fabsf(d->imu.balance_pitch) < 45) && (fabsf(d->imu.roll) < 45)) {
                    // 45 to prevent board engaging when upright or laying sideways
                    // 45 degree tolerance is more than plenty for tricks / extreme mounts
                    if (d->float_conf.fault_reversestop_enabled && d->motor.erpm < 0) {
                        // ignore push start backwards if reverse stop is enabled
                    } else {
                        engage(d);
                        break;
                    }
                }
            }

            break;
        case (STATE_DISABLED):
            break;
        }

        int32_t ticks =
            lrintf(VESC_IF->timer_seconds_elapsed_since(loop_timer) * SYSTEM_TICK_RATE_HZ);
        sleep_ticks = max(d->main_loop_ticks - ticks, 1);
    }
}

// TODO: The required buffer size is not provided by the confparser. Until it's
// added, use a number that should always be bigger. On a config write, we
// check if we've written past the buffer end and crash. On a config read,
// there's no way to check and the trailing end of the config will have bogus
// numbers read from the EEPROM.
#ifndef SERIALIZED_CONFIG_LENGTH
#define SERIALIZED_CONFIG_LENGTH 320
#endif

static void write_cfg_to_eeprom(Data *d) {
    const size_t words = (SERIALIZED_CONFIG_LENGTH - 1) / 4 + 1;
    const size_t bufsize = words * 4;
    uint32_t *buffer = VESC_IF->malloc(bufsize);
    if (!buffer) {
        log_error("Failed to write config: Out of memory.");
        return;
    }
    memset(buffer, 0, bufsize);

    uint32_t written_bytes = confparser_serialize_refloatconfig((uint8_t *) buffer, &d->float_conf);
    if (written_bytes > bufsize) {
        log_error("Config write buffer overflow, terminating.");
        fatal_error_terminate();
    }

    bool write_ok = true;
    for (uint32_t i = 0; i < words; ++i) {
        eeprom_var v;
        v.as_u32 = buffer[i];
        if (!VESC_IF->store_eeprom_var(&v, i)) {
            write_ok = false;
            break;
        }
    }

    VESC_IF->free(buffer);

    if (write_ok) {
        log_msg("Config written: %uB", written_bytes);
        beep_alert(d, 1, 0);
        leds_status_confirm(&d->leds);
    } else {
        log_error("Failed to write config.");
    }
}

static void aux_thd(void *arg) {
    Data *d = (Data *) arg;

    if (VESC_IF->thread_set_priority) {
        VESC_IF->thread_set_priority(-1);
    }

    time_t motor_config_refresh_timer = 0;
    int imu_sample_rate = VESC_IF->get_cfg_int(CFG_PARAM_IMU_sample_rate);

    while (!VESC_IF->should_terminate()) {
        bool running = d->state.state == STATE_RUNNING;

        int new_imu_sample_rate = VESC_IF->get_cfg_int(CFG_PARAM_IMU_sample_rate);
        if (new_imu_sample_rate != imu_sample_rate) {
            imu_sample_rate = new_imu_sample_rate;
            frequency_tracker_recalibrate(&d->imu_freq_tracker, imu_sample_rate, &d->time);
        }

        frequency_tracker_check(
            &d->main_freq_tracker, running, &d->time, &main_freq_update_reconfigure
        );
        frequency_tracker_check(
            &d->imu_freq_tracker, running, &d->time, &imu_freq_update_reconfigure
        );

        leds_update(&d->leds, &d->state, &d->motor, d->footpad.state);

        // store odometer if we've gone more than 200m
        if (!running && VESC_IF->mc_get_odometer() > d->odometer + 200) {
            VESC_IF->store_backup_data();
            d->odometer = VESC_IF->mc_get_odometer();
        }

        if (timer_older(&d->time, motor_config_refresh_timer, 0.5)) {
            motor_data_refresh_motor_config(
                &d->motor, d->float_conf.tiltback_lv, d->float_conf.tiltback_hv
            );
            timer_refresh(&d->time, &motor_config_refresh_timer);
        }

        VESC_IF->sleep_us(1e6 / LEDS_REFRESH_RATE);
    }
}

static void read_cfg_from_eeprom(Data *d) {
    uint32_t words = (SERIALIZED_CONFIG_LENGTH - 1) / 4 + 1;
    uint32_t *buffer = VESC_IF->malloc(words * sizeof(uint32_t));
    if (!buffer) {
        log_error("Failed to read config: Out of memory.");
        return;
    }

    eeprom_var v;
    bool read_ok = true;
    for (uint32_t i = 0; i < words; ++i) {
        if (!VESC_IF->read_eeprom_var(&v, i)) {
            read_ok = false;
            break;
        }
        buffer[i] = v.as_u32;
    }

    if (read_ok) {
        if (!confparser_deserialize_refloatconfig((uint8_t *) buffer, &d->float_conf)) {
            log_error("Failed to deserialize config, using defaults.");
            confparser_set_defaults_refloatconfig(&d->float_conf);
        }
    } else {
        log_error("Failed to read config, using defaults.");
        confparser_set_defaults_refloatconfig(&d->float_conf);
    }

    VESC_IF->free(buffer);
}

static void data_init(Data *d) {
    memset(d, 0, sizeof(Data));

    read_cfg_from_eeprom(d);

    time_init(&d->time);

    frequency_tracker_init(&d->main_freq_tracker, MAIN_THREAD_FREQ, &d->time);
    int imu_sample_rate = VESC_IF->get_cfg_int(CFG_PARAM_IMU_sample_rate);
    if (imu_sample_rate == 0) {
        // 6.02 doesn't provide IMU frequency; use a random number between 416
        // and 833 and let the frequency auto-adjust fix it
        imu_sample_rate = 620;
    }
    frequency_tracker_init(&d->imu_freq_tracker, imu_sample_rate, &d->time);
    latency_tracker_init(&d->imu_latency_tracker);

    balance_filter_init(&d->balance_filter);

    motor_data_init(&d->motor);
    imu_init(&d->imu, &d->time);
    pid_init(&d->pid);
    motor_control_init(&d->motor_control);

    torque_tilt_init(&d->torque_tilt);
    atr_init(&d->atr);
    brake_tilt_init(&d->brake_tilt);
    turn_tilt_init(&d->turn_tilt);
    booster_init(&d->booster);
    remote_init(&d->remote, &d->time);

    state_init(&d->state);
    footpad_sensor_init(&d->footpad);
    haptic_feedback_init(&d->haptic_feedback);
    alert_tracker_init(&d->alert_tracker);
    reverse_stop_init(&d->reverse_stop);

    // Must run before leds_setup(): beeper_init() configures VESC_PIN_PPM as a GPIO
    // output, which on some hardware is the same pad as LED_PIN_B6. Whichever is
    // configured last owns the pin, so the LED driver has to come second.
    if ((d->float_conf.is_beeper_enabled) ||
        (d->float_conf.inputtilt_remote_type != INPUTTILT_PPM)) {
        beeper_init();
    }

    leds_init(&d->leds);
    leds_setup(&d->leds, &d->float_conf.hardware.leds, &d->float_conf.leds);
    lcm_init(&d->lcm, &d->float_conf.hardware.leds);
    charging_init(&d->charging);
    bms_init(&d->bms);

    data_recorder_init(&d->data_record, imu_sample_rate);

    konami_init(
        &d->flywheel_konami, flywheel_konami_sequence, array_size(flywheel_konami_sequence)
    );
    konami_init(
        &d->headlights_on_konami,
        headlights_on_konami_sequence,
        array_size(headlights_on_konami_sequence)
    );
    konami_init(
        &d->headlights_off_konami,
        headlights_off_konami_sequence,
        array_size(headlights_off_konami_sequence)
    );

    ema_init(&d->balance_current);

    d->odometer = VESC_IF->mc_get_odometer();

    d->beep_num_left = 0;
    d->beep_duration = 0.0f;
    d->beeper_timer = 0;

    configure(d);
}

// See also:
// LcmCommands in lcm.h
// ChargingCommands in charging.h
enum {
    COMMAND_INFO = 0,  // get version / package info
    COMMAND_GET_RTDATA = 1,  // get rt data
    COMMAND_RT_TUNE = 2,  // runtime tuning (don't write to eeprom)
    COMMAND_TUNE_DEFAULTS = 3,  // set tune to defaults (no eeprom)
    COMMAND_CFG_SAVE = 4,  // save config to eeprom
    COMMAND_CFG_RESTORE = 5,  // restore config from eeprom
    COMMAND_TUNE_OTHER = 6,  // make runtime changes to startup/etc
    COMMAND_BOOSTER = 8,  // change booster settings
    COMMAND_PRINT_INFO = 9,  // print verbose info
    COMMAND_GET_ALLDATA = 10,  // send all data, compact
    COMMAND_EXPERIMENT = 11,  // generic cmd for sending data, used for testing/tuning new features
    COMMAND_LOCK = 12,
    COMMAND_HANDTEST = 13,
    COMMAND_TUNE_TILT = 14,
    COMMAND_REMOTE = 15,
    COMMAND_LIGHTS_CONTROL = 20,
    COMMAND_FLYWHEEL = 22,
    COMMAND_REALTIME_DATA_INTERNAL = 31,
    COMMAND_REALTIME_DATA_INTERNAL_IDS = 32,
    COMMAND_REALTIME_DATA = 33,
    COMMAND_ALERTS_LIST = 35,
    COMMAND_ALERTS_CONTROL = 36,
    COMMAND_DATA_RECORD = 41,

    // commands above 200 are unstable and can change protocol at any time
} Commands;

static void send_realtime_data(Data *d) {
    static const int bufsize = 72;
    uint8_t buffer[bufsize];
    int32_t ind = 0;
    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_GET_RTDATA;

    // RT Data
    buffer_append_float32_auto(buffer, d->balance_current.value, &ind);
    buffer_append_float32_auto(buffer, d->imu.balance_pitch, &ind);
    buffer_append_float32_auto(buffer, d->imu.roll, &ind);

    uint8_t state = (state_compat(&d->state) & 0xF);
    buffer[ind++] = (state & 0xF) + (sat_compat(&d->state) << 4);
    state = footpad_sensor_state_to_switch_compat(d->footpad.state);
    if (d->state.mode == MODE_HANDTEST) {
        state |= 0x8;
    }
    buffer[ind++] = (state & 0xF) + (d->beep_reason << 4);
    buffer_append_float32_auto(buffer, d->footpad.adc_left, &ind);
    buffer_append_float32_auto(buffer, d->footpad.adc_right, &ind);

    // Setpoints
    buffer_append_float32_auto(buffer, d->setpoint, &ind);
    buffer_append_float32_auto(buffer, d->atr.setpoint.value, &ind);
    buffer_append_float32_auto(buffer, d->brake_tilt.setpoint.value, &ind);
    buffer_append_float32_auto(buffer, d->torque_tilt.setpoint.value, &ind);
    buffer_append_float32_auto(buffer, d->turn_tilt.setpoint.value, &ind);
    buffer_append_float32_auto(buffer, d->remote.setpoint.value, &ind);

    // DEBUG
    buffer_append_float32_auto(buffer, d->imu.pitch, &ind);
    buffer_append_float32_auto(buffer, d->motor.filt_current.value, &ind);
    buffer_append_float32_auto(buffer, d->atr.accel_diff, &ind);
    if (d->state.charging) {
        buffer_append_float32_auto(buffer, d->charging.current, &ind);
        buffer_append_float32_auto(buffer, d->charging.voltage, &ind);
    } else {
        buffer_append_float32_auto(buffer, d->booster.torque.value, &ind);
        buffer_append_float32_auto(buffer, d->motor.dir_current, &ind);
    }
    buffer_append_float32_auto(buffer, d->remote.input, &ind);

    SEND_APP_DATA(buffer, bufsize, ind);
}

static void cmd_send_all_data(Data *d, unsigned char mode) {
    static const int bufsize = 60;
    uint8_t buffer[bufsize];
    int32_t ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_GET_ALLDATA;

    mc_fault_code fault = VESC_IF->mc_get_fault();
    if (fault != FAULT_CODE_NONE) {
        buffer[ind++] = 69;
        buffer[ind++] = fault;
    } else {
        buffer[ind++] = mode;

        // RT Data
        buffer_append_float16(buffer, d->balance_current.value, 10, &ind);
        buffer_append_float16(buffer, d->imu.balance_pitch, 10, &ind);
        buffer_append_float16(buffer, d->imu.roll, 10, &ind);

        uint8_t state = (state_compat(&d->state) & 0xF) + (sat_compat(&d->state) << 4);
        buffer[ind++] = state;

        // passed switch-state includes bit3 for handtest, and bits4..7 for beep reason
        state = footpad_sensor_state_to_switch_compat(d->footpad.state);
        if (d->state.mode == MODE_HANDTEST) {
            state |= 0x8;
        }
        buffer[ind++] = (state & 0xF) + (d->beep_reason << 4);

        buffer[ind++] = d->footpad.adc_left * 50;
        buffer[ind++] = d->footpad.adc_right * 50;

        // Setpoints (can be positive or negative)
        buffer[ind++] = d->setpoint * 5 + 128;
        buffer[ind++] = d->atr.setpoint.value * 5 + 128;
        buffer[ind++] = d->brake_tilt.setpoint.value * 5 + 128;
        buffer[ind++] = d->torque_tilt.setpoint.value * 5 + 128;
        buffer[ind++] = d->turn_tilt.setpoint.value * 5 + 128;
        buffer[ind++] = d->remote.setpoint.value * 5 + 128;

        buffer_append_float16(buffer, d->imu.pitch, 10, &ind);
        buffer[ind++] = d->booster.torque.value + 128;

        // Now send motor stuff:
        buffer_append_float16(buffer, d->motor.batt_voltage, 10, &ind);
        buffer_append_int16(buffer, d->motor.erpm, &ind);
        buffer_append_float16(buffer, d->motor.speed * (1.0f / 3.6f), 10, &ind);
        buffer_append_float16(buffer, d->motor.current, 10, &ind);
        buffer_append_float16(buffer, d->motor.batt_current.value, 10, &ind);
        buffer[ind++] = d->motor.duty_raw * 100 + 128;
        if (VESC_IF->foc_get_id != NULL) {
            buffer[ind++] = fabsf(VESC_IF->foc_get_id()) * 3;
        } else {
            // using 222 as magic number to avoid false positives with 255
            buffer[ind++] = 222;
            // ind = 35
        }

        if (mode >= 2) {
            // data not required as fast as possible
            buffer_append_float32_auto(buffer, VESC_IF->mc_get_distance_abs(), &ind);
            buffer[ind++] = fmaxf(0, d->motor.mosfet_temp * 2);
            buffer[ind++] = fmaxf(0, d->motor.motor_temp * 2);
            buffer[ind++] = 0;  // fmaxf(VESC_IF->mc_batt_temp() * 2);
            // ind = 42
        }
        if (mode >= 3) {
            // data required even less frequently
            buffer_append_uint32(buffer, VESC_IF->mc_get_odometer(), &ind);
            buffer_append_float16(buffer, VESC_IF->mc_get_amp_hours(false), 10, &ind);
            buffer_append_float16(buffer, VESC_IF->mc_get_amp_hours_charged(false), 10, &ind);
            buffer_append_float16(buffer, VESC_IF->mc_get_watt_hours(false), 1, &ind);
            buffer_append_float16(buffer, VESC_IF->mc_get_watt_hours_charged(false), 1, &ind);
            buffer[ind++] = fmaxf(0, fminf(125, VESC_IF->mc_get_battery_level(NULL) * 100)) * 2;
            // ind = 55
        }
        if (mode >= 4) {
            // make charge current and voltage available in mode 4
            buffer_append_float16(buffer, d->charging.current, 10, &ind);
            buffer_append_float16(buffer, d->charging.voltage, 10, &ind);
            // ind = 59
        }
    }

    SEND_APP_DATA(buffer, bufsize, ind);
}

static void split(unsigned char byte, int *h1, int *h2) {
    *h1 = byte & 0xF;
    *h2 = byte >> 4;
}

static void cmd_print_info(Data *d) {
    unused(d);
}

static void cmd_lock(Data *d, unsigned char *cfg) {
    if (d->state.state != STATE_RUNNING) {
        // restore config before locking to avoid accidentally writing temporary changes
        read_cfg_from_eeprom(d);
        d->float_conf.disabled = cfg[0];
        state_set_disabled(&d->state, cfg[0]);
        write_cfg_to_eeprom(d);
    }
}

static void cmd_handtest(Data *d, unsigned char *cfg) {
    if (d->state.state != STATE_READY) {
        return;
    }

    if (d->state.mode != MODE_NORMAL && d->state.mode != MODE_HANDTEST) {
        return;
    }

    d->state.mode = cfg[0] ? MODE_HANDTEST : MODE_NORMAL;
    if (d->state.mode == MODE_HANDTEST) {
        // Disable I-term and all tune modifiers and tilts
        d->float_conf.ki = 0;
        d->float_conf.kp_brake = 1;
        d->float_conf.kp2_brake = 1;
        d->float_conf.brkbooster_angle = 100;
        d->float_conf.booster_angle = 100;
        d->float_conf.torquetilt_strength = 0;
        d->float_conf.torquetilt_strength_regen = 0;
        d->float_conf.atr_strength_up = 0;
        d->float_conf.atr_strength_down = 0;
        d->float_conf.turntilt_strength = 0;
        d->float_conf.tiltback_constant = 0;
        d->float_conf.tiltback_variable = 0;
        d->float_conf.fault_delay_pitch = 50;
        d->float_conf.fault_delay_roll = 50;
    } else {
        read_cfg_from_eeprom(d);
        configure(d);
    }
}

static void cmd_experiment(Data *d, unsigned char *cfg) {
    unused(d);
    unused(cfg);
}

static void cmd_booster(Data *d, unsigned char *cfg) {
    int h1, h2;
    split(cfg[0], &h1, &h2);
    d->float_conf.booster_angle = h1 + 5;
    d->float_conf.booster_ramp = h2 + 2;

    split(cfg[1], &h1, &h2);
    if (h1 == 0) {
        d->float_conf.booster_current = 0;
    } else {
        d->float_conf.booster_current = 8 + h1 * 2;
    }

    split(cfg[2], &h1, &h2);
    d->float_conf.brkbooster_angle = h1 + 5;
    d->float_conf.brkbooster_ramp = h2 + 2;

    split(cfg[3], &h1, &h2);
    if (h1 == 0) {
        d->float_conf.brkbooster_current = 0;
    } else {
        d->float_conf.brkbooster_current = 8 + h1 * 2;
    }

    beep_alert(d, 1, false);
}

/**
 * cmd_runtime_tune		Extract tune info from 20byte message but don't write to EEPROM!
 */
static void cmd_runtime_tune(Data *d, unsigned char *cfg, int len) {
    int h1, h2;
    if (len >= 12) {
        split(cfg[0], &h1, &h2);
        d->float_conf.kp = h1 + 15;
        d->float_conf.kp2 = ((float) h2) / 10;

        split(cfg[1], &h1, &h2);
        d->float_conf.ki = h1;
        if (h1 == 1) {
            d->float_conf.ki = 0.005;
        } else if (h1 > 1) {
            d->float_conf.ki = ((float) (h1 - 1)) / 100;
        }
        d->float_conf.ki_limit = h2 + 19;
        if (h2 == 0) {
            d->float_conf.ki_limit = 0;
        }

        split(cfg[2], &h1, &h2);
        d->float_conf.booster_angle = h1 + 5;
        d->float_conf.booster_ramp = h2 + 2;

        split(cfg[3], &h1, &h2);
        if (h1 == 0) {
            d->float_conf.booster_current = 0;
        } else {
            d->float_conf.booster_current = 8 + h1 * 2;
        }
        d->float_conf.turntilt_strength = h2;

        split(cfg[4], &h1, &h2);
        d->float_conf.turntilt_angle_limit = (h1 & 0x3) + 2;
        d->float_conf.turntilt_start_erpm = (float) (h1 >> 2) * 500 + 1000;
        d->float_conf.mahony_kp = ((float) h2) / 10 + 1.5;

        split(cfg[5], &h1, &h2);
        if (h1 == 0) {
            d->float_conf.atr_strength_up = 0;
        } else {
            d->float_conf.atr_strength_up = ((float) h1) / 10.0 + 0.5;
        }
        if (h2 == 0) {
            d->float_conf.atr_strength_down = 0;
        } else {
            d->float_conf.atr_strength_down = ((float) h2) / 10.0 + 0.5;
        }

        split(cfg[6], &h1, &h2);
        d->float_conf.atr_speed_boost = ((float) (h2 * 5)) / 100;
        if (h1 != 0) {
            d->float_conf.atr_speed_boost *= -1;
        }

        split(cfg[7], &h1, &h2);
        d->float_conf.atr_angle_limit = h1 + 5;
        if (h2 > 0) {
            // kept for compatibility reasons
            // wider ranges can be set with byte[18]
            d->float_conf.atr.filter.on_speed_limit = (h2 & 0x3) + 3;
            d->float_conf.atr.filter.off_speed_limit = (h2 >> 2) + 2;
        }

        split(cfg[8], &h1, &h2);
        // atr_response_boost was removed
        // d->float_conf.atr_response_boost = ((float) h1) / 10 + 1;
        d->float_conf.atr.transition_boost = ((float) h2) / 5 + 1;

        split(cfg[9], &h1, &h2);
        d->float_conf.atr_amps_accel_ratio = h1 + 5;
        d->float_conf.atr_amps_decel_ratio = h2 + 5;

        split(cfg[10], &h1, &h2);
        d->float_conf.braketilt_strength = h1;
        d->float_conf.braketilt_lingering = h2;

        // cfg[11] used to be current min and max limits
    }
    if (len >= 16) {
        split(cfg[12], &h1, &h2);
        float thup = h1;
        float thdown = h2;
        d->float_conf.atr_threshold_up = thup / 2;
        d->float_conf.atr_threshold_down = thdown / 2;

        split(cfg[13], &h1, &h2);
        float ttup = h1;
        float ttdn = h2;
        d->float_conf.torquetilt_strength = ttup / 10 * 0.3;
        d->float_conf.torquetilt_strength_regen = ttdn / 10 * 0.3;

        split(cfg[14], &h1, &h2);
        float maxangle = h1;
        d->float_conf.torquetilt_start_current = h2 + 15;
        d->float_conf.torquetilt_angle_limit = maxangle / 2;

        split(cfg[15], &h1, &h2);
        float onspd = h1;
        float offspd = h2;
        if (len >= 19) {
            // use message length to identify apps that support the newer protocol
            d->float_conf.torque_tilt.filter.on_speed_limit = onspd + 3;
        } else {
            d->float_conf.torque_tilt.filter.on_speed_limit = onspd / 2;
        }
        d->float_conf.torque_tilt.filter.off_speed_limit = offspd + 3;
    }
    if (len >= 17) {
        split(cfg[16], &h1, &h2);
        d->float_conf.kp_brake = ((float) h1 + 1) / 10;
        d->float_conf.kp2_brake = ((float) h2) / 10;
        beep_alert(d, 1, 1);
    }
    if (len >= 19) {
        split(cfg[17], &h1, &h2);
        if (h1 > 0) {
            d->float_conf.mahony_kp_roll = ((float) h1) / 10 + 1.0;
        }
        if (h2 > 0) {
            d->float_conf.turntilt_start_angle = h2;
        }
        split(cfg[18], &h1, &h2);
        if ((h1 > 0) && (h2 > 0)) {
            d->float_conf.atr.filter.on_speed_limit = h1 * 2;
            d->float_conf.atr.filter.off_speed_limit = h2 * 2;
        }
    }
    if (len >= 26) {
        d->float_conf.atr.filter.time_constant = (float) max(1, cfg[19]) / 100.0f;
        d->float_conf.atr.filter.on_speed_time_constant = (float) max(1, cfg[20]) / 100.0f;
        d->float_conf.atr.filter.off_speed_time_constant = (float) max(1, cfg[21]) / 100.0f;
        d->float_conf.torque_tilt.filter.time_constant = (float) max(1, cfg[22]) / 100.0f;
        d->float_conf.torque_tilt.filter.on_speed_time_constant = (float) max(1, cfg[23]) / 100.0f;
        d->float_conf.torque_tilt.filter.off_speed_time_constant = (float) max(1, cfg[24]) / 100.0f;
        d->float_conf.turn_tilt.filter.time_constant = (float) max(1, cfg[25]) / 100.0f;
    }
    if (len >= 94) {
        // Full resolution values, override the coarse ones above. Encoded like in settings.xml
        // (integers as uint16) and clamped to its limits.
        RefloatConfig *c = &d->float_conf;
        int32_t i = 26;
        c->kp = clampf(buffer_get_float16(cfg, 10, &i), 0, 60);
        c->kp2 = clampf(buffer_get_float16(cfg, 100, &i), 0, 3);
        c->ki = clampf(buffer_get_float16(cfg, 100000, &i), 0, 0.3f);
        c->ki_limit = clampf(buffer_get_float16(cfg, 10, &i), 0, 500);
        c->mahony_kp = clampf(buffer_get_float16(cfg, 10000, &i), 0.2f, 3);
        c->mahony_kp_roll = clampf(buffer_get_float16(cfg, 10000, &i), 0, 3);
        c->kp_brake = clampf(buffer_get_float16(cfg, 100, &i), 0.2f, 3);
        c->kp2_brake = clampf(buffer_get_float16(cfg, 100, &i), 0, 3);
        c->torquetilt_strength = clampf(buffer_get_float16(cfg, 1000, &i), 0, 1);
        c->torquetilt_strength_regen = clampf(buffer_get_float16(cfg, 1000, &i), 0, 1);
        c->torquetilt_start_current = clampf(buffer_get_float16(cfg, 100, &i), 0, 100);
        c->torquetilt_angle_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 30);
        c->torque_tilt.filter.on_speed_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 100);
        c->torque_tilt.filter.off_speed_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 100);
        c->turntilt_strength = clampf(buffer_get_float16(cfg, 100, &i), -30, 30);
        c->turntilt_angle_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 30);
        c->turntilt_start_erpm = clampf(buffer_get_uint16(cfg, &i), 100, 10000);
        c->turntilt_erpm_boost = clampf(buffer_get_uint16(cfg, &i), 0, 10000);
        c->turntilt_erpm_boost_end = clampf(buffer_get_uint16(cfg, &i), 100, 50000);
        c->turntilt_yaw_aggregate = clampf(buffer_get_uint16(cfg, &i), 50, 180);
        c->turntilt_start_angle = clampf(buffer_get_float16(cfg, 100, &i), 0, 45);
        c->atr_strength_up = clampf(buffer_get_float16(cfg, 1000, &i), 0, 3.5f);
        c->atr_strength_down = clampf(buffer_get_float16(cfg, 1000, &i), 0, 3.5f);
        c->atr_threshold_up = clampf(buffer_get_float16(cfg, 100, &i), 0, 5);
        c->atr_threshold_down = clampf(buffer_get_float16(cfg, 100, &i), 0, 5);
        c->atr_speed_boost = clampf(buffer_get_float16(cfg, 10000, &i), -1, 1);
        c->atr_angle_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 30);
        c->atr.filter.on_speed_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 100);
        c->atr.filter.off_speed_limit = clampf(buffer_get_float16(cfg, 100, &i), 0, 100);
        c->atr.transition_boost = clampf(buffer_get_float16(cfg, 1000, &i), 1, 4);
        c->atr_amps_accel_ratio = clampf(buffer_get_float16(cfg, 100, &i), 5, 30);
        c->atr_amps_decel_ratio = clampf(buffer_get_float16(cfg, 100, &i), 4, 30);
        c->braketilt_strength = clampf(buffer_get_float16(cfg, 100, &i), 0, 20);
        c->braketilt_lingering = clampf(buffer_get_float16(cfg, 1000, &i), 1, 5);
    }

    reconfigure(d);
}

static void cmd_tune_defaults(Data *d) {
    d->float_conf.kp = CFG_DFLT_KP;
    d->float_conf.kp2 = CFG_DFLT_KP2;
    d->float_conf.ki = CFG_DFLT_KI;
    d->float_conf.mahony_kp = CFG_DFLT_MAHONY_KP;
    d->float_conf.mahony_kp_roll = CFG_DFLT_MAHONY_KP_ROLL;
    d->float_conf.kp_brake = CFG_DFLT_KP_BRAKE;
    d->float_conf.kp2_brake = CFG_DFLT_KP2_BRAKE;
    d->float_conf.ki_limit = CFG_DFLT_KI_LIMIT;
    d->float_conf.booster_angle = CFG_DFLT_BOOSTER_ANGLE;
    d->float_conf.booster_ramp = CFG_DFLT_BOOSTER_RAMP;
    d->float_conf.booster_current = CFG_DFLT_BOOSTER_CURRENT;
    d->float_conf.brkbooster_angle = CFG_DFLT_BRKBOOSTER_ANGLE;
    d->float_conf.brkbooster_ramp = CFG_DFLT_BRKBOOSTER_RAMP;
    d->float_conf.brkbooster_current = CFG_DFLT_BRKBOOSTER_CURRENT;
    d->float_conf.turntilt_strength = CFG_DFLT_TURNTILT_STRENGTH;
    d->float_conf.turntilt_angle_limit = CFG_DFLT_TURNTILT_ANGLE_LIMIT;
    d->float_conf.turntilt_start_angle = CFG_DFLT_TURNTILT_START_ANGLE;
    d->float_conf.turntilt_start_erpm = CFG_DFLT_TURNTILT_START_ERPM;
    d->float_conf.turntilt_erpm_boost = CFG_DFLT_TURNTILT_ERPM_BOOST;
    d->float_conf.turntilt_erpm_boost_end = CFG_DFLT_TURNTILT_ERPM_BOOST_END;
    d->float_conf.turntilt_yaw_aggregate = CFG_DFLT_TURNTILT_YAW_AGGREGATE;
    d->float_conf.atr_strength_up = CFG_DFLT_ATR_UPHILL_STRENGTH;
    d->float_conf.atr_strength_down = CFG_DFLT_ATR_DOWNHILL_STRENGTH;
    d->float_conf.atr_threshold_up = CFG_DFLT_ATR_THRESHOLD_UP;
    d->float_conf.atr_threshold_down = CFG_DFLT_ATR_THRESHOLD_DOWN;
    d->float_conf.atr_speed_boost = CFG_DFLT_ATR_SPEED_BOOST;
    d->float_conf.atr_angle_limit = CFG_DFLT_ATR_ANGLE_LIMIT;
    d->float_conf.atr.filter.on_speed_limit = CFG_DFLT_ATR_FILTER_ON_SPEED_LIMIT;
    d->float_conf.atr.filter.off_speed_limit = CFG_DFLT_ATR_FILTER_OFF_SPEED_LIMIT;
    d->float_conf.atr.transition_boost = CFG_DFLT_ATR_TRANSITION_BOOST;
    d->float_conf.atr_filter = CFG_DFLT_ATR_FILTER;
    d->float_conf.atr_amps_accel_ratio = CFG_DFLT_ATR_AMPS_ACCEL_RATIO;
    d->float_conf.atr_amps_decel_ratio = CFG_DFLT_ATR_AMPS_DECEL_RATIO;
    d->float_conf.braketilt_strength = CFG_DFLT_BRAKETILT_STRENGTH;
    d->float_conf.braketilt_lingering = CFG_DFLT_BRAKETILT_LINGERING;

    d->float_conf.startup_pitch_tolerance = CFG_DFLT_STARTUP_PITCH_TOLERANCE;
    d->float_conf.startup_roll_tolerance = CFG_DFLT_STARTUP_ROLL_TOLERANCE;
    d->float_conf.startup_speed = CFG_DFLT_STARTUP_SPEED;
    d->float_conf.startup_click_current = CFG_DFLT_STARTUP_CLICK_CURRENT;
    d->float_conf.brake_current = CFG_DFLT_BRAKE_CURRENT;
    d->float_conf.is_beeper_enabled = CFG_DFLT_IS_BEEPER_ENABLED;
    d->float_conf.tiltback_constant = CFG_DFLT_TILTBACK_CONSTANT;
    d->float_conf.tiltback_constant_erpm = CFG_DFLT_TILTBACK_CONSTANT_ERPM;
    d->float_conf.tiltback_variable = CFG_DFLT_TILTBACK_VARIABLE;
    d->float_conf.tiltback_variable_max = CFG_DFLT_TILTBACK_VARIABLE_MAX;
    d->float_conf.noseangling_speed = CFG_DFLT_NOSEANGLING_SPEED;
    d->float_conf.startup_pushstart_enabled = CFG_DFLT_PUSHSTART_ENABLED;
    d->float_conf.startup_delay_switch_half = CFG_DFLT_STARTUP_DELAY_SWITCH_HALF;
    d->float_conf.startup_simplestart_enabled = CFG_DFLT_SIMPLESTART_ENABLED;
    d->float_conf.startup_dirtylandings_enabled = CFG_DFLT_DIRTYLANDINGS_ENABLED;

    reconfigure(d);
}

/**
 * cmd_runtime_tune_tilt: Extract settings from 20byte message but don't write to EEPROM!
 */
static void cmd_runtime_tune_tilt(Data *d, unsigned char *cfg, int len) {
    unused(len);
    unsigned int flags = cfg[0];
    bool duty_beep = flags & 0x1;
    d->float_conf.is_dutybeep_enabled = duty_beep;
    float retspeed = cfg[1];
    if (retspeed > 0) {
        d->float_conf.tiltback_return_speed = retspeed / 10;
    }
    d->float_conf.tiltback_duty = (float) cfg[2] / 100.0;
    d->float_conf.tiltback_duty_angle = (float) cfg[3] / 10.0;
    d->float_conf.tiltback_duty_speed = (float) cfg[4] / 10.0;
    if (len >= 6) {
        d->float_conf.tiltback_speed = (float) cfg[5];
    }

    beep_alert(d, 3, 0);
}

/**
 * cmd_runtime_tune_other		Extract settings from 20byte message but don't write to
 * EEPROM!
 */
static void cmd_runtime_tune_other(Data *d, unsigned char *cfg, int len) {
    unsigned int flags = cfg[0];
    d->beeper_enabled = ((flags & 0x2) == 2);
    d->float_conf.fault_reversestop_enabled = ((flags & 0x4) == 4);
    d->float_conf.fault_is_dual_switch = ((flags & 0x8) == 8);
    d->float_conf.fault_darkride_enabled = ((flags & 0x10) == 0x10);
    bool dirty_landings = ((flags & 0x20) == 0x20);
    d->float_conf.startup_simplestart_enabled = ((flags & 0x40) == 0x40);
    d->float_conf.startup_pushstart_enabled = ((flags & 0x80) == 0x80);

    d->float_conf.is_beeper_enabled = d->beeper_enabled;
    d->float_conf.startup_dirtylandings_enabled = dirty_landings;

    // startup
    float ctrspeed = cfg[1];
    float pitchtolerance = cfg[2];
    float rolltolerance = cfg[3];
    float brakecurrent = cfg[4];
    float clickcurrent = cfg[5];

    d->float_conf.startup_speed = ctrspeed;
    d->float_conf.startup_pitch_tolerance = pitchtolerance / 10;
    d->float_conf.startup_roll_tolerance = rolltolerance;
    d->float_conf.brake_current = brakecurrent / 2;
    d->float_conf.startup_click_current = clickcurrent;

    // nose angling
    float tiltconst = cfg[6] - 100;
    float tiltspeed = cfg[7];
    int tilterpm = cfg[8] * 100;
    float tiltvarrate = cfg[9];
    float tiltvarmax = cfg[10];

    if (fabsf(tiltconst) <= 20) {
        d->float_conf.tiltback_constant = tiltconst / 2;
        d->float_conf.tiltback_constant_erpm = tilterpm;
        if (tiltspeed > 0) {
            d->float_conf.noseangling_speed = tiltspeed / 10;
        }
        d->float_conf.tiltback_variable = tiltvarrate / 100;
        if (tiltvarmax > 100) {
            // numbers above 100 are negative
            d->float_conf.tiltback_variable_max = (tiltvarmax - 100) / (-10);
        } else {
            d->float_conf.tiltback_variable_max = tiltvarmax / 10;
        }
        d->float_conf.tiltback_variable_erpm = cfg[11] * 100;
    }

    if (len >= 14) {
        int inputtilt = cfg[12] & 0x3;
        if (inputtilt <= INPUTTILT_PPM) {
            d->float_conf.inputtilt_remote_type = inputtilt;
            if (inputtilt > 0) {
                d->float_conf.inputtilt_angle_limit = cfg[12] >> 2;
                // inputtilt_speed was removed
                // d->float_conf.inputtilt_speed = cfg[13];
            }
        }
    }

    if (len >= 15) {
        int flags2 = cfg[14];
        // bits 0 & 1:
        d->float_conf.fault_moving_fault_disabled = ((flags2 & 0x1) == 0x1);
        d->float_conf.is_footbeep_enabled = ((flags2 & 0x2) == 0x2);
        d->switch_warn_beep_erpm = d->float_conf.is_footbeep_enabled ? 2000 : 100000;
        // bits 2 & 3:
        int pbmode = (flags2 >> 2) & 0x3;
        d->float_conf.parking_brake_mode = pbmode;
    }

    reconfigure(d);
}

void cmd_remote(Data *d, uint8_t *buf, int len) {
    if (len < 1) {
        return;
    }

    int8_t val = buf[0];
    if (val == -128) {
        return;
    }

    remote_command_input(&d->remote, val / 127.0f, &d->time, &d->float_conf);
}

static void cmd_flywheel_toggle(Data *d, unsigned char *cfg, int len) {
    if ((cfg[0] & 0x80) == 0) {
        return;
    }

    // Only proceed in NORMAL or FLYWHEEL mode
    if (d->state.mode != MODE_NORMAL && d->state.mode != MODE_FLYWHEEL) {
        return;
    }

    // If state is not READY, only proceed if mode is FLYWHEEL
    // (i.e. don't allow to turn FLYWHEEL on in any other mode than READY)
    if (d->state.state != STATE_READY && d->state.mode != MODE_FLYWHEEL) {
        return;
    }

    // cfg[0]: Command (0 = stop, 1 = start)
    // All of the below are mandatory, but can be 0 to just use defaults
    // cfg[1]: AngleP: kp*10 (e.g. 90: P=9.0)
    // cfg[2]: RateP:  kp2*100 (e.g. 50: RateP=0.5)
    // cfg[3]: Duty TB Angle * 10
    // cfg[4]: Duty TB Duty %
    // cfg[5]: Allow Abort via footpad (1 = do allow, 0 = don't allow)
    // Optional:
    // cfg[6]: Duty TB Speed in deg/sec
    int command = cfg[0] & 0x7F;
    if (command == 0) {
        // Ensure PID won't run with the wrong pitch by stopping before mode change
        state_flywheel_off(&d->state);
        flywheel_stop(d);
        return;
    }

    d->state.mode = MODE_FLYWHEEL;
    if (d->imu.flywheel_pitch_offset == 0 || command == 2) {
        // accidental button press?? board isn't evn close to being upright
        if (fabsf(d->imu.pitch) < 70) {
            d->state.mode = MODE_NORMAL;
            return;
        }

        imu_set_flywheel_offsets(&d->imu);
        beep_alert(d, 1, 1);
    } else {
        beep_alert(d, 3, 0);
    }
    d->flywheel_abort = false;

    // Tighter startup/fault tolerances
    d->startup_pitch_tolerance = 0.2;
    d->float_conf.startup_pitch_tolerance = 0.2;
    d->float_conf.startup_roll_tolerance = 25;
    d->float_conf.fault_pitch = 6;
    d->float_conf.fault_roll = 35;  // roll can fluctuate significantly in the upright position
    if (command & 0x4) {
        d->float_conf.fault_roll = 90;
    }
    d->float_conf.fault_delay_pitch = 50;  // 50ms delay should help filter out IMU noise
    d->float_conf.fault_delay_roll = 50;  // 50ms delay should help filter out IMU noise

    // Aggressive P with some D (aka Rate-P) for Mahony kp=0.3
    d->float_conf.kp = 8.0;
    d->float_conf.kp2 = 0.3;

    if (cfg[1] > 0) {
        d->float_conf.kp = cfg[1] * 0.1f;
    }
    if (cfg[2] > 0) {
        d->float_conf.kp2 = cfg[2] * 0.01f;
    }

    d->float_conf.tiltback_duty_angle = 2;
    d->float_conf.tiltback_duty = 0.1;
    d->float_conf.tiltback_duty_speed = 5;
    d->float_conf.tiltback_return_speed = 5;

    if (cfg[3] > 0) {
        d->float_conf.tiltback_duty_angle = cfg[3] * 0.1f;
    }
    if (cfg[4] > 0) {
        d->float_conf.tiltback_duty = cfg[4] * 0.01f;
    }
    if ((len > 6) && (cfg[6] > 1) && (cfg[6] < 100)) {
        d->float_conf.tiltback_duty_speed = cfg[6] * 0.5f;
        d->float_conf.tiltback_return_speed = cfg[6] * 0.5f;
    }

    // Disable I-term and all tune modifiers and tilts
    d->float_conf.ki = 0;
    d->float_conf.kp_brake = 1;
    d->float_conf.kp2_brake = 1;
    d->float_conf.brkbooster_angle = 100;
    d->float_conf.booster_angle = 100;
    d->float_conf.torquetilt_strength = 0;
    d->float_conf.torquetilt_strength_regen = 0;
    d->float_conf.atr_strength_up = 0;
    d->float_conf.atr_strength_down = 0;
    d->float_conf.turntilt_strength = 0;
    d->float_conf.tiltback_constant = 0;
    d->float_conf.tiltback_variable = 0;
    d->float_conf.brake_current = 0;
    d->float_conf.fault_darkride_enabled = false;
    d->float_conf.fault_reversestop_enabled = false;
    d->float_conf.tiltback_constant = 0;
    d->tiltback_variable_max_erpm = 0;
    d->tiltback_variable = 0;
}

void flywheel_stop(Data *d) {
    beep_on(d, 1);
    d->state.mode = MODE_NORMAL;
    read_cfg_from_eeprom(d);
    configure(d);
}

static void cmd_realtime_data_internal_ids() {
    static const int bufsize = 2 + 2 + ITEMS_IDS_SIZE(RT_DATA_ALL_ITEMS);
    uint8_t buffer[bufsize];
    int32_t ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_REALTIME_DATA_INTERNAL_IDS;

#define ADD_ID(target, id) buffer_append_string(buffer, id, &ind);
    // Send string ids of the realtime data items. The format is:
    // IDS_COUNT (1B)
    // [
    //   ID_LENTGTH (1B)
    //   [ID_CHARS] (number of chars equal to ID_LENGTH, terminal null omitted)
    // ] (ids one after another, times IDS_COUNT)
    //
    // The pattern is repeated twice, the first set of ids is realtime data
    // that is always sent, the second set of ids is realtime _runtime_
    // data, only sent when the board is engaged.
    buffer[ind++] = ITEMS_COUNT(RT_DATA_ITEMS);
    VISIT(RT_DATA_ITEMS, ADD_ID);
    buffer[ind++] = ITEMS_COUNT(RT_DATA_RUNTIME_ITEMS);
    VISIT(RT_DATA_RUNTIME_ITEMS, ADD_ID);
#undef ADD_ID

    SEND_APP_DATA(buffer, bufsize, ind);
}

static uint8_t encode_extra_flags(const DataRecord *dr) {
    return dr->recording;
}

static uint32_t encode_state_flags(
    const State *state, const FootpadSensor *footpad, const AlertTracker *at, uint8_t beep_reason
) {
    uint32_t res = 0;
    res |= state->mode << 28 | state->state << 24;
    res |= footpad->state << 22 | state->charging << 21 | at->fatal_error << 20 |
        state->darkride << 17 | state->wheelslip << 16;
    res |= state->sat << 12 | state->stop_condition << 8;
    res |= beep_reason;

    return res;
}

static void cmd_realtime_data_internal(Data *d) {
    static const int bufsize = 16 + ITEMS_COUNT(RT_DATA_ALL_ITEMS) * 2 + 9;
    uint8_t buffer[bufsize];
    int32_t ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_REALTIME_DATA_INTERNAL;

    // mask indicates what groups of data are sent, to prevent sending data
    // that are not useful in a given state
    uint8_t mask = 0;
    if (d->state.state == STATE_RUNNING) {
        mask |= 0x1;
    }

    if (d->state.charging) {
        mask |= 0x2;
    }

    mask |= 0x4;  // Append active alerts mask, always appended from now on

    buffer[ind++] = mask;

    buffer[ind++] = encode_extra_flags(&d->data_record);

    buffer_append_uint32(buffer, d->time.now, &ind);

    buffer_append_uint32(
        buffer, encode_state_flags(&d->state, &d->footpad, &d->alert_tracker, d->beep_reason), &ind
    );

#define WRITE_VALUE(target, id) buffer_append_float16_auto(buffer, d->target, &ind);
    VISIT(RT_DATA_ITEMS, WRITE_VALUE);

    if (d->state.state == STATE_RUNNING) {
        VISIT(RT_DATA_RUNTIME_ITEMS, WRITE_VALUE);
    }
#undef WRITE_VALUE

    if (d->state.charging) {
        buffer_append_float16_auto(buffer, d->charging.current, &ind);
        buffer_append_float16_auto(buffer, d->charging.voltage, &ind);
    }

    buffer_append_uint32(buffer, d->alert_tracker.active_alert_mask, &ind);
    buffer_append_uint32(buffer, 0, &ind);  // extra 32 bits for more flags if needed
    buffer[ind++] = d->alert_tracker.fw_fault_code;

    SEND_APP_DATA(buffer, bufsize, ind);
}

static void add_rt_item(
    uint8_t *buffer, int32_t *ind, uint32_t mask, uint32_t item_bit, float value, bool use_float32
) {
    if (!(mask & item_bit)) {
        return;
    }

    if (use_float32) {
        buffer_append_float32_auto(buffer, value, ind);
    } else {
        buffer_append_float16_auto(buffer, value, ind);
    }
}

enum {
    RT_MASK1_EXTRA_FLAGS = 1 << 0,
    RT_MASK1_STATE_FLAGS = 1 << 1,
    // spare slots
    RT_MASK1_SPEED = 1 << 6,
    RT_MASK1_ERPM = 1 << 7,
    RT_MASK1_CURRENT = 1 << 8,
    RT_MASK1_DIR_CURRENT = 1 << 9,
    RT_MASK1_FILT_CURRENT = 1 << 10,
    RT_MASK1_DUTY_CYCLE = 1 << 11,
    RT_MASK1_BATTERY_VOLTAGE = 1 << 12,
    RT_MASK1_BATTERY_CURRENT = 1 << 13,
    RT_MASK1_BATTERY_SOC = 1 << 14,
    RT_MASK1_MOSFET_TEMP = 1 << 15,
    RT_MASK1_MOTOR_TEMP = 1 << 16,
    RT_MASK1_PITCH = 1 << 17,
    RT_MASK1_BALANCE_PITCH = 1 << 18,
    RT_MASK1_ROLL = 1 << 19,
    RT_MASK1_ADC_LEFT = 1 << 20,
    RT_MASK1_ADC_RIGHT = 1 << 21,
    RT_MASK1_REMOTE_INPUT = 1 << 22,
    RT_MASK1_SETPOINT = 1 << 23,
    RT_MASK1_ATR_SETPOINT = 1 << 24,
    RT_MASK1_BRAKE_TILT_SETPOINT = 1 << 25,
    RT_MASK1_TORQUE_TILT_SETPOINT = 1 << 26,
    RT_MASK1_TURN_TILT_SETPOINT = 1 << 27,
    RT_MASK1_REMOTE_SETPOINT = 1 << 28,
    RT_MASK1_BALANCE_CURRENT = 1 << 29,
    RT_MASK1_LOOP_FREQUENCY = 1 << 30,
};

enum {
    RT_MASK2_ODOMETER = 1 << 0,
    RT_MASK2_DISTANCE_ABS = 1 << 1,
    RT_MASK2_CHARGING_VOLTAGE = 1 << 2,
    RT_MASK2_CHARGING_CURRENT = 1 << 3,
    RT_MASK2_AMP_HOURS = 1 << 4,
    RT_MASK2_AMP_HOURS_CHARGED = 1 << 5,
    RT_MASK2_WATT_HOURS = 1 << 6,
    RT_MASK2_WATT_HOURS_CHARGED = 1 << 7,
    RT_MASK2_MOTOR_ID = 1 << 8,  // The FOC direct axis motor current
    RT_MASK2_GNSS_LAT = 1 << 9,
    RT_MASK2_GNSS_LON = 1 << 10,
    RT_MASK2_GNSS_ALTITUDE = 1 << 11,
    RT_MASK2_GNSS_SPEED = 1 << 12,
    RT_MASK2_GNSS_ACCURACY = 1 << 13,
    RT_MASK2_GNSS_LAST_UPDATE = 1 << 14,
};

static void cmd_realtime_data(Data *d, uint8_t *buf, int len) {
    if (len < 5) {
        return;
    }

    int32_t ind = 0;
    uint8_t control_flags = buf[ind++];
    bool use_f32 = control_flags & 0x1;

    uint32_t mask1 = buffer_get_uint32(buf, &ind);
    uint32_t mask2 = 0;

    if (len >= 9) {
        mask2 = buffer_get_uint32(buf, &ind);
    }

    // 11B header + 4B time + (64 fields * 4B) + (2 * 4B extra for GNSS lat/lon float64s)
    static const int bufsize = 279;
    uint8_t buffer[bufsize];
    ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_REALTIME_DATA;

    buffer[ind++] = control_flags;
    buffer_append_uint32(buffer, mask1, &ind);
    buffer_append_uint32(buffer, mask2, &ind);

    buffer_append_uint32(buffer, d->time.now, &ind);

    if (mask1 & RT_MASK1_EXTRA_FLAGS) {
        buffer[ind++] = encode_extra_flags(&d->data_record);
    }

    if (mask1 & RT_MASK1_STATE_FLAGS) {
        buffer_append_uint32(
            buffer,
            encode_state_flags(&d->state, &d->footpad, &d->alert_tracker, d->beep_reason),
            &ind
        );
    }

    // MASK1
    add_rt_item(buffer, &ind, mask1, RT_MASK1_SPEED, d->motor.speed, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_ERPM, d->motor.erpm, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_CURRENT, d->motor.current, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_DIR_CURRENT, d->motor.dir_current, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_FILT_CURRENT, d->motor.filt_current.value, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_DUTY_CYCLE, d->motor.duty_cycle.value, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_BATTERY_VOLTAGE, d->motor.batt_voltage, use_f32);
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_BATTERY_CURRENT, d->motor.batt_current.value, use_f32
    );
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_BATTERY_SOC, VESC_IF->mc_get_battery_level(NULL), use_f32
    );
    add_rt_item(buffer, &ind, mask1, RT_MASK1_MOSFET_TEMP, d->motor.mosfet_temp, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_MOTOR_TEMP, d->motor.motor_temp, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_PITCH, d->imu.pitch, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_BALANCE_PITCH, d->imu.balance_pitch, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_ROLL, d->imu.roll, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_ADC_LEFT, d->footpad.adc_left, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_ADC_RIGHT, d->footpad.adc_right, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_REMOTE_INPUT, d->remote.input, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_SETPOINT, d->setpoint, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_ATR_SETPOINT, d->atr.setpoint.value, use_f32);
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_BRAKE_TILT_SETPOINT, d->brake_tilt.setpoint.value, use_f32
    );
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_TORQUE_TILT_SETPOINT, d->torque_tilt.setpoint.value, use_f32
    );
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_TURN_TILT_SETPOINT, d->turn_tilt.setpoint.value, use_f32
    );
    add_rt_item(buffer, &ind, mask1, RT_MASK1_REMOTE_SETPOINT, d->remote.setpoint.value, use_f32);
    add_rt_item(buffer, &ind, mask1, RT_MASK1_BALANCE_CURRENT, d->balance_current.value, use_f32);
    add_rt_item(
        buffer, &ind, mask1, RT_MASK1_LOOP_FREQUENCY, d->imu_freq_tracker.frequency, use_f32
    );

    // MASK2
    if (mask2 & RT_MASK2_ODOMETER) {
        buffer_append_uint32(buffer, VESC_IF->mc_get_odometer(), &ind);
    }
    add_rt_item(
        buffer, &ind, mask2, RT_MASK2_DISTANCE_ABS, VESC_IF->mc_get_distance_abs(), use_f32
    );
    add_rt_item(buffer, &ind, mask2, RT_MASK2_CHARGING_VOLTAGE, d->charging.voltage, use_f32);
    add_rt_item(buffer, &ind, mask2, RT_MASK2_CHARGING_CURRENT, d->charging.current, use_f32);
    add_rt_item(buffer, &ind, mask2, RT_MASK2_AMP_HOURS, VESC_IF->mc_get_amp_hours(false), use_f32);
    add_rt_item(
        buffer,
        &ind,
        mask2,
        RT_MASK2_AMP_HOURS_CHARGED,
        VESC_IF->mc_get_amp_hours_charged(false),
        use_f32
    );
    add_rt_item(
        buffer, &ind, mask2, RT_MASK2_WATT_HOURS, VESC_IF->mc_get_watt_hours(false), use_f32
    );
    add_rt_item(
        buffer,
        &ind,
        mask2,
        RT_MASK2_WATT_HOURS_CHARGED,
        VESC_IF->mc_get_watt_hours_charged(false),
        use_f32
    );
    add_rt_item(buffer, &ind, mask2, RT_MASK2_MOTOR_ID, VESC_IF->foc_get_id(), use_f32);

    // GNSS fields - lat/lon are always float64, the rest follow the use_f32 flag
    // Note: lat/lon are 8 byte values and the updates are not synchronized, so
    // it's possible to hit the exact moment between the high and low side
    // being updated and get an inconsistent read (different GNSS values are
    // obviously not synchronised between each other either).
    if (mask2 &
        (RT_MASK2_GNSS_LAT | RT_MASK2_GNSS_LON | RT_MASK2_GNSS_ALTITUDE | RT_MASK2_GNSS_SPEED |
         RT_MASK2_GNSS_ACCURACY | RT_MASK2_GNSS_LAST_UPDATE)) {
        volatile gnss_data *gnss = VESC_IF->mc_gnss();
        if (mask2 & RT_MASK2_GNSS_LAT) {
            buffer_append_float64(buffer, gnss->lat, &ind);
        }
        if (mask2 & RT_MASK2_GNSS_LON) {
            buffer_append_float64(buffer, gnss->lon, &ind);
        }
        add_rt_item(buffer, &ind, mask2, RT_MASK2_GNSS_ALTITUDE, gnss->height, use_f32);
        add_rt_item(buffer, &ind, mask2, RT_MASK2_GNSS_SPEED, gnss->speed * 3.6f, use_f32);
        add_rt_item(buffer, &ind, mask2, RT_MASK2_GNSS_ACCURACY, gnss->hdop, use_f32);
        if (mask2 & RT_MASK2_GNSS_LAST_UPDATE) {
            buffer_append_uint32(buffer, gnss->last_update, &ind);
        }
    }

    SEND_APP_DATA(buffer, bufsize, ind);
}

static void buffer_append_fault_name(uint8_t *buffer, mc_fault_code code, int32_t *index) {
    const char *str = VESC_IF->mc_fault_to_string(code);
    uint32_t length = strlen(str);
    if (length > 11 && str[0] == 'F') {
        str += 11;
    }
    buffer_append_string_max(buffer, str, index, 50);
}

static void cmd_alerts_list(const AlertTracker *at, uint8_t *buf, size_t len) {
    // Note: Accessing the circular buffer from multiple threads is racey.
    // Needs locking, but locking in the control loop is undesirable. Once
    // alert checking is outside the control loop thread, locking can be added.
    time_t since = 0;
    if (len >= 4) {
        int32_t ind = 0;
        since = buffer_get_uint32(buf, &ind);
    }

    uint8_t buffer[SEND_BUF_MAX_SIZE];
    int32_t ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_ALERTS_LIST;

    buffer_append_uint32(buffer, at->active_alert_mask, &ind);
    buffer_append_uint32(buffer, 0, &ind);  // extra 32 bits for more flags if needed
    buffer[ind++] = at->fw_fault_code;
    if (at->fw_fault_code != FAULT_CODE_NONE) {
        buffer_append_fault_name(buffer, at->fw_fault_code, &ind);
    }

    int size_index = ind++;
    uint8_t size = circular_buffer_size(&at->alert_buffer);
    uint8_t real_size = 0;
    for (uint8_t i = 0; i < size; ++i) {
        AlertRecord alert;
        circular_buffer_get(&at->alert_buffer, i, &alert);

        if (alert.time > since) {
            // 7 bytes fixed and at most 50 bytes string with one byte for size
            if (ind + 7 + 51 > SEND_BUF_MAX_SIZE) {
                // if we can't fit into the message buffer, we only send what we can
                break;
            }

            buffer_append_uint32(buffer, alert.time, &ind);
            buffer[ind++] = alert.id;
            buffer[ind++] = alert.active;
            buffer[ind++] = alert.code;
            if (alert.code != FAULT_CODE_NONE) {
                buffer_append_fault_name(buffer, alert.code, &ind);
            }
            ++real_size;
        }
    }

    buffer[size_index] = real_size;

    SEND_APP_DATA(buffer, SEND_BUF_MAX_SIZE, ind);
}

static void cmd_alerts_control(AlertTracker *at, uint8_t *buf, size_t len) {
    if (len < 1) {
        return;
    }
    uint8_t command = buf[0];
    if (command == 1) {  // clear fatal error
        alert_tracker_clear_fatal(at);
    }
}

static void lights_control_request(Leds *leds, uint8_t *buffer, size_t len, LcmData *lcm) {
    if (len < 5) {
        return;
    }

    int32_t ind = 0;
    uint32_t mask = buffer_get_uint32(buffer, &ind);

    if ((mask & 0xff) != 0) {
        uint8_t value = buffer[ind++];

        if (mask & 0x1) {
            leds_set_enabled(leds, value & 0x1);
        }

        if (mask & 0x2) {
            leds_set_headlights_enabled(leds, value & 0x2);
        }

        lcm_configure(lcm, leds);
    }
}

static void lights_control_response(const Leds *leds) {
    static const int bufsize = 3;
    uint8_t buffer[bufsize];
    int32_t ind = 0;

    buffer[ind++] = 101;  // Package ID
    buffer[ind++] = COMMAND_LIGHTS_CONTROL;

    const LedsRuntimeStatus *status = leds_get_runtime_status(leds);
    buffer[ind++] = status->headlights_enabled << 1 | status->enabled;

    SEND_APP_DATA(buffer, bufsize, ind);
}

static void cmd_info(const Data *d, unsigned char *buf, int len) {
    static const int bufsize = 4 + 20 + 3 + 20 + 13;
    uint8_t version = 1;
    int32_t i = 0;

    if (len > 0) {
        version = buf[i++];
    }

    int32_t ind = 0;
    uint8_t send_buffer[bufsize];
    send_buffer[ind++] = 101;  // Package ID
    send_buffer[ind++] = COMMAND_INFO;

    switch (version) {
    case 1:
        send_buffer[ind++] = MAJOR_VERSION * 10 + MINOR_VERSION;
        send_buffer[ind++] = 1;  // build number

        // Backwards compatibility for the LED type - external used to be 3
        uint8_t led_type = d->float_conf.hardware.leds.mode;
        if (led_type & LED_MODE_EXTERNAL) {
            led_type = 3;
        }

        // Send the full type here. This is redundant with cmd_light_info. It
        // likely shouldn't be here, as the type can be reconfigured and the
        // app would need to reconnect to pick up the change from this command.
        send_buffer[ind++] = led_type;
        break;
    case 2:
    // in case of unknown version, respond with the highest one that we know
    default: {
        uint8_t flags = 0;
        if (version == 2 && len > 1) {
            flags = buf[i++];
        }

        send_buffer[ind++] = 2;  // actual COMMAND_INFO version
        send_buffer[ind++] = flags;  // the flags repeated in the response

        buffer_append_string_fixed(send_buffer, PACKAGE_NAME, &ind, 20);

        send_buffer[ind++] = MAJOR_VERSION;
        send_buffer[ind++] = MINOR_VERSION;
        send_buffer[ind++] = PATCH_VERSION;

        buffer_append_string_fixed(send_buffer, VERSION_SUFFIX, &ind, 20);
        buffer_append_uint32(send_buffer, GIT_HASH, &ind);

        buffer_append_uint32(send_buffer, SYSTEM_TICK_RATE_HZ, &ind);
        uint32_t capabilities = 0;
        if (data_recorder_has_capability(&d->data_record)) {
            capabilities |= 1 << 31;
        }
        if (d->float_conf.hardware.leds.mode != LED_MODE_OFF) {
            capabilities |= 1;
            if (d->float_conf.hardware.leds.mode & LED_MODE_EXTERNAL) {
                capabilities |= 1 << 1;
            }
        }

        // Note: The last_update timestamp overflows every ~4.97 days and it can
        // end up being 0 for a 100us time frame, during which the package will
        // report no GNSS capability, this extremely niche case is not handled.
        if (VESC_IF->mc_gnss()->last_update != 0) {
            capabilities |= 1 << 2;
        }

        buffer_append_uint32(send_buffer, capabilities, &ind);

        uint8_t extra_flags = 0;
        send_buffer[ind++] = extra_flags;
    }
    }

    SEND_APP_DATA(send_buffer, bufsize, ind);
}

// Handler for incoming app commands
static void on_command_received(unsigned char *buffer, unsigned int len) {
    Data *d = (Data *) ARG;
    if (len < 2) {
        log_error("Received command data too short: %u bytes.", len);
        return;
    }

    uint8_t magicnr = buffer[0];
    uint8_t command = buffer[1];
    if (magicnr != 101) {
        log_error("Invalid Package ID: %u", (unsigned) magicnr);
        return;
    }

    switch (command) {
    case COMMAND_INFO: {
        cmd_info(d, &buffer[2], len - 2);
        return;
    }
    case COMMAND_GET_RTDATA: {
        send_realtime_data(d);
        return;
    }
    case COMMAND_RT_TUNE: {
        cmd_runtime_tune(d, &buffer[2], len - 2);
        return;
    }
    case COMMAND_TUNE_OTHER: {
        if (len >= 14) {
            cmd_runtime_tune_other(d, &buffer[2], len - 2);
        } else {
            log_error("Command data length incorrect: %u", len);
        }
        return;
    }
    case COMMAND_TUNE_TILT: {
        if (len >= 7) {
            cmd_runtime_tune_tilt(d, &buffer[2], len - 2);
        } else {
            log_error("Command data length incorrect: %u", len);
        }
        return;
    }
    case COMMAND_REMOTE: {
        cmd_remote(d, &buffer[2], len - 2);
        return;
    }
    case COMMAND_CFG_RESTORE: {
        read_cfg_from_eeprom(d);
        return;
    }
    case COMMAND_TUNE_DEFAULTS: {
        cmd_tune_defaults(d);
        return;
    }
    case COMMAND_CFG_SAVE: {
        write_cfg_to_eeprom(d);
        return;
    }
    case COMMAND_PRINT_INFO: {
        cmd_print_info(d);
        return;
    }
    case COMMAND_GET_ALLDATA: {
        if (len == 3) {
            cmd_send_all_data(d, buffer[2]);
        } else {
            log_error("Command data length incorrect: %u", len);
        }
        return;
    }
    case COMMAND_EXPERIMENT: {
        cmd_experiment(d, &buffer[2]);
        return;
    }
    case COMMAND_LOCK: {
        cmd_lock(d, &buffer[2]);
        return;
    }
    case COMMAND_HANDTEST: {
        cmd_handtest(d, &buffer[2]);
        return;
    }
    case COMMAND_BOOSTER: {
        if (len == 6) {
            cmd_booster(d, &buffer[2]);
        } else {
            log_error("Command data length incorrect: %u", len);
        }
        return;
    }
    case COMMAND_FLYWHEEL: {
        if (len >= 8) {
            cmd_flywheel_toggle(d, &buffer[2], len - 2);
        } else {
            log_error("Command data length incorrect: %u", len);
        }
        return;
    }
    case COMMAND_LCM_POLL: {
        lcm_poll_request(&d->lcm, &buffer[2], len - 2);
        lcm_poll_response(&d->lcm, &d->state, d->footpad.state, &d->motor, d->imu.pitch);
        return;
    }
    case COMMAND_LCM_LIGHT_INFO: {
        lcm_light_info_response(&d->lcm);
        return;
    }
    case COMMAND_LCM_LIGHT_CTRL: {
        lcm_light_ctrl_request(&d->lcm, &buffer[2], len - 2);
        return;
    }
    case COMMAND_LCM_DEVICE_INFO: {
        lcm_device_info_response(&d->lcm);
        return;
    }
    case COMMAND_LCM_GET_BATTERY: {
        lcm_get_battery_response(&d->lcm);
        return;
    }
    case COMMAND_CHARGING_STATE: {
        charging_state_request(&d->charging, &buffer[2], len - 2, &d->state);
        return;
    }
    case COMMAND_REALTIME_DATA_INTERNAL: {
        cmd_realtime_data_internal(d);
        return;
    }
    case COMMAND_REALTIME_DATA_INTERNAL_IDS: {
        cmd_realtime_data_internal_ids();
        return;
    }
    case COMMAND_REALTIME_DATA: {
        cmd_realtime_data(d, &buffer[2], len - 2);
        return;
    }
    case COMMAND_LIGHTS_CONTROL: {
        lights_control_request(&d->leds, &buffer[2], len - 2, &d->lcm);
        lights_control_response(&d->leds);
        return;
    }
    case COMMAND_DATA_RECORD: {
        data_recorder_request(&d->data_record, &buffer[2], len - 2);
        return;
    }
    case COMMAND_ALERTS_LIST: {
        cmd_alerts_list(&d->alert_tracker, &buffer[2], len - 2);
        return;
    }
    case COMMAND_ALERTS_CONTROL: {
        cmd_alerts_control(&d->alert_tracker, &buffer[2], len - 2);
        return;
    }
    default: {
        if (!VESC_IF->app_is_output_disabled()) {
            log_error("Unknown command received: %u", command);
        }
    }
    }
}

// Called from Lisp on init to pass in the version info of the firmware
static lbm_value ext_set_fw_version(lbm_value *args, lbm_uint argn) {
    Data *d = (Data *) ARG;
    if (argn > 2) {
        d->fw_version_major = VESC_IF->lbm_dec_as_i32(args[0]);
        d->fw_version_minor = VESC_IF->lbm_dec_as_i32(args[1]);
        d->fw_version_beta = VESC_IF->lbm_dec_as_i32(args[2]);
    }
    return VESC_IF->lbm_enc_sym_true;
}

// Called from Lisp to pass in values from the bms. Stores BMS values if
// arguments are passed in and BMS integration is enabled.
//
// Always returns whether BMS integration is enabled.
static lbm_value ext_bms(lbm_value *args, lbm_uint argn) {
    Data *d = (Data *) ARG;

    if (argn > 5 && d->float_conf.bms.enabled) {
        d->bms.cell_lv = VESC_IF->lbm_dec_as_float(args[0]);
        d->bms.cell_hv = VESC_IF->lbm_dec_as_float(args[1]);
        d->bms.cell_lt = VESC_IF->lbm_dec_as_i32(args[2]);
        d->bms.cell_ht = VESC_IF->lbm_dec_as_i32(args[3]);
        d->bms.bms_ht = VESC_IF->lbm_dec_as_i32(args[4]);
        d->bms.msg_age = VESC_IF->lbm_dec_as_float(args[5]);
        timer_refresh(&d->time, &d->bms.push_timer);
    }

    return d->float_conf.bms.enabled ? VESC_IF->lbm_enc_sym_true : VESC_IF->lbm_enc_sym_nil;
}

// Used to send the current or default configuration to VESC Tool.
static int get_cfg(uint8_t *buffer, bool is_default) {
    Data *d = (Data *) ARG;

    RefloatConfig *cfg;
    if (is_default) {
        cfg = VESC_IF->malloc(sizeof(RefloatConfig));
        if (!cfg) {
            log_error("Failed to send default config to VESC tool: Out of memory.");
            return 0;
        }
        confparser_set_defaults_refloatconfig(cfg);
    } else {
        cfg = &d->float_conf;
    }

    int res = confparser_serialize_refloatconfig(buffer, cfg);

    if (is_default) {
        VESC_IF->free(cfg);
    }

    return res;
}

// Used to set and write configuration from VESC Tool.
static bool set_cfg(uint8_t *buffer) {
    Data *d = (Data *) ARG;

    // don't let users use the Refloat Cfg "write" button in special modes
    if (d->state.mode != MODE_NORMAL) {
        return false;
    }

    bool res = confparser_deserialize_refloatconfig(buffer, &d->float_conf);

    // don't allow to disable the package in the RUNNING state
    if (d->state.state == STATE_RUNNING) {
        d->float_conf.disabled = false;
    }

    // Always reset the is_default flag on writing - whatever we write we
    // consider to not be the default config anymore
    d->float_conf.meta.is_default = false;

    // Store to EEPROM
    if (res) {
        write_cfg_to_eeprom(d);
        configure(d);
    }

    return res;
}

static int get_cfg_xml(uint8_t **buffer) {
    // Note: As the address of data_refloatconfig_ is not known
    // at compile time it will be relative to where it is in the
    // linked binary. Therefore we add PROG_ADDR to it so that it
    // points to where it ends up on the STM32.
    *buffer = data_refloatconfig_ + PROG_ADDR;
    return DATA_REFLOATCONFIG__SIZE;
}

// Called when code is stopped
static void stop(void *arg) {
    Data *d = (Data *) arg;
    VESC_IF->imu_set_read_callback(NULL);
    VESC_IF->set_app_data_handler(NULL);
    VESC_IF->conf_custom_clear_configs();
    if (d->aux_thread) {
        VESC_IF->request_terminate(d->aux_thread);
    }
    if (d->main_thread) {
        VESC_IF->request_terminate(d->main_thread);
    }
    log_msg("Terminating.");
    motor_data_destroy(&d->motor);
    leds_destroy(&d->leds);
    VESC_IF->free(d);
}

INIT_FUN(lib_info *info) {
    INIT_START
    log_msg("Initializing " PACKAGE_NAME " " PACKAGE_VERSION " (%x)", GIT_HASH);

    Data *d = VESC_IF->malloc(sizeof(Data));
    if (!d) {
        log_error("Out of memory, startup failed.");
        return false;
    }
    // Set the arg before calling anything, without it `Data *d = (Data *) ARG;` doesn't work
    info->arg = d;
    data_init(d);
    info->stop_fun = stop;

    // Periodically called from the aux thread. Do the first refresh here to avoid races.
    motor_data_refresh_motor_config(
        &d->motor, d->float_conf.tiltback_lv, d->float_conf.tiltback_hv
    );

    d->main_thread = VESC_IF->spawn(refloat_thd, 1536, "Refloat Main", d);
    if (!d->main_thread) {
        log_error("Failed to spawn Refloat Main thread.");
        return false;
    }

    d->aux_thread = VESC_IF->spawn(aux_thd, 1536, "Refloat Aux", d);
    if (!d->aux_thread) {
        log_error("Failed to spawn Refloat Auxiliary thread.");
        VESC_IF->request_terminate(d->main_thread);
        return false;
    }

    VESC_IF->imu_set_read_callback(imu_ref_callback);
    VESC_IF->conf_custom_add_config(get_cfg, set_cfg, get_cfg_xml);
    VESC_IF->set_app_data_handler(on_command_received);
    VESC_IF->lbm_add_extension("ext-set-fw-version", ext_set_fw_version);
    VESC_IF->lbm_add_extension("ext-bms", ext_bms);

    return true;
}

void fatal_error_terminate() {
    stop(ARG);
}
