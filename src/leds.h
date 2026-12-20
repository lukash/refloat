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

#pragma once

#include "conf/datatypes.h"
#include "footpad_sensor.h"
#include "led_driver.h"
#include "led_strip.h"
#include "motor_data.h"
#include "state.h"

#define LEDS_REFRESH_RATE 30

typedef struct {
    LedTransition transition;
    float split;
} TransitionState;

typedef struct {
    bool enabled;
    bool headlights_enabled;
} LedsRuntimeStatus;

typedef struct {
    LedStrip status_strip;
    LedStrip front_strip;
    LedStrip rear_strip;

    const CfgLeds *cfg;

    float last_updated;
    State state;
    float pitch;
    float roll;

    float left_sensor;
    float right_sensor;

    float on_off_fade;

    float motor_utilization_threshold;
    float status_utilization_blend;
    float status_idle_blend;
    float status_idle_time;
    float status_animation_start;

    float status_on_front_blend;
    float status_on_front_idle_blend;
    float status_on_front_idle_time;
    bool board_is_upright;
    bool board_is_carried;

    LedsRuntimeStatus runtime_status;
    // represents the state of a given flag being overriden at runtime
    LedsRuntimeStatus runtime_status_overriden;

    bool headlights_on;
    bool direction_forward;
    float split_distance;
    float headlights_time;
    float animation_start;

    float confirm_animation_start;

    TransitionState headlights_trans;
    TransitionState dir_trans;

    const LedBar *front_bar;
    const LedBar *front_dir_target;
    const LedBar *front_time_target;

    const LedBar *rear_bar;
    const LedBar *rear_dir_target;
    const LedBar *rear_time_target;

    uint32_t *led_data;
    LedDriver led_driver;
} Leds;

// Board carried on its side (e.g. by the handle). Hysteresis keeps walking
// wobble from toggling the lights. Shared by internal LEDs and the LCM.
#define CARRIED_ROLL_ON 35.0f
#define CARRIED_ROLL_OFF 25.0f

static inline bool board_carried_update(bool carried, float roll_deg) {
    float r = roll_deg < 0.0f ? -roll_deg : roll_deg;
    if (r > CARRIED_ROLL_ON) {
        return true;
    } else if (r < CARRIED_ROLL_OFF) {
        return false;
    }
    return carried;
}

void leds_init(Leds *leds);

void leds_setup(Leds *leds, CfgHwLeds *hw_cfg, const CfgLeds *cfg);

void leds_configure(Leds *leds, const CfgLeds *cfg);

const LedsRuntimeStatus *leds_get_runtime_status(const Leds *leds);

void leds_set_enabled(Leds *leds, bool value);

void leds_set_headlights_enabled(Leds *leds, bool value);

void leds_update(
    Leds *leds, const State *state, const MotorData *motor, FootpadSensorState fs_state
);

void leds_status_confirm(Leds *leds);

void leds_destroy(Leds *leds);
