// Run from the repository root with
// cc -std=c99 -Wall -Wextra tests/half_switch.c src/state.c -o /tmp/half_switch && /tmp/half_switch
#include "../src/state.h"

#include <assert.h>

int main(void) {
    State state;
    state_init(&state);
    assert(state_rearm_ready(&state, false, true));

    state_engage(&state);
    state_stop(&state, STOP_SWITCH_HALF);
    // A sensor returning during the delay and staying pressed must not start the board.
    assert(!state_rearm_ready(&state, false, false));
    assert(!state_rearm_ready(&state, false, true));
    assert(!state_rearm_ready(&state, true, true));
    assert(!state_rearm_ready(&state, true, true));

    // Even after Simple Start's timeout, a single held sensor is insufficient.
    assert(!state_rearm_ready(&state, true, false));
    assert(!state_rearm_ready(&state, true, false));
    assert(state_rearm_ready(&state, true, true));
    // A fresh press outside the pitch window is still valid when the board levels out.
    assert(state_rearm_ready(&state, true, true));
    state_engage(&state);

    // Each subsequent dismount needs its own fresh press.
    state_stop(&state, STOP_SWITCH_HALF);
    assert(!state_rearm_ready(&state, true, true));
    assert(!state_rearm_ready(&state, true, false));
    assert(state_rearm_ready(&state, true, true));
    state_engage(&state);

    for (int stop = STOP_PITCH; stop <= STOP_IMU_TIMEOUT; ++stop) {
        if (stop != STOP_SWITCH_HALF) {
            state_stop(&state, (StopCondition) stop);
            assert(state_rearm_ready(&state, false, true));
            state_engage(&state);
        }
    }

    state.darkride = true;
    state_stop(&state, STOP_SWITCH_HALF);
    state.darkride = false;
    assert(state_rearm_ready(&state, false, true));
    state_engage(&state);
    state.mode = MODE_HANDTEST;
    state_stop(&state, STOP_SWITCH_HALF);
    assert(state_rearm_ready(&state, false, true));
    return 0;
}
