#include "rescue/control.h"
#include <assert.h>
#include <math.h>
int main(void)
{
    drive_cal_t c = {{188.5f, 188.5f}, {56000, 56000}, 0.5f, 1.5f, 1, 350, 100, 100, 0};
    drive_t d;
    assert(drive_cal_valid(&c));
    drive_init(&d, UINT32_MAX - 5, 2, 65532);
    assert(drive_update(&d, &c, 4, 65533, 3, false) == DRIVE_OK);
    assert(d.accumulated[0] == 5 && d.accumulated[1] == 7);
    assert(drive_update(&d, &c, 14, 2, 65532, false) == DRIVE_OK);
    assert(!d.accumulated[0] && !d.accumulated[1]);
    d.requested[0] = 100;
    d.requested[1] = -100;
    bool stalled = false;
    for (uint32_t now = 24; now < 1600; now += 10) {
        drive_result_t r = drive_update(&d, &c, now, 2, 65532, true);
        assert(d.output[0] >= 0 && d.output[0] <= 100 && d.output[1] <= 0 && d.output[1] >= -100);
        if (r == DRIVE_STALL) {
            stalled = true;
            break;
        }
        assert(r == DRIVE_OK);
    }
    assert(stalled && !d.output[0] && !d.output[1]);
    assert(drive_update(&d, &c, d.last_ms + 10, 15000, 65532, true) == DRIVE_ENCODER);
    assert(drive_update(&d, &c, d.last_ms + 31, 15000, 65532, true) == DRIVE_TIMING);
    /* Field commissioning explicitly chooses this interval. Verify the low-speed regime
     * below the legacy 35 mm/s stall threshold for both physical wheel polarities. */
    c.low_progress_timeout_ms = 500;
    for (unsigned side = 0; side < 2; ++side) {
        for (int sign = -1; sign <= 1; sign += 2) {
            for (int motion = -1; motion <= 1; ++motion) {
                uint16_t raw[2] = {0, 0};
                drive_init(&d, 0, raw[0], raw[1]);
                d.requested[side] = sign * 20;
                drive_result_t r = DRIVE_OK;
                for (unsigned ms = 10; ms <= 1300 && r == DRIVE_OK; ms += 10) {
                    raw[side] = (uint16_t)(raw[side] + motion * sign * (side ? 1 : -1) * 59);
                    r = drive_update(&d, &c, ms, raw[0], raw[1], true);
                }
                assert(r == (motion > 0 ? DRIVE_OK : motion < 0 ? DRIVE_REVERSED : DRIVE_STALL));
            }
        }
    }
    drive_init(&d, 0, 0, 0);
    for (unsigned ms = 10; ms <= 1000; ms += 10) {
        d.requested[0] = ms < 350 ? 20 : ms < 600 ? 0 : -20;
        assert(drive_update(&d, &c, ms, 0, 0, true) == DRIVE_OK);
    }
    c.counts_per_turn[0] = 64;
    c.circumference_mm[0] = 400;
    drive_init(&d, 0, 0, 0);
    d.requested[0] = 1;
    for (unsigned ms = 10; ms <= 30000; ms += 10) {
        uint16_t raw = (uint16_t)(0u - (unsigned)(ms / 6250));
        assert(drive_update(&d, &c, ms, raw, 0, true) == DRIVE_OK);
    }
    c.kp = NAN;
    assert(!drive_cal_valid(&c));
    return 0;
}
