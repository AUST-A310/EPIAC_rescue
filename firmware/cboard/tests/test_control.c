#include "rescue/control.h"
#include <assert.h>
#include <math.h>
int main(void)
{
    drive_cal_t c = {{188.5f, 188.5f}, {56000, 56000}, 0.5f, 1.5f, 1, 350, 100, 100};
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
    c.kp = NAN;
    assert(!drive_cal_valid(&c));
    return 0;
}
