/* 对照双精度标量递推，覆盖导引实际使用的两状态滤波器。 */
#include "../h750/guidance.c"
#include <assert.h>
#include <stdio.h>

static void compare_covariance(float r, float q, float p1)
{
    kf2 k;
    kf2_init(&k, r, p1);
    double a = r, b = 0, c = p1;
    for (unsigned i = 0; i < 400; ++i) {
        double dt = 0.025;
        kf2_predict(&k, (float)dt, q);
        double aa = a + 2*dt*b + dt*dt*c + q*dt*dt*dt/3;
        double ab = b + dt*c + q*dt*dt/2;
        double bb = c + q*dt;
        kf2_update(&k, 0.0f, r);
        a = aa - aa*aa/(aa+r);
        b = ab - aa*ab/(aa+r);
        c = bb - ab*ab/(aa+r);
        assert(fabs(k.p00-a) < 1e-5*a);
        assert(fabs(k.p01-b) < 1e-5*b);
        assert(fabs(k.p11-c) < 1e-5*c);
        assert(k.p00*k.p11 >= k.p01*k.p01);
    }
}
static void test_vision_window(void)
{
    guide_state g;
    guide_reset(&g);
    g.found = 1;
    g.dt_us = 20000u;
    g.area_px2 = 16.0f;
    g.yaw_deg = -12.0f;
    uint32_t start = guide_vision_start_us(1);
    if (GUIDE_START_US == 800000u) assert(start == 700000u);
    for (uint32_t us = 0; us < start; us += g.dt_us) {
        g.since_trigger_us = us;
        assert(!guide_step(&g) && !g.active);
        assert(!primed && !range_primed && !lost_us && !pn_obs.state && !pn_obs.frozen);
        assert(k_los_yaw.p01 == 0 && k_los_pitch.p01 == 0 && k_range.p01 == 0);
    }
    g.since_trigger_us = start;
    assert(!guide_step(&g) && !g.active && primed && range_primed && pn_obs.state == GUIDE_AB_INIT1);
    g.since_trigger_us = GUIDE_START_US - 1u;
    assert(!guide_step(&g) && !g.active);
    g.since_trigger_us = GUIDE_START_US;
    assert(guide_step(&g) && g.active && !g.release);
    guide_reset(&g);
    assert(!g.active && !primed && !range_primed && !lost_us && !pn_obs.state && !pn_obs.frozen);
}

int main(void)
{
    test_vision_window();
    compare_covariance(GUIDE_LOS_R, GUIDE_LOS_Q_ACC, 4.0f);
    compare_covariance(GUIDE_RANGE_R, GUIDE_RANGE_Q_ACC, 100.0f);
    puts("PASS: vision start, output gate, session reset; LOS/range covariance vs double reference");
    return 0;
}
