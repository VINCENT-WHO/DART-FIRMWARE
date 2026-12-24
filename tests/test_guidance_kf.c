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
int main(void)
{
    compare_covariance(GUIDE_LOS_R, GUIDE_LOS_Q_ACC, 4.0f);
    compare_covariance(GUIDE_RANGE_R, GUIDE_RANGE_Q_ACC, 100.0f);
    puts("PASS: guidance LOS/range covariance vs double reference, 400 updates each");
    return 0;
}
