#include "chassis.h"
#include "zdt42_can.h"

/* ---- Configuration ------------------------------------------------------ */

/* Which motor address sits at each corner, in WHEEL_* order (FL, RL, FR, RR).

   CONFIRMED on the bench 2026-11-26 with the single-wheel test
   (Chassis_StartWheelTest): the wheels fired in the order 2, 1, 3, 4 and the
   FIRST one to turn was the front left corner. So FL=2, RL=1, FR=3, RR=4 --
   this table is now measured, not guessed.

   Why the earlier {1,2,3,4} was so nasty: the lateral command is +v on one
   side and -v on the other, so swapping front-for-rear on the SAME side makes
   the two left wheels fight each other and the lateral term cancels to nearly
   zero. Forward/backward still look perfect (all four go the same way) and the
   spin still works, but any tiny asymmetry -- motor-to-motor skew, friction,
   one wheel starting 20 ms late -- then dominates and the car pirouettes by a
   random angle. That is exactly the "not repeatable, sometimes spins a big
   angle" symptom.

   If you ever rewire: a wrong map is diagnosed by WHICH axis dies. Lateral
   dead => a front/rear swap on one side. Forward dead => a left/right swap.
   Both dead => the map is rotated 90 degrees. */
static const uint8_t WHEEL_ADDRESS[WHEEL_COUNT] = {2U, 1U, 3U, 4U};

/* Direction sign per motor ADDRESS (not per corner), measured on the bench:
   motor 3 and 4 ran backwards under the same +RPM command as 1 and 2. */
static const int8_t motor_sign[ZDT42_MOTOR_COUNT] = {+1, +1, -1, -1};

/* Send one motor command per slot. Four slots per wheel cycle => every wheel
   is refreshed every 4 x 20 = 80 ms. */
#define CHASSIS_DISPATCH_MS   20U

/* Acceleration step, 0-255. 200 => 2.8 ms per RPM, i.e. 0 to 60 RPM in 168 ms. */
#define CHASSIS_ACC           200U

/* Below this the wheel is commanded to a hard stop instead of a crawl. */
#define CHASSIS_RPM_DEADBAND  1.0f

/* 单轮最大线速度 mm/s。任一轮子超过它就对全部四轮等比缩放，
   保持运动方向/轮速差不变，避免单轮先饱和导致底盘跑偏。0 = 不限幅。 */
#define CHASSIS_MAX_WHEEL_MM_S  600

/* ---- Turn boost (麦轮底层优化) ----------------------------------------
   麦轮逆运动学里内侧轮速 = vx - k*omega。满舵时 k*omega 会吃掉 vx，
   内侧轮被压到 0 甚至反转（表现就是"转弯时一边轮子完全停下"）。
   这里给一个内侧轮速下限：当转弯会让内侧轮低于该值时，整组轮速一起上抬，
   既保住内侧轮不停转，又保留原来的轮速差（转弯率不变），外侧轮允许比
   LINE_SPEED 更高。单位 mm/s，0 表示关闭。 */
#define CHASSIS_MIN_INNER_MM_S  40   /* 整数 mm/s；设为 0 关闭转弯补偿 */

/* A status block older than this counts as unknown, not as ready. The driver
   refreshes each motor every ~300 ms, so 1200 ms is four missed rounds -- loose
   on purpose: a lost reply must pause the wheels for a moment, never abort a
   manoeuvre. */
#define CHASSIS_STATUS_STALE_MS  1200U

/* Roller chirality. The two knobs below are the ONLY things worth touching if
   the car moves in a mirror-image direction; everything else is geometry.

   Both stay at +1 now that WHEEL_ADDRESS[] matches the real wiring. If a future
   strafe is clean, full speed and simply mirrored, flip CHASSIS_LATERAL_SIGN --
   that is a roller-chirality (X vs O) property and has nothing to do with the
   corner map. */

/* CHASSIS_LATERAL_SIGN : -1.0f mirrors left/right strafe. Forward/back and
                          spin are unaffected by it. */
#define CHASSIS_LATERAL_SIGN  (+1.0f)

/* CHASSIS_SPIN_SIGN    : -1.0f mirrors the spin direction. */
#define CHASSIS_SPIN_SIGN     (+1.0f)

/* ---- Derived geometry --------------------------------------------------- */

#define RPM_PER_MM_S  (60.0f / (3.14159265f * CHASSIS_WHEEL_DIAMETER_MM))

/* ---- State -------------------------------------------------------------- */

static ChassisVelocity target;
static int32_t wheel_rpm[WHEEL_COUNT];
static uint8_t dispatch_index;
static uint32_t last_dispatch_ms;

/* Odometry: mean forward distance integrated from motor speed feedback. */
static float odo_mm;
static uint32_t odo_last_ms;

static bool selftest_active;
static bool selftest_started;
static uint32_t selftest_started_ms;
static bool selftest_paused;
static uint32_t selftest_paused_ms;

static bool disable_latched;

/* ---- Single wheel mapping test ------------------------------------------ */

/* Drives exactly ONE wheel at a time, in WHEEL_* order, so the corner <-> motor
   address mapping can be read off by eye instead of guessed. Watch which corner
   turns during the first 2 s, then the next one, and so on.

   WHEEL_* order is FL, RL, FR, RR -- so the expected order is
       wheel 1 = front left, 2 = rear left, 3 = front right, 4 = rear right.
   If the left front turns second instead of first, WHEEL_ADDRESS[] is wrong. */
#define CHASSIS_WHEEL_TEST_DRIVE_MS  2000U
#define CHASSIS_WHEEL_TEST_PAUSE_MS   700U
#define CHASSIS_WHEEL_TEST_PERIOD_MS  (CHASSIS_WHEEL_TEST_DRIVE_MS + CHASSIS_WHEEL_TEST_PAUSE_MS)
#define CHASSIS_WHEEL_TEST_RPM        40.0f

static bool wheel_test_active;
static uint32_t wheel_test_started_ms;

/* ---- Self test ---------------------------------------------------------- */

typedef struct
{
    float vx;
    float vy;
    float omega;
    uint32_t duration_ms;
} ChassisPhase;

static const ChassisPhase SELFTEST[] =
{
    {  200.0f,    0.0f,  0.0f, 1500U },   /* forward           */
    {    0.0f,    0.0f,  0.0f,  500U },   /* pause             */
    { -200.0f,    0.0f,  0.0f, 1500U },   /* backward          */
    {    0.0f,    0.0f,  0.0f,  500U },
    {    0.0f,  200.0f,  0.0f, 1500U },   /* strafe left       */
    {    0.0f,    0.0f,  0.0f,  500U },
    {    0.0f, -200.0f,  0.0f, 1500U },   /* strafe right      */
    {    0.0f,    0.0f,  0.0f,  500U }
};

#define SELFTEST_COUNT (sizeof(SELFTEST) / sizeof(SELFTEST[0]))

/* ---- Helpers ------------------------------------------------------------ */

static int32_t RpmToCommand(float rpm)
{
    if (rpm > -CHASSIS_RPM_DEADBAND && rpm < CHASSIS_RPM_DEADBAND)
    {
        return 0;
    }
    if (rpm < 0.0f)
    {
        return -(int32_t)(-rpm + 0.5f);
    }
    return (int32_t)(rpm + 0.5f);
}

/* Inverse mecanum kinematics for an X-roller layout.
   Positive vx = towards the nose, positive vy = towards the left,
   positive omega = counter-clockwise seen from above. */
static void SolveWheelRpm(const ChassisVelocity *v)
{
    const float half_base  = CHASSIS_WHEEL_BASE_MM * 0.5f;
    const float half_track = CHASSIS_TRACK_WIDTH_MM * 0.5f;
    const float k = (half_base + half_track) * CHASSIS_SPIN_SIGN;

    const float vy = v->vy * CHASSIS_LATERAL_SIGN;

    /* Turn boost: raise the whole vx so the inner wheels never stall.
       k*|omega| is the spin term that subtracts from the inner wheels. */
    float vx = v->vx;
#if CHASSIS_MIN_INNER_MM_S > 0
    /* 只在真的在转向时才补偿：静止/直行（omega=0）绝不能凭空加速。
       之前这里无条件抬 vx，导致上电 target 全 0 时四轮被顶到 40mm/s 自己转。 */
    const float spin = k * (v->omega < 0.0f ? -v->omega : v->omega);
    if (spin > 0.0f && v->vx != 0.0f)
    {
        const float need = spin + (vy < 0.0f ? -vy : vy) + (float)CHASSIS_MIN_INNER_MM_S;
        if (vx < need)
        {
            vx = need;   /* inner wheel kept at >= CHASSIS_MIN_INNER_MM_S */
        }
    }
#endif

    /* mm/s at each wheel, before the mm/s to RPM conversion. */
    float linear[WHEEL_COUNT] =
    {
        vx - vy - k * v->omega,   /* FL */
        vx + vy - k * v->omega,   /* RL */
        vx + vy + k * v->omega,   /* FR */
        vx - vy + k * v->omega    /* RR */
    };

#if CHASSIS_MAX_WHEEL_MM_S > 0
    /* 等比缩放：找最大轮速，超限时所有轮子一起乘同一系数。
       这样"直行/转向比例"不变，车不会因单个轮子饱和而跑偏。 */
    float peak = 0.0f;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        const float a = linear[i] < 0.0f ? -linear[i] : linear[i];
        if (a > peak)
        {
            peak = a;
        }
    }
    if (peak > (float)CHASSIS_MAX_WHEEL_MM_S)
    {
        const float scale = (float)CHASSIS_MAX_WHEEL_MM_S / peak;
        for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
        {
            linear[i] *= scale;
        }
    }
#endif

    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        float rpm = linear[i] * RPM_PER_MM_S;
        rpm *= (float)motor_sign[WHEEL_ADDRESS[i] - 1U];
        wheel_rpm[i] = RpmToCommand(rpm);
    }
}

static bool MotorReady(uint8_t address)
{
    const volatile Zdt42Status *status = &zdt42_status[address - 1U];
    return status->online != 0U &&
           (HAL_GetTick() - status->updated_ms) < CHASSIS_STATUS_STALE_MS &&
           (status->motor_flags & ZDT42_MOTOR_ENABLED) != 0U &&
           (status->motor_flags & ZDT42_MOTOR_STALL_FLAGS) == 0U;
}

/* ---- Dispatch ----------------------------------------------------------- */

/* One command per slot, round robin. The driver has a single command slot, so
   anything more would silently drop. Speed commands are idempotent, so a
   failed or skipped slot is simply retried one cycle later. The cursor always
   advances -- never retry the same motor in a tight loop, or one stuck motor
   starves the other three. */
static void Chassis_Dispatch(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - last_dispatch_ms) < CHASSIS_DISPATCH_MS)
    {
        return;
    }

    uint8_t index = dispatch_index;
    dispatch_index = (uint8_t)((index + 1U) % WHEEL_COUNT);
    last_dispatch_ms = now;

    uint8_t address = WHEEL_ADDRESS[index];
    const volatile Zdt42Status *status = &zdt42_status[address - 1U];

    if (status->online == 0U)
    {
        return;
    }

    if ((status->motor_flags & ZDT42_MOTOR_ENABLED) == 0U)
    {
        /* A speed command to a disabled motor is rejected: enable first. */
        (void)Zdt42_Request(ZDT42_ENABLE, address, 0, 0, 0U);
    }
    else
    {
        (void)Zdt42_Request(ZDT42_SPEED, address, wheel_rpm[index], 0, CHASSIS_ACC);
    }
}

/* ---- Public API --------------------------------------------------------- */

void Chassis_Init(void)
{
    target.vx = 0.0f;
    target.vy = 0.0f;
    target.omega = 0.0f;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        wheel_rpm[i] = 0;
    }
    dispatch_index = 0U;
    last_dispatch_ms = 0U;
    selftest_active = false;
    selftest_started = false;
    selftest_started_ms = 0U;
    selftest_paused = false;
    selftest_paused_ms = 0U;
    wheel_test_active = false;
    wheel_test_started_ms = 0U;
    disable_latched = false;
}

bool Chassis_IsReady(void)
{
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (!MotorReady(WHEEL_ADDRESS[i]))
        {
            return false;
        }
    }
    return true;
}

void Chassis_SetVelocity(const ChassisVelocity *velocity)
{
    if (disable_latched)
    {
        return;
    }
    selftest_active = false;
    wheel_test_active = false;
    target = *velocity;
}

void Chassis_Stop(void)
{
    selftest_active = false;
    wheel_test_active = false;
    target.vx = 0.0f;
    target.vy = 0.0f;
    target.omega = 0.0f;
    /* 立即清轮速指令：光清 target 要等下一次 SolveWheelRpm 才生效，
       十字急停时这 20ms 的延迟表现就是"没完全停下"。 */
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        wheel_rpm[i] = 0;
    }
}

void Chassis_LatchDisable(void)
{
    if (disable_latched)
    {
        return;
    }
    disable_latched = true;
    Chassis_Stop();
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        wheel_rpm[i] = 0;
    }
    Zdt42_LatchDisable();
}

void Chassis_StartSelfTest(void)
{
    if (disable_latched)
    {
        return;
    }
    wheel_test_active = false;
    selftest_active = true;
    selftest_started = false;
    selftest_paused = false;
    selftest_paused_ms = 0U;
}

void Chassis_StartWheelTest(void)
{
    if (disable_latched)
    {
        return;
    }
    selftest_active = false;
    wheel_test_active = true;
    wheel_test_started_ms = HAL_GetTick();
}

/* One wheel at a time, forward, with a pause in between. Bypasses the
   kinematics entirely -- this is a wiring check, not a motion test. */
static void Chassis_RunWheelTest(void)
{
    const uint32_t period = CHASSIS_WHEEL_TEST_PERIOD_MS;
    uint32_t elapsed = HAL_GetTick() - wheel_test_started_ms;

    if (elapsed >= period * WHEEL_COUNT)
    {
        wheel_test_active = false;
        for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
        {
            wheel_rpm[i] = 0;
        }
        return;
    }

    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        wheel_rpm[i] = 0;
    }

    if ((elapsed % period) < CHASSIS_WHEEL_TEST_DRIVE_MS)
    {
        uint8_t index = (uint8_t)(elapsed / period);
        float rpm = CHASSIS_WHEEL_TEST_RPM * (float)motor_sign[WHEEL_ADDRESS[index] - 1U];
        wheel_rpm[index] = RpmToCommand(rpm);
    }
}

void Chassis_Update(void)
{
    /* The driver must be pumped on every pass, never delayed. */
    Zdt42_Poll();

    /* Odometry: integrate each wheel's feedback rpm over elapsed time.
       mean forward distance = avg(rpm) * (2*pi*r/60) * dt, r = diameter/2. */
    {
        const uint32_t now = HAL_GetTick();
        if (odo_last_ms == 0U)
        {
            odo_last_ms = now;
        }
        else
        {
            const float dt = (float)(now - odo_last_ms) / 1000.0f;
            odo_last_ms = now;
            if (dt > 0.0f && dt < 0.5f)
            {
                float rpm_sum = 0.0f;
                uint8_t valid = 0U;
                for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
                {
                    const uint8_t addr = WHEEL_ADDRESS[i];
                    const volatile Zdt42Status *st = &zdt42_status[addr - 1U];
                    if (st->online != 0U &&
                        (now - st->updated_ms) < CHASSIS_STATUS_STALE_MS)
                    {
                        /* motor_sign already folds the mounting direction; undo it
                           so all four contribute with the same body-forward sign. */
                        rpm_sum += (float)st->speed_rpm * (float)motor_sign[addr - 1U];
                        ++valid;
                    }
                }
                if (valid > 0U)
                {
                    const float mm_per_rpm_s =
                        3.14159265f * CHASSIS_WHEEL_DIAMETER_MM / 60.0f;
                    odo_mm += (rpm_sum / valid) * mm_per_rpm_s * dt;
                }
            }
        }
    }

    if (disable_latched)
    {
        return;
    }

    if (selftest_active)
    {
        uint32_t now = HAL_GetTick();

        if (!Chassis_IsReady())
        {
            /* Hold the wheels at zero, but DO NOT restart the sequence.

               This used to do selftest_started = false, which replays phase 0 as
               soon as the motors look ready again -- and because phase 0 is
               "forward", a car that lost one status block for a moment would
               visibly restart its forward run from the beginning, over and over.

               Readiness is a transient property: one late status reply, one
               stall flag set for a single frame, one motor still answering its
               enable ACK. None of those means the manoeuvre should be thrown
               away. So the phase clock is frozen here and resumed exactly where
               it stopped. */
            if (!selftest_paused)
            {
                selftest_paused = true;
                selftest_paused_ms = now;
            }
            target.vx = 0.0f;
            target.vy = 0.0f;
            target.omega = 0.0f;
        }
        else
        {
            if (!selftest_started)
            {
                selftest_started = true;
                selftest_started_ms = now;
            }
            else if (selftest_paused)
            {
                /* Charge the standing-still time to the clock, so the phase
                   index does not jump forward while the car was not moving. */
                selftest_started_ms += now - selftest_paused_ms;
            }
            selftest_paused = false;

            uint32_t elapsed = now - selftest_started_ms;
            uint32_t cursor = 0U;
            uint8_t phase = 0U;

            for (phase = 0U; phase < SELFTEST_COUNT; ++phase)
            {
                if (elapsed < cursor + SELFTEST[phase].duration_ms)
                {
                    break;
                }
                cursor += SELFTEST[phase].duration_ms;
            }
            if (phase >= SELFTEST_COUNT)
            {
                selftest_started_ms = now;
                phase = 0U;
            }
            target.vx = SELFTEST[phase].vx;
            target.vy = SELFTEST[phase].vy;
            target.omega = SELFTEST[phase].omega;
        }
    }

    if (wheel_test_active)
    {
        /* Wiring check: wheel_rpm[] is written directly, so skip the kinematics
           entirely -- otherwise SolveWheelRpm() would immediately overwrite it. */
        if (!Chassis_IsReady())
        {
            wheel_test_started_ms = HAL_GetTick();
            for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
            {
                wheel_rpm[i] = 0;
            }
        }
        else
        {
            Chassis_RunWheelTest();
        }
        Chassis_Dispatch();
        return;
    }

    SolveWheelRpm(&target);
    Chassis_Dispatch();
}

void Chassis_ResetOdo(void)
{
    odo_mm = 0.0f;
    odo_last_ms = HAL_GetTick();
}

float Chassis_GetOdoMm(void)
{
    return odo_mm;
}
