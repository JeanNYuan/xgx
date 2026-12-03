#include "chassis.h"
#include "zdt42_can.h"
#include <math.h>
#include <string.h>

ChassisStrafeTrim chassis_strafe_trim[2] = {{{1, 1, 1, 1, 0, 0}}, {{1, 1, 1, 1, 0, 0}}};
uint32_t chassis_trim_revision;
float chassis_motion_config[6] = {0, 0, 0, 0, 600.0f, 0};
bool Chassis_SetMotionConfig(const float value[6])
{
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(value[i]))
            return false;
    for (unsigned i = 0; i < 4; ++i)
        if (fabsf(value[i]) > 0.5f)
            return false;
    if (value[4] < 20.0f || value[4] > 1000.0f || value[5] != 0.0f)
        return false;
    memcpy(chassis_motion_config, value, sizeof(chassis_motion_config));
    ++chassis_trim_revision;
    return true;
}
bool Chassis_SetStrafeTrim(uint8_t direction, const float value[6])
{
    if (direction > 1U)
        return false;
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(value[i]) ||
            (i < 4 ? (value[i] < 0.5f || value[i] > 1.5f) : (value[i] < -0.5f || value[i] > 0.5f)))
            return false;
    memcpy(chassis_strafe_trim[direction].value, value,
           sizeof(chassis_strafe_trim[direction].value));
    ++chassis_trim_revision;
    return true;
}

/* ---- Configuration ------------------------------------------------------ */

/* Motor addresses in WHEEL_* order (FL, RL, FR, RR), confirmed by the user:
   front left = 3, rear left = 4, front right = 2, rear right = 1.
   All motion modes and the single-wheel test share this physical mapping. */
static const uint8_t WHEEL_ADDRESS[WHEEL_COUNT] = {3U, 4U, 2U, 1U};

/* Direction sign per motor ADDRESS. Calibrated from the user's forward test:
   the previous {+1,+1,-1,-1} drove the chassis backwards.
   Body-forward therefore requires addresses 1/2 negative, 3/4 positive.
   Odometry and the single-wheel test use the same forward convention. */
static const int8_t motor_sign[ZDT42_CHASSIS_COUNT] = {-1, -1, +1, +1};

/* Send one motor command per slot. Four slots per wheel cycle => every wheel
   is refreshed every 4 x 20 = 80 ms. */
#define CHASSIS_DISPATCH_MS 20U

/* Acceleration step, 0-255. 200 => 2.8 ms per RPM, i.e. 0 to 60 RPM in 168 ms. */
#define CHASSIS_ACC 200U

/* Below this the wheel is commanded to a hard stop instead of a crawl. */
#define CHASSIS_RPM_DEADBAND 1.0f

/* Emm F6/FD command range, not a chassis speed tuning limit.
   Reject an unrepresentable wheel mix instead of silently scaling it down. */
#define CHASSIS_PROTOCOL_MAX_RPM 3000.0f

/* A status block older than this counts as unknown, not as ready. The driver
   refreshes each motor every ~300 ms, so 1200 ms is four missed rounds -- loose
   on purpose: a lost reply must pause the wheels for a moment, never abort a
   manoeuvre. */
#define CHASSIS_STATUS_STALE_MS 1200U

/* Optional axis direction trims applied to the calibrated wheel mixer below.
   Physical wheel addresses and per-address motor polarity are independent. */

/* CHASSIS_LATERAL_SIGN : -1.0f mirrors left/right strafe. Forward/back and
                          spin are unaffected by it. */
#define CHASSIS_LATERAL_SIGN (+1.0f)

/* CHASSIS_SPIN_SIGN    : -1.0f mirrors the spin direction. */
#define CHASSIS_SPIN_SIGN (+1.0f)

/* ---- Derived geometry --------------------------------------------------- */

#define RPM_PER_MM_S (60.0f / (3.14159265f * CHASSIS_WHEEL_DIAMETER_MM))

/* ---- State -------------------------------------------------------------- */

static ChassisVelocity target;
static int32_t wheel_rpm[WHEEL_COUNT];
/* 缓启动只作用于平移(vx/vy)；旋转 omega 立即到位，不进斜坡。
   轮速层不再 ramp——否则 120mm/s^2 会把 omega 的变化拖到数秒，
   车已经偏过去了转向才建立，形成长周期摆动。 */
static float ramped_vx;
static float ramped_vy;
static uint32_t last_ramp_ms;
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
#define CHASSIS_WHEEL_TEST_DRIVE_MS 2000U
#define CHASSIS_WHEEL_TEST_PAUSE_MS 700U
#define CHASSIS_WHEEL_TEST_PERIOD_MS (CHASSIS_WHEEL_TEST_DRIVE_MS + CHASSIS_WHEEL_TEST_PAUSE_MS)
#define CHASSIS_WHEEL_TEST_RPM 40.0f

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

static const ChassisPhase SELFTEST[] = {
    {200.0f, 0.0f, 0.0f, 1500U},                                /* forward           */
    {0.0f, 0.0f, 0.0f, 500U},                                   /* pause             */
    {-200.0f, 0.0f, 0.0f, 1500U},                               /* backward          */
    {0.0f, 0.0f, 0.0f, 500U},     {0.0f, 200.0f, 0.0f, 1500U},  /* strafe left       */
    {0.0f, 0.0f, 0.0f, 500U},     {0.0f, -200.0f, 0.0f, 1500U}, /* strafe right      */
    {0.0f, 0.0f, 0.0f, 500U}};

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

/* Wheel assembly correction requested by the user:
   exchange the previous strafe and yaw wheel patterns, keeping physical
   corner addresses and forward motor polarity unchanged. vy is mm/s and
   omega is rad/s; k converts yaw to wheel linear velocity before mixing.
   All API callers (host, vision, self-test) share this mapping. */
static bool MixWheelLinear(const ChassisVelocity *v, float linear[WHEEL_COUNT])
{
    if (!v || !isfinite(v->vx) || !isfinite(v->vy) || !isfinite(v->omega))
        return false;
    const float half_base = CHASSIS_WHEEL_BASE_MM * 0.5f;
    const float half_track = CHASSIS_TRACK_WIDTH_MM * 0.5f;
    const float k = (half_base + half_track) * CHASSIS_SPIN_SIGN;

    const float vy = v->vy * CHASSIS_LATERAL_SIGN;

    /* Add the requested translation and rotation wheel vectors directly.
       A zero or reversing inner-wheel target is valid for a tight curve;
       increasing vx here would change the requested path and bend radius. */
    const float vx = v->vx;

    /* Calibration offsets are retired after correcting the wheel assembly.
       Keep the acceleration ramp below; only the two wheel patterns change. */
    const float yaw = k * v->omega;
    linear[WHEEL_FL] = vx - vy - yaw;
    linear[WHEEL_RL] = vx + vy - yaw;
    linear[WHEEL_FR] = vx + vy + yaw;
    linear[WHEEL_RR] = vx - vy + yaw;
    for (uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        if (!isfinite(linear[i]) || fabsf(linear[i] * RPM_PER_MM_S) > CHASSIS_PROTOCOL_MAX_RPM)
            return false;
    }
    return true;
}

static void SolveWheelRpm(const ChassisVelocity *v)
{
    /* Ramp ONLY the translational components; yaw is applied immediately.
       A wheel-level ramp would slow omega changes by the same 120 mm/s^2
       limit, so a 1.4 rad/s yaw command took ~2.8 s to build up while the
       car had already run wide -- the source of the long-period oscillation. */
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_ramp_ms;
    last_ramp_ms = now;
    if (elapsed > 20U)
        elapsed = 20U;
    const float step = chassis_motion_config[4] * (float)elapsed * 0.001f;

    const float dvx = v->vx - ramped_vx;
    ramped_vx += (dvx > step) ? step : ((dvx < -step) ? -step : dvx);
    const float dvy = v->vy - ramped_vy;
    ramped_vy += (dvy > step) ? step : ((dvy < -step) ? -step : dvy);

    /* Mix the ramped translation with the UNRAMPED yaw target. */
    const ChassisVelocity applied = {ramped_vx, ramped_vy, v->omega};
    float linear[WHEEL_COUNT];
    if (!MixWheelLinear(&applied, linear))
    {
        Chassis_Stop();
        return;
    }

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
    return status->online != 0U && (HAL_GetTick() - status->updated_ms) < CHASSIS_STATUS_STALE_MS &&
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
    ramped_vx = 0.0f;
    ramped_vy = 0.0f;
    last_ramp_ms = HAL_GetTick();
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

bool Chassis_SetVelocity(const ChassisVelocity *velocity)
{
    float linear[WHEEL_COUNT];
    if (disable_latched || !MixWheelLinear(velocity, linear))
    {
        return false;
    }
    selftest_active = false;
    wheel_test_active = false;
    target = *velocity;
    return true;
}

void Chassis_Stop(void)
{
    selftest_active = false;
    wheel_test_active = false;
    target.vx = 0.0f;
    target.vy = 0.0f;
    target.omega = 0.0f;
    ramped_vx = 0.0f;
    ramped_vy = 0.0f;
    last_ramp_ms = HAL_GetTick();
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
                    if (st->online != 0U && (now - st->updated_ms) < CHASSIS_STATUS_STALE_MS)
                    {
                        /* motor_sign already folds the mounting direction; undo it
                           so all four contribute with the same body-forward sign. */
                        rpm_sum += (float)st->speed_rpm * (float)motor_sign[addr - 1U];
                        ++valid;
                    }
                }
                if (valid > 0U)
                {
                    const float mm_per_rpm_s = 3.14159265f * CHASSIS_WHEEL_DIAMETER_MM / 60.0f;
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

    if (!Chassis_IsReady())
    {
        /* Start the ramp only after all four drives are ready; do not build
           up a hidden full-speed demand while a drive is still enabling. */
        ramped_vx = 0.0f;
        ramped_vy = 0.0f;
        memset(wheel_rpm, 0, sizeof(wheel_rpm));
        last_ramp_ms = HAL_GetTick();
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
