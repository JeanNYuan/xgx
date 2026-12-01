#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

/* ---- Geometry, millimetres, measured by the mechanical team ------------- */
#define CHASSIS_TRACK_WIDTH_MM     262.4f  /* left-to-right wheel centre distance */
#define CHASSIS_WHEEL_BASE_MM      224.0f  /* front-to-back wheel centre distance */

/* Wheel outer diameter. CONFIRM THIS before trusting any mm/s number: every
   speed scales linearly with it, a wrong value just makes the car faster or
   slower than asked, never misdirected. */
#define CHASSIS_WHEEL_DIAMETER_MM   60.0f

/* Corner index order. Do not reorder without redoing the kinematics. */
enum
{
    WHEEL_FL = 0,   /* left front  */
    WHEEL_RL = 1,   /* left rear   */
    WHEEL_FR = 2,   /* right front */
    WHEEL_RR = 3,   /* right rear  */
    WHEEL_COUNT = 4
};

/* Body-frame velocity. */
typedef struct
{
    float vx;      /* mm/s, positive = towards the nose   */
    float vy;      /* mm/s, positive = towards the left   */
    float omega;   /* rad/s, positive = counter-clockwise seen from above */
} ChassisVelocity;

void Chassis_Init(void);

/* Per strafe direction: FL, RL, FR, RR lateral gains, forward drift ratio,
   yaw tangent ratio. Defaults {1,1,1,1,0,0}; RAM only. */
typedef struct { float value[6]; } ChassisStrafeTrim;
extern ChassisStrafeTrim chassis_strafe_trim[2]; /* 0 left, 1 right */
extern uint32_t chassis_trim_revision;
bool Chassis_SetStrafeTrim(uint8_t direction, const float value[6]);
/* Forward side/yaw ratio, reverse side/yaw ratio, wheel acceleration mm/s^2,
   reserved=0. RAM calibration; stop and disable bypass the acceleration ramp. */
extern float chassis_motion_config[6];
bool Chassis_SetMotionConfig(const float value[6]);

/* No chassis tuning speed cap. Reject nonfinite values or a wheel mix beyond
   the Emm protocol's 3000 RPM; never silently scale the requested velocity.
   Accepted targets take effect through the configured acceleration ramp. */
bool Chassis_SetVelocity(const ChassisVelocity *velocity);

/* Ramp every wheel to zero and leave the motors enabled. */
void Chassis_Stop(void);

/* Cancel driving and keep the motors disabled until reset. */
void Chassis_LatchDisable(void);

/* Feed this from the main loop as often as possible. It also pumps the motor
   driver, so Zdt42_Poll() must not be called separately. */
void Chassis_Update(void);

/* Repeat the forward/backward/left/right sequence until stopped. */
void Chassis_StartSelfTest(void);

/* Wiring check: spin ONE wheel at a time in WHEEL_* order (FL, RL, FR, RR),
   2 s each with a 0.7 s pause. Watch which corner turns first -- that corner is
   the one WHEEL_ADDRESS[0] points at. Runs once, then stops. */
void Chassis_StartWheelTest(void);

/* True once all four motors are online, enabled and free of stall flags. */
bool Chassis_IsReady(void);

/* ---- Odometry (wheel-feedback integrated forward distance) --------------
   Chassis_ResetOdo() zeroes the accumulated distance; Chassis_GetOdoMm()
   returns the mean forward distance travelled by the four wheels since then
   (mm, signed). Updated by Chassis_Update() from each motor's speed feedback. */
void Chassis_ResetOdo(void);
float Chassis_GetOdoMm(void);

#endif
