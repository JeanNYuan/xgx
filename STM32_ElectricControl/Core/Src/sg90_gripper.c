#include "sg90_gripper.h"
#include <string.h>
#if defined(GRIPPER_NATIVE_TEST)
extern uint32_t HAL_GetTick(void);
extern bool GripperHw_Init(void);
extern bool GripperHw_Output(bool enabled, uint32_t pulse);
#else
#include "stm32f4xx_hal.h"
static TIM_HandleTypeDef gripper_timer;
static bool hw_enabled;
static void Pin(bool pwm)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_15;
    g.Mode = pwm ? GPIO_MODE_AF_PP : GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOD, &g);
}
static bool GripperHw_Init(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    Pin(false);
    hw_enabled = false;
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_HCLK_DIV1)
        clock *= 2U;
    gripper_timer.Instance = TIM4;
    gripper_timer.Init.Prescaler = clock / 1000000U - 1U;
    gripper_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    gripper_timer.Init.Period = 19999;
    gripper_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    gripper_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&gripper_timer) != HAL_OK)
        return false;
    TIM_OC_InitTypeDef c = {0};
    c.OCMode = TIM_OCMODE_PWM1;
    c.Pulse = GRIPPER_OPEN_US;
    c.OCPolarity = TIM_OCPOLARITY_HIGH;
    c.OCFastMode = TIM_OCFAST_DISABLE;
    return HAL_TIM_PWM_ConfigChannel(&gripper_timer, &c, TIM_CHANNEL_4) == HAL_OK;
}
static bool GripperHw_Output(bool enabled, uint32_t pulse)
{
    if (!enabled)
    {
        if (hw_enabled)
            (void)HAL_TIM_PWM_Stop(&gripper_timer, TIM_CHANNEL_4);
        hw_enabled = false;
        Pin(false);
        return true;
    }
    __HAL_TIM_SET_COMPARE(&gripper_timer, TIM_CHANNEL_4, pulse);
    if (!hw_enabled)
    {
        __HAL_TIM_SET_COUNTER(&gripper_timer, 0);
        gripper_timer.Instance->EGR = TIM_EGR_UG;
        Pin(true);
        if (HAL_TIM_PWM_Start(&gripper_timer, TIM_CHANNEL_4) != HAL_OK)
        {
            Pin(false);
            return false;
        }
        hw_enabled = true;
    }
    return true;
}
#endif
volatile GripperStatus gripper;
static uint32_t started, duration, from_us, last_update;
static bool Apply(void)
{
    if (GripperHw_Output(gripper.enabled != 0, gripper.pulse_us))
        return true;
    ++gripper.errors;
    gripper.fault = 1;
    gripper.enabled = gripper.moving = 0;
    gripper.remaining_ms = 0;
    (void)GripperHw_Output(false, gripper.pulse_us);
    return false;
}
void Gripper_Init(void)
{
    memset((void *)&gripper, 0, sizeof(gripper));
    gripper.close_us = GRIPPER_CLOSE_US;
    gripper.open_us = GRIPPER_OPEN_US;
    gripper.pulse_us = gripper.target_us = GRIPPER_OPEN_US;
    gripper.initialized = GripperHw_Init() ? 1U : 0U;
    if (!gripper.initialized)
    {
        gripper.fault = 1;
        ++gripper.errors;
    }
    started = duration = last_update = 0;
    from_us = gripper.pulse_us;
}
bool Gripper_IsReady(void)
{
    return gripper.initialized && !gripper.latched && !gripper.fault;
}
void Gripper_Hold(void)
{
    gripper.moving = 0;
    gripper.remaining_ms = 0;
    gripper.target_us = gripper.pulse_us;
    /* Keep PWM and grip; no physical position/force can be inferred. */
}
int32_t Gripper_Command(uint32_t op, uint32_t pulse, uint32_t ms)
{
    if (gripper.latched)
        return -3;
    if (!gripper.initialized || gripper.fault)
        return -10;
    if (op < 1 || op > 5 || ms > 30000U)
        return -1;
    if (op == 2)
        pulse = GRIPPER_CLOSE_US;
    else if (op == 3)
        pulse = GRIPPER_OPEN_US;
    if (op <= 3 && (pulse < 500U || pulse > 2500U))
        return -1;
    ++gripper.commands;
    if (op >= 4)
    {
        Gripper_Hold();
        if (op == 4)
        {
            gripper.enabled = 0;
            if (!Apply())
                return -10;
        }
        return 1;
    }
    started = last_update = HAL_GetTick();
    duration = ms;
    from_us = gripper.pulse_us;
    gripper.target_us = pulse;
    /* After power-up or PWM-off the actual angle is unknown. First pulse goes
       directly to the requested target; ms is still the group's settling wait. */
    if (!gripper.enabled)
    {
        gripper.pulse_us = pulse;
        from_us = pulse;
    }
    gripper.enabled = 1;
    gripper.moving = ms ? 1U : 0U;
    gripper.remaining_ms = ms;
    if (!ms)
    {
        gripper.pulse_us = pulse;
        ++gripper.completed;
    }
    return Apply() ? 1 : -10;
}
void Gripper_Update(void)
{
    if (!gripper.moving || !gripper.enabled || gripper.latched)
        return;
    uint32_t now = HAL_GetTick(), elapsed = now - started;
    if (elapsed >= duration)
    {
        gripper.pulse_us = gripper.target_us;
        gripper.moving = 0;
        gripper.remaining_ms = 0;
        if (Apply())
            ++gripper.completed;
        return;
    }
    gripper.remaining_ms = duration - elapsed;
    if (now - last_update < 5U)
        return;
    last_update = now;
    int32_t delta = (int32_t)gripper.target_us - (int32_t)from_us;
    gripper.pulse_us = (uint32_t)((int32_t)from_us + delta * (int32_t)elapsed / (int32_t)duration);
    (void)Apply();
}
void Gripper_LatchDisable(void)
{
    Gripper_Hold();
    gripper.latched = 1;
    gripper.enabled = 0;
    if (gripper.initialized)
        (void)Apply();
}
