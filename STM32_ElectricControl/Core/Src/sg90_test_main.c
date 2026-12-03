/* Dedicated SG90_TEST target. Only USART1 and TIM4_CH4 are initialized. */
#include "stm32f4xx_hal.h"
#include "sg90_test_protocol.h"
#include <stdio.h>
#include <string.h>

volatile Sg90State sg90;
static UART_HandleTypeDef uart;
static TIM_HandleTypeDef timer;
static uint8_t rx_byte,rx_ring[256];
static volatile uint8_t rx_head,rx_tail;
static bool hardware_enabled;

static void Fail(void){__disable_irq();GPIOD->BSRR=(uint32_t)GPIO_PIN_15<<16;for(;;){}}
void SysTick_Handler(void){HAL_IncTick();}
void USART1_IRQHandler(void){HAL_UART_IRQHandler(&uart);}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u)
{
    if(u!=&uart)return;
    uint8_t next=(uint8_t)(rx_head+1U);
    if(next==rx_tail)++sg90.rx_errors;else{rx_ring[rx_head]=rx_byte;rx_head=next;}
    (void)HAL_UART_Receive_IT(&uart,&rx_byte,1);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u){if(u==&uart)++sg90.rx_errors;}
void HAL_UART_MspInit(UART_HandleTypeDef *u)
{
    if(u->Instance!=USART1)return;
    __HAL_RCC_USART1_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_6|GPIO_PIN_7;g.Mode=GPIO_MODE_AF_PP;
    g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=GPIO_AF7_USART1;HAL_GPIO_Init(GPIOB,&g);
    HAL_NVIC_SetPriority(USART1_IRQn,5,0);HAL_NVIC_EnableIRQ(USART1_IRQn);
}
static void Clock(void)
{
    RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};
    __HAL_RCC_PWR_CLK_ENABLE();__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    o.OscillatorType=RCC_OSCILLATORTYPE_HSE;o.HSEState=RCC_HSE_ON;
    o.PLL.PLLState=RCC_PLL_ON;o.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    o.PLL.PLLM=4;o.PLL.PLLN=168;o.PLL.PLLP=RCC_PLLP_DIV2;o.PLL.PLLQ=7;
    if(HAL_RCC_OscConfig(&o)!=HAL_OK)Fail();
    c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.AHBCLKDivider=RCC_SYSCLK_DIV1;c.APB1CLKDivider=RCC_HCLK_DIV4;c.APB2CLKDivider=RCC_HCLK_DIV2;
    if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_5)!=HAL_OK)Fail();
}
static void Pin(bool pwm)
{
    GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_15;g.Mode=pwm?GPIO_MODE_AF_PP:GPIO_MODE_OUTPUT_PP;
    g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;g.Alternate=GPIO_AF2_TIM4;
    HAL_GPIO_WritePin(GPIOD,GPIO_PIN_15,GPIO_PIN_RESET);HAL_GPIO_Init(GPIOD,&g);
}
static void Output(void)
{
    if(!sg90.enabled){
        if(hardware_enabled)(void)HAL_TIM_PWM_Stop(&timer,TIM_CHANNEL_4);
        hardware_enabled=false;Pin(false);return;
    }
    /* ARR and CCR4 preload together at the next natural period boundary. */
    timer.Instance->CR1|=TIM_CR1_UDIS;
    __HAL_TIM_SET_AUTORELOAD(&timer,sg90.period_us-1U);
    __HAL_TIM_SET_COMPARE(&timer,TIM_CHANNEL_4,sg90.pulse_us);
    timer.Instance->CR1&=~TIM_CR1_UDIS;
    if(!hardware_enabled){
        __HAL_TIM_SET_COUNTER(&timer,0);timer.Instance->EGR=TIM_EGR_UG;Pin(true);
        if(HAL_TIM_PWM_Start(&timer,TIM_CHANNEL_4)!=HAL_OK){sg90.enabled=0;sg90.fault=3;Pin(false);return;}
        hardware_enabled=true;
    }
}
static void Text(const char *text)
{
    if(HAL_UART_Transmit(&uart,(const uint8_t*)text,(uint16_t)strlen(text),50)!=HAL_OK)++sg90.rx_errors;
}
static void State(void)
{
    char text[144];
    (void)snprintf(text,sizeof(text),"SG90,STATE,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",(unsigned long)HAL_GetTick(),(unsigned long)sg90.enabled,(unsigned long)sg90.frequency_hz,(unsigned long)sg90.pulse_us,(unsigned long)sg90.period_us,(unsigned long)sg90.fault,(unsigned long)sg90.rx_errors);
    Text(text);
}
int main(void)
{
    HAL_Init();Clock();Sg90_Init(&sg90);
    __HAL_RCC_GPIOD_CLK_ENABLE();__HAL_RCC_GPIOE_CLK_ENABLE();__HAL_RCC_TIM4_CLK_ENABLE();Pin(false);
    GPIO_InitTypeDef key={0};key.Pin=GPIO_PIN_4;key.Mode=GPIO_MODE_INPUT;key.Pull=GPIO_PULLDOWN;HAL_GPIO_Init(GPIOE,&key);
    timer.Instance=TIM4;
    uint32_t clock=HAL_RCC_GetPCLK1Freq();if((RCC->CFGR&RCC_CFGR_PPRE1)!=RCC_HCLK_DIV1)clock*=2U;
    timer.Init.Prescaler=clock/1000000U-1U;timer.Init.Period=19999;
    timer.Init.CounterMode=TIM_COUNTERMODE_UP;timer.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;timer.Init.AutoReloadPreload=TIM_AUTORELOAD_PRELOAD_ENABLE;
    if(HAL_TIM_PWM_Init(&timer)!=HAL_OK)Fail();
    TIM_OC_InitTypeDef channel={0};channel.OCMode=TIM_OCMODE_PWM1;channel.Pulse=1500;
    channel.OCPolarity=TIM_OCPOLARITY_HIGH;channel.OCFastMode=TIM_OCFAST_DISABLE;
    if(HAL_TIM_PWM_ConfigChannel(&timer,&channel,TIM_CHANNEL_4)!=HAL_OK)Fail();
    uart.Instance=USART1;uart.Init.BaudRate=115200;uart.Init.WordLength=UART_WORDLENGTH_8B;uart.Init.StopBits=UART_STOPBITS_1;
    uart.Init.Parity=UART_PARITY_NONE;uart.Init.Mode=UART_MODE_TX_RX;uart.Init.HwFlowCtl=UART_HWCONTROL_NONE;uart.Init.OverSampling=UART_OVERSAMPLING_16;
    if(HAL_UART_Init(&uart)!=HAL_OK)Fail();
    (void)HAL_UART_Receive_IT(&uart,&rx_byte,1);
    char line[96];unsigned length=0;bool discard=false;uint32_t reported=HAL_GetTick(),handled_errors=0;
    State();
    for(;;){
        if(uart.RxState==HAL_UART_STATE_READY)(void)HAL_UART_Receive_IT(&uart,&rx_byte,1);
        if(handled_errors!=sg90.rx_errors){handled_errors=sg90.rx_errors;length=0;discard=true;}
        while(rx_tail!=rx_head){
            char b=(char)rx_ring[rx_tail];rx_tail=(uint8_t)(rx_tail+1U);
            if(b=='\r')continue;
            if(b=='\n'){
                if(!discard&&length){
                    line[length]=0;Sg90Reply reply=Sg90_Command(&sg90,line,HAL_GetTick());
                    if(reply.changed){
                        if(sg90.enabled&&HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_4)==GPIO_PIN_SET){sg90.enabled=0;sg90.fault=2;reply.code=-6;}
                        Output();if(sg90.fault==3)reply.code=-5;
                    }
                    char ack[64];(void)snprintf(ack,sizeof(ack),"SG90,ACK,%lu,%d\n",(unsigned long)reply.sequence,reply.code);Text(ack);State();
                }
                length=0;discard=false;
            }else if(!discard){if(length<sizeof(line)-1U)line[length++]=b;else{discard=true;++sg90.rx_errors;}}
        }
        if(HAL_GPIO_ReadPin(GPIOE,GPIO_PIN_4)==GPIO_PIN_SET&&sg90.enabled){sg90.enabled=0;sg90.fault=2;Output();State();}
        if(Sg90_Expire(&sg90,HAL_GetTick())){Output();State();}
        if(HAL_GetTick()-reported>=250U){reported=HAL_GetTick();State();}
    }
}
