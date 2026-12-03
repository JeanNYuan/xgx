/* Standalone diagnostic: disconnect BusLinker; short PC10 directly to PC11.
   No CAN, SG90 or bus-servo application is initialized. */
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <string.h>

typedef struct {
 uint32_t magic,phase,tick_ms,device_id;
 uint32_t gpio_low_ok,gpio_high_ok,gpio_low_idr,gpio_high_idr;
 uint32_t poll_tx_ok,poll_rx_ok,poll_rx_bad,poll_timeout,poll_last_rx;
 uint32_t irq_tx_ok,irq_rx_ok,irq_rx_bad,irq_entries,irq_errors,irq_last_rx;
 uint32_t tx_error,init_error,rx_start_error;
 uint32_t uart_sr,uart_cr1,uart_cr2,uart_cr3,uart_brr;
 uint32_t gpio_moder,gpio_afrh,gpio_idr,pclk1_hz,rx_state,error_code;
} Uart4TestStatus;
volatile Uart4TestStatus uart4_test;
static UART_HandleTypeDef u4,u1;
static uint8_t irq_byte;
void SysTick_Handler(void){HAL_IncTick();}
void UART4_IRQHandler(void){++uart4_test.irq_entries;HAL_UART_IRQHandler(&u4);}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u)
{
 if(u!=&u4)return;
 uart4_test.irq_last_rx=irq_byte;
 if(irq_byte==0x55U)++uart4_test.irq_rx_ok;else ++uart4_test.irq_rx_bad;
 if(HAL_UART_Receive_IT(&u4,&irq_byte,1)!=HAL_OK)++uart4_test.rx_start_error;
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u){if(u==&u4)++uart4_test.irq_errors;}
static void Fatal(void){++uart4_test.init_error;uart4_test.phase=99;for(;;){}}
static void Clock(void)
{
 RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};
 __HAL_RCC_PWR_CLK_ENABLE();__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
 o.OscillatorType=RCC_OSCILLATORTYPE_HSE;o.HSEState=RCC_HSE_ON;
 o.PLL.PLLState=RCC_PLL_ON;o.PLL.PLLSource=RCC_PLLSOURCE_HSE;
 o.PLL.PLLM=4;o.PLL.PLLN=168;o.PLL.PLLP=RCC_PLLP_DIV2;o.PLL.PLLQ=7;
 if(HAL_RCC_OscConfig(&o)!=HAL_OK)Fatal();
 c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
 c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.AHBCLKDivider=RCC_SYSCLK_DIV1;
 c.APB1CLKDivider=RCC_HCLK_DIV4;c.APB2CLKDivider=RCC_HCLK_DIV2;
 if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_5)!=HAL_OK)Fatal();
}
static void Snapshot(void)
{
 uart4_test.tick_ms=HAL_GetTick();uart4_test.uart_sr=UART4->SR;
 uart4_test.uart_cr1=UART4->CR1;uart4_test.uart_cr2=UART4->CR2;uart4_test.uart_cr3=UART4->CR3;uart4_test.uart_brr=UART4->BRR;
 uart4_test.gpio_moder=GPIOC->MODER;uart4_test.gpio_afrh=GPIOC->AFR[1];uart4_test.gpio_idr=GPIOC->IDR;
 uart4_test.pclk1_hz=HAL_RCC_GetPCLK1Freq();uart4_test.rx_state=(uint32_t)u4.RxState;uart4_test.error_code=u4.ErrorCode;
}
static void Report(void)
{
 char b[200];
 (void)snprintf(b,sizeof(b),"UART4_TEST phase=%lu GPIO=%lu/%lu POLL_TX=%lu RX=%lu IRQ_TX=%lu RX=%lu ERR=%lu\r\n",
  (unsigned long)uart4_test.phase,(unsigned long)uart4_test.gpio_low_ok,(unsigned long)uart4_test.gpio_high_ok,
  (unsigned long)uart4_test.poll_tx_ok,(unsigned long)uart4_test.poll_rx_ok,
  (unsigned long)uart4_test.irq_tx_ok,(unsigned long)uart4_test.irq_rx_ok,(unsigned long)uart4_test.irq_errors);
 (void)HAL_UART_Transmit(&u1,(const uint8_t*)b,(uint16_t)strlen(b),50);
}
static void InitUart(UART_HandleTypeDef *u,USART_TypeDef *instance)
{
 u->Instance=instance;u->Init.BaudRate=115200;u->Init.WordLength=UART_WORDLENGTH_8B;
 u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;
 u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;
 if(HAL_UART_Init(u)!=HAL_OK)Fatal();
}
int main(void)
{
 HAL_Init();uart4_test.magic=0x55345431U;Clock();
 uart4_test.device_id=DBGMCU->IDCODE;
 __HAL_RCC_GPIOC_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();
 __HAL_RCC_UART4_CLK_ENABLE();__HAL_RCC_USART1_CLK_ENABLE();HAL_NVIC_DisableIRQ(UART4_IRQn);
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_6|GPIO_PIN_7;g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLUP;
 g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=GPIO_AF7_USART1;HAL_GPIO_Init(GPIOB,&g);InitUart(&u1,USART1);

 uart4_test.phase=1;
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_10,GPIO_PIN_RESET);
 g.Pin=GPIO_PIN_10;g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;HAL_GPIO_Init(GPIOC,&g);
 g.Pin=GPIO_PIN_11;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_PULLDOWN;HAL_GPIO_Init(GPIOC,&g);
 for(unsigned i=0;i<10;i++){
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_10,GPIO_PIN_RESET);HAL_Delay(5);
  uint32_t low=GPIOC->IDR&(GPIO_PIN_10|GPIO_PIN_11);uart4_test.gpio_low_idr=low;
  if(low==0)++uart4_test.gpio_low_ok;
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_10,GPIO_PIN_SET);HAL_Delay(5);
  uint32_t high=GPIOC->IDR&(GPIO_PIN_10|GPIO_PIN_11);uart4_test.gpio_high_idr=high;
  if(high==(GPIO_PIN_10|GPIO_PIN_11))++uart4_test.gpio_high_ok;
 }
 HAL_GPIO_WritePin(GPIOC,GPIO_PIN_10,GPIO_PIN_RESET);
 g.Pin=GPIO_PIN_10|GPIO_PIN_11;g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLUP;g.Alternate=GPIO_AF8_UART4;HAL_GPIO_Init(GPIOC,&g);
 InitUart(&u4,UART4);uart4_test.phase=2;
 for(unsigned i=0;i<20;i++){
  uint8_t tx=0x55,rx=0;__HAL_UART_CLEAR_OREFLAG(&u4);
  if(HAL_UART_Transmit(&u4,&tx,1,20)==HAL_OK)++uart4_test.poll_tx_ok;else ++uart4_test.tx_error;
  HAL_StatusTypeDef result=HAL_UART_Receive(&u4,&rx,1,10);
  uart4_test.poll_last_rx=rx;
  if(result==HAL_OK){if(rx==tx)++uart4_test.poll_rx_ok;else ++uart4_test.poll_rx_bad;}
  else ++uart4_test.poll_timeout;
  Snapshot();if(i%5U==0)Report();HAL_Delay(90);
 }
 __HAL_UART_CLEAR_OREFLAG(&u4);uart4_test.phase=3;
 HAL_NVIC_SetPriority(UART4_IRQn,6,0);HAL_NVIC_ClearPendingIRQ(UART4_IRQn);HAL_NVIC_EnableIRQ(UART4_IRQn);
 if(HAL_UART_Receive_IT(&u4,&irq_byte,1)!=HAL_OK)++uart4_test.rx_start_error;
 uint32_t last=HAL_GetTick()-250U,reported=HAL_GetTick();
 for(;;){
  if(u4.RxState==HAL_UART_STATE_READY){if(HAL_UART_Receive_IT(&u4,&irq_byte,1)!=HAL_OK)++uart4_test.rx_start_error;}
  if(HAL_GetTick()-last>=250U){last=HAL_GetTick();uint8_t tx=0x55;
   if(HAL_UART_Transmit(&u4,&tx,1,20)==HAL_OK)++uart4_test.irq_tx_ok;else ++uart4_test.tx_error;
  }
  Snapshot();if(HAL_GetTick()-reported>=500U){reported=HAL_GetTick();Report();}
 }
}
