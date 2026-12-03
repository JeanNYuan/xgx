#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
#include <stdbool.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY} HAL_StatusTypeDef;
typedef struct {uint32_t RxState,ErrorCode;} UART_HandleTypeDef;
typedef struct {uint32_t TimeSeg1,TimeSeg2,Prescaler,AutoBusOff,AutoRetransmission;} CAN_InitTypeDef;
typedef struct {CAN_InitTypeDef Init;} CAN_HandleTypeDef;
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC;} CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {uint32_t FilterBank,FilterMode,FilterScale,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation,SlaveStartFilterBank;} CAN_FilterTypeDef;
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 0
#define CAN_FILTER_FIFO0 0
#define CAN_RX_FIFO0 0
#define CAN_BTR_TS1_Pos 0
#define CAN_BTR_TS2_Pos 4
#define ENABLE 1
#define DISABLE 0
#define CAN_ID_STD 0
#define CAN_RTR_DATA 0
#define CAN_TX_MAILBOX0 1
#define CAN_TX_MAILBOX1 2
#define CAN_TX_MAILBOX2 4
#define HAL_UART_STATE_READY 0x20
#define HAL_UART_STATE_BUSY_RX 0x22
#define HAL_UART_ERROR_NONE 0U
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*,const uint8_t*,uint16_t,uint32_t);
uint32_t HAL_UART_GetError(const UART_HandleTypeDef*);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef*);
uint32_t HAL_GetTick(void);
uint32_t HAL_RCC_GetPCLK1Freq(void);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*,CAN_TxHeaderTypeDef*,uint8_t*,uint32_t*);
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,uint32_t);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef*,uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,uint32_t,CAN_RxHeaderTypeDef*,uint8_t*);
#endif
