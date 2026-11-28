#include "can.h"
#include "core_config.h"

#include <stdio.h>
#include <stdbool.h>
#include <stm32g4xx_hal.h>
#include <string.h>
#include <math.h>

#if (CORE_CAN_DISABLE_TX_QUEUE != 1) || (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_USE_MSGBUF == 1) || (CORE_CAN_DISABLE_RX_QUEUE != 1)
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "message_buffer.h"
#endif

#include "gpio.h"
#include "clock.h"
#include "timeout.h"
#include "error_handler.h"
#include "boot.h"
#include "timestamp.h"

#include "rtt.h"

#define SRAMCAN_FLS_SIZE            ( 1U * 4U)         /* Filter Standard Element Size in bytes */
#define SRAMCAN_FLE_SIZE            ( 2U * 4U)         /* Filter Extended Element Size in bytes */
#define SRAMCAN_RF0_SIZE            (18U * 4U)         /* RX FIFO 0 Elements Size in bytes      */
#define SRAMCAN_RF1_SIZE            (18U * 4U)         /* RX FIFO 1 Elements Size in bytes      */
#define SRAMCAN_TEF_SIZE            ( 2U * 4U)         /* TX Event FIFO Elements Size in bytes  */
#define SRAMCAN_TFQ_SIZE            (18U * 4U)         /* TX FIFO/Queue Elements Size in bytes  */

#define SRAMCAN_FLSSA ((uint32_t)0)                                                      /* Filter List Standard Start
                                                                                            Address                  */
#define SRAMCAN_FLESA ((uint32_t)(SRAMCAN_FLSSA + (SRAMCAN_FLS_NBR * SRAMCAN_FLS_SIZE))) /* Filter List Extended Start
                                                                                            Address                  */
#define SRAMCAN_RF0SA ((uint32_t)(SRAMCAN_FLESA + (SRAMCAN_FLE_NBR * SRAMCAN_FLE_SIZE))) /* Rx FIFO 0 Start Address  */
#define SRAMCAN_RF1SA ((uint32_t)(SRAMCAN_RF0SA + (SRAMCAN_RF0_NBR * SRAMCAN_RF0_SIZE))) /* Rx FIFO 1 Start Address  */
#define SRAMCAN_TEFSA ((uint32_t)(SRAMCAN_RF1SA + (SRAMCAN_RF1_NBR * SRAMCAN_RF1_SIZE))) /* Tx Event FIFO Start
                                                                                            Address */
#define SRAMCAN_TFQSA ((uint32_t)(SRAMCAN_TEFSA + (SRAMCAN_TEF_NBR * SRAMCAN_TEF_SIZE))) /* Tx FIFO/Queue Start
                                                                                            Address                  */
#define SRAMCAN_SIZE  ((uint32_t)(SRAMCAN_TFQSA + (SRAMCAN_TFQ_NBR * SRAMCAN_TFQ_SIZE))) /* Message RAM size         */

static core_CAN_module_t can1;
static core_CAN_module_t can2;
static core_CAN_module_t can3;

const uint8_t core_CAN_dlc_lookup[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
core_CAN_errors_t core_CAN_errors = {0};
uint32_t msgbuf_overflow = 0;

static void rx_handler(FDCAN_GlobalTypeDef *can);
#if CORE_CAN_USE_MSGBUF != 1
static void add_CAN_message_to_rx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data);
static void add_CAN_extended_message_to_rx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data, bool use_fd);
#endif
static bool CAN_clock_set_params(FDCAN_HandleTypeDef *hfdcan, uint32_t baudrate);

// can_temp must be aligned because the lowest 8 bytes must be interpreted as
// a core_CAN_head_t struct when message buffers are enabled.
static uint8_t __attribute__((aligned(4))) can_temp[72];
static uint8_t message_marker = 0;

#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
#if (CORE_CAN_MSGBUF1_SIZE > 0)
static uint8_t msgbuf1_storage[CORE_CAN_MSGBUF1_SIZE];
static StaticMessageBuffer_t msgbuf1;
static MessageBufferHandle_t msgbuf1_handle = NULL;
static uint32_t msgbuf1_msb;
#endif
#if (CORE_CAN_MSGBUF2_SIZE > 0)
static uint8_t msgbuf2_storage[CORE_CAN_MSGBUF2_SIZE];
static StaticMessageBuffer_t msgbuf2;
static MessageBufferHandle_t msgbuf2_handle = NULL;
static uint32_t msgbuf2_msb;
#endif
#if (CORE_CAN_MSGBUF3_SIZE > 0)
static uint8_t msgbuf3_storage[CORE_CAN_MSGBUF3_SIZE];
static StaticMessageBuffer_t msgbuf3;
static MessageBufferHandle_t msgbuf3_handle = NULL;
static uint32_t msgbuf3_msb;
#endif
#endif

#define CAT3(a, b, c) (a##b##c)
#define CORE_CAN_MSGBUF_STORAGE_BY_NUM(n) CAT3(msgbuf, n, _storage)
#define CORE_CAN_MSGBUF_HANDLE_BY_NUM(n) CAT3(msgbuf, n, _handle)
#define CORE_CAN_MSGBUF_BY_NUM(n) CAT3(msgbuf, n, )
#define CORE_CAN_MSGBUF_SIZE_BY_NUM(n) CAT3(CORE_CAN_MSGBUF, n, _SIZE)
#define CORE_CAN_MSGBUF_MSB_BY_NUM(n) CAT3(msgbuf, n, _msb)

#define initialize_msgbuf(n) do { \
        if ((n > 0) && (CORE_CAN_MSGBUF_HANDLE_BY_NUM(n) == NULL)) { \
            CORE_CAN_MSGBUF_HANDLE_BY_NUM(n) = xMessageBufferCreateStatic( \
                    CORE_CAN_MSGBUF_SIZE_BY_NUM(n), \
                    CORE_CAN_MSGBUF_STORAGE_BY_NUM(n), \
                    &(CORE_CAN_MSGBUF_BY_NUM(n)) \
            ); \
        } } while(0)

core_CAN_module_t *core_CAN_convert(FDCAN_GlobalTypeDef *can) {
    if (can == FDCAN1) return &can1;
    if (can == FDCAN2) return &can2;
    if (can == FDCAN3) return &can3;
    return NULL;
}

bool core_CAN_init(FDCAN_GlobalTypeDef *can, uint32_t baudrate)
{
    // Initialize FDCAN clock and port clocks
    core_clock_FDCAN_init(can);
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can == NULL) return false;

    // Initialize pins
    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;


    // GPIO inits specific to different CAN buses, and HAL GPIO inits
    if (can == FDCAN1)
    {
        p_can->hfdcan.Instance = FDCAN1;
        gpio.Pin = CORE_FDCAN1_TX_PIN;
        gpio.Alternate = CORE_FDCAN1_TX_AF;
        HAL_GPIO_Init(CORE_FDCAN1_TX_PORT, &gpio);
        gpio.Pin = CORE_FDCAN1_RX_PIN;
        gpio.Alternate = CORE_FDCAN1_RX_AF;
        HAL_GPIO_Init(CORE_FDCAN1_RX_PORT, &gpio);

        // Auto retransmission settings
        p_can->hfdcan.Init.AutoRetransmission = CORE_FDCAN1_AUTO_RETRANSMISSION ? ENABLE : DISABLE;
        p_can->autort = CORE_FDCAN1_AUTO_RETRANSMISSION;

        // Set max filter numbers
        p_can->hfdcan.Init.StdFiltersNbr = CORE_FDCAN1_MAX_STANDARD_FILTER_NUM;
        p_can->hfdcan.Init.ExtFiltersNbr = CORE_FDCAN1_MAX_EXTENDED_FILTER_NUM;

        // Extended frame settings
        p_can->use_fd = CORE_FDCAN1_USE_FD;

#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
        // Initialize the message buffer associated with FDCAN1 if it has not
        // already been initialized by a previous FDCAN init.
        initialize_msgbuf(CORE_FDCAN1_MSGBUF);
        p_can->msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN1_MSGBUF);
        p_can->timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN1_MSGBUF);
#if (defined(CORE_FDCAN1_ECHO_MSGBUF) && (CORE_FDCAN1_ECHO_MSGBUF != 0))
        initialize_msgbuf(CORE_FDCAN1_ECHO_MSGBUF);
        p_can->echo_msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN1_ECHO_MSGBUF);
        p_can->echo_timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN1_ECHO_MSGBUF);
#endif
#endif
    }
    else if (can == FDCAN2)
    {
        p_can->hfdcan.Instance = FDCAN2;
        gpio.Pin = CORE_FDCAN2_TX_PIN;
        gpio.Alternate = CORE_FDCAN2_TX_AF;
        HAL_GPIO_Init(CORE_FDCAN2_TX_PORT, &gpio);
        gpio.Pin = CORE_FDCAN2_RX_PIN;
        gpio.Alternate = CORE_FDCAN2_RX_AF;
        HAL_GPIO_Init(CORE_FDCAN2_RX_PORT, &gpio);

        // Auto retransmission settings
        p_can->hfdcan.Init.AutoRetransmission = CORE_FDCAN2_AUTO_RETRANSMISSION ? ENABLE : DISABLE;
        p_can->autort = CORE_FDCAN2_AUTO_RETRANSMISSION;

        // Set max filter numbers
        p_can->hfdcan.Init.StdFiltersNbr = CORE_FDCAN2_MAX_STANDARD_FILTER_NUM;
        p_can->hfdcan.Init.ExtFiltersNbr = CORE_FDCAN2_MAX_EXTENDED_FILTER_NUM;

        // Extended frame settings
        p_can->use_fd = CORE_FDCAN2_USE_FD;
#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
        // Initialize the message buffer associated with FDCAN2 if it has not
        // already been initialized by a previous FDCAN init.
        initialize_msgbuf(CORE_FDCAN2_MSGBUF);
        p_can->msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN2_MSGBUF);
        p_can->timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN2_MSGBUF);
#if (defined(CORE_FDCAN2_ECHO_MSGBUF) && (CORE_FDCAN2_ECHO_MSGBUF != 0))
        initialize_msgbuf(CORE_FDCAN2_ECHO_MSGBUF);
        p_can->echo_msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN2_ECHO_MSGBUF);
        p_can->echo_timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN2_ECHO_MSGBUF);
#endif
#endif
    }
    else if (can == FDCAN3)
    {
        p_can->hfdcan.Instance = FDCAN3;
        gpio.Pin = CORE_FDCAN3_TX_PIN;
        gpio.Alternate = CORE_FDCAN3_TX_AF;
        HAL_GPIO_Init(CORE_FDCAN3_TX_PORT, &gpio);
        gpio.Pin = CORE_FDCAN3_RX_PIN;
        gpio.Alternate = CORE_FDCAN3_RX_AF;
        HAL_GPIO_Init(CORE_FDCAN3_RX_PORT, &gpio);

        // Auto retransmission settings
        p_can->hfdcan.Init.AutoRetransmission = CORE_FDCAN3_AUTO_RETRANSMISSION ? ENABLE : DISABLE;
        p_can->autort = CORE_FDCAN3_AUTO_RETRANSMISSION;

        // Set max filter numbers
        p_can->hfdcan.Init.StdFiltersNbr = CORE_FDCAN3_MAX_STANDARD_FILTER_NUM;
        p_can->hfdcan.Init.ExtFiltersNbr = CORE_FDCAN3_MAX_EXTENDED_FILTER_NUM;

        // Extended frame settings
        p_can->use_fd = CORE_FDCAN3_USE_FD;
#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
        // Initialize the message buffer associated with FDCAN3 if it has not
        // already been initialized by a previous FDCAN init.
        initialize_msgbuf(CORE_FDCAN3_MSGBUF);
        p_can->msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN3_MSGBUF);
        p_can->timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN3_MSGBUF);
#if (defined(CORE_FDCAN3_ECHO_MSGBUF) && (CORE_FDCAN3_ECHO_MSGBUF != 0))
        initialize_msgbuf(CORE_FDCAN3_ECHO_MSGBUF);
        p_can->echo_msgbuf = CORE_CAN_MSGBUF_HANDLE_BY_NUM(CORE_FDCAN3_ECHO_MSGBUF);
        p_can->echo_timestamp_msb = &CORE_CAN_MSGBUF_MSB_BY_NUM(CORE_FDCAN3_ECHO_MSGBUF);
#endif
#endif
    }
    else return false;

    // Initialize CAN interface
    p_can->hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    p_can->hfdcan.Init.FrameFormat = (p_can->use_fd ? FDCAN_FRAME_FD_NO_BRS : FDCAN_FRAME_CLASSIC);
    p_can->hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    p_can->hfdcan.Init.TransmitPause = DISABLE;
    p_can->hfdcan.Init.ProtocolException = ENABLE;
    p_can->hfdcan.Init.TxFifoQueueMode = FDCAN_TX_QUEUE_OPERATION;
    CAN_clock_set_params(&(p_can->hfdcan), baudrate);
    if (HAL_FDCAN_Init(&(p_can->hfdcan)) != HAL_OK) return false;

    // Configure FDCAN module to use TIM3 as the timestamp source
    HAL_FDCAN_EnableTimestampCounter(&(p_can->hfdcan), FDCAN_TIMESTAMP_EXTERNAL);

    // Reject all frames not configured in filter
    if (HAL_FDCAN_ConfigGlobalFilter(&(p_can->hfdcan), FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return false;
    }

    // Set up RX interrupts
    if (can == FDCAN1)
    {
        HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0); // Main bus has slightly higher priority than sensor bus
        HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    }
    else if (can == FDCAN2)
    {
        HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn, 5, 0); // Main bus has slightly higher priority than sensor bus
        HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
    }
    else
    {
        HAL_NVIC_SetPriority(FDCAN3_IT0_IRQn, 5, 0); // Main bus has slightly higher priority than sensor bus
        HAL_NVIC_EnableIRQ(FDCAN3_IT0_IRQn);
    }

    // Configure interrupts and set notifications for CAN bus
    if (HAL_FDCAN_ConfigInterruptLines(&(p_can->hfdcan), FDCAN_IT_GROUP_RX_FIFO0 | FDCAN_IT_GROUP_SMSG | FDCAN_IT_GROUP_PROTOCOL_ERROR | FDCAN_IT_GROUP_TX_FIFO_ERROR, FDCAN_INTERRUPT_LINE0)) return false;
    if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) return false;
    if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_TX_COMPLETE, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2) != HAL_OK) return false;
    if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_ARB_PROTOCOL_ERROR, 0) != HAL_OK) return false;
    if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_DATA_PROTOCOL_ERROR, 0) != HAL_OK) return false;
    if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_BUS_OFF, 0) != HAL_OK) return false;
#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
    if (p_can->echo_msgbuf) {
        if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_TX_EVT_FIFO_NEW_DATA, 0) != HAL_OK) return false;
    }
#endif
    //if (HAL_FDCAN_ActivateNotification(&(p_can->hfdcan), FDCAN_IT_TX_ABORT_COMPLETE, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2) != HAL_OK) return false;

    size_t msgsize = (p_can->use_fd ? sizeof(CanExtendedMessage_s) : sizeof(CanMessage_s));
#if (CORE_CAN_USE_MSGBUF != 1) && (CORE_CAN_DISABLE_RX_QUEUE != 1)
    // Create queue to put received messages in
    p_can->can_queue_rx = xQueueCreate(CORE_CAN_QUEUE_LENGTH, msgsize);
    if (p_can->can_queue_rx == 0) error_handler();
#endif

#if (!defined(CORE_CAN_DISABLE_TX_QUEUE)) || (CORE_CAN_DISABLE_TX_QUEUE == 0)
    // Create queue to put outgoing messages in
    p_can->can_queue_tx = xQueueCreate(CORE_CAN_QUEUE_LENGTH, msgsize);
    if (p_can->can_queue_tx == 0) error_handler();
#endif

#if (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_DISABLE_TX_QUEUE != 1)
    p_can->can_tx_semaphore = xSemaphoreCreateBinary();
    xSemaphoreGive(p_can->can_tx_semaphore);
#endif

    // Start CAN interface
    if (HAL_FDCAN_Start(&(p_can->hfdcan)) != HAL_OK) return false;

    return true;
}

#if !defined(CORE_CAN_DISABLE_TX_QUEUE) || (CORE_CAN_DISABLE_TX_QUEUE == 0) || defined(DOXYGEN)
bool core_CAN_add_message_to_tx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint64_t data)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can->use_fd) {
        CanExtendedMessage_s message;
        message.id = id;
        message.dlc = dlc;
        message.use_fd = false;
        memcpy(&(message.data), &data, 8);
        return xQueueSendToBack(p_can->can_queue_tx, &message, 0);
    } else {
        CanMessage_s message = {(int)id, dlc, data};
        return xQueueSendToBack(p_can->can_queue_tx, &message, 0);
    }
}

bool core_CAN_add_extended_message_to_tx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (!(p_can->use_fd)) return false;
    if (dlc > 64) return false;
    CanExtendedMessage_s message;
    message.id = id;
    message.dlc = dlc;
    message.use_fd = true;
    //for (uint8_t i=0; i < dlc; i++) message.data[i] = data[i];
    memcpy(&(message.data), data, dlc);
    return xQueueSendToBack(p_can->can_queue_tx, &message, 0);
}

bool core_CAN_send_from_tx_queue_task(FDCAN_GlobalTypeDef *can)
{
    CanExtendedMessage_s dequeuedExtendedMessage;
    CanMessage_s dequeuedMessage;
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can->use_fd) {
        uint64_t data;
        while ((xQueueReceive(p_can->can_queue_tx, &dequeuedExtendedMessage, portMAX_DELAY) == pdTRUE)) {
            /*if (autort)*/ xSemaphoreTake(p_can->can_tx_semaphore, portMAX_DELAY);
            if (dequeuedExtendedMessage.use_fd) {
                if (!core_CAN_send_fd_message(can, dequeuedExtendedMessage.id, dequeuedExtendedMessage.dlc, dequeuedExtendedMessage.data)) break;
            } else {
                memcpy(&data, dequeuedExtendedMessage.data, 8);
                //uint8_t dlc = dequeuedExtendedMessage.dlc;
                if (!core_CAN_send_message(can, dequeuedExtendedMessage.id, dequeuedExtendedMessage.dlc, data)) xSemaphoreGive(p_can->can_tx_semaphore);
            }
        }
    } else {
        while ((xQueueReceive(p_can->can_queue_tx, &dequeuedMessage, portMAX_DELAY) == pdTRUE)) {
            /*if (autort)*/ xSemaphoreTake(p_can->can_tx_semaphore, portMAX_DELAY);
            if (!core_CAN_send_message(can, dequeuedMessage.id, dequeuedMessage.dlc, dequeuedMessage.data)) {
                xSemaphoreGive(p_can->can_tx_semaphore);
            }
        }
    }
    return false;
}
#endif

bool core_CAN_send_message(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint64_t data)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    HAL_StatusTypeDef err = HAL_OK + 1;

    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = (id & 0x1fffffff);
    header.IdType = (id >= 2048 ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID);
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    header.MessageMarker = message_marker++;

#if (!defined(CORE_CAN_BUS_OFF_BLOCK)) || (CORE_CAN_BUS_OFF_BLOCK == 1)
    while ((can->PSR & (0x3 << 3)) != (0x01 << 3));
#else
    while (((can->PSR & (0x3 << 3)) != (0x01 << 3)) && (!(can->PSR & FDCAN_PSR_BO)));
    if (!(can->PSR & FDCAN_PSR_BO))
#endif
    err = HAL_FDCAN_AddMessageToTxFifoQ(&(p_can->hfdcan), &header, (uint8_t*) &data);
    if (err != HAL_OK) {
        core_CAN_errors.tx_lost++;
    }
    return err == HAL_OK;
}

bool core_CAN_send_fd_message(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    HAL_StatusTypeDef err = HAL_OK;

    uint8_t i=0;
    while (core_CAN_dlc_lookup[i] < dlc) i++;
    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = (id & 0x1fffffff);
    header.IdType = (id >= 2048 ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID);
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = i;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_FD_CAN;
    header.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    header.MessageMarker = message_marker++;
#if (!defined(CORE_CAN_BUS_OFF_BLOCK)) || (CORE_CAN_BUS_OFF_BLOCK == 1)
    while ((can->PSR & (0x3 << 3)) != (0x01 << 3));
#else
    while (((can->PSR & (0x3 << 3)) != (0x01 << 3)) && (!(can->PSR & FDCAN_PSR_BO)));
    if (!(can->PSR & FDCAN_PSR_BO))
#endif
    err = HAL_FDCAN_AddMessageToTxFifoQ(&(p_can->hfdcan), &header, data);
    return err == HAL_OK;
}

#if ((defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)) || defined(DOXYGEN)
BaseType_t core_CAN_msgbuf_insert_ts(core_CAN_module_t *p_can, uint8_t *buf, uint8_t buflen, uint32_t lsb) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t t1 = CORE_CAN_TIMER->CNT;
    uint32_t t2 = TIM3->CNT;
    uint32_t t3 = CORE_CAN_TIMER->CNT;
    BaseType_t woken = 0;
    if (t1 != t3) t2 = 0xffff;
    if (lsb != 0xffffffff) {
        if (t2 < lsb) t1 = t3 - 1;
        t2 = lsb;
    }
    if (*(p_can->timestamp_msb) != t1) {
        uint32_t tbuf[3];
        tbuf[0] = (t2<<16) | 0x0404;
        tbuf[1] = 0;
        tbuf[2] = t1;
        // MSB changed, insert MSB packet
        if (xMessageBufferSendFromISR(p_can->msgbuf, tbuf, 12, &woken) == 0) {
            // Increment the error counter
            msgbuf_overflow++;
            __set_PRIMASK(primask);
            return woken;
        }
        *(p_can->timestamp_msb) = t1;
    }
    *((uint16_t*)(buf+2)) = t2;
    if (xMessageBufferSendFromISR(p_can->msgbuf, buf, buflen, &woken) == 0) {
        // Increment the error counter
        msgbuf_overflow++;
    }
    __set_PRIMASK(primask);
    return woken;
}
#endif

static void rx_handler(FDCAN_GlobalTypeDef *can)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
#if (CORE_CAN_DISABLE_TX_QUEUE != 1) || (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_USE_MSGBUF == 1) || (CORE_CAN_DISABLE_RX_QUEUE != 1)
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
#endif

    // If the interrupt flag is set for FIFO0
    if (p_can->hfdcan.Instance->IR & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) {
        // Reset interrupt flag for FIFO0
        p_can->hfdcan.Instance->IR = FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
        FDCAN_RxHeaderTypeDef header;

        // Retrieve Rx messages from RX FIFO0
        while (HAL_FDCAN_GetRxMessage(&(p_can->hfdcan), FDCAN_RX_FIFO0, &header, can_temp+8) == HAL_OK) {
            // Enter the bootloader if the the boot ID or the broadcast ID is received
            if ((header.IdType == FDCAN_EXTENDED_ID) && ((header.Identifier == (CORE_BOOT_FDCAN_ID << 18)) || (header.Identifier == (0x7ff << 18))) && (can_temp[8] == 0x55)) {
                //core_GPIO_toggle_heartbeat();
                core_boot_reset_and_enter();
            }
            // Reset any timeouts
            core_timeout_reset_by_module_ref(can, header.Identifier);
#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
            ((core_CAN_head_t*)(can_temp))->type = (((uint32_t)can - (uint32_t)FDCAN1)>>10) + 1;
            ((core_CAN_head_t*)(can_temp))->length = core_CAN_dlc_lookup[header.DataLength];
            ((core_CAN_head_t*)(can_temp))->fdf = (header.FDFormat == FDCAN_FD_CAN ? 1 : 0);
            ((core_CAN_head_t*)(can_temp))->id = header.Identifier;
            ((core_CAN_head_t*)(can_temp))->xtd = (header.IdType == FDCAN_EXTENDED_ID ? 1 : 0);
            // Generate the timestamp data for the received CAN message. Recall
            // that TIM3 increments every microsecond and CORE_CAN_TIMER
            // increments whenever TIM3 overflows. To get the full timestamp,
            // the values of both timers are needed. However, if TIM3
            // overflows after reading CORE_CAN_TIMER and before reading TIM3,
            // then the timestamp is corrupted. Thus, CORE_CAN_TIMER must be
            // read a second time to detect overflows.
#if !((!defined(CORE_CAN_TIMESTAMP)) || (CORE_CAN_TIMESTAMP == 0))
#if (!defined(CORE_CAN_HW_TIMESTAMP)) || (CORE_CAN_HW_TIMESTAMP == 0)
            xHigherPriorityTaskWoken |= core_CAN_msgbuf_insert_ts(p_can, can_temp, 8+core_CAN_dlc_lookup[header.DataLength], -1);
#else
            xHigherPriorityTaskWoken |= core_CAN_msgbuf_insert_ts(p_can, can_temp, 8+core_CAN_dlc_lookup[header.DataLength], header.RxTimestamp);
#endif
#else
            if (xMessageBufferSendFromISR(p_can->msgbuf, can_temp, 8+core_CAN_dlc_lookup[header.DataLength], &xHigherPriorityTaskWoken) == 0) {
                // Increment the error counter
                msgbuf_overflow++;
            }
#endif

#elif (CORE_CAN_DISABLE_RX_QUEUE != 1)
            // Add the message to the RX queue (and yield from there)
            if (header.IdType == FDCAN_EXTENDED_ID) header.Identifier |= (1<<30);
            if (p_can->use_fd) add_CAN_extended_message_to_rx_queue(can, header.Identifier, core_CAN_dlc_lookup[header.DataLength], can_temp+8, header.FDFormat == FDCAN_FD_CAN);
            else add_CAN_message_to_rx_queue(can, header.Identifier, core_CAN_dlc_lookup[header.DataLength], can_temp+8);
#endif
        }
#if (CORE_CAN_DISABLE_TX_QUEUE != 1) || (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_USE_MSGBUF == 1) || (CORE_CAN_DISABLE_RX_QUEUE != 1)
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
#endif

    }
    // Transmission completed successfully
    else if (p_can->hfdcan.Instance->IR & FDCAN_IR_TC) {
        // Clear interrupt flag
        p_can->hfdcan.Instance->IR = FDCAN_IR_TC;
#if (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_DISABLE_TX_QUEUE != 1)
        // When producing echos make sure that the echo has been handled
        // before giving the semaphore, so that the element in the TX transmit
        // queue is not overwritten with a new message. The order of the TC
        // and TEFN interrupts pertaining to a particular message is not defined
        if (!(p_can->echo_msgbuf)) {
            xSemaphoreGiveFromISR(p_can->can_tx_semaphore, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
#endif
    }
    // Error occurred, give the semaphore so the transmitting task does not
    // block indefinitely.
    else if (p_can->hfdcan.Instance->IR & FDCAN_IR_PEA) {
        core_CAN_errors.arbitration_error++;
        p_can->hfdcan.Instance->IR = FDCAN_IR_PEA;
#if (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_DISABLE_TX_QUEUE != 1)
        if (!(p_can->autort)) {
            xSemaphoreGiveFromISR(p_can->can_tx_semaphore, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
#endif
    }
    else if (p_can->hfdcan.Instance->IR & FDCAN_IR_PED) {
        p_can->hfdcan.Instance->IR = FDCAN_IR_PED;
        core_CAN_errors.data_error++;
    }
    else if (p_can->hfdcan.Instance->IR & FDCAN_IR_BO) {
        // Bus-off status detected, reset module
        p_can->hfdcan.Instance->IR = FDCAN_IR_BO;
        p_can->hfdcan.Instance->CCCR &= ~FDCAN_CCCR_INIT;
        core_CAN_errors.bus_off++;
    }
#if (defined(CORE_CAN_USE_MSGBUF)) && (CORE_CAN_USE_MSGBUF != 0)
    else if (p_can->hfdcan.Instance->IR & FDCAN_IR_TEFN) {
        uint32_t GetIndex, h1, h2;
        uint32_t *ram_addr;
        p_can->hfdcan.Instance->IR = FDCAN_IR_TEFN;
        while ((can->TXEFS & FDCAN_TXEFS_EFFL) > 0) {
            GetIndex = ((can->TXEFS & FDCAN_TXEFS_EFGI) >> FDCAN_TXEFS_EFGI_Pos);
            ram_addr = (uint32_t *)(p_can->hfdcan.msgRam.TxEventFIFOSA + (GetIndex * SRAMCAN_TEF_SIZE));
            h1 = ram_addr[0];     // Message ID
            h2 = ram_addr[1];     // Message marker, flags, DLC, and timestamp
            can->TXEFA = GetIndex;
            for (int i=0; i < 3; i++) {
                ram_addr = (uint32_t *)(p_can->hfdcan.msgRam.TxFIFOQSA + (i * SRAMCAN_TFQ_SIZE));
                //rprintf("check %08x %08x\n", ram_addr[0], ram_addr[1]);
                if (((ram_addr[0] & 0x5FFFFFFF) == (h1 & 0x5FFFFFFF)) && ((ram_addr[1] & 0xff000000) == (h2 & 0xff000000))) {
                    //rprintf("echo %08x\n", ram_addr[3]);
                    // Found message in TX buffer matching received echo
                    uint32_t len = core_CAN_dlc_lookup[(h2 >> 16) & 0x0000000f];
                    // Populate bus, length, and FD fields
                    ((uint32_t*)(can_temp))[0] = ((h2 & 0x00200000) >> 6) | (len << 8) | ((((uint32_t)can - (uint32_t)FDCAN1)>>10) + 1);
                    // Need to adjust standard IDs since the hardware stored the ID in the upper 11 bits but the
                    // CAN stream is expecting all values to be LSB-justified
                    ((uint32_t*)(can_temp))[1] = (h1 & 0x40000000 ? h1 : ((h1 & 0xE0000000) | ((h1 & 0x1FFFFFFF) >> 18)));
                    for (int j=0; j < 16; j++) {
                        ((uint32_t*)(can_temp))[j+2] = ram_addr[j+2];
                    }
                    xHigherPriorityTaskWoken |= core_CAN_msgbuf_insert_ts(p_can, can_temp, 8+len, h2 & 0x0000ffff);
                    break;
                }
            }
        }
#if (CORE_CAN_DISABLE_SEMAPHORE != 1) || (CORE_CAN_DISABLE_TX_QUEUE != 1)
        xSemaphoreGiveFromISR(p_can->can_tx_semaphore, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
#endif
    }
#endif
}

#if ((CORE_CAN_USE_MSGBUF != 1) && (CORE_CAN_DISABLE_RX_QUEUE != 1)) || defined(DOXYGEN)
static void add_CAN_extended_message_to_rx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data, bool use_fd) {
    core_CAN_module_t *p_can = core_CAN_convert(can);

    CanExtendedMessage_s rx_msg;
    rx_msg.id = id;
    rx_msg.dlc = dlc;
    rx_msg.use_fd = use_fd;
    memcpy(rx_msg.data, data, dlc);

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(p_can->can_queue_rx, &rx_msg, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static void add_CAN_message_to_rx_queue(FDCAN_GlobalTypeDef *can, uint32_t id, uint8_t dlc, uint8_t *data) {
    core_CAN_module_t *p_can = core_CAN_convert(can);
    uint64_t msg_data = 0;
    memcpy(&msg_data, data, dlc);

    CanMessage_s rx_msg;
    rx_msg.data = msg_data;
    rx_msg.id = id;
    rx_msg.dlc = dlc;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(p_can->can_queue_rx, &rx_msg, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

bool core_CAN_receive_extended_from_queue(FDCAN_GlobalTypeDef *can, CanExtendedMessage_s *received_message)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can == NULL) return false;

    // Receive CAN message from queue, copy it to buffer "received_message"
    // Return true if it read a value from the queue, false if not
    return (xQueueReceive(p_can->can_queue_rx, received_message, pdMS_TO_TICKS(CORE_CAN_RX_TIMEOUT)) == pdTRUE);
}

bool core_CAN_receive_from_queue(FDCAN_GlobalTypeDef *can, CanMessage_s *received_message)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can == NULL) return false;

    // Receive CAN message from queue, copy it to buffer "received_message"
    // Return true if it read a value from the queue, false if not
    return (xQueueReceive(p_can->can_queue_rx, received_message, pdMS_TO_TICKS(CORE_CAN_RX_TIMEOUT)) == pdTRUE);
}
#endif

#if (CORE_CAN_USE_MSGBUF == 1) || defined(DOXYGEN)
uint8_t core_CAN_receive_from_msgbuf(FDCAN_GlobalTypeDef *can, uint8_t *buf, TickType_t timeout) {
    core_CAN_module_t *p_can = core_CAN_convert(can);
    return xMessageBufferReceive(p_can->msgbuf, buf, 72, timeout);
}
#endif

// Call RX interrupt handlers
void FDCAN1_IT0_IRQHandler(void) {rx_handler(FDCAN1);}
void FDCAN2_IT0_IRQHandler(void) {rx_handler(FDCAN2);}
void FDCAN3_IT0_IRQHandler(void) {rx_handler(FDCAN3);}

bool core_CAN_add_filter(FDCAN_GlobalTypeDef *can, bool isExtended, uint32_t id1, uint32_t id2)
{
    core_CAN_module_t *p_can = core_CAN_convert(can);
    if (p_can == NULL) return false;
    uint8_t *p_num_filters;
    uint8_t max_filter_num;

    // Setup for each CAN bus, whether it's standard or extended
    if (isExtended) max_filter_num = p_can->hfdcan.Init.ExtFiltersNbr;
    else max_filter_num = p_can->hfdcan.Init.StdFiltersNbr;

    if (isExtended) {
        p_num_filters = &(p_can->fdcan_num_extended_filters);
    } else {
        p_num_filters = &(p_can->fdcan_num_standard_filters);
    }
    if (*p_num_filters + 1 >  max_filter_num) return false;
    FDCAN_FilterTypeDef filter;
    filter.IdType = isExtended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    filter.FilterIndex = *p_num_filters;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = id1;
    filter.FilterID2 = id2;
    *p_num_filters = *p_num_filters + 1;

    return HAL_FDCAN_ConfigFilter(&(p_can->hfdcan), &filter) == HAL_OK;

}

static bool CAN_clock_set_params(FDCAN_HandleTypeDef *hfdcan, uint32_t baudrate)
{
    hfdcan->Init.NominalPrescaler = 8;
    hfdcan->Init.NominalSyncJumpWidth = 1;
    hfdcan->Init.DataPrescaler = 1; // Data timing fields unused for classic CAN
    hfdcan->Init.DataSyncJumpWidth = 1;
    hfdcan->Init.DataTimeSeg1 = 1;
    hfdcan->Init.DataTimeSeg2 = 1;


    // CAN BitRate = SysClk/
    //              (APB1ClockDivider * NominalPrescaler * (1 + NominalTimeSeg1 + NominalTimeSeg2))
    uint32_t ns_sum = (((uint32_t)CORE_CLOCK_SYSCLK_FREQ * 1000)/(baudrate * 1 * 8));
    if ((ns_sum * baudrate * 1 * 8) != (CORE_CLOCK_SYSCLK_FREQ * 1000)) return false;
    ns_sum -= 1;

    // Make NominalTimeSeg1 ~75% of the sum of it and NominalTimeSeg2.
    uint8_t seg1 = round(ns_sum * 0.85f);
    uint8_t seg2 = ns_sum - seg1;

    hfdcan->Init.NominalTimeSeg1 = seg1;
    hfdcan->Init.NominalTimeSeg2 = seg2;
    return true;
}
