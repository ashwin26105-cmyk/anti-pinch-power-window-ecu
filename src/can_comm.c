#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_can.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/can.h"
#include "config.h"
#include "can_comm.h"

#define OBJ_STATUS  1u
#define OBJ_FAULT   2u
#define OBJ_RX      3u

/* Watch these in the debugger when running in loopback */
static volatile uint32_t g_rx_count;
static volatile uint32_t g_rx_last_id;
static uint8_t           g_rx_data[8];

static uint8_t s_status_data[4];
static uint8_t s_fault_data[3];

void can_comm_init(bool loopback)
{
    tCANMsgObject rx;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_CAN0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB)) { }
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_CAN0)) { }

    GPIOPinConfigure(GPIO_PB4_CAN0RX);
    GPIOPinConfigure(GPIO_PB5_CAN0TX);
    GPIOPinTypeCAN(GPIO_PORTB_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    CANInit(CAN0_BASE);
    CANBitRateSet(CAN0_BASE, SysCtlClockGet(), CAN_BITRATE);

    if (loopback) {
        /* TX fed back to RX internally, missing ACK ignored */
        HWREG(CAN0_BASE + CAN_O_CTL) |= CAN_CTL_TEST;
        HWREG(CAN0_BASE + CAN_O_TST) |= CAN_TST_LBACK;
    }

    CANEnable(CAN0_BASE);

    /* Accept every ID */
    rx.ui32MsgID     = 0u;
    rx.ui32MsgIDMask = 0u;
    rx.ui32Flags     = MSG_OBJ_USE_ID_FILTER;
    rx.ui32MsgLen    = 8u;
    rx.pui8MsgData   = g_rx_data;
    CANMessageSet(CAN0_BASE, OBJ_RX, &rx, MSG_OBJ_TYPE_RX);
}

static void send(uint32_t obj, uint32_t id, uint8_t *data, uint32_t len)
{
    tCANMsgObject tx;

    tx.ui32MsgID     = id;
    tx.ui32MsgIDMask = 0u;
    tx.ui32Flags     = 0u;
    tx.ui32MsgLen    = len;
    tx.pui8MsgData   = data;
    CANMessageSet(CAN0_BASE, obj, &tx, MSG_OBJ_TYPE_TX);
}

void can_send_status(uint8_t state, bool fault_latched, uint32_t current_mA)
{
    s_status_data[0] = state;
    s_status_data[1] = fault_latched ? 1u : 0u;
    s_status_data[2] = (uint8_t)(current_mA & 0xFFu);
    s_status_data[3] = (uint8_t)((current_mA >> 8) & 0xFFu);
    send(OBJ_STATUS, CAN_ID_STATUS, s_status_data, 4u);
}

void can_send_fault(uint8_t code, uint32_t peak_mA)
{
    s_fault_data[0] = code;
    s_fault_data[1] = (uint8_t)(peak_mA & 0xFFu);
    s_fault_data[2] = (uint8_t)((peak_mA >> 8) & 0xFFu);
    send(OBJ_FAULT, CAN_ID_FAULT, s_fault_data, 3u);
}

void can_poll_rx(void)
{
    tCANMsgObject rx;

    /* NEWDAT bit (n-1) set when object n has new data */
    if (CANStatusGet(CAN0_BASE, CAN_STS_NEWDAT) & (1u << (OBJ_RX - 1u))) {
        rx.pui8MsgData = g_rx_data;
        CANMessageGet(CAN0_BASE, OBJ_RX, &rx, true);
        g_rx_last_id = rx.ui32MsgID;
        g_rx_count++;
    }
}

uint32_t can_rx_count(void)
{
    return g_rx_count;
}
