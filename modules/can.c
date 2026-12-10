/**********************************************************************************
 * can.c
 *
 * Author:  WWU FSAE
 *          Nicole Swierstra, Jackson Newman
 *
 * Version: v68
 *
 * Function:
 *      Ported from v68-PDB can.c.
 *      VCU differences: IRQ handler names match startup.c, CAN_rxTask lives in
 *      main.c, memcpy_32 kept for main.c.
 **********************************************************************************/
#ifndef STM32H533xx
#define STM32H533xx
#endif
#include <stdint.h>
#include <string.h>     /* memcpy (provided by startup.c) */
#include "can.h"
#include "stm32h5xx.h"
#include "vendor/FreeRTOS-Kernel/include/queue.h"
#include "vendor/FreeRTOS-Kernel/include/semphr.h"

/* FreeRTOS */
static QueueHandle_t rx_queue[CAN_NUM_BUSES];   /* Two Queue Handles */
static SemaphoreHandle_t tx_mutex[CAN_NUM_BUSES];
static volatile uint32_t rx_dropped[CAN_NUM_BUSES];
static volatile uint32_t tx_dropped[CAN_NUM_BUSES];  /* frames dropped because TX FIFO was full */
static bool startup = true;

/*******************************************************************************
 * CAN_busInit()
 *
 * Function:
 *      Configures one FDCAN peripheral and puts it on the bus. Shared by both buses;
 *      only the prescaler differs.
 *
 *      Bit time = 16 tq (sync 1 + TSEG1 13 + TSEG2 2) -> sample point 87.5%, SJW 2 tq.
 *      Kernel clock 16 MHz HSE, so
 *      brp = 16 MHz / (16 * baud) - 1 (see CANx_BAUD_PRES in can.h).
 *******************************************************************************/
static void CAN_busInit(FDCAN_GlobalTypeDef* FDCAN, uint32_t nbrp) {
    /* Wake from sleep */
    FDCAN->CCCR &= ~FDCAN_CCCR_CSR;
    while (FDCAN->CCCR & FDCAN_CCCR_CSA);

    /* Enter init mode, then unlock the protected config registers */
    FDCAN->CCCR |= FDCAN_CCCR_INIT;
    while ((FDCAN->CCCR & FDCAN_CCCR_INIT) == 0);
    FDCAN->CCCR |= FDCAN_CCCR_CCE;
    while ((FDCAN->CCCR & FDCAN_CCCR_CCE) == 0);

    /* Automatic retransmission left ON (DAR = 0), same as PDB */
    FDCAN->CCCR |= FDCAN_CCCR_FDOE;  /* FD frame format enabled */

    /* Register fields hold (value - 1) */
    FDCAN->NBTP = (nbrp              << FDCAN_NBTP_NBRP_Pos)   |
                  ((CAN_TSEG1 - 1UL) << FDCAN_NBTP_NTSEG1_Pos) |
                  ((CAN_TSEG2 - 1UL) << FDCAN_NBTP_NTSEG2_Pos) |
                  ((CAN_SJW - 1UL)   << FDCAN_NBTP_NSJW_Pos);

    /* No filters: accept all std + ext frames into FIFO0, overwrite when full */
    FDCAN->RXGFC |= (0 << FDCAN_RXGFC_ANFS_Pos) |
                    (0 << FDCAN_RXGFC_ANFE_Pos) |
                    FDCAN_RXGFC_F0OM | FDCAN_RXGFC_F1OM;

    FDCAN->TXBC &= ~FDCAN_TXBC_TFQM;  /* Tx FIFO mode, not queue */

    /* RX FIFO0 new msg -> IRQ line 0, RX FIFO1 new msg -> IRQ line 1 */
    FDCAN->IE  |= FDCAN_IE_RF0NE | FDCAN_IE_RF1NE;
    FDCAN->ILS |= FDCAN_ILS_RXFIFO1;
    FDCAN->ILE |= FDCAN_ILE_EINT0 | FDCAN_ILE_EINT1;

    /* Leave init mode (also clears CCE): peripheral joins the bus */
    FDCAN->CCCR &= ~FDCAN_CCCR_INIT;
    while (FDCAN->CCCR & FDCAN_CCCR_INIT);
}

/*******************************************************************************
 * CAN_gpioInit()
 *
 * Function:
 *      Routes the FDCAN pins, AF9 on the H5:
 *          FDCAN1  RX PA11  TX PA12
 *          FDCAN2  RX PB5   TX PB13
 *      Push-pull, no pull, low speed. AFR is written before MODER. Safe to call again.
 *      This is the only place the CAN pins are configured (not gpio.c).
 *******************************************************************************/
#define CAN_GPIO_AF     9UL

static void CAN_gpioInit(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;                                                 /* let the clock enable land */

    /* FDCAN1: PA11 RX, PA12 TX */
    GPIOA->AFR[1]   = (GPIOA->AFR[1] & ~(GPIO_AFRH_AFSEL11 | GPIO_AFRH_AFSEL12))
                    | (CAN_GPIO_AF << GPIO_AFRH_AFSEL11_Pos)
                    | (CAN_GPIO_AF << GPIO_AFRH_AFSEL12_Pos);
    GPIOA->OTYPER  &= ~(GPIO_OTYPER_OT11 | GPIO_OTYPER_OT12);           /* push-pull */
    GPIOA->PUPDR   &= ~(GPIO_PUPDR_PUPD11 | GPIO_PUPDR_PUPD12);         /* no pull */
    GPIOA->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED11 | GPIO_OSPEEDR_OSPEED12); /* low speed */
    GPIOA->MODER    = (GPIOA->MODER & ~(GPIO_MODER_MODE11 | GPIO_MODER_MODE12))
                    | GPIO_MODER_MODE11_1 | GPIO_MODER_MODE12_1;        /* 10 = AF */

    /* FDCAN2: PB5 RX, PB13 TX */
    GPIOB->AFR[0]   = (GPIOB->AFR[0] & ~GPIO_AFRL_AFSEL5)
                    | (CAN_GPIO_AF << GPIO_AFRL_AFSEL5_Pos);
    GPIOB->AFR[1]   = (GPIOB->AFR[1] & ~GPIO_AFRH_AFSEL13)
                    | (CAN_GPIO_AF << GPIO_AFRH_AFSEL13_Pos);
    GPIOB->OTYPER  &= ~(GPIO_OTYPER_OT5 | GPIO_OTYPER_OT13);
    GPIOB->PUPDR   &= ~(GPIO_PUPDR_PUPD5 | GPIO_PUPDR_PUPD13);
    GPIOB->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED5 | GPIO_OSPEEDR_OSPEED13);
    GPIOB->MODER    = (GPIOB->MODER & ~(GPIO_MODER_MODE5 | GPIO_MODER_MODE13))
                    | GPIO_MODER_MODE5_1 | GPIO_MODER_MODE13_1;
}

void CAN_init() {
    /* First call only: create RTOS objects (CAN_reset() re-enters here) */
    if (startup) {
        for (int i = 0; i < CAN_NUM_BUSES; i++) {
            rx_queue[i] = xQueueCreate(CAN_RX_QUEUE_LEN, sizeof(CAN_Message_t));
            tx_mutex[i] = xSemaphoreCreateMutex();
            configASSERT(rx_queue[i] != NULL && tx_mutex[i] != NULL);
        }
        startup = false;
    }

    /* One clock enable covers both FDCAN peripherals */
    RCC->APB1HENR |= RCC_APB1HENR_FDCANEN;
    __DSB(); /* make sure the clock is on before touching FDCAN registers */

    CAN_gpioInit();     /* pins on the bus before the peripherals leave init */
    CAN_busInit(FDCAN1, CAN1_BAUD_PRES);
    CAN_busInit(FDCAN2, CAN2_BAUD_PRES);

    /* Priorities: CAN1 (CTRL) preempts CAN2 */
    NVIC_SetPriority(FDCAN1_IT0_IRQn, CAN1_IRQ_PRIORITY);
    NVIC_SetPriority(FDCAN1_IT1_IRQn, CAN1_IRQ_PRIORITY);
    NVIC_SetPriority(FDCAN2_IT0_IRQn, CAN2_IRQ_PRIORITY);
    NVIC_SetPriority(FDCAN2_IT1_IRQn, CAN2_IRQ_PRIORITY);

    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
    NVIC_EnableIRQ(FDCAN2_IT1_IRQn);
}

void CAN_reset() {
    /* Disable interrupts */
    NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    NVIC_DisableIRQ(FDCAN1_IT1_IRQn);
    NVIC_DisableIRQ(FDCAN2_IT0_IRQn);
    NVIC_DisableIRQ(FDCAN2_IT1_IRQn);

    RCC->APB1HENR &= ~RCC_APB1HENR_FDCANEN;
    __DSB();
    RCC->APB1HRSTR |= RCC_APB1HRSTR_FDCANRST;
    __DSB();
    RCC->APB1HRSTR &= ~RCC_APB1HRSTR_FDCANRST;
    __DSB();

    CAN_init();
}

/* VCU-only: word copy used by main.c to unpack received frames */
void memcpy_32(uint32_t* dest, uint32_t* src, uint32_t l) {
    while (l > 0) {
        *dest++ = *src++;
        l--;
    }
}

uint32_t _get_id(FDCAN_Rx_FIFO_Element_Typedef* msg) {
    return (msg->H0 & FDCAN_RXBH0_XTD_Msk) ? (msg->H0 & FDCAN_RXBH0_EXTID_Msk) :
            (msg->H0 & FDCAN_RXBH0_STDID_Msk) >> FDCAN_RXBH0_STDID_Pos;
}

uint8_t _get_dlc(FDCAN_Rx_FIFO_Element_Typedef* msg) {
    return (msg->H1 & FDCAN_RXBH1_DLC_Msk) >> FDCAN_RXBH1_DLC_Pos;
}

uint32_t* _get_data(FDCAN_Rx_FIFO_Element_Typedef* msg) {
    return msg->data;
}

int CAN_bytesFromDLC(int dlc) {
    const int bytes[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
    return bytes[dlc];
}
int CAN_DLCFromBytes(int bytes) {
    if (bytes <= 8) return bytes;
    if (bytes <= 24) return (bytes + 27) >> 2;
    return (bytes + 191) >> 4;
}

/* FreeRTOS */
void CAN_sendmessage(FDCAN_GlobalTypeDef* FDCAN, uint16_t id, uint8_t length, uint8_t* data) {
    CAN_Bus_t bus;

    /* Select which bus */
    if (FDCAN == FDCAN1) {
        bus = CAN1_BUS;
    } else if (FDCAN == FDCAN2) {
        bus = CAN2_BUS;
    } else {
        return;
    }
    SemaphoreHandle_t lock = tx_mutex[bus];

    /*
     * Take one of the mutexs if failed to acquire bail
     */
    if (xSemaphoreTake(lock, CAN_TX_LOCK_WAIT) != pdTRUE) return;

    /*
     * If the TX FIFO is full, increment the dropped counter and bail.
     */
    if (FDCAN->TXFQS & FDCAN_TXFQS_TFQF_Msk) {
        tx_dropped[bus]++;
        xSemaphoreGive(lock);
        return;
    }

    /* first open buffer slot */
    int j = (FDCAN->TXFQS & FDCAN_TXFQS_TFQPI_Msk) >> FDCAN_TXFQS_TFQPI_Pos;

    /* Find the indexed buffer */
    FDCAN_SRAM_Typedef * fd_ram = (FDCAN == FDCAN1) ? FDCAN1_RAM : FDCAN2_RAM;
    FDCAN_Tx_FIFO_Element_Typedef *msg = &fd_ram->tx_buffers[j];

    msg->H0 = 0; /* 11 bit ID goes to T0 */
    msg->H0 |= ((uint32_t)id << FDCAN_TXBH0_STDID_Pos); /* STDID */

    /* Copy through a local buffer: never reads past the caller's data, no unaligned loads */
    uint8_t buf[8] = {0};
    if (length > 8) length = 8;
    memcpy(buf, data, length);
    msg->H1 = ((uint32_t)length << FDCAN_TXBH1_DLC_Pos);
    memcpy((void*)msg->data, buf, 8);

    FDCAN->TXBAR |= (1UL << j); /* Trigger message by writing to TX buffer */
    xSemaphoreGive(lock);   /* Release mutex */
}

static void CAN_receiveMessage(uint32_t id, uint16_t bus, uint16_t len, uint32_t* data, BaseType_t* xHigherPriorityTaskWoken) {
    /* Create a CAN message */
    CAN_Message_t msg = {id, len, bus, {data[0], data[1]}};

    /*
     * Sends the message to its respective queue, sets xHigher... to true if
     * the task it interrupted had lower priority
     */
    if (xQueueSendFromISR(rx_queue[bus], &msg, xHigherPriorityTaskWoken) != pdTRUE) rx_dropped[bus]++;
}

/*******************************************************************************
 * CAN_FIFO_Process()
 *
 * Drains one RX FIFO of one bus into that bus's FreeRTOS queue.
 *******************************************************************************/
static void CAN_FIFO_Process(FDCAN_GlobalTypeDef* FDCAN, CAN_Bus_t bus, int fifo, BaseType_t* xHigherPriorityTaskWoken) {
    /*
     * Find where the bus's recieved frames are stored. Each CAN peripheral has
     * its own block of message RAM. Bus 0 = CAN1, Bus 1 = CAN2, and each has
     * two RX FIFOs (0 and 1).
     */
    FDCAN_SRAM_Typedef* fd_ram = (bus == CAN1_BUS) ? FDCAN1_RAM : FDCAN2_RAM;

    /*
     * Select the status register of FDCAN RX FIFO x.
     * Bits [3:0] fill level or number of elements stored
     * Bits [9:8] index pointer of oldest frame to read
     * Bits [16-17] index to next frame to fill/ write
     */
    volatile uint32_t* status = fifo ? &FDCAN->RXF1S : &FDCAN->RXF0S;
    volatile uint32_t* ack    = fifo ? &FDCAN->RXF1A : &FDCAN->RXF0A;
    FDCAN_Rx_FIFO_Element_Typedef* elements = fifo ? fd_ram->rx_fifo1 : fd_ram->rx_fifo0;

    /* RXF0S and RXF1S share a layout, so the FIFO0 masks work for both */
    while (*status & FDCAN_RXF0S_F0FL_Msk) {
        uint32_t idx = (*status & FDCAN_RXF0S_F0GI_Msk) >> FDCAN_RXF0S_F0GI_Pos;
        FDCAN_Rx_FIFO_Element_Typedef* msg = elements + idx;
        CAN_receiveMessage(_get_id(msg), bus, CAN_bytesFromDLC(_get_dlc(msg)), _get_data(msg), xHigherPriorityTaskWoken);
        *ack = idx;
    }
}

/*******************************************************************************
 * fdcanX_itY_handler()
 *
 * RX FIFO interrupts. Names must match the vector table in startup.c.
 *******************************************************************************/
void fdcan1_it0_handler() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    FDCAN1->IR = FDCAN_IR_RF0N;    /* Clear new message */
    CAN_FIFO_Process(FDCAN1, CAN1_BUS, 0, &xHigherPriorityTaskWoken);
    /* If the CAN_rxTask has higher PRIO than what it interrupted, switch */
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void fdcan1_it1_handler() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    FDCAN1->IR = FDCAN_IR_RF1N;    /* Clear new message */
    CAN_FIFO_Process(FDCAN1, CAN1_BUS, 1, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void fdcan2_it0_handler() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    FDCAN2->IR = FDCAN_IR_RF0N;    /* Clear new message */
    CAN_FIFO_Process(FDCAN2, CAN2_BUS, 0, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void fdcan2_it1_handler() {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    FDCAN2->IR = FDCAN_IR_RF1N;    /* Clear new message */
    CAN_FIFO_Process(FDCAN2, CAN2_BUS, 1, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

bool CAN_getMessage(uint16_t bus, CAN_Message_t* msg, TickType_t wait) {
    return xQueueReceive(rx_queue[bus], msg, wait) == pdTRUE;
}

uint32_t CAN_rxDropped(uint16_t bus) {
    return rx_dropped[bus];
}

uint32_t CAN_txDropped(uint16_t bus) {
    return tx_dropped[bus];
}
