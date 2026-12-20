#include "uart.h"

#include "fsl_clock.h"
#include "fsl_lpuart.h"
#include "fsl_port.h"
#include "fsl_reset.h"
#include "system_time.h"

#define UART_BAUD_RATE 115200U
#define UART_TX_TIMEOUT_MS 50U
#define UART_RX_ERROR_FLAGS \
    (kLPUART_RxOverrunFlag | kLPUART_NoiseErrorFlag | kLPUART_FramingErrorFlag | kLPUART_ParityErrorFlag)
#define UART_RX_BUFFER_SIZE 512U

static volatile uint8_t s_rxBuffer[UART_RX_BUFFER_SIZE];
static volatile uint16_t s_rxHead;
static volatile uint16_t s_rxTail;
static volatile uint32_t s_pendingErrors;
static volatile uart_diagnostics_t s_diagnostics;

void LPUART0_IRQHandler(void)
{
    uint32_t flags = LPUART_GetStatusFlags(LPUART0);
    uint32_t errors = flags & UART_RX_ERROR_FLAGS;

    if ((errors & kLPUART_RxOverrunFlag) != 0U)
    {
        s_diagnostics.overrun_errors++;
    }
    if ((errors & kLPUART_FramingErrorFlag) != 0U)
    {
        s_diagnostics.framing_errors++;
    }
    if ((errors & kLPUART_NoiseErrorFlag) != 0U)
    {
        s_diagnostics.noise_errors++;
    }
    if ((errors & kLPUART_ParityErrorFlag) != 0U)
    {
        s_diagnostics.parity_errors++;
    }
    if (errors != 0U)
    {
        s_pendingErrors |= errors;
        (void)LPUART_ClearStatusFlags(LPUART0, errors);
    }

    while ((LPUART_GetStatusFlags(LPUART0) & kLPUART_RxDataRegFullFlag) != 0U)
    {
        uint8_t byte = LPUART_ReadByte(LPUART0);
        uint16_t next = (uint16_t)((s_rxHead + 1U) % UART_RX_BUFFER_SIZE);

        if (next == s_rxTail)
        {
            s_diagnostics.software_overflows++;
            s_pendingErrors |= kLPUART_RxOverrunFlag;
        }
        else
        {
            s_rxBuffer[s_rxHead] = byte;
            s_rxHead = next;
        }
    }
}

bool UART_Init(void)
{
    lpuart_config_t config;
    uint32_t clockHz;
    const port_pin_config_t uartPinConfig = {
        kPORT_PullUp,
        kPORT_LowPullResistor,
        kPORT_FastSlewRate,
        kPORT_PassiveFilterDisable,
        kPORT_OpenDrainDisable,
        kPORT_LowDriveStrength,
        kPORT_NormalDriveStrength,
        kPORT_MuxAlt2,
        kPORT_InputBufferEnable,
        kPORT_InputNormal,
        kPORT_UnlockRegister
    };

    CLOCK_EnableClock(kCLOCK_GatePORT0);
    RESET_ReleasePeripheralReset(kPORT0_RST_SHIFT_RSTn);
    RESET_ReleasePeripheralReset(kLPUART0_RST_SHIFT_RSTn);

    PORT_SetPinConfig(PORT0, 2U, &uartPinConfig);
    PORT_SetPinConfig(PORT0, 3U, &uartPinConfig);

    LPUART_GetDefaultConfig(&config);
    config.baudRate_Bps = UART_BAUD_RATE;
    config.parityMode = kLPUART_ParityDisabled;
    config.dataBitsCount = kLPUART_EightDataBits;
    config.stopBitCount = kLPUART_OneStopBit;
    config.rxFifoWatermark = 0U;
    config.enableTx = true;
    config.enableRx = true;

    clockHz = CLOCK_GetLpuartClkFreq(0U);
    if ((clockHz == 0U) || (LPUART_Init(LPUART0, &config, clockHz) != kStatus_Success))
    {
        return false;
    }

    s_rxHead = 0U;
    s_rxTail = 0U;
    s_pendingErrors = 0U;
    s_diagnostics.overrun_errors = 0U;
    s_diagnostics.framing_errors = 0U;
    s_diagnostics.noise_errors = 0U;
    s_diagnostics.parity_errors = 0U;
    s_diagnostics.software_overflows = 0U;
    (void)LPUART_ClearStatusFlags(LPUART0, UART_RX_ERROR_FLAGS);
    LPUART_EnableInterrupts(LPUART0, kLPUART_RxDataRegFullInterruptEnable |
                                         kLPUART_RxOverrunInterruptEnable |
                                         kLPUART_NoiseErrorInterruptEnable |
                                         kLPUART_FramingErrorInterruptEnable |
                                         kLPUART_ParityErrorInterruptEnable);
    NVIC_ClearPendingIRQ(LPUART0_IRQn);
    NVIC_SetPriority(LPUART0_IRQn, 2U);
    NVIC_EnableIRQ(LPUART0_IRQn);
    return true;
}

void UART_FlushRx(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_rxHead = 0U;
    s_rxTail = 0U;
    s_pendingErrors = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

uart_read_result_t UART_ReadByte(uint8_t *byte)
{
    uint32_t primask;

    if (byte == NULL)
    {
        return UART_READ_ERROR;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (s_pendingErrors != 0U)
    {
        s_pendingErrors = 0U;
        if (primask == 0U)
        {
            __enable_irq();
        }
        return UART_READ_ERROR;
    }
    if (s_rxTail == s_rxHead)
    {
        if (primask == 0U)
        {
            __enable_irq();
        }
        return UART_READ_NONE;
    }
    *byte = s_rxBuffer[s_rxTail];
    s_rxTail = (uint16_t)((s_rxTail + 1U) % UART_RX_BUFFER_SIZE);
    if (primask == 0U)
    {
        __enable_irq();
    }
    return UART_READ_BYTE;
}

bool UART_GetDiagnostics(uart_diagnostics_t *diagnostics)
{
    uint32_t primask;

    if (diagnostics == NULL)
    {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    diagnostics->overrun_errors = s_diagnostics.overrun_errors;
    diagnostics->framing_errors = s_diagnostics.framing_errors;
    diagnostics->noise_errors = s_diagnostics.noise_errors;
    diagnostics->parity_errors = s_diagnostics.parity_errors;
    diagnostics->software_overflows = s_diagnostics.software_overflows;
    if (primask == 0U)
    {
        __enable_irq();
    }
    return true;
}

bool UART_Write(const uint8_t *data, uint32_t length)
{
    uint32_t index;
    uint32_t start = SYSTEM_TIME_GetCycles();
    uint32_t timeoutCycles = SYSTEM_TIME_CyclesFromMs(UART_TX_TIMEOUT_MS);

    if ((data == NULL) && (length != 0U))
    {
        return false;
    }

    for (index = 0U; index < length; index++)
    {
        while ((LPUART_GetStatusFlags(LPUART0) & kLPUART_TxDataRegEmptyFlag) == 0U)
        {
            if ((uint32_t)(SYSTEM_TIME_GetCycles() - start) >= timeoutCycles)
            {
                return false;
            }
        }

        LPUART_WriteByte(LPUART0, data[index]);
    }

    while ((LPUART_GetStatusFlags(LPUART0) &
            kLPUART_TransmissionCompleteFlag) == 0U)
    {
        if ((uint32_t)(SYSTEM_TIME_GetCycles() - start) >= timeoutCycles)
        {
            return false;
        }
    }

    return true;
}

bool UART_WriteLine(const char *line)
{
    uint32_t length = 0U;

    if (line == NULL)
    {
        return false;
    }

    while ((length < 255U) && (line[length] != '\0'))
    {
        length++;
    }

    if (length >= 255U)
    {
        return false;
    }

    return UART_Write((const uint8_t *)line, length) &&
           UART_Write((const uint8_t *)"\r\n", 2U);
}
