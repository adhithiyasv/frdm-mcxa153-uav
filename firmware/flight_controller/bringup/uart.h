#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    UART_READ_ERROR = -1,
    UART_READ_NONE = 0,
    UART_READ_BYTE = 1
} uart_read_result_t;

typedef struct
{
    uint32_t overrun_errors;
    uint32_t framing_errors;
    uint32_t noise_errors;
    uint32_t parity_errors;
    uint32_t software_overflows;
} uart_diagnostics_t;

bool UART_Init(void);
void UART_FlushRx(void);
uart_read_result_t UART_ReadByte(uint8_t *byte);
bool UART_GetDiagnostics(uart_diagnostics_t *diagnostics);
bool UART_Write(const uint8_t *data, uint32_t length);
bool UART_WriteLine(const char *line);

#endif
