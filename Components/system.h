#pragma once

#include "main.h"
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdarg.h>
#include <string.h>
#include "gpio.h"
#include "usart.h"

void system_init(void);
void system_loop(void);

void adc_enable(void);
bool adc_start(void);
void configure_adc_dma(uint32_t bufferaddr, uint32_t bufferlen);
void adc_dma_transfer_complete_callback(void);
void adc_dma_transfer_half_callback(void);
void adc_dma_transfer_error_callback(void);
void adc_overrun_callback(void);

void uart2_tx_buffer(uint8_t *buffer, uint32_t len);
void uart1_rx_start_int(void);
void uart1_rx_callback(void);
void uart1_tx_dma_cplt_callback(void);
void uart1_tx_dma_enable(void);
void uart1_tx_dma_disable(void);
void configure_uart1_tx_dma(uint32_t buffer_addr, uint32_t len);
void process_crsf_uart_buffer(void);
void system_2khz_timer_callback(void);

void pack_uart_data(uint8_t *buffer);
