#include "system.h"
#include "adc.h"
#include "crsf.h"
#include "dshot.h"
#include "cs1237.h"

// ADC CHANNEL
uint16_t adc_dma_buffer[3];
// ADC-BAT: PA0
// ADC-CURR: PA1
// ADC-TEMP: PA3

// CRSFTX: PB3
// CRSFRX: PB7

// SCK: PA12
// SDA: PA11

// DSHOT: PB0

// DATATX: PA2 (UART2)

// CRSF UART RX BUFFER
#define CRSF_UART_BUFFER_SIZE 128
uint8_t crsf_uart_buffer_1[CRSF_UART_BUFFER_SIZE];
uint16_t crsf_uart_buffer_1_size = 0;
uint8_t crsf_uart_buffer_2[CRSF_UART_BUFFER_SIZE];
uint16_t crsf_uart_buffer_2_size = 0;
uint8_t crsf_uart_buffer_index = 0;
void uart1_rx_callback(void)
{
    uint8_t data = LL_USART_ReceiveData8(USART1);
    if(crsf_uart_buffer_index == 0){
        if(crsf_uart_buffer_1_size >= CRSF_UART_BUFFER_SIZE){//full
            crsf_uart_buffer_2_size = 0;
            crsf_uart_buffer_index = 1;
            crsf_uart_buffer_2[crsf_uart_buffer_2_size] = data;
            crsf_uart_buffer_2_size ++;
        }else{
            crsf_uart_buffer_1[crsf_uart_buffer_1_size] = data;
            crsf_uart_buffer_1_size ++;
        }
    }else if(crsf_uart_buffer_index == 1){
        if(crsf_uart_buffer_2_size >= CRSF_UART_BUFFER_SIZE){//full
            crsf_uart_buffer_1_size = 0;
            crsf_uart_buffer_index = 0;
            crsf_uart_buffer_1[crsf_uart_buffer_1_size] = data;
            crsf_uart_buffer_1_size ++;
        }else{
            crsf_uart_buffer_2[crsf_uart_buffer_2_size] = data;
            crsf_uart_buffer_2_size ++;
        }
    }
}

// 高频率运行 处理UART缓冲区数据
void process_crsf_uart_buffer(void)
{
    if(crsf_uart_buffer_index == 1){ // 当前buffer1空闲 可以读取
        for(uint16_t i=0; i< crsf_uart_buffer_1_size; i++){
            crsf_process_byte(crsf_uart_buffer_1[i]);
        }
        crsf_uart_buffer_1_size = 0; // 复位
    }else if(crsf_uart_buffer_index == 0){ // 当前buffer2空闲 可以读取
        for(uint16_t i=0; i< crsf_uart_buffer_2_size; i++){
            crsf_process_byte(crsf_uart_buffer_2[i]);
        }
        crsf_uart_buffer_2_size = 0; // 复位
    }
}

// LOG BUFFER
uint8_t log_buffer[128];
void log(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    vsnprintf((char*)log_buffer, sizeof(log_buffer), fmt, args);
    va_end(args);
    uart2_tx_buffer(log_buffer, strlen((char*)log_buffer));
}

// 使能ADC
void adc_enable(void)
{
    __IO uint32_t backup_setting_adc_dma_transfer = 0U;
    if (LL_ADC_IsEnabled(ADC1) == 0){ // 配置时要求ADC处于关闭状态
        LL_ADC_EnableInternalRegulator(ADC1);/* Enable ADC internal voltage regulator */
        LL_mDelay(1);
        /* Disable ADC DMA transfer request during calibration */
        backup_setting_adc_dma_transfer = LL_ADC_REG_GetDMATransfer(ADC1);
        LL_ADC_REG_SetDMATransfer(ADC1, LL_ADC_REG_DMA_TRANSFER_NONE);
        LL_ADC_StartCalibration(ADC1);/* Run ADC self calibration */
        while (LL_ADC_IsCalibrationOnGoing(ADC1) != 0);
        /* Restore ADC DMA transfer request after calibration */
        LL_ADC_REG_SetDMATransfer(ADC1, backup_setting_adc_dma_transfer);
        LL_mDelay(1);
        LL_ADC_Enable(ADC1);
        while (LL_ADC_IsActiveFlag_ADRDY(ADC1) == 0); // 等待变为Active
    }
}

// ADC must be enabled without conversion on going on group regular, without ADC disable command on going. 
bool adc_start(void)
{   /* Start ADC group regular conversion */
    if ((LL_ADC_IsEnabled(ADC1) == 1)               &&
        (LL_ADC_IsDisableOngoing(ADC1) == 0)        &&
        (LL_ADC_REG_IsConversionOngoing(ADC1) == 0)){
        LL_ADC_REG_StartConversion(ADC1);
        return true;
    }else{
        return false;
    }
}

// 配置ADC DMA传输方式
// 注意ADC的中断优先级要高于DMA的中断优先级
void configure_adc_dma(uint32_t bufferaddr, uint32_t bufferlen)
{
    /* Select ADC as DMA transfer request */ // 使用DMA通道2传输ADC数据
    LL_DMAMUX_SetRequestID(DMAMUX1, LL_DMAMUX_CHANNEL_2, LL_DMAMUX_REQ_ADC1);
    // 设置DMA传输源地址和目标地址
    LL_DMA_ConfigAddresses(DMA1, LL_DMA_CHANNEL_2,
                LL_ADC_DMA_GetRegAddr(ADC1, LL_ADC_DMA_REG_REGULAR_DATA),
                bufferaddr, LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_2, bufferlen); // 设置DMA传输大小
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_2); // 使能DMA传输完成中断
    LL_DMA_EnableIT_HT(DMA1, LL_DMA_CHANNEL_2); // 使能DMA传输半满中断
    LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_2); // 使能DMA传输错误中断
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_2); /* Enable the DMA transfer */
}

void adc_dma_transfer_complete_callback(void)
{

}

void adc_dma_transfer_half_callback(void)
{

}

void adc_dma_transfer_error_callback(void)
{

}

void adc_overrun_callback(void)
{

}

// UART2 发送缓冲区数据 轮询方式
void uart2_tx_buffer(uint8_t *buffer, uint32_t len)
{
    uint32_t index = 0;
    uint8_t *p = buffer;
    /* Send characters one per one, until last char to be sent */
    for (index = 0; index < len; index++){
        while (!LL_USART_IsActiveFlag_TXE(USART2));/* Wait for TXE flag to be raised */
        /* Write character in Transmit Data register. TXE flag is cleared by writing data in TDR register */
        LL_USART_TransmitData8(USART2, *p++);
        }
    while(!LL_USART_IsActiveFlag_TC(USART2));/* Wait for TC flag to be raised for last char */
}

// 启动UART1中断接收方式
void uart1_rx_start_int(void)
{
    LL_USART_ClearFlag_ORE(USART1);/* Clear Overrun flag, in case characters have already been sent to USART */
    LL_USART_EnableIT_RXNE(USART1);/* Enable RXNE and Error interrupts */
}

// UART1 DMA 发送完毕回调函数
void uart1_tx_dma_cplt_callback(void)
{
    
}

// 启动UART1 DMA
void uart1_tx_dma_enable(void)
{
    LL_USART_EnableDMAReq_TX(USART1);
    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_1);
}

// 停止UART1 DMA
void uart1_tx_dma_disable(void)
{
    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
}

void configure_uart1_tx_dma(uint32_t buffer_addr, uint32_t len)
{
    LL_DMA_ConfigAddresses(DMA1, LL_DMA_CHANNEL_1, (uint32_t)buffer_addr,
                        LL_USART_DMA_GetRegAddr(USART1, LL_USART_DMA_REG_DATA_TRANSMIT),
                        LL_DMA_GetDataTransferDirection(DMA1, LL_DMA_CHANNEL_1));
    LL_DMA_SetDataLength(DMA1, LL_DMA_CHANNEL_1, len);
    LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_1);
    LL_DMA_EnableIT_TE(DMA1, LL_DMA_CHANNEL_1);
}

void system_init(void)
{
    log("System Start\r\n");
    HAL_Delay(100);
    log("CS1237 Init\r\n");
    cs1237_init();
    // cs1237_set_config(2, 2);    // 设置频率 640Hz
    cs1237_set_config(2, 3);    // 设置频率 1280Hz
    cs1237_set_config(0, 0);    // Channel A
    // cs1237_set_config(0, 3); // 内部短接测试   16771616 -5605
    cs1237_set_config(1, 3);    // PGA=128
    HAL_Delay(10);

    log("Enable ADC...\r\n");
    adc_enable();
    log("ADC Enabled.\r\n");
    log("Configure ADC DMA...\r\n");
    configure_adc_dma((uint32_t)adc_dma_buffer, 3);
    log("ADC DMA Configured.\r\n");
    log("Start ADC...\r\n");
    bool ret = adc_start();
    if (ret){
        log("ADC Started Success.\r\n");
    }else{
        log("ADC Start Failed.\r\n");
    }
    log("UART1 RX Start Interrupt.\r\n");
    uart1_rx_start_int(); // 启动CRSF接收中断

    log("Start 2kHz Timer...\r\n");
    LL_TIM_ClearFlag_UPDATE(TIM1);  /* Clear the update flag */
    LL_TIM_EnableIT_UPDATE(TIM1);   /* Enable the update interrupt */
    LL_TIM_EnableCounter(TIM1);     /* Enable counter */
    // DSHOT通道复位
    dshot_update_channel(0, 0, false);
    dshot_update_channel(1, 0, false);
    dshot_update_channel(2, 0, false);
    dshot_update_channel(3, 0, false);

    log("Start TIM DMA Burst...\r\n");
    dshot_configure_dma_burst();
    log("System Enter Loop...\r\n");
}

uint32_t sys_tick_2khz = 0;
uint32_t last_crsf_systick = 0;
static bool system_update = false;
static int32_t cs1237_raw_data; // CS1237 ADC原始数据
static uint8_t uart_tx_buffer[17];
static float throttle; // 归一化油门数值

void system_2khz_timer_callback(void)
{
    sys_tick_2khz ++;
    system_update = true;
}

void system_loop(void)
{
    cs1237_raw_data = cs1237_read_raw(); // 阻塞读取ADC数据

    pack_uart_data(uart_tx_buffer);      // 打包UART数据包
    uart2_tx_buffer(uart_tx_buffer, 17); // 发送UART数据包

    dshot_dma_burst_start(); // DSHOT更新
    process_crsf_uart_buffer();

    if(!crsf_is_timeout()){
        if(is_armed()){
            throttle = crsf_get_channel_norm(2, 988, 2011); // 获取归一化油门数值
            dshot_update_channel_norm(2, throttle, false);
        }else{  // 未解锁
            dshot_disarm(2);
        }
    }else{  // 超时处理 立即锁定电机确保安全
        dshot_disarm(2);
    }
}

// 打包UART发送数据包
// 数据包格式:
// 帧头0xAA 1
// uint32_t timestamp_ms 时间戳ms 4
// int32_t cs1237_raw_data CS1237 ADC原始数据 4
// uint16_t vbat_adc_raw VBAT ADC原始数据 2 
// uint16_t curr_adc_raw CURR ADC原始数据 2 
// float throttle 归一化油门数值 4
void pack_uart_data(uint8_t *buffer)
{
    static uint32_t timestamp_ms = 0;
    timestamp_ms = sys_tick_2khz / 2;
    buffer[0] = 0xAA;
    memcpy(&buffer[1], &timestamp_ms, 4);
    memcpy(&buffer[5], &cs1237_raw_data, 4);
    memcpy(&buffer[9], &(adc_dma_buffer[0]), 2);
    memcpy(&buffer[11], &(adc_dma_buffer[1]), 2);
    memcpy(&buffer[13], &throttle, 4);
}
