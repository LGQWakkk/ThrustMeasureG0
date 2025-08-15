#pragma once
// 20250630 Wakkk For HAL LL
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define PACKED __attribute__((__packed__))

#define CRSF_MAX_CHANNELS   24U         // Maximum number of channels from crsf datastream
#define CRSF_FRAMELEN_MAX   64U         // maximum possible framelength
#define CRSF_HEADER_LEN     2U          // header length
#define CRSF_FRAME_PAYLOAD_MAX (CRSF_FRAMELEN_MAX - CRSF_HEADER_LEN)     // maximum size of the frame length field in a packet
#define CRSF_FRAME_LENGTH_MIN 2         // min value for _frame.length
#define ELRS_BAUDRATE      420000U
#define CRSF_HEADER_TYPE_LEN     (CRSF_HEADER_LEN + 1)           // header length including type
#define CRSF_FRAMETYPE_RC_CHANNELS_PACKED 0x16  // RC 通道数据帧
#define CRSF_ADDRESS_FLIGHT_CONTROLLER 0xC8 

// CRSF帧数据格式
typedef struct{
    uint8_t device_address;
    uint8_t length;
    uint8_t type;
    uint8_t payload[CRSF_FRAME_PAYLOAD_MAX - 1]; // type is already accounted for
}PACKED CRSF_Frame;

// 11bit 8通道数据结构定义
typedef struct{
#if __BYTE_ORDER != __LITTLE_ENDIAN
#error "Only supported on little-endian architectures"
#endif
    uint32_t ch0 : 11;
    uint32_t ch1 : 11;
    uint32_t ch2 : 11;
    uint32_t ch3 : 11;
    uint32_t ch4 : 11;
    uint32_t ch5 : 11;
    uint32_t ch6 : 11;
    uint32_t ch7 : 11;
}PACKED Channels11Bit_8Chan_t;

void crsf_reset_buffer(void);
void crsf_process_byte(uint8_t byte);
void crsf_check_frame(void);
bool crsf_decode_crsf_packet(void);
void decode_11bit_channels(const uint8_t* buffer, uint8_t nchannels, uint16_t *values, uint16_t mult, uint16_t div, uint16_t offset);
uint8_t crc8_dvb_s2_update(uint8_t crc, const void *data, uint32_t length);
uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a);
uint8_t crc8_dvb(uint8_t crc, uint8_t a, uint8_t seed);

extern uint8_t _frame_ofs;
extern CRSF_Frame _frame;
extern uint16_t output_channels[CRSF_MAX_CHANNELS];

bool crsf_is_timeout(void);
uint16_t crsf_get_channel(uint8_t index);
float crsf_get_channel_norm(uint8_t index, uint16_t min, uint16_t max);
bool is_armed(void);
