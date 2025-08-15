# 20250814 Wakkk
import serial
from serial.tools import list_ports
import struct
import numpy as np

CS1237_FREQUENCY = 1260

def find_serial_port():
    available_ports = list_ports.comports()
    if not available_ports:
        print("No available serial ports found")
        return None
    first_port = available_ports[0]
    print(f"Using Serial Port: {first_port.device}")
    try:
        ser = serial.Serial(first_port.device, baudrate=1000000, timeout=1)
        print("Serial Port Opened")
        return ser
    except serial.SerialException as e:
        print(f"Error Opening Serial Port: {e}")
        return None

    # static uint32_t timestamp_ms = 0;
    # timestamp_ms = sys_tick_2khz / 2;
    # buffer[0] = 0xAA;
    # memcpy(&buffer[1], &timestamp_ms, 4);
    # memcpy(&buffer[5], &cs1237_raw_data, 4);
    # memcpy(&buffer[9], &(adc_dma_buffer[0]), 2);
    # memcpy(&buffer[11], &(adc_dma_buffer[1]), 2);
    # memcpy(&buffer[13], &throttle, 4);

imu_data = []
def parse_imu_data(data):
    global imu_data
    if data[0] != 0xAA:
        return False
    timestamp_ms = struct.unpack('<L', data[1:5])[0]
    cs1237_raw = struct.unpack('<i', data[5:9])[0]
    adc_vbat = struct.unpack('<H', data[9:11])[0]
    adc_curr = struct.unpack('<H', data[11:13])[0]
    throttle = struct.unpack('<f', data[13:17])[0]
    imu_data.append([timestamp_ms, cs1237_raw, adc_vbat, adc_curr, throttle])
    return True

serial_port = find_serial_port()
if serial_port:
    data_packet_size = 17
    while True:
        data = serial_port.read(data_packet_size)
        if len(data) == data_packet_size:
            if parse_imu_data(data):
                pass
            else:
                print("Invalid Data Received")
                serial_port.reset_input_buffer()
        else:
            print("Invalid Data Received")
            serial_port.reset_input_buffer()

        # Check Data
        data_len = len(imu_data)
        if data_len > CS1237_FREQUENCY * 10:
            print("Data List Length:", data_len)
            data_list_np = np.array(imu_data)
            np.save("thrust.npy", data_list_np)
            break 
    print("Data Saved")
    serial_port.close()
