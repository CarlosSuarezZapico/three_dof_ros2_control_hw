/**
 *    @file  serial_to_can.hpp
 *    @brief Library to handle CAN to serial communication for motors
 *
 *    @author  Carlos Suarez Zapico, carlossuarezzapico@gmail.com
 *
 *    @internal
 *    Created  23-May-2025
 *    Modification 23-May-2025
 *    Project: HUMANOID
 *    Revision  ---
 * ==========
 */

#ifndef _SERIAL_TO_CAN_
#define _SERIAL_TO_CAN_

#include <iostream>
#include <fcntl.h>
//#include <termios.h>
#include <unistd.h>
#include <errno.h>
#include <cstring>
#include <csignal>
#include <fstream>
#include <vector>
#include <algorithm>
#include <iomanip>
#include <sys/select.h>
#include <chrono>
#include <cstdint> //standard types
#include <asm/termbits.h> 
#include <sys/ioctl.h>  
#include <sys/select.h>



namespace serial_to_can {
    int adapter_init(const char *tty_device, int baudrate);

    int send_data_frame(std::vector<unsigned char> data, int tty_fd);

    void print_packet_hex(const std::vector<uint8_t>& packet);

    //void readSerial_Capture1Packet(int fd, feedback_motor & motor_fdb2, float timeout_millisec = 2.0);

    /**
     * @brief Reads incoming serial data until a timeout occurs when no data is received
     * Teh data is stored in the provided buffer.
     * @param fd File descriptor for the serial port
     * @param buffer Vector to store the read bytes
     * @param idle_timeout_ms Timeout in milliseconds after which to stop reading if no data is received 
     * @return void
     */ 
    void readSerialUntilIdleTimeout(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms);
    void readSerialUntilIdleTimeout2(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms);
    void readSerialUntilIdleTimeout_v4(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms);
    bool read_one_packet(int fd, std::vector<uint8_t>& buffer, float timeout_ms);

    /**
     * @brief From the buffer it filters out the individual packets
     * @param buffer Raw income 
     * @return packets separated
     */ 
    std::vector<std::vector<uint8_t>> extract_packets(std::vector<uint8_t>& buffer);
}

#endif