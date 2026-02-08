/**
 *    @file  can_motor_handler.h
 *    @brief Read and Send serial data from a device and process CAN packets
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

#ifndef _CAN_MOTOR_HANDLER_
#define _CAN_MOTOR_HANDLER_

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
#include "utils/utils.hpp"

#define CANUSB_TTY_BAUD_RATE_DEFAULT 2000000
#define MAX_FRAME_SIZE 13

using namespace std;

namespace can_motor{

    enum motor_model{MY_ACTUATOR, K_TECH};

    inline void print_hex(const unsigned char* buffer, int length) {
        std::cout << ("Data Frame (Hex): ");
        for (int i = 0; i < length; i++) {
            std::cout << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(buffer[i]) << " ";
        }
        std::cout << std::endl;
    }

    template<typename T>
        class property{
            public:
                std::chrono::high_resolution_clock::time_point time;
                bool received;
                T value;
            public:
                property():value{0}, received{false}{} 
    };

    struct timestamp_fdb{           
        double     current_amps;       
        int16_t    angular_vel_deg_s;  
        float      angular_vel_rad_s;  
        uint16_t   angle_resolution;     
        float      angle_degrees;
        float      angle_rad;
        int        temp_celsius; 
        std::chrono::high_resolution_clock::time_point last_sample_time;
        bool       received =false;      
    }; 

    class feedback_motor{
        private :
            unsigned char hex_id;
            size_t SIZE_PACKET = 13;
            can_motor::motor_model model;
            int    temp_celsius                   = 0; //degrees celsius
            int    temp_celsius_2                 = 0; //degrees celsius
            double current_amps_motor             = 0; //ampers
            double currentA_amps_motor            = 0; //ampers
            double currentB_amps_motor            = 0; //ampers
            double currentC_amps_motor            = 0; //ampers
            int    speed_deg_per_sec              = 0; //degrees_per_second
            int    angle_degrees_motor            = 0; //degrees
            int    multiencoder_position_int      = 0; 
            double time_feedback                  = 0;
            int operating_mode                    = 0;
            float motor_power                     = 0.0;
            float encoder_zero_offset             = 0.0;
            float encoder_zero_offset_zero        = 0.0;
            timestamp_fdb       fdb_data; 
            
            //& AUX
            uint8_t temperature_uint8, temperature_uint8_2, brake_release_cmd;
            int8_t temperature;
            int16_t current, speed_degrees_s, angle_resolution, acceleration;
            uint16_t current_uint16, speed_uint16, voltage_uint8, error, acceleration_uint16, power_int, angle_uint16;
            uint32_t position_uint32_zero, position_uint32, sampling_time_ms;
            
            //& Timestamp critical feedback
            property<int32_t> multiencoder_position;
            int brake_release_state             = 2; //unknown first 2
            property<int> voltage;
        
        public:
            feedback_motor(unsigned char hex_id, can_motor::motor_model model);
            void decipher_frame_motor(const std::vector<uint8_t>& packet);
            std::tuple<bool, std::chrono::high_resolution_clock::time_point> check_fdb_received(); //!MAKES NO SENSE
            timestamp_fdb get_fdb_data() const { return fdb_data; }
    };

       
    class cmd_motor{
        private :
            unsigned char hex_id; 
            unsigned char data_frame_send[MAX_FRAME_SIZE] = {0x00};    
            int total_frame_len = MAX_FRAME_SIZE;
            void init_frame_send();

        public:
            cmd_motor(unsigned char hex_id2);
            std::vector<unsigned char> get_data_frame_cmd();
            int send_cmd_packet(unsigned char data[], int tty_fd);   
            void fill_cmd_packet(unsigned char data[]);
            void set_torque(int16_t torque);
            void clear_error_cmd();
            int16_t set_torque_SAT(int16_t torque, int16_t max_torque, int16_t min_torque);
            void set_velocity(u_int32_t speedControl);

    };

    class motor_io_can{
        private :
            unsigned char hex_id;
        public:
            explicit motor_io_can(unsigned char hex_id2, can_motor::motor_model model);
            feedback_motor fdb;
            cmd_motor cmd;
    };

}
#endif // _CAN_MOTOR_HANDLER_
