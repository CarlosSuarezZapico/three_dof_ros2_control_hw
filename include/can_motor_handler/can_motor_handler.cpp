/**
 *    @file  can_motor_handler.cpp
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
#include "can_motor_handler/can_motor_handler.hpp"

namespace can_motor {

    //& FEEDBACK MOTOR METHODS DEFINITIONS
    feedback_motor::feedback_motor(unsigned char hex_id, can_motor::motor_model model) : hex_id(hex_id), model(model) {
        // Initialize properties
        multiencoder_position.time = std::chrono::high_resolution_clock::now();
        multiencoder_position.received = false;
    }

    void feedback_motor::decipher_frame_motor(const std::vector<uint8_t>& packet){
        if (hex_id == packet[2]){
            if( ((0x02 == packet[3] && (model == can_motor::motor_model::MY_ACTUATOR)) || (0x01 == packet[3] && (model == can_motor::motor_model::K_TECH)) ) && (packet.size() == SIZE_PACKET)){
                //& COMMAND BYTE 0xA1 (AUTOMATICALLY REPLIED AFTER TORQUE COMMAND)
                switch (packet[4]) {
                    case 0xA1:
                    case 0xA2: 
                    case 0xA4:
                    case 0xA6:
                    case 0xA8:
                    case 0x9C:
                        fdb_data.last_sample_time = std::chrono::high_resolution_clock::now();
                        fdb_data.received = true;
                        //& Temperature (in Celsius)
                        temperature_uint8 = ((uint8_t)packet[5]);
                        temperature = (int8_t)temperature_uint8;
                        temp_celsius = (int) temperature;
                        fdb_data.temp_celsius = temp_celsius;
                        //& INTENSITY (in Amps)
                        current_uint16 = (uint16_t)((((uint8_t)packet[7] << 8) | ((uint8_t)packet[6])));
                        current = (int16_t)current_uint16; // 0.01A/unit
                        current_amps_motor = (double) current*0.01; // in amps
                        fdb_data.current_amps = current_amps_motor;
                        //std::cout << "[Feedback Motor] Id:" << std::hex << (int)hex_id <<  "Current in Amps " << std::dec << current_amps_motor << endl;  
                        //& SPEED (Degrees per second)
                        speed_uint16 = (uint16_t)((((uint8_t)packet[9] << 8) | ((uint8_t)packet[8])));
                        speed_degrees_s = (int16_t)speed_uint16;
                        fdb_data.angular_vel_deg_s = speed_degrees_s; // in degrees per second
                        fdb_data.angular_vel_rad_s = fdb_data.angular_vel_deg_s * (3.14159265359 / 180.0); // in radians
                        //& POSITION (Degrees)
                        angle_resolution = (uint16_t)((((uint8_t)packet[11] << 8) | ((uint8_t)packet[10])));
                        fdb_data.angle_resolution = angle_resolution; // in degrees
                        fdb_data.angle_degrees = fmod(((float)angle_resolution * (360.0 / 65536) + 360.0f), 360.0f); // in degrees
                        fdb_data.angle_rad = fdb_data.angle_degrees * (3.14159265359 / 180.0); // in radians
                        //std::cout << "[Feedback Motor] Id:" << std::hex << (int)hex_id <<  "Angle Degrees " << std::dec << angle_degrees_motor << endl;  
                        break;
                    case 0x9A:
                        temperature_uint8_2 = ((uint8_t)packet[5]);
                        temp_celsius_2 = (int) temperature_uint8_2;                        
                        brake_release_cmd = ((uint8_t)packet[7]);        
                        brake_release_state = (int) brake_release_cmd;
                        voltage_uint8 = (uint16_t)((((uint8_t)packet[9] << 8) | ((uint8_t)packet[8])));
                        voltage.value = (int) voltage_uint8*0.1; //unit 0.1V/LSB)
                        voltage.time = std::chrono::high_resolution_clock::now();;                    
                        error = (uint16_t)((((uint8_t)packet[11] << 8) | ((uint8_t)packet[10])));
                        break;
                    case 0x42:
                        acceleration_uint16 = (uint16_t)((((uint8_t)packet[11] << 8) | ((uint8_t)packet[10])));
                        acceleration = (int16_t)acceleration_uint16; // DEGREES (maximum range ±32767degree).
                        break;
                    case 0x30:
                        // current_controler.kp = ((int) packet[6]);
                        // current_controler.ki = ((int) packet[7]);
                        // speed_controler.kp = ((int) packet[8]);
                        // speed_controler.ki = ((int) packet[9]);                        
                        // position_controler.kp = ((int) packet[10]);
                        // position_controler.ki = ((int) packet[11]);
                        break;
                    case 0x70:
                        operating_mode = (int) packet[11];
                        break;
                    case 0x71:
                        power_int = (uint16_t)((((uint8_t)packet[11] << 8) | ((uint8_t)packet[10])));
                        motor_power = (float) power_int;
                        break;
                    case 0x62:
                        //ENCODER ZERO OFFSET
                        position_uint32_zero = (u_int32_t)( (((uint8_t)packet[11] << 24) | (((uint8_t)packet[10] << 16) | (((uint8_t)packet[9] << 8) | ((uint8_t)packet[8])))));
                        encoder_zero_offset_zero = (float) position_uint32_zero;
                        break;
                    case 0x60:
                        //NOT TESTED
                        position_uint32 = (uint32_t)( (((uint8_t)packet[11] << 24) | (((uint8_t)packet[10] << 16) | (((uint8_t)packet[9] << 8) | ((uint8_t)packet[8])))));
                        multiencoder_position_int = (int) position_uint32; // degrees per second
                        multiencoder_position.time = std::chrono::high_resolution_clock::now();;
                        multiencoder_position.received = true;
                        multiencoder_position.value = multiencoder_position_int;
                        break;  
                    case 0xB1:
                        sampling_time_ms = (uint32_t)( (((uint8_t)packet[11] << 24) | (((uint8_t)packet[10] << 16) | (((uint8_t)packet[9] << 8) | ((uint8_t)packet[8])))));
                        break;
                    case 0x76:
                        cout << "[Feedback Motor] Id:" <<  std::hex << (int)hex_id <<  "Motor Reset Requested" << endl;            
                        break;     
                    case 0x81:
                        cout << "[Feedback Motor] Id:" <<  std::hex << (int)hex_id << "Motor Shutdown Requested" << endl;             
                        break; 
                    default:
                        std::cout << "Unknown command: " << std::hex << (int)packet[4] << std::dec << std::endl;
                        break;
                }
            }
            if (packet.size() != SIZE_PACKET){
                //std::cout << "The package size is not correct size, expected " << SIZE_PACKET << ", got " << packet.size() << std::endl;
            }
        }
        else {
            std::cout << "The package corresponds to another motor, expected " << std::hex << (int)hex_id << ", got " << std::hex << (int)packet[2] << std::dec << std::endl;

        }
    }

    std::tuple<bool, std::chrono::high_resolution_clock::time_point> feedback_motor::check_fdb_received(){
        return std::make_tuple(fdb_data.received, fdb_data.last_sample_time);
    }

    //& CMD_MOTOR METHODS DEFINITIONS
    cmd_motor::cmd_motor(unsigned char hex_id2) : hex_id(hex_id2){
        init_frame_send();
    }

    void cmd_motor::init_frame_send(){
        int data_length_code = 8;
        int index_frame = 0;
        /* Byte 0: Packet Start */
        data_frame_send[index_frame++] = 0xaa;
        /* Byte 1: CAN Bus Data Frame Information */
        data_frame_send[index_frame] = 0x00;
        data_frame_send[index_frame] |= 0xC0; /* Bit 7 Always 1, Bit 6 Always 1 */
        data_frame_send[index_frame] &= 0xDF; /* STD frame */
        data_frame_send[index_frame] &= 0xEF; /* 0=Data */
        data_frame_send[index_frame] |= data_length_code; /* DLC=data_len */
        index_frame++;
        /* Byte 2 to 3: ID */
        data_frame_send[index_frame++] = hex_id; /* lsb */
        data_frame_send[index_frame++] = 0x01; /* msb */
        //print_hex(data_frame_send, index_frame);
    }

    std::vector<unsigned char> cmd_motor::get_data_frame_cmd(){
        std::vector<unsigned char> data_frame(data_frame_send, data_frame_send + total_frame_len);
        return data_frame;
    }

    void cmd_motor::fill_cmd_packet(unsigned char data[]){
        int data_length_code = sizeof(data);
        int data_frame_len = 4;
        /* Byte 4 to (4+data_len): Data */
        for (int i = 0; i < data_length_code; i++)
            data_frame_send[data_frame_len++] = data[i];

        /* Last byte: End of frame */
        data_frame_send[data_frame_len++] = 0x55;
    }

    void cmd_motor::set_torque(int16_t torque){
        unsigned char data[8] = {0xA1, 0x00, 0x00, 0x00, (torque & 0xFF), ((torque>>8) & 0xFF), 0x00, 0x00}; 
        fill_cmd_packet(data);
    }

    int16_t cmd_motor::set_torque_SAT(int16_t torque, int16_t max_torque, int16_t min_torque){
        int16_t torque_out = general_utils::VAL_SAT<int16_t>(torque, max_torque, min_torque);
        set_torque(torque_out);
        return torque_out;
    }

    void cmd_motor::set_velocity(u_int32_t speedControl){
        unsigned char data[8] = {0xA2, 0x00, 0x00, 0x00, (speedControl & 0xFF),((speedControl>>8) & 0xFF),((speedControl>>16) & 0xFF),((speedControl>>24) & 0xFF)}; 
        fill_cmd_packet(data);
    }

    void cmd_motor::clear_error_cmd(){
        unsigned char data[8] = {0x9B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; 
        fill_cmd_packet(data);
    }

    //& MOTOR_IO_CAN METHODS DEFINITIONS
    motor_io_can::motor_io_can(unsigned char hex_id2, can_motor::motor_model model) : hex_id(hex_id2), fdb(hex_id2, model), cmd(hex_id2) {
    }


        
}