/**
 *    @file  serial_to_can.cpp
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

#include "serial_to_can/serial_to_can.hpp"

namespace serial_to_can {
    int adapter_init(const char *tty_device, int baudrate){
        int result;
        struct termios2 tio;

        int tty_fd = open(tty_device, O_RDWR | O_NOCTTY);
        if (tty_fd == -1) {
            fprintf(stderr, "open(%s) failed: %s\n", tty_device, strerror(errno));
            return -1;
        } 
        result = ioctl(tty_fd, TCGETS2, &tio);
        if (result == -1) {
            fprintf(stderr, "ioctl() failed: %s\n", strerror(errno));
            close(tty_fd);
            return -1;
        }
        tio.c_cflag &= ~CBAUD;
        tio.c_cflag = BOTHER | CS8 | CSTOPB;
        tio.c_iflag = IGNPAR;
        tio.c_oflag = 0;
        tio.c_lflag = 0;
        tio.c_ispeed = baudrate;
        tio.c_ospeed = baudrate;
        result = ioctl(tty_fd, TCSETS2, &tio);
        if (result == -1) {
            fprintf(stderr, "ioctl() failed: %s\n", strerror(errno));
            close(tty_fd);
            return -1;
        }
        return tty_fd;
    }

    int send_data_frame(std::vector<unsigned char> data, int tty_fd) {
        int result;
        result = write(tty_fd, data.data(), data.size());
        if (result == -1) {
            fprintf(stderr, "write() failed: %s\n", strerror(errno));
            return -1;
        }
        return 0;
    }

    void print_packet_hex(const std::vector<uint8_t>& packet) {
        std::cout << "Packet:";
        for (uint8_t byte : packet) {
            printf(" %02X", byte);
        }
        std::cout << std::endl;
    }

    /**
     * @brief Reads incoming serial data until a timeout occurs when no data is received
     * Teh data is stored in the provided buffer.
     * @param fd File descriptor for the serial port
     * @param buffer Vector to store the read bytes
     * @param idle_timeout_ms Timeout in milliseconds after which to stop reading if no data is received 
     * @return void
     */ 
    void readSerialUntilIdleTimeout(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms) {
        auto last_data_time = std::chrono::steady_clock::now();
        std::chrono::duration<float, std::milli> idle_timeout(idle_timeout_ms);
        while (true) {
            uint8_t byte;
            int n = read(fd, &byte, 1);
            std::cout << "Reading Bytes2\n";
            if (n > 0) {
                buffer.push_back(byte);
                last_data_time = std::chrono::steady_clock::now();  // Reset timeout
            } else if (n < 0 && errno != EAGAIN) {
                std::cout << "Error\n";
                perror("read");
                return;
            }
            // Check if no new data has arrived in the idle window
            auto now = std::chrono::steady_clock::now();
            if (now - last_data_time >= idle_timeout) {
                std::cout << "Timeout\n";
                return;  // No data received within timeout — exit
            }
            // Optional: yield CPU
            //std::this_thread::sleep_for(std::chrono::milliseconds(0.1));
        }
    }


void readSerialUntilIdleTimeout2(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms) { 
    auto last_data_time = std::chrono::steady_clock::now();
    std::chrono::duration<float, std::milli> idle_timeout(idle_timeout_ms);
    while (true) {
        fd_set read_fds; 
        FD_ZERO(&read_fds);
        FD_SET(fd, &read_fds);
        // Set timeout for select
        struct timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 100; // 100 microseconds
        int retval = select(fd + 1, &read_fds, NULL, NULL, &timeout);
        if (retval == -1) {
            perror("select");
            return;
        } else if (retval > 0 && FD_ISSET(fd, &read_fds)) {
            uint8_t byte;
            int n = read(fd, &byte, 1);
            if (n > 0) {
                buffer.push_back(byte);
                last_data_time = std::chrono::steady_clock::now();// Reset timeout
            } else if (n < 0 && errno != EAGAIN) {
                perror("read");
                return;
            }
        }
        auto now = std::chrono::steady_clock::now();
        if (now - last_data_time >= idle_timeout) {
            //std::cout << "Idle timeout reached.\n";
            return;
        }
    }
}

void readSerialUntilIdleTimeout_v3(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms) { 
    auto last_data_time = std::chrono::steady_clock::now();
    std::chrono::duration<float, std::milli> idle_timeout(idle_timeout_ms);
    while (true) {
        fd_set read_fds; 
        FD_ZERO(&read_fds);
        FD_SET(fd, &read_fds);
        // Set timeout for select
        struct timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 50; // 50 microseconds
        int retval = select(fd + 1, &read_fds, NULL, NULL, &timeout);
        if (retval == -1) {
            perror("select");
            return;
        } else if (retval > 0 && FD_ISSET(fd, &read_fds)) {
            uint8_t byte;
            int n = read(fd, &byte, 1);
            if (n > 0) {
                buffer.push_back(byte);
                last_data_time = std::chrono::steady_clock::now();// Reset timeout
            } else if (n < 0 && errno != EAGAIN) {
                perror("read");
                return;
            }
        }
        auto now = std::chrono::steady_clock::now();
        if (now - last_data_time >= idle_timeout) {
            //std::cout << "Idle timeout reached.\n";
            return;
        }
    }
}

static inline void set_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

void readSerialUntilIdleTimeout_v4(int fd, std::vector<uint8_t>& buffer, float idle_timeout_ms) {
    set_nonblock(fd);
    using clock = std::chrono::steady_clock;
    auto last_data_time = clock::now();
    const auto idle = std::chrono::duration<float, std::milli>(idle_timeout_ms);

    while (true) {
        // how long until idle deadline?
        auto now = clock::now();
        auto elapsed = now - last_data_time;
        if (elapsed >= idle) {
            return;
        }
        auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(idle - elapsed);

        // set select timeout to the remaining time
        timeval tv;
        tv.tv_sec  = static_cast<time_t>(remaining.count() / 1000000);
        tv.tv_usec = static_cast<suseconds_t>(remaining.count() % 1000000);

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);

        int rv = select(fd + 1, &rfds, nullptr, nullptr, &tv);
        if (rv == -1) {
            if (errno == EINTR) continue; // retry on signal
            perror("select");
            return; // exit on real error (no impact on timeout since we exit)
        }
        if (rv == 0) {
            // no data until the idle deadline
            std::cout << "Idle timeout reached: No data received.\n";
            return;
        }

        if (FD_ISSET(fd, &rfds)) {
            // drain all available bytes now
            uint8_t tmp[1024];
            while (true) {
                ssize_t n = read(fd, tmp, sizeof(tmp));
                if (n > 0) {
                    buffer.insert(buffer.end(), tmp, tmp + n);
                    last_data_time = clock::now(); // reset idle clock on *any* data
                } else if (n == -1 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    break; // drained for now
                } else if (n == 0) {
                    // EOF on serial is unusual; treat as timeout end
                    return;
                } else {
                    perror("read");
                    return;
                }
            }
        }
    }
}

    bool read_one_packet(int fd, std::vector<uint8_t>& buffer, float timeout_ms) {
        buffer.clear(); // we'll return exactly one packet if found
        const auto start = std::chrono::steady_clock::now();
        const auto deadline = start + std::chrono::duration<float, std::milli>(timeout_ms);
        bool in_packet = false;
        std::vector<uint8_t> packet;
        while (true) {
            // Compute remaining time for select (don’t block past the deadline)
            auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                // Timed out without a complete packet; return whatever was in-progress (possibly empty)
                buffer = packet;
                return false;
            }
            auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
            fd_set read_fds;
            FD_ZERO(&read_fds);
            FD_SET(fd, &read_fds);
            struct timeval tv;
            tv.tv_sec  = static_cast<time_t>(remaining.count() / 1000000);
            tv.tv_usec = static_cast<suseconds_t>(remaining.count() % 1000000);
            int retval = select(fd + 1, &read_fds, nullptr, nullptr, &tv);
            if (retval == -1) {
                perror("select");
                // On error, return whatever was captured so far.
                buffer = packet;
                return false;          
            }
            if (retval == 0) {
                // select hit the current remaining timeout; loop will check deadline and exit if reached
                continue;
            }
            if (FD_ISSET(fd, &read_fds)) {
                uint8_t tmp[256];
                ssize_t n = read(fd, tmp, sizeof(tmp));
                if (n > 0) {
                    for (ssize_t i = 0; i < n; ++i) {
                        uint8_t b = tmp[i];
                        if (!in_packet) {
                            if (b == 0xAA) {
                                in_packet = true;
                                packet.clear();
                                packet.push_back(b); // include start byte
                            }
                            // ignore bytes until start marker
                        } else {
                            packet.push_back(b);
                            if (b == 0x55) {
                                // complete packet found; return it
                                buffer = packet;
                                return true;
                            }
                            // otherwise keep accumulating
                        }
                    }
                } else if (n == 0) {
                    // EOF; nothing more to read. Return whatever we have (possibly incomplete).
                    buffer = packet;
                    return false;
                } else { // n < 0
                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        // no data; continue until deadline
                        continue;
                    } else {
                        perror("read");
                        buffer = packet;
                        return false;
                    }
                }
            }
        }
    }


    /**
     * @brief From the buffer it filters out the individual packets
     * @param buffer Raw income 
     * @return packets separated
     */ 
    std::vector<std::vector<uint8_t>> extract_packets(std::vector<uint8_t>& buffer) {
        std::vector<std::vector<uint8_t>> packets;
        size_t i = 0;
        while (i < buffer.size()) {
            // Look for the start byte
            if (buffer[i] == 0xAA) {
                // Look for the end byte
                size_t j = i + 1;
                while (j < buffer.size() && buffer[j] != 0x55) {
                    ++j;
                }

                if (j < buffer.size() && buffer[j] == 0x55) {
                    // Found a full packet
                    std::vector<uint8_t> packet(buffer.begin() + i, buffer.begin() + j + 1);
                    packets.push_back(packet);
                    i = j + 1;  // Move past the end of the current packet
                } else {
                    // Incomplete packet at end of buffer
                    break;
                }
            } else {
                ++i;  // Skip non-start bytes
            }
        }
        return packets;
    }

}
