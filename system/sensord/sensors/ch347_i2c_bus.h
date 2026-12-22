#pragma once

#include <cstdint>
#include <mutex>
#include <string>

class CH347_I2CBus {
private:
    int ch347_fd;
    std::string device_path;
    std::mutex m;

    // rate-limit repeated failure logs (avoid flooding swaglog)
    uint64_t last_fail_log_ns = 0;
    uint64_t fail_log_suppressed = 0;
    void log_fail(const char* what);

    bool open_locked();

public:
    CH347_I2CBus(const char* device_path);
    ~CH347_I2CBus();

    int read_register(uint8_t device_address, uint8_t register_address, uint8_t *buffer, uint8_t len);
    int set_register(uint8_t device_address, uint8_t register_address, uint8_t data);
    bool is_open() const { return ch347_fd >= 0; }

    // Close and re-open the underlying CH347 device + re-init the I2C interface.
    // Returns true on success. Safe to call repeatedly.
    bool reconnect();
};