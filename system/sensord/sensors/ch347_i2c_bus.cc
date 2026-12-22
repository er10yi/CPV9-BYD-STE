#include "ch347_i2c_bus.h"

#include <stdexcept>
#include <unistd.h>
#include <cstdio>

#include "../../../third_party/ch347/include/ch347_lib.h"
#include "common/swaglog.h"
#include "common/timing.h"

// Only log a repeated failure once per second; count the suppressed ones so
// the flood ("CH347 I2C write register failed" ...) never fills the log again.
void CH347_I2CBus::log_fail(const char* what) {
    uint64_t now = nanos_since_boot();
    fail_log_suppressed++;
    if (now - last_fail_log_ns >= 1000000000ULL) {
        if (fail_log_suppressed > 1) {
            LOGW("CH347 I2C %s (repeated %lu times in last interval)", what, (unsigned long)fail_log_suppressed);
        } else {
            LOGW("CH347 I2C %s", what);
        }
        last_fail_log_ns = now;
        fail_log_suppressed = 0;
    }
}

bool CH347_I2CBus::open_locked() {
    ch347_fd = CH347OpenDevice(device_path.c_str());
    if (ch347_fd < 0) {
        return false;
    }

    CH34xSetTimeout(ch347_fd, 2000, 2000);

    if (!CH347I2C_Set(ch347_fd, 0x03)) {
        CH347CloseDevice(ch347_fd);
        ch347_fd = -1;
        return false;
    }
    return true;
}

CH347_I2CBus::CH347_I2CBus(const char* device_path) : ch347_fd(-1), device_path(device_path) {
    std::lock_guard lk(m);
    if (!open_locked()) {
        LOGW("CH347OpenDevice/init failed for %s", device_path);
        throw std::runtime_error("Failed to open CH347 device");
    }
    LOGD("CH347 device opened successfully, fd=%d (750KHz)", ch347_fd);
}

CH347_I2CBus::~CH347_I2CBus() {
    std::lock_guard lk(m);
    if (ch347_fd >= 0) {
        CH347CloseDevice(ch347_fd);
        ch347_fd = -1;
    }
}

bool CH347_I2CBus::reconnect() {
    std::lock_guard lk(m);
    if (ch347_fd >= 0) {
        CH347CloseDevice(ch347_fd);
        ch347_fd = -1;
    }
    bool ok = open_locked();
    if (ok) {
        LOGW("CH347 device reconnected successfully, fd=%d", ch347_fd);
    }
    return ok;
}

int CH347_I2CBus::read_register(uint8_t device_address, uint8_t register_address, uint8_t *buffer, uint8_t len) {
    std::lock_guard lk(m);

    if (ch347_fd < 0) {
        return -1;
    }

    // 单次事务使用重复起始(Repeated Start / Sr):
    // START → 写设备地址(W) + 寄存器地址 → Sr → 读数据 → STOP
    // 避免两次独立调用之间的 STOP+START 产生的时序窗口和数据撕裂问题
    uint8_t wbuf[2] = {static_cast<uint8_t>(device_address << 1), register_address};
    if (!CH347StreamI2C(ch347_fd, 2, wbuf, len, buffer)) {
        log_fail("read register failed");
        return -1;
    }

    return len;
}

int CH347_I2CBus::set_register(uint8_t device_address, uint8_t register_address, uint8_t data) {
    std::lock_guard lk(m);

    if (ch347_fd < 0) {
        return -1;
    }

    uint8_t wbuf[3] = {static_cast<uint8_t>(device_address << 1), register_address, data};
    if (!CH347StreamI2C(ch347_fd, 3, wbuf, 0, NULL)) {
        log_fail("set register failed");
        return -1;
    }

    return 0;
}
