#include <sys/resource.h>
#include <sys/stat.h>
#include <stdio.h>
#include "system/hardware/hw.h"
#include <chrono>
#include <thread>
#include <vector>
#include <map>
#include <poll.h>
#include <linux/gpio.h>
#include <signal.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include "cereal/services.h"
#include "cereal/messaging/messaging.h"
#include "common/i2c.h"
#include "common/ratekeeper.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "system/sensord/sensors/bmx055_accel.h"
#include "system/sensord/sensors/bmx055_gyro.h"
#include "system/sensord/sensors/bmx055_magn.h"
#include "system/sensord/sensors/bmx055_temp.h"
#include "system/sensord/sensors/constants.h"
#include "system/sensord/sensors/lsm6ds3_accel.h"
#include "system/sensord/sensors/lsm6ds3_gyro.h"
#include "system/sensord/sensors/lsm6ds3_temp.h"
#include "system/sensord/sensors/mmc5603nj_magn.h"

#include "system/sensord/sensors/serial.h"
#include "system/sensord/sensors/wit_c_sdk.h"
#include "system/sensord/sensors/REG.h"
#include "system/sensord/sensors/ch347_i2c_bus.h"

#include <stdint.h>

#define PI_CONST 3.14159265358979323846f
#define IMU_UART_PATH "/dev/jy62"
#define JY62_LOOP_RATE 100.0f

#define I2C_BUS_IMU 1

#define LSM6DS3_I2C_ADDR      0x6A
#define LSM6DS3_WHO_AM_I_REG  0x0F
#define LSM6DS3_CTRL1_XL      0x10
#define LSM6DS3_CTRL2_G       0x11
#define LSM6DS3_CTRL3_C       0x12
#define LSM6DS3_OUTX_L_G      0x22
#define LSM6DS3_OUTX_L_XL     0x28
#define LSM6DS3_STATUS_REG    0x1E

#define LSM6DS3_CHIP_ID       0x69
#define LSM6DS3TRC_CHIP_ID    0x6A

#define LSM6DS3_ODR_208HZ     0x50
#define LSM6DS3_ACCEL_FS_2G   0x00
#define LSM6DS3_GYRO_FS_245DPS 0x00

#define LSM6DS3_ACCEL_SENSITIVITY_2G  0.061f
#define LSM6DS3_GYRO_SENSITIVITY_245  8.75f

#define LSM6DS3_LOOP_RATE     200.0f

static int g_serial_fd = -1;
static volatile bool acc_update = false;
static volatile bool gyro_update = false;
volatile bool do_exit_jy62 = false;

const float ACCEL_ALPHA = 0.15f;
const float GYRO_ALPHA = 0.2f;
float last_acc_filtered[3] = {0, 0, 0};
float last_gyro_filtered[3] = {0, 0, 0};

ExitHandler do_exit;

void SerialWriteCallback(uint8_t *data, uint32_t len) {
    if (g_serial_fd >= 0) {
        write(g_serial_fd, data, len);
    }
}

void SensorDataUpdata(uint32_t uiReg, uint32_t uiRegNum) {
    for(uint32_t i = 0; i < uiRegNum; i++) {
        switch(uiReg + i) {
            case 0x34: case 0x35: case 0x36:
                acc_update = true;
                break;
            case 0x37: case 0x38: case 0x39:
                gyro_update = true;
                break;
            default:
                break;
        }
    }
}

void JY62_CalibrateAndZero() {
    uint8_t accl_cal[] = {0xFF, 0xAA, 0x67};
    write(g_serial_fd, accl_cal, 3);
    LOGD("发送加计校准指令...");
    usleep(300000);

    uint8_t z_zero[] = {0xFF, 0xAA, 0x52};
    write(g_serial_fd, z_zero, 3);
    LOGD("发送Z轴归零指令...");
    usleep(100000);
}

int jy62_reconnect(const char* dev) {
    if (g_serial_fd >= 0) {
        close(g_serial_fd);
        g_serial_fd = -1;
    }
    g_serial_fd = serial_open(dev, 115200);
    if (g_serial_fd >= 0) {
        WitSerialWriteRegister(SerialWriteCallback);
        WitRegisterCallBack(SensorDataUpdata);
        WitInit(WIT_PROTOCOL_NORMAL, 0x50);
        JY62_CalibrateAndZero();
        LOGD("JY62串口重连成功");
    }
    return g_serial_fd;
}

void serial_sensor_loop() {
    LOGD("===== 外部IMU驱动启动（校准/归零已使能）=====");

    const char* device_path = IMU_UART_PATH;
    if (const char* env_device = getenv("IMU_UART_PATH")) {
        device_path = env_device;
    }

    LOGD("IMU串口路径: %s", device_path);

    struct stat st;
    if (stat(device_path, &st) != 0) {
        LOGW("JY62串口设备不存在: %s (errno=%d)", device_path, errno);
    } else {
        LOGD("JY62串口设备存在，权限: %o", st.st_mode & 0777);
    }

    g_serial_fd = serial_open(device_path, 115200);
    if (g_serial_fd < 0) {
        LOGW("串口打开失败(errno=%d)，等待设备...", errno);
        while(!do_exit) {
            usleep(1000000);
            g_serial_fd = serial_open(device_path, 115200);
            if (g_serial_fd >= 0) break;
        }
        if (!do_exit) {
            LOGD("串口打开成功，fd: %d", g_serial_fd);
        }
    } else {
        LOGD("串口打开成功，fd: %d", g_serial_fd);
    }

    if (!do_exit) {
        WitSerialWriteRegister(SerialWriteCallback);
        WitRegisterCallBack(SensorDataUpdata);
        WitInit(WIT_PROTOCOL_NORMAL, 0x50);
        LOGD("JY62 SDK 初始化完成");

        JY62_CalibrateAndZero();
    }

    PubMaster pm({"accelerometer", "gyroscope"});
    RateKeeper rk("sensord_jy62", JY62_LOOP_RATE);
    LOGD("JY62 开始发送数据到 locationd");

    int acc_cnt = 0, gyro_cnt = 0;
    uint64_t last_print = 0;
    int reconnect_cnt = 0;   // consecutive read errors
    int eof_cnt = 0;         // consecutive read()==0 (EOF / device gone)

    while (!do_exit) {
        uint8_t buf[64];

        if (g_serial_fd < 0) {
            // device not open (previous reconnect failed) -> keep retrying every 1s
            usleep(1000000);
            LOGW("JY62串口未打开，尝试重连...");
            jy62_reconnect(device_path);
            reconnect_cnt = 0;
            eof_cnt = 0;
            continue;
        }

        int bytes_read = read(g_serial_fd, buf, sizeof(buf));

        if (bytes_read < 0) {
            // EAGAIN/EWOULDBLOCK just means no data right now (VMIN=0/VTIME=0),
            // not a real error -> don't count it toward reconnect.
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                usleep(2000);
                continue;
            }
            reconnect_cnt++;
            if (reconnect_cnt >= 20) {
                LOGW("JY62串口读取失败(errno=%d)，尝试重连...", errno);
                jy62_reconnect(device_path);
                reconnect_cnt = 0;
                eof_cnt = 0;
            }
            usleep(10000);
            continue;
        }

        if (bytes_read == 0) {
            // A serial device that has been unplugged / re-enumerated returns EOF (0)
            // instead of an error. Detect it and reconnect instead of busy-spinning.
            eof_cnt++;
            if (eof_cnt >= 50) {
                LOGW("JY62串口疑似断开(连续EOF)，尝试重连...");
                jy62_reconnect(device_path);
                eof_cnt = 0;
                reconnect_cnt = 0;
            }
            usleep(10000);
            continue;
        }

        reconnect_cnt = 0;
        eof_cnt = 0;

        for (int i = 0; i < bytes_read; i++) {
            WitSerialDataIn(buf[i]);
        }

        uint64_t timestamp = nanos_since_boot();
        bool has_acc = acc_update;
        bool has_gyro = gyro_update;
        acc_update = false;
        gyro_update = false;

        if (has_acc) {
            acc_cnt++;
            float raw_acc_x = sReg[0x34] / 32768.0f * 16.0f * 9.81f;
            float raw_acc_y = sReg[0x35] / 32768.0f * 16.0f * 9.81f;
            float raw_acc_z = sReg[0x36] / 32768.0f * 16.0f * 9.81f;

            float acc_x = ACCEL_ALPHA * raw_acc_x + (1 - ACCEL_ALPHA) * last_acc_filtered[0];
            float acc_y = ACCEL_ALPHA * raw_acc_y + (1 - ACCEL_ALPHA) * last_acc_filtered[1];
            float acc_z = ACCEL_ALPHA * raw_acc_z + (1 - ACCEL_ALPHA) * last_acc_filtered[2];
            last_acc_filtered[0] = acc_x;
            last_acc_filtered[1] = acc_y;
            last_acc_filtered[2] = acc_z;

            MessageBuilder msg;
            auto event = msg.initEvent();
            event.setLogMonoTime(timestamp);
            event.setValid(true);
            auto acc_msg = event.initAccelerometer();
            acc_msg.setTimestamp(timestamp);
            acc_msg.setSensor(SENSOR_ACCELEROMETER);
            acc_msg.setType(SENSOR_TYPE_ACCELEROMETER);
            acc_msg.setTemperature(25.0f);
            acc_msg.initAcceleration().setV({acc_z, acc_y, -acc_x});
            pm.send("accelerometer", msg);
        }

        if (has_gyro) {
            gyro_cnt++;
            float raw_gyro_x = sReg[0x37] / 32768.0f * 2000.0f * PI_CONST / 180.0f;
            float raw_gyro_y = sReg[0x38] / 32768.0f * 2000.0f * PI_CONST / 180.0f;
            float raw_gyro_z = sReg[0x39] / 32768.0f * 2000.0f * PI_CONST / 180.0f;

            float gyro_x = GYRO_ALPHA * raw_gyro_x + (1 - GYRO_ALPHA) * last_gyro_filtered[0];
            float gyro_y = GYRO_ALPHA * raw_gyro_y + (1 - GYRO_ALPHA) * last_gyro_filtered[1];
            float gyro_z = GYRO_ALPHA * raw_gyro_z + (1 - GYRO_ALPHA) * last_gyro_filtered[2];
            last_gyro_filtered[0] = gyro_x;
            last_gyro_filtered[1] = gyro_y;
            last_gyro_filtered[2] = gyro_z;

            MessageBuilder msg;
            auto event = msg.initEvent();
            event.setLogMonoTime(timestamp);
            event.setValid(true);
            auto gyro_msg = event.initGyroscope();
            gyro_msg.setTimestamp(timestamp);
            gyro_msg.setSensor(SENSOR_GYRO_UNCALIBRATED);
            gyro_msg.setType(SENSOR_TYPE_GYROSCOPE_UNCALIBRATED);
            gyro_msg.setTemperature(25.0f);
            gyro_msg.initGyroUncalibrated().setV({gyro_z, gyro_y, -gyro_x});
            pm.send("gyroscope", msg);
        }

        if (timestamp - last_print > 1000000000ULL) {
            float raw_acc_x = sReg[0x34] / 32768.0f * 16.0f * 9.81f;
            float raw_acc_y = sReg[0x35] / 32768.0f * 16.0f * 9.81f;
            float raw_acc_z = sReg[0x36] / 32768.0f * 16.0f * 9.81f;
            float raw_gyro_x = sReg[0x37] / 32768.0f * 2000.0f * PI_CONST / 180.0f;
            float raw_gyro_y = sReg[0x38] / 32768.0f * 2000.0f * PI_CONST / 180.0f;
            float raw_gyro_z = sReg[0x39] / 32768.0f * 2000.0f * PI_CONST / 180.0f;

            LOGD("JY62状态: 帧率[Acc=%dHz Gyro=%dHz] | 原始数据[Acc=%.3f,%.3f,%.3f m/s² Gyro=%.3f,%.3f,%.3f rad/s] | 滤波后[Acc=%.3f,%.3f,%.3f m/s² Gyro=%.3f,%.3f,%.3f rad/s]",
                 acc_cnt, gyro_cnt,
                 raw_acc_x, raw_acc_y, raw_acc_z,
                 raw_gyro_x, raw_gyro_y, raw_gyro_z,
                 last_acc_filtered[0], last_acc_filtered[1], last_acc_filtered[2],
                 last_gyro_filtered[0], last_gyro_filtered[1], last_gyro_filtered[2]);
            acc_cnt = 0;
            gyro_cnt = 0;
            last_print = timestamp;
        }

        rk.keepTime();
    }

    if (g_serial_fd >= 0) {
        close(g_serial_fd);
    }
    WitDeInit();
    LOGD("JY62 驱动已安全退出");
}

bool lsm6ds3_ch347_write_reg(CH347_I2CBus* bus, uint8_t reg, uint8_t value) {
    return bus->set_register(LSM6DS3_I2C_ADDR, reg, value) == 0;
}

bool lsm6ds3_ch347_read_reg(CH347_I2CBus* bus, uint8_t reg, uint8_t *value) {
    return bus->read_register(LSM6DS3_I2C_ADDR, reg, value, 1) == 1;
}

bool lsm6ds3_ch347_read_multi(CH347_I2CBus* bus, uint8_t reg, uint8_t *buffer, int len) {
    return bus->read_register(LSM6DS3_I2C_ADDR, reg, buffer, len) == len;
}

bool lsm6ds3_ch347_init(CH347_I2CBus* bus) {
    LOGD("初始化 LSM6DS3 (CH347 外部模式)...");

    uint8_t chip_id = 0;
    if (!lsm6ds3_ch347_read_reg(bus, LSM6DS3_WHO_AM_I_REG, &chip_id)) {
        LOGW("读取 LSM6DS3 WHO_AM_I 失败");
        return false;
    }
    LOGD("LSM6DS3 chip ID: 0x%02X", chip_id);

    if (chip_id != LSM6DS3_CHIP_ID && chip_id != LSM6DS3TRC_CHIP_ID) {
        LOGE("LSM6DS3 chip ID 不匹配: 0x%02X (期望 0x%02X 或 0x%02X)",
             chip_id, LSM6DS3_CHIP_ID, LSM6DS3TRC_CHIP_ID);
        return false;
    }

    if (!lsm6ds3_ch347_write_reg(bus, LSM6DS3_CTRL3_C, 0x01)) {
        LOGW("LSM6DS3 软复位失败");
        return false;
    }
    usleep(200000);

    if (!lsm6ds3_ch347_write_reg(bus, LSM6DS3_CTRL1_XL, LSM6DS3_ODR_208HZ | LSM6DS3_ACCEL_FS_2G)) {
        LOGW("配置 LSM6DS3 CTRL1_XL 失败");
        return false;
    }
    usleep(10000);

    if (!lsm6ds3_ch347_write_reg(bus, LSM6DS3_CTRL2_G, LSM6DS3_ODR_208HZ | LSM6DS3_GYRO_FS_245DPS)) {
        LOGW("配置 LSM6DS3 CTRL2_G 失败");
        return false;
    }
    usleep(10000);

    if (!lsm6ds3_ch347_write_reg(bus, LSM6DS3_CTRL3_C, 0x44)) {
        LOGW("配置 LSM6DS3 CTRL3_C 失败");
        return false;
    }
    usleep(10000);

    LOGD("LSM6DS3 初始化完成 (ODR=104Hz, Accel=±2g, Gyro=±245dps)");
    return true;
}

void lsm6ds3_ch347_loop() {
    LOGD("===== LSM6DS3 外部IMU驱动启动 (CH347 I2C) =====");

    // 默认路径名必须包含 "ch34x_pis" 子串，libch347.a 通过 strstr() 匹配
    // 来决定是否启用 Vendor Mode (FuncType=2)。若路径名不匹配，库会回退到
    // TTY Mode，导致 I2C 写寄存器（软复位、CTRL1_XL 等）失败，表现为
    // WHO_AM_I 读正常但初始化写失败。
    const char* device_path = "/dev/ch34x_pis_lsm6ds3";
    if (const char* env_device = getenv("IMU_CH347_PATH")) {
        device_path = env_device;
    }

    LOGD("CH347设备路径: %s", device_path);

    CH347_I2CBus* bus = nullptr;
    try {
        bus = new CH347_I2CBus(device_path);
    } catch (const std::exception& e) {
        LOGW("CH347设备打开失败: %s", e.what());
        LOGW("等待设备...");
        while (!do_exit) {
            usleep(1000000);
            try {
                bus = new CH347_I2CBus(device_path);
                break;
            } catch (const std::exception&) {
            }
        }
    }

    if (!do_exit && !lsm6ds3_ch347_init(bus)) {
        LOGW("LSM6DS3 初始化失败");
        delete bus;
        return;
    }

    PubMaster pm({"accelerometer", "gyroscope"});
    RateKeeper rk("sensord_lsm6ds3", LSM6DS3_LOOP_RATE);

    int acc_cnt = 0, gyro_cnt = 0;
    uint64_t last_print = 0;

    // ====================== LSM6DS3校准 ======================
    LOGD("LSM6DS3 开始校准，请保持静止...");
    const int CALIBRATION_SAMPLES = 500;
    float acc_offset[3] = {0, 0, 0};
    float gyro_offset[3] = {0, 0, 0};
    int calib_acc_cnt = 0, calib_gyro_cnt = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES && !do_exit; i++) {
        uint8_t status = 0;
        if (!lsm6ds3_ch347_read_reg(bus, LSM6DS3_STATUS_REG, &status)) {
            i--;
            usleep(10000);
            continue;
        }

        if ((status & 0x01) != 0) {
            uint8_t data[6];
            if (!lsm6ds3_ch347_read_multi(bus, LSM6DS3_OUTX_L_XL, data, 6)) {
                i--;
                usleep(10000);
                continue;
            }
            int16_t raw_accel[3] = {
                (int16_t)(data[1] << 8 | data[0]),
                (int16_t)(data[3] << 8 | data[2]),
                (int16_t)(data[5] << 8 | data[4])
            };
            acc_offset[0] += raw_accel[0];
            acc_offset[1] += raw_accel[1];
            acc_offset[2] += raw_accel[2];
            calib_acc_cnt++;
        }

        if ((status & 0x02) != 0) {
            uint8_t data[6];
            if (!lsm6ds3_ch347_read_multi(bus, LSM6DS3_OUTX_L_G, data, 6)) {
                i--;
                usleep(10000);
                continue;
            }
            int16_t raw_gyro[3] = {
                (int16_t)(data[1] << 8 | data[0]),
                (int16_t)(data[3] << 8 | data[2]),
                (int16_t)(data[5] << 8 | data[4])
            };
            gyro_offset[0] += raw_gyro[0];
            gyro_offset[1] += raw_gyro[1];
            gyro_offset[2] += raw_gyro[2];
            calib_gyro_cnt++;
        }
        usleep(10000);
    }

    if (calib_acc_cnt > 0) {
        acc_offset[0] /= calib_acc_cnt;
        acc_offset[1] /= calib_acc_cnt;
        acc_offset[2] /= calib_acc_cnt;
    }
    if (calib_gyro_cnt > 0) {
        gyro_offset[0] /= calib_gyro_cnt;
        gyro_offset[1] /= calib_gyro_cnt;
        gyro_offset[2] /= calib_gyro_cnt;
    }

    float acc_offset_mps2[3] = {
        acc_offset[0] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f,
        acc_offset[1] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f,
        acc_offset[2] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f
    };
    float gyro_offset_rads[3] = {
        gyro_offset[0] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f,
        gyro_offset[1] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f,
        gyro_offset[2] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f
    };

    acc_offset_mps2[2] -= 9.81f;

    LOGD("LSM6DS3校准完成 | 加速度偏移: [%.4f, %.4f, %.4f] m/s² | 角速度偏移: [%.6f, %.6f, %.6f] rad/s",
         acc_offset_mps2[0], acc_offset_mps2[1], acc_offset_mps2[2],
         gyro_offset_rads[0], gyro_offset_rads[1], gyro_offset_rads[2]);
    // =========================================================

    // consecutive I2C failure counter -> triggers CH347 reconnect + LSM6DS3 re-init
    int fail_cnt = 0;
    const int FAIL_THRESHOLD = 50;   // ~0.5s of back-to-back failures before recovering

    while (!do_exit) {
        uint8_t status = 0;
        if (!lsm6ds3_ch347_read_reg(bus, LSM6DS3_STATUS_REG, &status)) {
            if (++fail_cnt >= FAIL_THRESHOLD) {
                LOGW("LSM6DS3/CH347 连续读取失败%d次，尝试重连并重新初始化...", fail_cnt);
                if (bus->reconnect() && lsm6ds3_ch347_init(bus)) {
                    LOGW("LSM6DS3/CH347 恢复成功");
                    fail_cnt = 0;
                } else {
                    LOGW("LSM6DS3/CH347 恢复失败，等待后重试...");
                    fail_cnt = 0;
                    usleep(1000000);
                }
            } else {
                usleep(10000);
            }
            continue;
        }
        fail_cnt = 0;

        if ((status & 0x01) != 0) {
            uint8_t data[6];
            if (!lsm6ds3_ch347_read_multi(bus, LSM6DS3_OUTX_L_XL, data, 6)) {
                usleep(10000);
                continue;
            }

            int16_t raw_accel[3] = {
                (int16_t)(data[1] << 8 | data[0]),
                (int16_t)(data[3] << 8 | data[2]),
                (int16_t)(data[5] << 8 | data[4])
            };

            float acc_x = raw_accel[0] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f - acc_offset_mps2[0];
            float acc_y = raw_accel[1] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f - acc_offset_mps2[1];
            float acc_z = raw_accel[2] * LSM6DS3_ACCEL_SENSITIVITY_2G / 1000.0f * 9.81f - acc_offset_mps2[2];

            uint64_t timestamp = nanos_since_boot();

            MessageBuilder msg;
            auto event = msg.initEvent();
            event.setLogMonoTime(timestamp);
            event.setValid(true);
            auto acc_msg = event.initAccelerometer();
            acc_msg.setTimestamp(timestamp);
            acc_msg.setSensor(SENSOR_ACCELEROMETER);
            acc_msg.setType(SENSOR_TYPE_ACCELEROMETER);
            acc_msg.setTemperature(25.0f);
            acc_msg.initAcceleration().setV({acc_z, acc_y, -acc_x});
            pm.send("accelerometer", msg);

            acc_cnt++;
        }

        if ((status & 0x02) != 0) {
            uint8_t data[6];
            if (!lsm6ds3_ch347_read_multi(bus, LSM6DS3_OUTX_L_G, data, 6)) {
                usleep(10000);
                continue;
            }

            int16_t raw_gyro[3] = {
                (int16_t)(data[1] << 8 | data[0]),
                (int16_t)(data[3] << 8 | data[2]),
                (int16_t)(data[5] << 8 | data[4])
            };

            float gyro_x = raw_gyro[0] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f - gyro_offset_rads[0];
            float gyro_y = raw_gyro[1] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f - gyro_offset_rads[1];
            float gyro_z = raw_gyro[2] * LSM6DS3_GYRO_SENSITIVITY_245 / 1000.0f * PI_CONST / 180.0f - gyro_offset_rads[2];

            uint64_t timestamp = nanos_since_boot();

            MessageBuilder msg;
            auto event = msg.initEvent();
            event.setLogMonoTime(timestamp);
            event.setValid(true);
            auto gyro_msg = event.initGyroscope();
            gyro_msg.setTimestamp(timestamp);
            gyro_msg.setSensor(SENSOR_GYRO_UNCALIBRATED);
            gyro_msg.setType(SENSOR_TYPE_GYROSCOPE_UNCALIBRATED);
            gyro_msg.setTemperature(25.0f);
            gyro_msg.initGyroUncalibrated().setV({gyro_z, gyro_y, -gyro_x});
            pm.send("gyroscope", msg);

            gyro_cnt++;
        }

        uint64_t timestamp = nanos_since_boot();
        if (timestamp - last_print > 1000000000ULL) {
            LOGD("LSM6DS3状态: 帧率[Acc=%dHz Gyro=%dHz]", acc_cnt, gyro_cnt);
            acc_cnt = 0;
            gyro_cnt = 0;
            last_print = timestamp;
        }

        rk.keepTime();
    }

    delete bus;
    LOGD("LSM6DS3 驱动已安全退出");
}

void interrupt_loop(std::vector<std::tuple<Sensor *, std::string>> sensors) {
  PubMaster pm({"gyroscope", "accelerometer"});

  int fd = -1;
  for (auto &[sensor, msg_name] : sensors) {
    if (sensor->has_interrupt_enabled()) {
      fd = sensor->gpio_fd;
      break;
    }
  }

  uint64_t offset = nanos_since_epoch() - nanos_since_boot();
  struct pollfd fd_list[1] = {0};
  fd_list[0].fd = fd;
  fd_list[0].events = POLLIN | POLLPRI;

  while (!do_exit) {
    int err = poll(fd_list, 1, 100);
    if (err == -1) {
      if (errno == EINTR) {
        continue;
      }
      return;
    } else if (err == 0) {
      LOGE("poll timed out");
      continue;
    }

    if ((fd_list[0].revents & (POLLIN | POLLPRI)) == 0) {
      LOGE("no poll events set");
      continue;
    }

    struct gpioevent_data evdata[16];
    err = HANDLE_EINTR(read(fd, evdata, sizeof(evdata)));
    if (err < 0 || err % sizeof(*evdata) != 0) {
      LOGE("error reading event data %d", err);
      continue;
    }

    uint64_t cur_offset = nanos_since_epoch() - nanos_since_boot();
    uint64_t diff = cur_offset > offset ? cur_offset - offset : offset - cur_offset;
    if (diff > 10*1e6) {
      LOGW("time jumped: %lu %lu", cur_offset, offset);
      offset = cur_offset;
      continue;
    }

    int num_events = err / sizeof(*evdata);
    uint64_t ts = evdata[num_events - 1].timestamp - cur_offset;

    for (auto &[sensor, msg_name] : sensors) {
      if (!sensor->has_interrupt_enabled()) {
        continue;
      }

      MessageBuilder msg;
      if (!sensor->get_event(msg, ts)) {
        continue;
      }

      if (!sensor->is_data_valid(ts)) {
        continue;
      }

      pm.send(msg_name.c_str(), msg);
    }
  }
}

void polling_loop(Sensor *sensor, std::string msg_name) {
  PubMaster pm({msg_name.c_str()});
  RateKeeper rk(msg_name, services.at(msg_name).frequency);
  while (!do_exit) {
    MessageBuilder msg;
    if (sensor->get_event(msg) && sensor->is_data_valid(nanos_since_boot())) {
      pm.send(msg_name.c_str(), msg);
    }
    rk.keepTime();
  }
}

int sensor_loop(I2CBus *i2c_bus_imu) {
  std::vector<std::tuple<Sensor *, std::string>> sensors_init = {
    {new BMX055_Accel(i2c_bus_imu), "accelerometer2"},
    {new BMX055_Gyro(i2c_bus_imu), "gyroscope2"},
    {new BMX055_Magn(i2c_bus_imu), "magnetometer"},
    {new BMX055_Temp(i2c_bus_imu), "temperatureSensor2"},

    {new LSM6DS3_Accel(i2c_bus_imu, GPIO_LSM_INT), "accelerometer"},
    {new LSM6DS3_Gyro(i2c_bus_imu, GPIO_LSM_INT, true), "gyroscope"},
    {new LSM6DS3_Temp(i2c_bus_imu), "temperatureSensor"},

    {new MMC5603NJ_Magn(i2c_bus_imu), "magnetometer"},
  };

  std::vector<std::thread> threads;
  for (auto &[sensor, msg_name] : sensors_init) {
    int err = sensor->init();
    if (err < 0) {
      continue;
    }

    if (!sensor->has_interrupt_enabled()) {
      threads.emplace_back(polling_loop, sensor, msg_name);
    }
  }

  setpriority(PRIO_PROCESS, 0, -18);
  util::set_core_affinity({1});

  std::string irq_path = "/proc/irq/336/smp_affinity_list";
  if (!util::file_exists(irq_path)) {
    irq_path = "/proc/irq/335/smp_affinity_list";
  }
  std::system(util::string_format("sudo su -c 'echo 1 > %s'", irq_path.c_str()).c_str());

  threads.emplace_back(&interrupt_loop, std::ref(sensors_init));

  for (auto &t : threads) {
    t.join();
  }

  for (auto &[sensor, msg_name] : sensors_init) {
    sensor->shutdown();
    delete sensor;
  }
  return 0;
}

int main(int argc, char *argv[]) {
  try {
    if (Hardware::PC()) {
      LOGD("Running in PC environment");

      int imu_enabled = 0;
      if (const char* env_enabled = getenv("IMU_ENABLED")) {
          imu_enabled = atoi(env_enabled);
      }

      if (imu_enabled == 0) {
          LOGD("IMU_ENABLED=0, 不启动外部IMU驱动");
          return 0;
      } else if (imu_enabled == 1) {
          LOGD("IMU_ENABLED=1, 使用JY62外部IMU");
          serial_sensor_loop();
      } else if (imu_enabled == 2) {
          LOGD("IMU_ENABLED=2, 使用LSM6DS3外部IMU (CH347 I2C)");
          lsm6ds3_ch347_loop();
      } else {
          LOGD("IMU_ENABLED=%d, 无效值，不启动外部IMU驱动", imu_enabled);
          return 0;
      }

      return 0;
    } else {
      LOGD("Running in embedded environment, using I2C sensors");

      auto i2c_bus_imu = std::make_unique<I2CBus>(I2C_BUS_IMU);
      return sensor_loop(i2c_bus_imu.get());
    }
  } catch (std::exception &e) {
    LOGE("Sensor initialization failed: %s", e.what());

    if (g_serial_fd >= 0) {
      serial_close(g_serial_fd);
    }

    return -1;
  }
}