#ifndef SEND_H
#define SEND_H

/*
 * send.h —— Windows C++ 端的一行调用接口（header-only，无需另编译.cpp）
 *
 * 用法：
 *     #include "send.h"
 *     sendmeaage(120.0, 180.0);   // 以最高120°/s转到水平舵机名义180°
 *
 * 参数顺序固定为：
 *     第1个：角速度，单位 °/s，范围 1..300，四舍五入到整数°/s
 *     第2个：水平绝对目标角度，单位 °，范围 0..180，四舍五入到整数°
 *
 * 返回值：true=命令行已经写入Windows串口驱动；false=参数错或串口失败。
 * 失败原因用 sendmeaage_last_error() 读取。
 *
 * 串口默认COM3；需要换端口时先调用一次：
 *     sendmeaage_set_port("COM4");
 *
 * 这个函数发送一次后立即返回，不等舵机走完；命令是锁存动作，固件会按指定
 * 速度/加减速规划走完并保持在目标角。需要连续做两个动作时请等前一个走完，
 * 或自行延时。它要求单片机已烧录支持 "M <角度> <速度>" 的新固件。
 */

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include <windows.h>

#include <cmath>
#include <limits>
#include <mutex>
#include <string>

namespace sendmeaage_detail {

    constexpr double kMinSpeedDps = 1.0;
    constexpr double kMaxSpeedDps = 300.0;
    constexpr double kMinAngleDeg = 0.0;
    constexpr double kMaxAngleDeg = 180.0;
    constexpr DWORD kBaudRate = 115200;

    inline std::string windows_error_text(DWORD code) {
        char* buffer = nullptr;
        const DWORD flags = FORMAT_MESSAGE_ALLOCATE_BUFFER |
            FORMAT_MESSAGE_FROM_SYSTEM |
            FORMAT_MESSAGE_IGNORE_INSERTS;
        const DWORD length = FormatMessageA(
            flags, nullptr, code, 0, reinterpret_cast<char*>(&buffer), 0, nullptr);
        if (length == 0 || buffer == nullptr) {
            return "Windows错误码 " + std::to_string(code);
        }
        std::string text(buffer, length);
        LocalFree(buffer);
        while (!text.empty() && (text.back() == '\r' || text.back() == '\n')) {
            text.pop_back();
        }
        return text + "（错误码 " + std::to_string(code) + "）";
    }

    /*
     * 把两个double参数验证并四舍五入，生成STM32能解析的一行ASCII。
     * 单独拆出来既方便阅读，也能脱离串口做单元测试。
     */
    inline bool make_move_command(double angular_velocity_dps,
        double horizontal_angle_deg,
        std::string& line, std::string& error) {
        if (!std::isfinite(angular_velocity_dps) ||
            !std::isfinite(horizontal_angle_deg)) {
            error = "角速度或角度是NaN/无穷大";
            return false;
        }
        if (angular_velocity_dps < kMinSpeedDps ||
            angular_velocity_dps > kMaxSpeedDps) {
            error = "角速度必须在1..300°/s之间";
            return false;
        }
        if (horizontal_angle_deg < kMinAngleDeg ||
            horizontal_angle_deg > kMaxAngleDeg) {
            error = "水平角度必须在0..180°之间";
            return false;
        }

        const long speed_dps = std::lround(angular_velocity_dps);
        const long angle_deg = std::lround(horizontal_angle_deg);
        if (speed_dps < 1 || speed_dps > 300) {
            error = "角速度四舍五入后超出1..300°/s";
            return false;
        }
        if (angle_deg < 0 || angle_deg > 180) {
            error = "角度四舍五入后超出0..180°";
            return false;
        }

        // 注意线上字段顺序是"角度 速度"；C++函数参数顺序是"速度 角度"。
        line = "M " + std::to_string(angle_deg) + " " +
            std::to_string(speed_dps) + "\n";
        error.clear();
        return true;
    }

    /* 一个进程内只有一份连接；析构时自动关闭系统句柄。 */
    class SerialConnection {
    public:
        ~SerialConnection() { close(); }

        void set_port(const char* port_name, std::string& error) {
            if (port_name == nullptr || port_name[0] == '\0') {
                error = "COM端口名不能为空";
                return;
            }
            const std::string name(port_name);
            if (name.size() > 100) {
                error = "COM端口名太长";
                return;
            }
            port_.assign(name.begin(), name.end());
            close();  // 下次sendmeaage会按新端口重新打开。
            error.clear();
        }

        bool write_line(const std::string& line, std::string& error) {
            if (!ensure_open(error)) {
                return false;
            }
            DWORD written = 0;
            if (!WriteFile(handle_, line.data(), static_cast<DWORD>(line.size()),
                &written, nullptr)) {
                error = windows_error_text(GetLastError());
                close();
                return false;
            }
            if (written != line.size()) {
                error = "串口写入不完整";
                close();
                return false;
            }
            error.clear();
            return true;
        }

        void close() {
            if (handle_ != INVALID_HANDLE_VALUE) {
                CloseHandle(handle_);
                handle_ = INVALID_HANDLE_VALUE;
            }
        }

    private:
        bool ensure_open(std::string& error) {
            if (handle_ != INVALID_HANDLE_VALUE) {
                return true;
            }

            // Windows设备路径要求：COM3 写成 \\.\COM3。
            const std::wstring device_name = L"\\\\.\\" + port_;
            HANDLE opened = CreateFileW(
                device_name.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
            if (opened == INVALID_HANDLE_VALUE) {
                error = windows_error_text(GetLastError());
                return false;
            }
            handle_ = opened;

            if (!SetupComm(handle_, 4096, 4096)) {
                error = windows_error_text(GetLastError());
                close();
                return false;
            }

            DCB dcb{};
            dcb.DCBlength = sizeof(dcb);
            if (!GetCommState(handle_, &dcb)) {
                error = windows_error_text(GetLastError());
                close();
                return false;
            }
            dcb.BaudRate = kBaudRate;
            dcb.ByteSize = 8;
            dcb.StopBits = ONESTOPBIT;
            dcb.Parity = NOPARITY;
            dcb.fBinary = TRUE;
            dcb.fParity = FALSE;
            dcb.fOutxCtsFlow = FALSE;
            dcb.fOutxDsrFlow = FALSE;
            dcb.fOutX = FALSE;
            dcb.fInX = FALSE;
            dcb.fDtrControl = DTR_CONTROL_ENABLE;
            dcb.fRtsControl = RTS_CONTROL_ENABLE;
            dcb.fAbortOnError = FALSE;
            if (!SetCommState(handle_, &dcb)) {
                error = windows_error_text(GetLastError());
                close();
                return false;
            }

            COMMTIMEOUTS timeouts{};
            timeouts.ReadIntervalTimeout = MAXDWORD;
            timeouts.ReadTotalTimeoutMultiplier = 0;
            timeouts.ReadTotalTimeoutConstant = 0;
            timeouts.WriteTotalTimeoutMultiplier = 0;
            timeouts.WriteTotalTimeoutConstant = 200;
            if (!SetCommTimeouts(handle_, &timeouts)) {
                error = windows_error_text(GetLastError());
                close();
                return false;
            }
            PurgeComm(handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
            error.clear();
            return true;
        }

        std::wstring port_ = L"COM3";
        HANDLE handle_ = INVALID_HANDLE_VALUE;
    };

    inline std::mutex& connection_mutex() {
        static std::mutex mutex;
        return mutex;
    }

    inline SerialConnection& connection() {
        static SerialConnection instance;
        return instance;
    }

    inline std::string& thread_error() {
        thread_local std::string error;
        return error;
    }

}  // namespace sendmeaage_detail

/*
 * 用户只需要调用的函数。
 * 第1个参数 angular_velocity_dps：角速度，°/s。
 * 第2个参数 horizontal_angle_deg：水平绝对目标，°。
 */
inline bool sendmeaage(double angular_velocity_dps,
    double horizontal_angle_deg) {
    using namespace sendmeaage_detail;
    std::lock_guard<std::mutex> lock(connection_mutex());

    std::string line;
    std::string error;
    if (!make_move_command(angular_velocity_dps, horizontal_angle_deg, line,
        error)) {
        thread_error() = error;
        return false;
    }

    if (!connection().write_line(line, error)) {
        thread_error() = "串口发送失败：" + error;
        return false;
    }
    thread_error().clear();
    return true;
}

/* 可选：修改端口。默认COM3，不调用也可以。 */
inline bool sendmeaage_set_port(const char* port_name) {
    using namespace sendmeaage_detail;
    std::lock_guard<std::mutex> lock(connection_mutex());
    std::string error;
    connection().set_port(port_name, error);
    if (!error.empty()) {
        thread_error() = error;
        return false;
    }
    thread_error().clear();
    return true;
}

/* 最近一次sendmeaage失败的中文原因；成功时为空。 */
inline const std::string& sendmeaage_last_error() {
    return sendmeaage_detail::thread_error();
}

#endif  // SEND_H
