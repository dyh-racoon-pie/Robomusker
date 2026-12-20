#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include <windows.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <ctime>
#include <cwchar>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "YawBridgeCore.h"

namespace {

constexpr DWORD kBaudRate = 115200;
constexpr double kCenterDeg = 90.0;
constexpr double kYawSign = 1.0;
constexpr double kMinDeg = 0.0;
constexpr double kMaxDeg = 180.0;
constexpr int kPitchPlaceholderDeg = 90;
constexpr double kMaxSendHz = 20.0;
constexpr double kLogIntervalSec = 0.25;

struct Options {
  std::wstring port = L"COM3";
  double seconds = 0.0;
  std::wstring sim_path;
  std::wstring log_path;
  bool help = false;
};

std::wstring win_error_text(DWORD error) {
  wchar_t* buffer = nullptr;
  const DWORD flags = FORMAT_MESSAGE_ALLOCATE_BUFFER |
                      FORMAT_MESSAGE_FROM_SYSTEM |
                      FORMAT_MESSAGE_IGNORE_INSERTS;
  const DWORD length = FormatMessageW(
      flags, nullptr, error, 0, reinterpret_cast<wchar_t*>(&buffer), 0,
      nullptr);
  if (length == 0 || buffer == nullptr) {
    return L"错误码 " + std::to_wstring(error);
  }
  std::wstring message(buffer, length);
  LocalFree(buffer);
  while (!message.empty() &&
         (message.back() == L'\r' || message.back() == L'\n')) {
    message.pop_back();
  }
  return message + L"（错误码 " + std::to_wstring(error) + L"）";
}

std::string to_utf8(const std::wstring& text) {
  if (text.empty()) {
    return {};
  }
  const int count = WideCharToMultiByte(
      CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0,
      nullptr, nullptr);
  if (count <= 0) {
    return "?";
  }
  std::string output(static_cast<std::size_t>(count), '\0');
  WideCharToMultiByte(CP_UTF8, 0, text.data(),
                      static_cast<int>(text.size()), output.data(), count,
                      nullptr, nullptr);
  return output;
}

std::filesystem::path executable_directory() {
  std::vector<wchar_t> buffer(32768);
  const DWORD length =
      GetModuleFileNameW(nullptr, buffer.data(),
                         static_cast<DWORD>(buffer.size()));
  if (length == 0 || length >= buffer.size()) {
    throw std::runtime_error("cannot locate executable");
  }
  return std::filesystem::path(std::wstring(buffer.data(), length))
      .parent_path();
}

class EventLogger {
 public:
  bool open(const std::filesystem::path& path, std::wstring& error) {
    path_ = path;
    file_.open(path, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!file_.is_open()) {
      error = L"无法打开日志文件：" + path.wstring();
      return false;
    }
    return true;
  }

  void emit(const char* channel, const std::string& message) {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    localtime_s(&local, &tt);
    const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now.time_since_epoch()).count() % 1000;
    char stamp[48];
    std::snprintf(stamp, sizeof stamp, "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
                  local.tm_year + 1900, local.tm_mon + 1, local.tm_mday,
                  local.tm_hour, local.tm_min, local.tm_sec,
                  static_cast<long long>(millis));
    const std::string line = std::string(stamp) + " [" + channel + "] " + message;
    std::lock_guard<std::mutex> lock(mutex_);
    std::cout << line << '\n' << std::flush;
    if (file_.is_open()) {
      file_ << line << '\n' << std::flush;
    }
  }

  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
  std::ofstream file_;
  std::mutex mutex_;
};

std::filesystem::path default_log_path() {
  SYSTEMTIME now{};
  GetLocalTime(&now);
  wchar_t name[80];
  std::swprintf(name, sizeof name / sizeof name[0],
                L"debug_%04u%02u%02u_%02u%02u%02u_%03ums.log",
                now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute,
                now.wSecond, now.wMilliseconds);
  return executable_directory() / L"logs" / name;
}

void print_usage() {
  std::cout
      << "用法：YawBridge.exe [--port COM3] [--seconds 0] [--sim <角度源exe>] [--log <日志文件>]\n"
      << "  --port   Windows 串口号，默认 COM3\n"
      << "  --seconds 限时运行秒数，0 表示持续到 Ctrl+C\n"
      << "  --sim    角度源程序；默认优先用同级工程的最新OpenCVCourse，\n"
      << "           找不到时回退到同目录YawSimulator.exe\n"
      << "  --log    调试日志路径；默认BridgeLink\\logs\\debug_时间戳.log\n";
}

Options parse_options(int argc, wchar_t** argv) {
  Options options;
  const std::filesystem::path here = executable_directory();
  // In BridgeLink this resolves to ..\x64\Release\OpenCVCourse-.exe.
  // The workspace CMake build still falls back to its original simulator.
  const std::filesystem::path vision =
      here.parent_path() / L"x64" / L"Release" / L"OpenCVCourse-.exe";
  options.sim_path = std::filesystem::is_regular_file(vision)
                         ? vision.wstring()
                         : (here / L"YawSimulator.exe").wstring();

  for (int i = 1; i < argc; ++i) {
    const std::wstring_view arg(argv[i]);
    if (arg == L"--help" || arg == L"-h") {
      options.help = true;
      return options;
    }
    if (i + 1 >= argc) {
      throw std::runtime_error("missing value after option");
    }
    const wchar_t* value = argv[++i];
    if (arg == L"--port") {
      options.port = value;
      if (options.port.empty()) {
        throw std::runtime_error("port must not be empty");
      }
    } else if (arg == L"--sim") {
      options.sim_path = value;
      if (options.sim_path.empty()) {
        throw std::runtime_error("simulator path must not be empty");
      }
    } else if (arg == L"--seconds") {
      wchar_t* end = nullptr;
      const double seconds = std::wcstod(value, &end);
      if (end == value || *end != L'\0' || !std::isfinite(seconds) ||
          seconds < 0.0) {
        throw std::runtime_error("seconds must be a non-negative number");
      }
      options.seconds = seconds;
    } else if (arg == L"--log") {
      options.log_path = value;
      if (options.log_path.empty()) {
        throw std::runtime_error("log path must not be empty");
      }
    } else {
      throw std::runtime_error("unknown option");
    }
  }
  return options;
}

class SerialPort {
 public:
  SerialPort() = default;
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;
  ~SerialPort() { close(); }

  bool open(const std::wstring& short_name, std::wstring& error) {
    close();
    const std::wstring device_name = L"\\\\.\\" + short_name;
    handle_ = CreateFileW(device_name.c_str(), GENERIC_READ | GENERIC_WRITE,
                          0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL,
                          nullptr);
    if (handle_ == INVALID_HANDLE_VALUE) {
      error = win_error_text(GetLastError());
      return false;
    }

    if (!SetupComm(handle_, 4096, 4096)) {
      error = win_error_text(GetLastError());
      close();
      return false;
    }

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(handle_, &dcb)) {
      error = win_error_text(GetLastError());
      close();
      return false;
    }
    dcb.BaudRate = kBaudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fTXContinueOnXoff = TRUE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fAbortOnError = FALSE;
    if (!SetCommState(handle_, &dcb)) {
      error = win_error_text(GetLastError());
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
      error = win_error_text(GetLastError());
      close();
      return false;
    }
    PurgeComm(handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
    error.clear();
    return true;
  }

  bool write_all(const std::string& bytes, std::wstring& error) {
    DWORD written = 0;
    if (!WriteFile(handle_, bytes.data(), static_cast<DWORD>(bytes.size()),
                   &written, nullptr)) {
      error = win_error_text(GetLastError());
      return false;
    }
    if (written != bytes.size()) {
      error = L"串口写入不完整";
      return false;
    }
    return true;
  }

  // COMMTIMEOUTS above are configured for immediate return: this returns
  // whatever bytes are available now, or zero without blocking.
  DWORD read_some(char* buffer, DWORD capacity, std::wstring& error) const {
    DWORD received = 0;
    if (handle_ == INVALID_HANDLE_VALUE) return 0;
    if (!ReadFile(handle_, buffer, capacity, &received, nullptr)) {
      error = win_error_text(GetLastError());
      return 0;
    }
    return received;
  }

  bool is_open() const { return handle_ != INVALID_HANDLE_VALUE; }

  void close() {
    if (handle_ != INVALID_HANDLE_VALUE) {
      CloseHandle(handle_);
      handle_ = INVALID_HANDLE_VALUE;
    }
  }

 private:
  HANDLE handle_ = INVALID_HANDLE_VALUE;
};

class SimulatorProcess {
 public:
  SimulatorProcess() = default;
  SimulatorProcess(const SimulatorProcess&) = delete;
  SimulatorProcess& operator=(const SimulatorProcess&) = delete;
  ~SimulatorProcess() { cleanup(); }

  bool start(const std::wstring& executable,
             const std::wstring& arguments,
             std::wstring& error) {
    SECURITY_ATTRIBUTES security{};
    security.nLength = sizeof(security);
    security.bInheritHandle = TRUE;
    HANDLE read_pipe = nullptr;
    HANDLE write_pipe = nullptr;
    if (!CreatePipe(&read_pipe, &write_pipe, &security, 0)) {
      error = win_error_text(GetLastError());
      return false;
    }
    if (!SetHandleInformation(read_pipe, HANDLE_FLAG_INHERIT, 0)) {
      error = win_error_text(GetLastError());
      CloseHandle(read_pipe);
      CloseHandle(write_pipe);
      return false;
    }

    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    startup.dwFlags = STARTF_USESTDHANDLES | STARTF_USESHOWWINDOW;
    startup.wShowWindow = SW_HIDE;
    startup.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
    startup.hStdOutput = write_pipe;
    startup.hStdError = write_pipe;

    std::wstring command = L"\"" + executable + L"\" " + arguments;
    std::vector<wchar_t> mutable_command(command.begin(), command.end());
    mutable_command.push_back(L'\0');

    PROCESS_INFORMATION info{};
    const BOOL ok = CreateProcessW(
        executable.c_str(), mutable_command.data(), nullptr, nullptr, TRUE,
        CREATE_NO_WINDOW, nullptr, nullptr, &startup, &info);
    const DWORD create_error = ok ? ERROR_SUCCESS : GetLastError();
    CloseHandle(write_pipe);  // Child owns the only write handle now.
    if (!ok) {
      error = win_error_text(create_error);
      CloseHandle(read_pipe);
      return false;
    }

    read_pipe_ = read_pipe;
    process_ = info.hProcess;
    thread_ = info.hThread;
    error.clear();
    return true;
  }

  DWORD read_some(char* buffer, DWORD capacity, std::wstring& error) const {
    DWORD read = 0;
    if (!ReadFile(read_pipe_, buffer, capacity, &read, nullptr)) {
      const DWORD code = GetLastError();
      if (code != ERROR_BROKEN_PIPE && code != ERROR_HANDLE_EOF) {
        error = win_error_text(code);
      }
      return 0;
    }
    return read;
  }

  DWORD wait(DWORD timeout_ms) const {
    return WaitForSingleObject(process_, timeout_ms);
  }

  bool exit_code(DWORD& code) const {
    return GetExitCodeProcess(process_, &code) != FALSE;
  }

  void terminate_and_wait() {
    if (process_ == nullptr) {
      return;
    }
    if (WaitForSingleObject(process_, 0) == WAIT_TIMEOUT) {
      TerminateProcess(process_, 1);
      WaitForSingleObject(process_, 2000);
    }
  }

  void cleanup() {
    if (process_ != nullptr) {
      terminate_and_wait();
      CloseHandle(process_);
      process_ = nullptr;
    }
    if (thread_ != nullptr) {
      CloseHandle(thread_);
      thread_ = nullptr;
    }
    if (read_pipe_ != nullptr) {
      CloseHandle(read_pipe_);
      read_pipe_ = nullptr;
    }
  }

 private:
  HANDLE read_pipe_ = nullptr;
  HANDLE process_ = nullptr;
  HANDLE thread_ = nullptr;
};

void log_tx_g(EventLogger& logger, std::uint64_t sequence,
              const yawlink::YawTargetEstimator& estimator, int command) {
  char buffer[256];
  std::snprintf(buffer, sizeof(buffer),
                "G %d %d | send_seq=%llu estimated_yaw_deg=%+.3f servo_target_deg=%.3f",
                command, kPitchPlaceholderDeg,
                static_cast<unsigned long long>(sequence),
                estimator.estimated_yaw_deg(), estimator.raw_servo_deg());
  logger.emit("TX_MCU", buffer);
}

}  // namespace

int wmain(int argc, wchar_t** argv) {
  SetConsoleOutputCP(CP_UTF8);
  SetConsoleCP(CP_UTF8);

  Options options;
  try {
    options = parse_options(argc, argv);
  } catch (const std::exception& exc) {
    std::cerr << "YawBridge: " << exc.what() << "\n";
    print_usage();
    return 2;
  }
  if (options.help) {
    print_usage();
    return 0;
  }

  if (!std::filesystem::is_regular_file(options.sim_path)) {
    std::cerr << "找不到角度源程序：" << to_utf8(options.sim_path) << "\n";
    return 2;
  }

  SerialPort port;
  std::wstring error;
  if (!port.open(options.port, error)) {
    std::cerr << "打不开串口 " << to_utf8(options.port) << "："
              << to_utf8(error) << "\n";
    std::cerr << "检查 COM 号、USB 连接，并关闭占用它的串口助手。\n";
    std::cerr << "若Visual Studio正在运行OpenCVCourse，请先停止调试；"
                 "一个COM口不能被视觉直发和桥接同时打开。\n";
    return 1;
  }

  EventLogger logger;
  const std::filesystem::path log_path =
      options.log_path.empty() ? default_log_path() : std::filesystem::path(options.log_path);
  std::error_code directory_error;
  if (!log_path.parent_path().empty()) {
    std::filesystem::create_directories(log_path.parent_path(), directory_error);
  }
  if (directory_error || !logger.open(log_path, error)) {
    std::cerr << "无法创建调试日志：" << to_utf8(error) << "\n";
    return 2;
  }
  logger.emit("BRIDGE", "COM port opened: " + to_utf8(options.port) +
                            " 115200 8N1; log=" +
                            to_utf8(log_path.wstring()));
  logger.emit("BRIDGE", "angle_source=" + to_utf8(options.sim_path));

  std::wstring simulation_args;
  if (options.seconds > 0.0) {
    const double frames_exact = options.seconds * 50.0;
    if (frames_exact > 4'000'000'000.0) {
      std::cerr << "--seconds 太大\n";
      return 2;
    }
    const unsigned long long frames = std::max<unsigned long long>(
        1ULL, static_cast<unsigned long long>(std::llround(frames_exact)));
    simulation_args = L"--frames " + std::to_wstring(frames);
  }

  SimulatorProcess simulator;
  // The angle source inherits this environment. In vision this selects the
  // AIM_DELTA-only mode, so vision will not open COM3 or send commands itself.
  SetEnvironmentVariableW(L"YAW_AIM_STREAM", L"1");
  if (!simulator.start(options.sim_path, simulation_args, error)) {
    logger.emit("ERROR", "Cannot start angle source: " + to_utf8(error));
    return 1;
  }

  yawlink::YawTargetEstimator estimator(kCenterDeg, kYawSign, kMinDeg,
                                        kMaxDeg);
  const auto send_period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(1.0 / kMaxSendHz));
  auto last_send = std::chrono::steady_clock::time_point::min();
  bool sent_any = false;
  std::optional<std::uint64_t> last_sequence;
  std::uint64_t missing_records = 0;
  std::uint64_t sent_records = 0;
  int exit_code = 0;
  bool link_failed = false;

  std::atomic<bool> rx_stop{false};
  std::atomic<bool> rx_failed{false};
  std::atomic<std::uint64_t> mcu_lines{0};
  std::atomic<std::uint64_t> mcu_ack{0};
  std::atomic<std::uint64_t> mcu_state{0};
  std::atomic<std::uint64_t> mcu_pong{0};
  std::atomic<std::uint64_t> mcu_boot{0};
  std::atomic<std::uint64_t> mcu_error_lines{0};
  std::atomic<std::uint64_t> mcu_bad_lines{0};

  std::thread receiver([&]() {
    std::string rx_pending;
    bool synchronized = false;
    char rx_buffer[512];
    while (!rx_stop.load()) {
      std::wstring rx_error;
      const DWORD received =
          port.read_some(rx_buffer, static_cast<DWORD>(sizeof rx_buffer), rx_error);
      if (!rx_error.empty()) {
        logger.emit("ERROR", "COM receive failed: " + to_utf8(rx_error));
        rx_failed.store(true);
        break;
      }
      if (received == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      rx_pending.append(rx_buffer, received);
      std::size_t newline = std::string::npos;
      while ((newline = rx_pending.find('\n')) != std::string::npos) {
        std::string line = rx_pending.substr(0, newline);
        rx_pending.erase(0, newline + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        const bool known = line.rfind("BOOT,", 0) == 0 ||
                           line.rfind("PONG,", 0) == 0 ||
                           line.rfind("ACK,", 0) == 0 ||
                           line.rfind("STATE,", 0) == 0 ||
                           line.rfind("ERR,", 0) == 0;
        if (!synchronized) {
          if (!known) continue;  // Discard a partial line purged mid-transmission.
          synchronized = true;
        }
        ++mcu_lines;
        if (line.rfind("ACK,", 0) == 0) ++mcu_ack;
        else if (line.rfind("STATE,", 0) == 0) ++mcu_state;
        else if (line.rfind("PONG,", 0) == 0) ++mcu_pong;
        else if (line.rfind("BOOT,", 0) == 0) ++mcu_boot;
        else if (line.rfind("ERR,", 0) == 0) ++mcu_error_lines;
        else ++mcu_bad_lines;
        logger.emit(known ? "MCU_RX" : "MCU_UNKNOWN", line);
      }
    }
  });

  logger.emit("BRIDGE", "C++ bridge started; servo target=90.0 deg; press Ctrl+C to stop");
  if (port.write_all("PING\n", error)) {
    logger.emit("TX_MCU", "PING | reverse-link check");
  } else {
    logger.emit("ERROR", "PING write failed: " + to_utf8(error));
    rx_failed.store(true);
  }

  std::string pending;
  char buffer[4096];

  while (!link_failed) {
    std::wstring read_error;
    const DWORD count =
        simulator.read_some(buffer, static_cast<DWORD>(sizeof(buffer)),
                            read_error);
    if (!read_error.empty()) {
      logger.emit("ERROR", "Read angle source failed: " + to_utf8(read_error));
      exit_code = 1;
      break;
    }
    if (count == 0) {
      break;  // EOF: simulator exited.
    }
    pending.append(buffer, count);

    std::size_t newline = std::string::npos;
    while ((newline = pending.find('\n')) != std::string::npos) {
      std::string line = pending.substr(0, newline);
      pending.erase(0, newline + 1);
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (line.empty()) {
        continue;
      }

      const auto record = yawlink::parse_delta_line(line);
      if (!record.has_value()) {
        // Diagnostics share the stdout pipe with protocol records.
        logger.emit("VISION", line);
        continue;
      }

      if (last_sequence.has_value()) {
        if (record->sequence <= *last_sequence) {
          continue;  // Never apply a duplicate delta.
        }
        if (record->sequence != *last_sequence + 1) {
          const std::uint64_t gap =
              record->sequence - *last_sequence - 1;
          missing_records += gap;
          logger.emit("WARN", "Missing vision delta records: " + std::to_string(gap));
        }
      }
      last_sequence = record->sequence;

      const int command = estimator.apply_delta(record->dyaw_rad);
      const auto now = std::chrono::steady_clock::now();
      if (!sent_any || now - last_send >= send_period) {
        const std::string command_line =
            "G " + std::to_string(command) + " " +
            std::to_string(kPitchPlaceholderDeg) + "\n";
        if (!port.write_all(command_line, error)) {
          logger.emit("ERROR", "COM write failed: " + to_utf8(error));
          exit_code = 1;
          link_failed = true;
          break;
        }
        ++sent_records;
        sent_any = true;
        last_send = now;
        log_tx_g(logger, sent_records, estimator, command);
      }
    }
  }

  if (!link_failed) {
    const DWORD wait_result = simulator.wait(5000);
    if (wait_result == WAIT_TIMEOUT) {
      logger.emit("ERROR", "Angle source did not exit; terminating it");
      simulator.terminate_and_wait();
      exit_code = 1;
    } else {
      DWORD simulator_code = 0;
      if (simulator.exit_code(simulator_code) && simulator_code != 0) {
        logger.emit("ERROR", "Angle source exit_code=" + std::to_string(simulator_code));
        exit_code = 1;
      }
    }
  } else {
    simulator.terminate_and_wait();
  }

  if (port.is_open()) {
    std::wstring ignored_error;
    if (port.write_all("G 90 90\n", ignored_error)) {
      logger.emit("TX_MCU", "G 90 90 | shutdown_recenter");
      // Keep receiving for a little over one servo settle time so the log
      // includes actual ACK/STATE evidence of the return to 90 degrees.
      std::this_thread::sleep_for(std::chrono::milliseconds(650));
    } else {
      logger.emit("ERROR", "Shutdown recenter write failed: " + to_utf8(ignored_error));
    }
  }
  rx_stop.store(true);
  if (receiver.joinable()) receiver.join();
  port.close();
  if (rx_failed.load()) exit_code = 1;

  const std::uint64_t received_records =
      last_sequence.has_value() ? (*last_sequence + 1) : 0;
  char summary[512];
  std::snprintf(summary, sizeof summary,
                "vision_frames=%llu sent_G=%llu missing_deltas=%llu "
                "mcu_lines=%llu ack=%llu state=%llu pong=%llu boot=%llu "
                "mcu_err=%llu unknown=%llu rx_failed=%d exit_code=%d log=%s",
                static_cast<unsigned long long>(received_records),
                static_cast<unsigned long long>(sent_records),
                static_cast<unsigned long long>(missing_records),
                static_cast<unsigned long long>(mcu_lines.load()),
                static_cast<unsigned long long>(mcu_ack.load()),
                static_cast<unsigned long long>(mcu_state.load()),
                static_cast<unsigned long long>(mcu_pong.load()),
                static_cast<unsigned long long>(mcu_boot.load()),
                static_cast<unsigned long long>(mcu_error_lines.load()),
                static_cast<unsigned long long>(mcu_bad_lines.load()),
                rx_failed.load() ? 1 : 0, exit_code, to_utf8(log_path.wstring()).c_str());
  logger.emit("SUMMARY", summary);
  return exit_code;
}
