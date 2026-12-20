#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cwchar>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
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

void print_usage() {
  std::cout
      << "用法：YawBridge.exe [--port COM3] [--seconds 0] [--sim <角度源exe>]\n"
      << "  --port   Windows 串口号，默认 COM3\n"
      << "  --seconds 限时运行秒数，0 表示持续到 Ctrl+C\n"
      << "  --sim    角度源程序；默认优先用同级工程的最新OpenCVCourse，\n"
      << "           找不到时回退到同目录YawSimulator.exe\n";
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

void print_status(const yawlink::YawTargetEstimator& estimator, int command) {
  char buffer[256];
  std::snprintf(buffer, sizeof(buffer),
                "估计yaw %+6.1f° -> 舵机目标 %6.1f° -> G %d %d\n",
                estimator.estimated_yaw_deg(), estimator.raw_servo_deg(),
                command, kPitchPlaceholderDeg);
  std::cout << buffer;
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
    std::cerr << "无法启动角度源程序：" << to_utf8(error) << "\n";
    return 1;
  }

  yawlink::YawTargetEstimator estimator(kCenterDeg, kYawSign, kMinDeg,
                                        kMaxDeg);
  const auto send_period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(1.0 / kMaxSendHz));
  const auto log_period =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(kLogIntervalSec));
  auto last_send = std::chrono::steady_clock::time_point::min();
  auto last_log = std::chrono::steady_clock::time_point::min();
  bool sent_any = false;
  int last_logged_command = std::numeric_limits<int>::min();
  std::optional<std::uint64_t> last_sequence;
  std::uint64_t missing_records = 0;
  std::uint64_t sent_records = 0;
  int exit_code = 0;
  bool link_failed = false;

  std::cout << "桥接已启动（C++ / Win32）：" << to_utf8(options.port)
            << "，舵机目标≈" << std::fixed << std::setprecision(1)
            << estimator.raw_servo_deg() << "°；角度源="
            << to_utf8(options.sim_path) << "；按 Ctrl+C 结束。\n";

  std::string pending;
  char buffer[4096];

  while (!link_failed) {
    std::wstring read_error;
    const DWORD count =
        simulator.read_some(buffer, static_cast<DWORD>(sizeof(buffer)),
                            read_error);
    if (!read_error.empty()) {
        std::cerr << "读取角度源输出失败：" << to_utf8(read_error) << "\n";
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
        // Simulator diagnostics share the pipe; keep them visible on stderr.
        std::cerr << "[角度源] " << line << "\n";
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
          std::cerr << "警告：丢失/跳过了 " << gap << " 条角度增量\n";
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
          std::cerr << "串口写入失败：" << to_utf8(error) << "\n";
          exit_code = 1;
          link_failed = true;
          break;
        }
        ++sent_records;
        sent_any = true;
        last_send = now;

        if (command != last_logged_command || now - last_log >= log_period) {
          print_status(estimator, command);
          last_logged_command = command;
          last_log = now;
        }
      }
    }
  }

  if (!link_failed) {
    const DWORD wait_result = simulator.wait(5000);
    if (wait_result == WAIT_TIMEOUT) {
      std::cerr << "角度源未在预期时间退出，终止它。\n";
      simulator.terminate_and_wait();
      exit_code = 1;
    } else {
      DWORD simulator_code = 0;
      if (simulator.exit_code(simulator_code) && simulator_code != 0) {
        std::cerr << "角度源异常退出，退出码 " << simulator_code << "\n";
        exit_code = 1;
      }
    }
  } else {
    simulator.terminate_and_wait();
  }

  if (port.is_open()) {
    std::wstring ignored_error;
    port.write_all("G 90 90\n", ignored_error);
  }
  port.close();

  const std::uint64_t received_records =
      last_sequence.has_value() ? (*last_sequence + 1) : 0;
  std::cout << "结束：收到角度帧 " << received_records
            << "，发送串口命令 " << sent_records
            << "，缺帧 " << missing_records << "。\n";
  return exit_code;
}
