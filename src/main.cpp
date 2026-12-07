#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "dr02_pro_inference/robot_controller.hpp"

namespace dr02_pro_inference {
namespace {

void PrintUsage(const char* program) {
  std::cout
      << "Usage: " << program << " [options] [--ros-args ...]\n"
      << "  --server-host HOST       OpenPI host (default 127.0.0.1)\n"
      << "  --server-port PORT       OpenPI port (default 8000)\n"
      << "  --prompt TEXT            language instruction\n"
      << "  --chunk-json PATH        action chunk JSON output path"
         " (default log/openpi_action_chunks.json)\n"
      << "  --action-timeout-ms MS   inference wait timeout (default 1500)\n"
      << "  --enable-motion          publish /JOINTS_CMD and /gripper/position_cmd\n"
      << "  --help                   show this message\n";
}

RuntimeOptions ParseArguments(int argc, char** argv) {
  RuntimeOptions options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--ros-args") break;
    auto value = [&](const char* name) -> std::string {
      if (index + 1 >= argc) {
        throw std::runtime_error(std::string(name) + " requires a value");
      }
      return argv[++index];
    };
    if (argument == "--server-host") {
      options.server_host = value("--server-host");
    } else if (argument == "--server-port") {
      const int port = std::stoi(value("--server-port"));
      if (port < 1 || port > 65535) throw std::runtime_error("invalid port");
      options.server_port = static_cast<std::uint16_t>(port);
    } else if (argument == "--prompt") {
      options.prompt = value("--prompt");
    } else if (argument == "--chunk-json") {
      options.chunk_json_path = value("--chunk-json");
      if (options.chunk_json_path.empty()) {
        throw std::runtime_error("--chunk-json must not be empty");
      }
    } else if (argument == "--action-timeout-ms") {
      options.action_timeout_ms = std::stoi(value("--action-timeout-ms"));
      if (options.action_timeout_ms < 100) {
        throw std::runtime_error("--action-timeout-ms must be >= 100");
      }
    } else if (argument == "--enable-motion") {
      options.enable_motion = true;
    } else if (argument == "--help" || argument == "-h") {
      PrintUsage(argv[0]);
      std::exit(0);
    } else {
      throw std::runtime_error("unknown argument: " + argument);
    }
  }
  return options;
}

class KeyboardReader {
 public:
  explicit KeyboardReader(std::shared_ptr<RobotController> controller)
      : controller_(std::move(controller)) {}

  ~KeyboardReader() { Stop(); }

  void Start() {
    if (!isatty(STDIN_FILENO)) {
      std::cerr << "[keyboard] stdin is not a TTY; z/s/d/e are disabled"
                << std::endl;
      return;
    }
    if (tcgetattr(STDIN_FILENO, &old_termios_) != 0) {
      std::cerr << "[keyboard] tcgetattr failed" << std::endl;
      return;
    }
    termios raw = old_termios_;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
      std::cerr << "[keyboard] tcsetattr failed" << std::endl;
      return;
    }
    old_flags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, old_flags_ | O_NONBLOCK);
    terminal_configured_ = true;
    running_.store(true);
    thread_ = std::thread(&KeyboardReader::Loop, this);
  }

  void Stop() {
    running_.store(false);
    if (thread_.joinable()) thread_.join();
    if (terminal_configured_) {
      fcntl(STDIN_FILENO, F_SETFL, old_flags_);
      tcsetattr(STDIN_FILENO, TCSANOW, &old_termios_);
      terminal_configured_ = false;
    }
  }

 private:
  void Loop() {
    while (running_.load() && rclcpp::ok()) {
      char key = 0;
      if (read(STDIN_FILENO, &key, 1) == 1) controller_->PostKey(key);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  std::shared_ptr<RobotController> controller_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  termios old_termios_{};
  int old_flags_{0};
  bool terminal_configured_{false};
};

}  // namespace
}  // namespace dr02_pro_inference

int main(int argc, char** argv) {
  using namespace dr02_pro_inference;
  try {
    const RuntimeOptions options = ParseArguments(argc, argv);
    rclcpp::init(argc, argv);
    auto controller = std::make_shared<RobotController>(options);
    controller->StartRuntime();
    KeyboardReader keyboard(controller);
    keyboard.Start();
    rclcpp::spin(controller);
    keyboard.Stop();
    controller->StopRuntime();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "fatal: " << error.what() << std::endl;
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
