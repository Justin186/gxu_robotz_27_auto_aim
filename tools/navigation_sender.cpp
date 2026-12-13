#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <thread>

#include "io/navigation_sender.hpp"
#include "tools/exiter.hpp"

namespace
{
void usage(const char * program)
{
  std::cerr
    << "用法: " << program
    << " <串口> <vx> <vy> <cmd_posture> <cmd_enhance_stance> <cmd_allow_ammo_target>"
       " <cmd_trigger_remote_ammo> <cmd_trigger_remote_hp> [baudrate] [rate_hz] [little|big]\n"
    << "示例: " << program << " /dev/ttyACM0 0 0 3 0 0 0 0 115200 20 little\n";
}

template <typename T>
T parse(const char * text, const char * name)
{
  try {
    size_t pos = 0;
    const auto value = std::stod(text, &pos);
    if (text[pos] != '\0') {
      throw std::invalid_argument("包含无效字符");
    }
    return static_cast<T>(value);
  } catch (const std::exception & error) {
    throw std::invalid_argument(std::string(name) + " 无效: " + error.what());
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 9 || argc > 12) {
    usage(argv[0]);
    return 2;
  }

  try {
    io::NavCommand command;
    command.vx = parse<float>(argv[2], "vx");
    command.vy = parse<float>(argv[3], "vy");
    command.cmd_posture = parse<uint8_t>(argv[4], "cmd_posture");
    command.cmd_enhance_stance = parse<uint8_t>(argv[5], "cmd_enhance_stance");
    command.cmd_allow_ammo_target = parse<uint16_t>(argv[6], "cmd_allow_ammo_target");
    command.cmd_trigger_remote_ammo = parse<uint8_t>(argv[7], "cmd_trigger_remote_ammo");
    command.cmd_trigger_remote_hp = parse<uint8_t>(argv[8], "cmd_trigger_remote_hp");
    if (command.cmd_posture < 1 || command.cmd_posture > 3) {
      throw std::invalid_argument("cmd_posture 必须是 1、2 或 3");
    }

    uint32_t baudrate = argc >= 10 ? parse<uint32_t>(argv[9], "baudrate") : 115200;
    const double rate_hz = argc >= 11 ? parse<double>(argv[10], "rate_hz") : 20.0;
    if (baudrate == 0 || rate_hz <= 0) {
      throw std::invalid_argument("baudrate 和 rate_hz 必须大于 0");
    }

    auto crc_order = tools::CrcByteOrder::Little;
    if (argc == 12) {
      const std::string order = argv[11];
      if (order == "big") {
        crc_order = tools::CrcByteOrder::Big;
      } else if (order != "little") {
        throw std::invalid_argument("CRC 字节序只能是 little 或 big");
      }
    }

    io::NavigationSender sender(argv[1], baudrate, crc_order);
    tools::Exiter exiter;
    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    std::cout << "导航帧发送中，按 Ctrl+C 停止；帧率 " << rate_hz << " Hz\n";
    while (!exiter.exit()) {
      sender.send(command);
      std::this_thread::sleep_for(period);
    }
  } catch (const std::exception & error) {
    std::cerr << "navigation_sender: " << error.what() << '\n';
    return 1;
  }

  return 0;
}
