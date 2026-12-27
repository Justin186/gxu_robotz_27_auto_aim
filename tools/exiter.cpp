#include "exiter.hpp"

#include <unistd.h>

#include <atomic>
#include <csignal>
#include <stdexcept>

namespace tools
{
namespace
{
// 信号处理函数里只能做异步信号安全的操作，用原子标志 + write(2)
std::atomic<bool> exit_{false};
bool exiter_inited_ = false;

constexpr char kFirstMsg[] = "\n[exiter] 收到 Ctrl+C，正在安全退出（再按一次 Ctrl+C 可强制退出）\n";
constexpr char kForceMsg[] = "\n[exiter] 再次收到 Ctrl+C，强制退出\n";

void on_sigint(int)
{
  if (exit_.exchange(true)) {
    // 第二次 Ctrl+C：恢复默认处理并重新抛出信号，保证任何情况下都能退出
    // （例如相机 SDK 卡在驱动里、析构无法返回）
    (void)!::write(STDERR_FILENO, kForceMsg, sizeof(kForceMsg) - 1);
    std::signal(SIGINT, SIG_DFL);
    std::raise(SIGINT);
    return;
  }

  (void)!::write(STDERR_FILENO, kFirstMsg, sizeof(kFirstMsg) - 1);
}
}  // namespace

bool exit_requested() { return exit_.load(); }

Exiter::Exiter()
{
  if (exiter_inited_) throw std::runtime_error("Multiple Exiter instances!");
  std::signal(SIGINT, on_sigint);
  exiter_inited_ = true;
}

bool Exiter::exit() const { return exit_.load(); }

}  // namespace tools
