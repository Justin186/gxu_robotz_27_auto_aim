#ifndef TOOLS__EXITER_HPP
#define TOOLS__EXITER_HPP

namespace tools
{
// 查询是否已收到退出请求（Ctrl+C）。
// 供阻塞等待处（如相机取图）使用，避免为了查询标志而构造第二个 Exiter。
bool exit_requested();

class Exiter
{
public:
  Exiter();

  bool exit() const;
};

}  // namespace tools

#endif  // TOOLS__EXITER_HPP
