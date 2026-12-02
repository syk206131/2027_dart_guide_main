#include "exiter.hpp"

#include <atomic>
#include <csignal>
#include <stdexcept>

namespace tools
{
namespace
{
static_assert(
  std::atomic<bool>::is_always_lock_free,
  "Exiter needs a lock-free atomic<bool> to be written from the SIGINT handler");
std::atomic<bool> exit_{false};
bool exiter_inited_ = false;

void handle_sigint(int)
{
  exit_.store(true, std::memory_order_relaxed);
}
}  // namespace

Exiter::Exiter()
{
  if (exiter_inited_) throw std::runtime_error("Multiple Exiter instances!");
  std::signal(SIGINT, handle_sigint);
  exiter_inited_ = true;
}

bool Exiter::exit() const { return exit_.load(std::memory_order_relaxed); }

}  // namespace tools
