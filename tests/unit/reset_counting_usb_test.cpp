// SPDX-License-Identifier: Apache-2.0
// 数 USB 端点解绑（总线复位 / 断开 / 去配置）的 USB 设备类。判据：libxr 新版 USB 核心
// 在断开、复位或切换配置时调用每个类的 UnbindEndpoints，包装类递增计数并原样转发给 Base。
//
// The USB class that counts endpoint unbinds (bus reset / disconnect / teardown).
// Oracle: the new libxr USB core calls UnbindEndpoints on every device class; the
// wrapper increments its counter and forwards the call to Base unchanged.
#include "xrdap/vendor/reset_counting_usb.hpp"

#include "check.hpp"

namespace LibXR::USB
{
class EndpointPool
{
};
}  // namespace LibXR::USB

namespace
{
using LibXR::USB::EndpointPool;

// 代替 libxr 的设备类：有带参数的构造函数和虚函数 UnbindEndpoints / Stand-in for a
// libxr device class: a constructor with an argument and the virtual UnbindEndpoints.
class FakeClass
{
 public:
  explicit FakeClass(int v) : init_arg(v) {}
  virtual ~FakeClass() = default;
  virtual void UnbindEndpoints(EndpointPool& pool, bool in_isr)
  {
    ++seen;
    last_pool = &pool;
    last_isr = in_isr;
  }
  int init_arg = 0;
  int seen = 0;
  EndpointPool* last_pool = nullptr;
  bool last_isr = false;
};
}  // namespace

// libxr 经基类指针调用 / libxr calls through the base pointer.
TEST(ResetCountingUsbCountsUnbinds)
{
  EndpointPool pool;
  XrDap::ResetCountingUsb<FakeClass> usb(7);
  CHECK_EQ(usb.init_arg, 7);
  FakeClass& as_base = usb;
  CHECK_EQ(usb.BusResets().load(), 0U);
  as_base.UnbindEndpoints(pool, true);
  CHECK_EQ(usb.BusResets().load(), 1U);
  as_base.UnbindEndpoints(pool, false);
  CHECK_EQ(usb.BusResets().load(), 2U);
}

TEST(ResetCountingUsbForwardsPoolAndIsr)
{
  EndpointPool pool_a;
  EndpointPool pool_b;
  XrDap::ResetCountingUsb<FakeClass> usb(1);
  FakeClass& as_base = usb;
  as_base.UnbindEndpoints(pool_a, true);
  CHECK_EQ(usb.seen, 1);
  CHECK(usb.last_pool == &pool_a);
  CHECK(usb.last_isr);
  as_base.UnbindEndpoints(pool_b, false);
  CHECK_EQ(usb.seen, 2);
  CHECK(usb.last_pool == &pool_b);
  CHECK(!usb.last_isr);
}
