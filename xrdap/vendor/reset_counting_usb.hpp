// SPDX-License-Identifier: Apache-2.0
#pragma once

// 数 USB 端点解绑（总线复位 / 断开 / 去配置）的 libxr USB 设备类。libxr 新版 USB 核心
// 在复位、断开或配置撤销时对每个设备类调用 UnbindEndpoints；DapVendor::SetUsbResetSource
// 读这个计数，计数变了而连接在 USB 上时，连接和采样作废。用法：把端口原来用的 USB
// 类包一层，
//   using UsbDap = XrDap::ResetCountingUsb<LibXR::USB::DapLinkV2Class<Swd, ...>>;
//   vendor.SetUsbResetSource(&dap.BusResets());
//
// A libxr USB device class that counts USB endpoint unbinds (bus reset / disconnect /
// deconfiguration). The libxr USB core calls UnbindEndpoints on every device class on
// reset, disconnect or configuration teardown; DapVendor::SetUsbResetSource reads the
// count, and when it changes while the connection is on USB, the connection and sampling
// lapse. Use: wrap the USB class the port already uses,
//   using UsbDap = XrDap::ResetCountingUsb<LibXR::USB::DapLinkV2Class<Swd, ...>>;
//   vendor.SetUsbResetSource(&dap.BusResets());

#include <atomic>
#include <cstdint>

namespace LibXR::USB
{
class EndpointPool;
}  // namespace LibXR::USB

namespace XrDap
{

/// @brief 数 USB 端点解绑（复位/断开）的设备类 / A USB device class that counts
///        endpoint unbinds (resets/disconnects).
/// @tparam Base libxr 的 USB 设备类（有虚函数 UnbindEndpoints），构造函数原样继承 / A
///         libxr USB device class (with the virtual UnbindEndpoints); its constructors
///         are inherited as they are.
template <typename Base>
class ResetCountingUsb : public Base
{
 public:
  using Base::Base;

  /// @brief 端点解绑（复位/断开）的次数 / Number of endpoint unbinds
  ///        (resets/disconnects).
  /// @note 任何任务和中断可读 / Readable from any task or interrupt.
  const std::atomic<uint32_t>& BusResets() const { return resets_; }

  /// @brief 递增计数，再交给 Base / Increment the count, then forward to Base.
  /// @note libxr 在 USB 的 owner 中调用（中断或应用线程）/ libxr calls it in the USB
  ///       owner (an interrupt or an application thread).
  void UnbindEndpoints(LibXR::USB::EndpointPool& pool, bool in_isr) override
  {
    resets_.fetch_add(1U, std::memory_order_relaxed);
    Base::UnbindEndpoints(pool, in_isr);
  }

 private:
  std::atomic<uint32_t> resets_{0U};
};

}  // namespace XrDap
