// SPDX-License-Identifier: Apache-2.0
#pragma once

// USB 上的控制口：EP0 的厂商控制传输，发给 DAP 接口。不增加接口，不占端点。
//   SEND  bmRequestType 0x41（OUT，厂商，接口）bRequest 0x01
//         数据 = 控制请求（op + 载荷）；wLength == 0 时不静默丢弃，经执行上下文回复
//         [0x00, kStatusBadRequest (0xF1)]。
//   RECV  bmRequestType 0xC1（IN，厂商，接口）bRequest 0x02
//         数据 = 控制应答（op + 状态 + 载荷）
// 适配 libxr 新版 USB DeviceClass：通过派生包装 UsbControlClass<DapBase, Cap> 覆写
// GetControlReceiveCapacity()（返回 >= Cap，突破默认的 64 字节上限）、OnControlRequest
// 和 OnControlData，不再依赖旧版 VendorPort。请求仍在 Executor::Run 中单线程执行。
//
// The probe's control port over USB: vendor control transfers on EP0, addressed to the
// DAP interface. No extra interface and no endpoint.
//   SEND  bmRequestType 0x41 (OUT, vendor, interface), bRequest 0x01, data = the control
//         request (op + payload); wLength == 0 is not silently dropped and answers
//         [0x00, kStatusBadRequest (0xF1)] through the execution context.
//   RECV  bmRequestType 0xC1 (IN, vendor, interface), bRequest 0x02, data = the control
//         answer (op + status + payload)
// Adapted to libxr's new USB DeviceClass: UsbControlClass<DapBase, Cap> wraps DapBase
// and overrides GetControlReceiveCapacity() (returning >= Cap, above the default 64 B),
// OnControlRequest and OnControlData, without legacy VendorPort. Requests still run
// single-threaded inside Executor::Run.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "usb/core/core.hpp"
#include "xrdap/control/control.hpp"

namespace LibXR::USB
{
class EndpointPool;
}  // namespace LibXR::USB

namespace XrDap::Control
{

inline constexpr uint8_t kUsbSendType = 0x41U;
inline constexpr uint8_t kUsbRecvType = 0xC1U;
inline constexpr uint8_t kUsbSend = 0x01U;
inline constexpr uint8_t kUsbRecv = 0x02U;

/// @brief 承载 EP0 厂商控制口的 USB 设备类包装 / USB device class wrapper hosting the
///        EP0 vendor control port.
/// @tparam DapBase libxr DAP 类（或其包装，如 ResetCountingUsb<DapLinkV2Class<...>>），
///         提供 DeviceClass 控制虚函数与 WakeStep / libxr DAP class (or a wrapper such
///         as ResetCountingUsb<DapLinkV2Class<...>>) providing DeviceClass control
///         virtuals and WakeStep.
/// @tparam Cap 请求和应答缓冲各自的字节数（默认 96 > 64）/ Bytes of each of the
///         request and answer buffers (default 96 > 64).
template <typename DapBase, uint16_t Cap = 96>
class UsbControlClass : public DapBase
{
  static_assert(Cap >= 2U, "Cap must hold at least op and status");

 public:
  using DapBase::DapBase;

  static constexpr uint16_t kControlCapacity = Cap;

  /// @brief 绑定执行器并注册空闲工作钩子 / Bind the executor and register the idle work
  ///        hook.
  /// @note 初始化时调用，exec 的生命周期需长于 USB 活动期 / Call at initialisation; exec
  ///       must outlive active USB traffic.
  template <typename ExecT>
  void BindExecutor(ExecT& exec)
  {
    exec_ctx_ = &exec;
    exec_control_ = +[](void* ctx, const uint8_t* req, uint16_t len, uint8_t* resp,
                        uint16_t cap, uint16_t& out)
    { static_cast<ExecT*>(ctx)->ControlHere(req, len, resp, cap, out); };
    exec.SetExtraWork(&UsbControlClass::Work, this);
  }

  /// @brief 声明 EP0 控制 OUT 接收缓冲容量（至少 Cap）/ Declare EP0 control OUT
  ///        receive capacity (at least Cap).
  size_t GetControlReceiveCapacity() const override
  {
    const size_t base_cap = DapBase::GetControlReceiveCapacity();
    return base_cap > Cap ? base_cap : Cap;
  }

  /// @brief EP0 SETUP 阶段处理 / Handle EP0 SETUP stage.
  LibXR::ErrorCode OnControlRequest(bool in_isr, const LibXR::USB::SetupPacket& setup,
                                    LibXR::ConstRawData& in_data) override
  {
    if (setup.bmRequestType == kUsbSendType && setup.bRequest == kUsbSend)
    {
      if (exec_control_ == nullptr)
      {
        return LibXR::ErrorCode::NOT_SUPPORT;
      }
      const uint32_t cur = ctl_.load(std::memory_order_acquire);
      if (setup.wLength > Cap || (cur & kActiveMask) != 0U)
      {
        return LibXR::ErrorCode::FAILED;
      }
      if (setup.wLength == 0U)
      {
        // DeviceCore 在 wLength == 0 时跳过 OnControlData 直接进状态阶段；此处交给执行
        // 上下文处理以返回 [0x00, kStatusBadRequest (0xF1)]，避免静默丢弃。
        // DeviceCore skips OnControlData when wLength == 0 and completes the status
        // stage directly; queue to the execution context so it replies
        // [0x00, kStatusBadRequest (0xF1)] instead of silently dropping the request.
        uint32_t expected = cur;
        const uint8_t slot = static_cast<uint8_t>(expected & kUsbSlotBit);
        req_len_[slot] = 0U;
        if (!ctl_.compare_exchange_strong(expected, expected | kPendingBit,
                                          std::memory_order_acq_rel,
                                          std::memory_order_acquire))
        {
          return LibXR::ErrorCode::FAILED;
        }
        this->WakeStep(in_isr);
      }
      return LibXR::ErrorCode::OK;
    }

    if (setup.bmRequestType == kUsbRecvType && setup.bRequest == kUsbRecv)
    {
      if (exec_control_ == nullptr)
      {
        return LibXR::ErrorCode::NOT_SUPPORT;
      }
      uint32_t cur = ctl_.load(std::memory_order_acquire);
      if (setup.wLength == 0U || (cur & kReadyBit) == 0U || (cur & kReadingBit) != 0U)
      {
        in_data = {nullptr, 0U};
        return LibXR::ErrorCode::OK;
      }
      // 先以同代次原子把 kReadyBit 换成 kReadingBit 独占 resp_[resp_slot]，再拷进 send_，
      // 最后清 kReadingBit；若中途发生解绑（epoch 变化）则丢弃，绝不吃掉新会话应答。
      // Claim kReadyBit -> kReadingBit within the same epoch before copying
      // resp_[resp_slot] into send_, then clear kReadingBit and drop if unbind raced.
      const uint32_t recv_epoch = cur >> kEpochShift;
      uint8_t resp_slot = 0U;
      bool claimed = false;
      while ((cur & kReadyBit) != 0U && (cur & kReadingBit) == 0U &&
             (cur >> kEpochShift) == recv_epoch)
      {
        resp_slot = static_cast<uint8_t>((cur & kRespSlotBit) != 0U ? 1U : 0U);
        const uint32_t next = (cur & ~kReadyBit) | kReadingBit;
        if (ctl_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                       std::memory_order_acquire))
        {
          claimed = true;
          break;
        }
      }
      if (!claimed)
      {
        in_data = {nullptr, 0U};
        return LibXR::ErrorCode::OK;
      }
      const uint16_t len = resp_len_[resp_slot];
      if (len != 0U)
      {
        std::memcpy(send_, resp_[resp_slot], len);
      }
      const uint32_t prev = ctl_.fetch_and(~kReadingBit, std::memory_order_acq_rel);
      if ((prev >> kEpochShift) != recv_epoch)
      {
        in_data = {nullptr, 0U};
        return LibXR::ErrorCode::OK;
      }
      in_data = {send_, len};
      return LibXR::ErrorCode::OK;
    }

    return DapBase::OnControlRequest(in_isr, setup, in_data);
  }

  /// @brief EP0 OUT 数据阶段收齐 / Handle completed EP0 OUT data stage.
  LibXR::ErrorCode OnControlData(bool in_isr, const LibXR::USB::SetupPacket& setup,
                                 LibXR::ConstRawData data) override
  {
    if (setup.bmRequestType == kUsbSendType && setup.bRequest == kUsbSend)
    {
      uint32_t cur = ctl_.load(std::memory_order_acquire);
      if (exec_control_ == nullptr || data.size_ > Cap ||
          (data.size_ != 0U && data.addr_ == nullptr) || (cur & kActiveMask) != 0U)
      {
        return LibXR::ErrorCode::FAILED;
      }
      const uint8_t slot = static_cast<uint8_t>(cur & kUsbSlotBit);
      if (data.size_ != 0U)
      {
        std::memcpy(req_[slot], data.addr_, data.size_);
      }
      req_len_[slot] = static_cast<uint16_t>(data.size_);
      if (!ctl_.compare_exchange_strong(cur, cur | kPendingBit, std::memory_order_acq_rel,
                                        std::memory_order_acquire))
      {
        return LibXR::ErrorCode::FAILED;
      }
      this->WakeStep(in_isr);
      return LibXR::ErrorCode::OK;
    }

    return DapBase::OnControlData(in_isr, setup, data);
  }

  /// @brief 解绑时递增代次并清除待处理/待取标志，释放空闲槽位以便重枚举首包 SEND 立即
  ///        受理（无需等待在途 Work() 退出）/
  ///        On unbind, advance the epoch and clear pending/ready bits so the first SEND
  ///        after re-enumeration is accepted at once without waiting for an in-flight
  ///        Work() call to return.
  void UnbindEndpoints(LibXR::USB::EndpointPool& pool, bool in_isr) override
  {
    uint32_t cur = ctl_.load(std::memory_order_acquire);
    for (;;)
    {
      const uint32_t next_epoch = ((cur >> kEpochShift) + 1U) << kEpochShift;
      const uint32_t next =
          next_epoch | (cur & (kUsbSlotBit | kRespSlotBit | kReadingBit));
      if (ctl_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                     std::memory_order_acquire))
      {
        break;
      }
    }
    DapBase::UnbindEndpoints(pool, in_isr);
  }

 private:
  using ControlHereFn = void (*)(void* ctx, const uint8_t* req, uint16_t len,
                                 uint8_t* resp, uint16_t cap, uint16_t& out);

  static constexpr uint32_t kUsbSlotBit = 1U << 0U;
  static constexpr uint32_t kPendingBit = 1U << 1U;
  static constexpr uint32_t kReadyBit = 1U << 2U;
  static constexpr uint32_t kBusyBit = 1U << 3U;
  static constexpr uint32_t kRespSlotBit = 1U << 4U;
  static constexpr uint32_t kReadingBit = 1U << 5U;
  static constexpr uint32_t kActiveMask = kPendingBit | kBusyBit | kReadyBit;
  static constexpr uint32_t kEpochShift = 6U;

  /// 执行上下文里调用：认领待处理请求并翻槽位后执行，仅在同一代次下发布应答 / Called in
  /// the execution context: claim the pending slot, flip usb_slot, execute, and publish
  /// kReadyBit only if the epoch did not advance.
  static bool Work(void* ctx)
  {
    auto* self = static_cast<UsbControlClass*>(ctx);
    uint32_t cur = self->ctl_.load(std::memory_order_acquire);
    uint8_t exec_slot = 0U;
    uint8_t write_resp_slot = 0U;
    uint32_t exec_epoch = 0U;
    for (;;)
    {
      if ((cur & kPendingBit) == 0U)
      {
        return false;
      }
      exec_slot = static_cast<uint8_t>(cur & kUsbSlotBit);
      write_resp_slot = static_cast<uint8_t>((cur & kRespSlotBit) != 0U ? 0U : 1U);
      exec_epoch = cur >> kEpochShift;
      const uint32_t next = ((cur ^ kUsbSlotBit) & ~kPendingBit) | kBusyBit;
      if (self->ctl_.compare_exchange_weak(cur, next, std::memory_order_acq_rel,
                                           std::memory_order_acquire))
      {
        break;
      }
    }
    if ((self->ctl_.load(std::memory_order_acquire) >> kEpochShift) != exec_epoch)
    {
      return true;
    }
    uint16_t out = 0U;
    if (self->exec_control_ != nullptr)
    {
      self->exec_control_(self->exec_ctx_, self->req_[exec_slot],
                          self->req_len_[exec_slot], self->resp_[write_resp_slot], Cap,
                          out);
      if (out > Cap)
      {
        out = Cap;
      }
    }
    uint32_t pub = self->ctl_.load(std::memory_order_acquire);
    if ((pub >> kEpochShift) != exec_epoch)
    {
      return true;
    }
    self->resp_len_[write_resp_slot] = out;
    while ((pub >> kEpochShift) == exec_epoch)
    {
      uint32_t next = (pub & ~(kBusyBit | kRespSlotBit)) | kReadyBit;
      if (write_resp_slot != 0U)
      {
        next |= kRespSlotBit;
      }
      if (self->ctl_.compare_exchange_weak(pub, next, std::memory_order_acq_rel,
                                           std::memory_order_acquire))
      {
        break;
      }
    }
    return true;
  }

  ControlHereFn exec_control_ = nullptr;
  void* exec_ctx_ = nullptr;
  std::atomic<uint32_t> ctl_{0U};
  uint8_t req_[2][Cap] = {};
  uint8_t resp_[2][Cap] = {};
  uint8_t send_[Cap] = {};
  uint16_t req_len_[2] = {};
  uint16_t resp_len_[2] = {};
};

}  // namespace XrDap::Control
