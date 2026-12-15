// SPDX-License-Identifier: Apache-2.0
#pragma once

// XR 厂商扩展命令（0x80 到 0x85，协议版本 2）：多地址读写、指针链解引用、探针端周期采样。
// 还可挂一条附加命令（SetExtraCommand，由平台挂上，例如 XRDAP-ESP 的 Wi-Fi 配置）。由
// Executor 在执行上下文里调用，采样也在那里一帧一帧地做（Sample）。DAP_Connect 记下它来自
// 哪条链路；连接在哪条链路上、链路丢了怎么办见 OnLinkLost。协议见 docs/protocol.md 第 3
// 节。
//
// XR vendor extension commands (0x80 to 0x85, protocol version 2): multi-address
// read/write, pointer-chain dereference and probe-side periodic sampling. One extra
// command can be attached (SetExtraCommand, attached by the platform, e.g. XRDAP-ESP's
// Wi-Fi configuration). Executor calls it in the execution context, where sampling is
// also done one frame at a time (Sample). DAP_Connect notes the link it came from; which
// link the connection is on and what happens when the link is lost: see OnLinkLost. See
// docs/protocol.md section 3.

#include <atomic>
#include <cstdint>

#include "debug/swd.hpp"
#include "xrdap/session/transport.hpp"
#include "xrdap/vendor/mem_ap.hpp"
#include "xrdap/vendor/protocol.hpp"
#include "xrdap/vendor/sampler.hpp"
#include "xrdap/vendor/sampling.hpp"

namespace XrDap
{

/// XR 厂商扩展命令处理器 / XR vendor extension command handler.
class DapVendor
{
 public:
  /// 一条命令的处理结果 / Outcome of one command.
  enum class Result : uint8_t
  {
    PASS,     ///< 标准命令，交给 libxr 执行 / Standard command, left to libxr.
    HANDLED,  ///< 已执行并填好回复 / Executed, reply filled in.
    REFUSED,  ///< 采样期间不执行，已回 0xFF / Not run while sampling, answered 0xFF.
  };

  /// 附加命令处理函数，返回 true 表示已填好回复 / Extra command handler; returns true
  /// once the reply is filled in.
  using ExtraHandler = bool (*)(void* ctx, const uint8_t* req, uint16_t len,
                                uint8_t* resp, uint16_t cap, uint16_t& out);

  /// 附加命令的请求字节数，规则同 RequestLength / Request bytes of the extra command,
  /// the same rules as RequestLength.
  using ExtraLength = bool (*)(const uint8_t* req, uint16_t avail, uint16_t& len);

  /// @brief 把一个功能位并入 INFO / Merge one feature bit into INFO.
  /// @note 初始化时调用 / Call at initialisation.
  void AddFeature(uint32_t bit) { added_features_ |= bit; }

  /// @brief 挂一条附加命令，其 feature 并入 INFO 功能位 / Attach one extra command whose
  ///        feature bit is merged into INFO.
  /// @param cmd 命令字节，应在 0x85 之后 / Command byte, expected above 0x85.
  /// @param length 算这条命令的请求字节数，DAP_ExecuteCommands / DAP_QueueCommands 里要用
  ///        / Works out the request bytes of this command, needed inside
  ///        DAP_ExecuteCommands / DAP_QueueCommands.
  /// @param handler 至少有 2 字节回复空间时才被调用，回复不能超过给它的 cap /
  ///        Called only with at least 2 bytes of reply space; its reply must not exceed
  ///        the cap it is given.
  /// @note 初始化时、命令开始执行之前调用，只能挂一条 / Call at initialisation, before
  ///       commands run; only one is supported.
  void SetExtraCommand(uint8_t cmd, uint32_t feature, ExtraHandler handler, void* ctx,
                       ExtraLength length);

  /// @brief 设置 USB 复位计数来源：连接在 USB 上时计数变了，连接和采样作废 / Set the USB
  ///        reset-count source: when the connection is on USB and the count changes, the
  ///        connection and sampling lapse.
  /// @param resets 总线复位次数，通常是 ResetCountingUsb::BusResets() / Number of bus
  ///        resets, usually ResetCountingUsb::BusResets().
  /// @note 初始化时调用；生命周期需长于本对象 / Call at initialisation; it must outlive
  ///       this object.
  void SetUsbResetSource(const std::atomic<uint32_t>* resets) { usb_resets_ = resets; }

  /// @brief 返回当前仍由链路 t 持有的完整状态令牌；若当前连接不处于 t 上返回 0 / Return
  /// the
  ///        current packed session token owned by link `t`, or 0 when `t` does not hold
  ///        the connection.
  /// @note 任何任务可读 / Readable from any task.
  uint32_t LinkToken(Transport t) const
  {
    if (t == Transport::NONE)
    {
      return 0U;
    }
    const uint32_t cur = link_state_.load(std::memory_order_acquire);
    return StateLink(cur) == t ? cur : 0U;
  }

  /// @brief 链路 t 上由 `token` 标识的会话丢失：仅当当前原子状态精确等于 `token` 且属于
  ///        `t` 时原子清零并推进代数；旧会话的迟到通知绝不会误伤同一链路上的新会话 /
  ///        Session `token` on link `t` was lost: clears the connection and bumps epoch
  ///        only when `link_state_` still matches `token` (preventing a stale
  ///        notification from clearing a newer session on the same link).
  /// @note 任何任务，不能在中断里 / Any task, not from an interrupt.
  void OnLinkLost(Transport t, uint32_t token)
  {
    if (t == Transport::NONE || token == 0U || StateLink(token) != t)
    {
      return;
    }
    uint32_t expected = token;
    const uint32_t next = PackLinkState(NextEpoch(StateEpoch(token)), Transport::NONE);
    (void)link_state_.compare_exchange_strong(expected, next, std::memory_order_acq_rel,
                                              std::memory_order_acquire);
  }

  /// @brief 当前连接在哪条链路上，没有连接为 NONE / The link the connection is on, NONE
  ///        when not connected.
  Transport ConnectedLink()
  {
    CheckUsbReset();
    return StateLink(link_state_.load(std::memory_order_acquire));
  }

  /// @brief 下一条命令从哪条链路来 / Which link the next command comes from.
  /// @note 执行器在执行前调用 / Called by the executor before it runs a command.
  void SetCurrentLink(Transport t) { current_link_ = t; }

  /// @brief DAP_ExecuteCommands / DAP_QueueCommands 里一条厂商命令的请求字节数：0x80 到
  ///        0x85，以及挂上的附加命令 / Request bytes of one vendor command inside
  ///        DAP_ExecuteCommands / DAP_QueueCommands: 0x80 to 0x85, and the extra command
  ///        when attached.
  /// @return 不是这些命令或内容不完整时 false / False for other commands or incomplete
  ///         content.
  /// @note 纯解析，不取锁，任何上下文（包括中断）/ Pure parsing with no lock, any
  ///       context (interrupts included).
  bool RequestLength(const uint8_t* req, uint16_t avail, uint16_t& len) const;

 public:
  /// @param swd SWD 实现，生命周期需长于本对象 / SWD implementation; must outlive this
  ///        object.
  explicit DapVendor(LibXR::Debug::Swd& swd)
      : mem_(swd), sampler_(mem_, &DapVendor::KeepSampling, this)
  {
  }

  bool Connected();
  /// 采样发起时的链路代数是否还有效 / Whether the link epoch sampling started in is
  /// still valid.
  bool LinkAlive(uint32_t epoch);
  bool IsVendor(uint8_t cmd) const;
  bool CmdInfo(uint16_t len, uint8_t* resp, uint16_t& out);
  /// @param sampling 正在采样：沿用采样稳定的 CSW 位 / Sampling is running: reuse its
  ///        stable CSW bits.
  bool CmdRead(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t& out,
               bool sampling);
  bool CmdWrite(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t& out);

  /// USB 复位计数变了且连接在 USB 上：链路丢了 / The USB reset count changed while the
  /// connection is on USB: the link is gone.
  void CheckUsbReset();
  /// 连接和采样就此作废 / The connection and sampling lapse here.
  void Drop();

  Vendor::MemAp mem_;

  static constexpr uint32_t kLinkMask = 0x7U;
  static constexpr uint32_t kEpochShift = 3U;
  static constexpr uint32_t kEpochMask = 0x1FFFFFFFU;
  static_assert(static_cast<uint32_t>(Transport::CONSOLE) <= kLinkMask,
                "Transport enum exceeds 3-bit link field");

  static constexpr uint32_t NextEpoch(uint32_t epoch)
  {
    const uint32_t next = (epoch + 1U) & kEpochMask;
    return next == 0U ? 1U : next;
  }

  static constexpr uint32_t PackLinkState(uint32_t epoch, Transport t)
  {
    return (epoch << kEpochShift) | (static_cast<uint32_t>(t) & kLinkMask);
  }

  static constexpr Transport StateLink(uint32_t state)
  {
    return static_cast<Transport>(state & kLinkMask);
  }

  static constexpr uint32_t StateEpoch(uint32_t state) { return state >> kEpochShift; }

  /// 当前这条命令从哪条链路来，Executor 在执行前设置；只在 DAP 执行上下文里读写 /
  /// Which link the current command came from, set by the Executor before it runs; read
  /// and written in the DAP execution context only.
  Transport current_link_ = Transport::NONE;
  /// 低 3 位为当前连接链路（NONE=0），高 29 位为非零单调递增会话代数；用单一 32 位原子
  /// 状态的 CAS 保证跨任务断链通知只作废同一代的对应链路 / Low 3 bits hold the active
  /// Transport (NONE=0); upper 29 bits hold a non-zero epoch. Single-word CAS prevents a
  /// stale cross-task OnLinkLost from clearing a newer session on another link.
  std::atomic<uint32_t> link_state_{PackLinkState(1U, Transport::NONE)};
  /// 本次 DAP_Connect 建立时的完整状态字（含代数与链路，仅执行上下文读写）/ Packed link
  /// state at DAP_Connect (executor context only).
  uint32_t connected_state_ = 0U;
  /// 分包 SUB_START 暂存条目所属的会话状态字（仅执行上下文读写）/ Packed link state
  /// owning staged SUB_START items (executor context only).
  uint32_t staged_state_ = 0U;
  const std::atomic<uint32_t>* usb_resets_ = nullptr;
  uint32_t usb_reset_base_ = 0U;
  /// 最近一次成功的 SUB_START 要的是紧凑帧 / The last successful SUB_START asked for
  /// compact frames.
  bool compact_frames_ = false;

  uint8_t extra_cmd_ = 0U;
  uint32_t extra_feature_ = 0U;
  uint32_t added_features_ = 0U;
  ExtraHandler extra_handler_ = nullptr;
  ExtraLength extra_length_ = nullptr;
  void* extra_ctx_ = nullptr;

 public:
  /// @brief 处理一条命令 / Handle one command.
  /// @note 只在 libxr DAP 执行上下文里调用（Executor 的钩子）/ Call only in the libxr DAP
  ///       execution context (Executor's hook).
  Result OnCommand(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
                   uint16_t& out);

  /// @brief 执行上下文每一轮调用：到了要采的节拍就采一帧 / Called once per round of the
  ///        execution context: samples one frame when a tick is due.
  /// @return true 时下一个要采的节拍已经到了 / True when the next tick is already due.
  bool Sample(Vendor::TickTimer& timer) { return sampler_.Sample(timer); }

  /// 是否有节拍到期要采 / Whether a tick is due.
  bool SampleDue() const { return sampler_.Due(); }

  /// @brief 是否正在采样 / Whether sampling runs.
  /// @note 任何上下文 / Any context.
  bool Sampling() const { return sampler_.Active(); }

  /// @brief 设置叫醒执行上下文的函数，节拍到了时由节拍中断调用；不设置时中断只计数 /
  ///        Set the function that wakes the execution context, called by the tick
  ///        interrupt when a tick is due; without it the interrupt only counts.
  /// @note 初始化时调用 / Call at initialisation.
  void SetWake(Vendor::WakeFn fn, void* ctx) { sampler_.SetWake(fn, ctx); }

  /// @brief 节拍定时器中断调用 / Called by the tick timer interrupt.
  /// @note 中断上下文 / Interrupt context.
  void OnTickIsr(uint32_t elapsed_ticks = 1U) { sampler_.OnTickIsr(elapsed_ticks); }

  /// @brief 执行上下文自旋节拍推进（无 ISR）/ Direct tick advance for ISR-free spin mode.
  void OnTickPoll(uint32_t elapsed_ticks = 1U) { sampler_.OnTickPoll(elapsed_ticks); }

 private:
  static bool KeepSampling(void* ctx, uint32_t epoch);

  void ClearStagedState()
  {
    staged_state_ = 0U;
    sampler_.ClearStaged();
  }

  bool HandleVendor(uint8_t cmd, const uint8_t* req, uint16_t len, uint8_t* resp,
                    uint16_t cap, uint16_t& out);
  bool CmdSubStart(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t& out);
  bool CmdSubCtrl(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t& out);
  /// @brief 取走采样缓冲里的帧，回复带头和帧 / Take frames from the sampling buffer; the
  ///        reply carries the head and the frames.
  /// @param req 请求 / Request.
  /// @param len 请求长度 / Request length.
  /// @param resp 回复缓冲 / Reply buffer.
  /// @param cap 回复缓冲容量 / Capacity of the reply buffer.
  /// @param out 回复长度 / Reply length.
  /// @note 不在采样时状态为 0x02，回复照样带头和剩下的帧，上位机据此知道采样已停（例如
  ///       会话结束）/ While not sampling the status is 0x02 and the reply still carries
  ///       the head and the frames left, so the host learns that sampling stopped (for
  ///       example because the session ended).
  bool CmdSubRead(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
                  uint16_t& out);

  Vendor::Sampler sampler_;
};

}  // namespace XrDap
