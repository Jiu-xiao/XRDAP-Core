// SPDX-License-Identifier: Apache-2.0
#pragma once

// 两块配对探针之间经无线的 DAP 会话。主机探针（接在电脑的 USB 上）把电脑的 DAP 命令经
// 无线转发出去，再把应答交回 USB；远端探针（接目标）执行它们。这个类决定探针现在是什么
// 角色，并处理控制口操作；具体的事在 host_link.hpp、channel_picker.hpp、remote_link.hpp、
// pairing.hpp 和 radio_port.hpp。包格式见 packet.hpp，会话规则见 session.hpp，设置和控制
// 口操作见 settings.hpp。
//
// 角色：AUTO 设置（默认）下，配对的探针没有自己的调试会话时当远端。USB 上的 DAP_Connect
// 开始一个会话：探针用新会话号 PING 对方，对方应答时会话走无线，直到下一个 DAP_Connect 或
// DAP_Disconnect；否则探针驱动自己的目标。会话不会自己在无线和有线之间切换，对方掉线时
// 命令很快失败，不会落到另一个目标上。LOCAL、HOST、REMOTE 设置固定角色。未配对的探针完全
// 不用无线：无论角色设置，它都是有线探针，也不执行无线收到的命令。
//
// 配对：RequestPairing()（例如按住按键 3 s）让探针配对至多 10 s，见 identity.hpp。配对
// 结束后设置重新生效，配对期间 USB 命令在本地执行。
//
// 上下文：所有成员只在执行上下文（单循环探针的主循环）里调用。Service() 每轮调用一次。
//
// A DAP session over the radio between two paired probes. The host probe (on the PC's
// USB) forwards the PC's DAP commands over the radio and returns the answers to USB; the
// remote probe (wired to the target) executes them. This class decides which role the
// probe has now and handles the control port operations; the work itself is in
// host_link.hpp, channel_picker.hpp, remote_link.hpp, pairing.hpp and radio_port.hpp.
// Packets: packet.hpp; session rules: session.hpp; settings and control port operations:
// settings.hpp.
//
// Roles. With the AUTO setting (the default) a paired probe serves the radio as a remote
// while it has no debug session of its own. DAP_Connect from USB starts a session: the
// probe pings its peer with a new session id, and when the peer answers the session runs
// over the radio until the next DAP_Connect or DAP_Disconnect; otherwise the probe drives
// its own target. A session does not switch between radio and wire on its own, so a peer
// that drops out makes the commands fail quickly instead of reaching another target. The
// LOCAL, HOST and REMOTE settings fix the role. An unpaired probe does not use the radio
// at all: it is a wired probe whatever its role setting, and never executes commands from
// the radio.
//
// Pairing: RequestPairing() (e.g. a key held for 3 s) puts the probe into pairing for up
// to 10 s, see identity.hpp. The settings apply again afterwards; USB commands run
// locally meanwhile.
//
// Context: every member is called in the execution context only (the main loop of a
// single-loop probe). Service() is called once per round.

#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "xrdap/control/control.hpp"
#include "xrdap/protocol/dap_cmd.hpp"
#include "xrdap/radio/forwarding.hpp"
#include "xrdap/radio/host_link.hpp"
#include "xrdap/radio/identity.hpp"
#include "xrdap/radio/pairing.hpp"
#include "xrdap/radio/peer_table.hpp"
#include "xrdap/radio/radio_port.hpp"
#include "xrdap/radio/remote_link.hpp"
#include "xrdap/radio/settings.hpp"
#include "xrdap/radio/transceiver.hpp"
#include "xrdap/radio/uart_channel.hpp"
#include "xrdap/session/transport.hpp"

namespace XrDap::Radio
{

struct EmptyMultiPeerState
{
};

/// 物理按键事件（由平台防抖后按单调时钟投递到执行上下文）/ Physical button events
/// delivered from the platform button task into the execution context.
enum class ButtonEventKind : uint8_t
{
  kPress = 0,
  kHold3s = 1,
  kHold6s = 2,
  kRelease = 3,
};

/// 物理长按手势状态（由执行上下文统一锁存与裁决）/ Physical button gesture stage
/// owned by the RadioLink execution context.
enum class ButtonGestureStage : uint8_t
{
  kIdle = 0,         ///< 无按压手势 / No active press gesture
  kPressed = 1,      ///< 已按下但未满 3 s（主机松手切槽）/ Held < 3 s
  kReadyToPair = 2,  ///< 满 3 s 琥珀就绪，松手触发配对 / Ready (>= 3 s); release pairs
  kConsumed6s = 3,   ///< 满 6 s 已消费（已清槽或空槽取消）/ Consumed at 6 s
};

struct MultiPeerState
{
  PeerTableData peers{};
  PeerStore* peer_store = nullptr;
  uint8_t online_mask = 0U;
  int8_t slot_rssi[kMaxPeerSlots] = {kRssiUnknown, kRssiUnknown, kRssiUnknown,
                                     kRssiUnknown, kRssiUnknown, kRssiUnknown,
                                     kRssiUnknown, kRssiUnknown};
  bool peers_save_dirty = false;
  uint32_t peers_save_due_us = 0U;

  bool usb_host_attached = true;
  bool usb_reapply_pending = false;
  uint8_t running_radio_slot = 0U;
  bool running_pure_remote = false;
  uint32_t slot_table_gen = 0U;
  uint8_t pair_target_slot = 0U;

  bool gesture_active = false;
  bool gesture_pure_remote = false;
  uint8_t gesture_slot = 0U;
  bool gesture_slot_valid = false;
  uint32_t gesture_gen = 0U;
  ButtonGestureStage gesture_stage = ButtonGestureStage::kIdle;

  uint32_t clear_feedback_seq = 0U;
  bool clear_feedback_cleared = false;
};

/// @brief 无线 DAP 会话 / DAP sessions over the radio.
/// @tparam RadioT 收发器驱动（transceiver.hpp）/ Transceiver driver (transceiver.hpp).
/// @tparam ExecT 命令执行器（Executor<DapT>）/ Command executor (Executor<DapT>).
/// @tparam WindowSize 空中并发窗口大小（1 = 原停等）/ In-flight air window depth (1 =
/// legacy).
/// @tparam UartChunkCap 无线串口子信道单包缓冲上限（默认 kUartMaxChunk = 512 B；RAM 紧张
///         平台如 SX1281 可按实际 MTU 传 237 B 节省内存）/ Radio UART chunk storage cap
///         (defaults to 512 B; RAM-tight SX1281 boards may pass 237 B).
/// @tparam PeerSlots 1 对多配对槽位数（1 = 传统单对端，8 = RMLINK-S3 1 对多）/
///         Peer slot count (1 = legacy 1:1, kMaxPeerSlots = RMLINK-S3 1-to-N).
template <typename RadioT, typename ExecT, uint8_t WindowSize = 1,
          uint16_t UartChunkCap = kUartMaxChunk, uint8_t PeerSlots = 1>
class RadioLink
{
  static_assert(PeerSlots == 1U || PeerSlots == kMaxPeerSlots,
                "PeerSlots must be 1 or kMaxPeerSlots");

 public:
  using TakeUsbFn = bool (*)(void* ctx, uint8_t* out, uint16_t cap, uint16_t& len,
                             uint32_t& epoch);
  using SubmitUsbFn = bool (*)(void* ctx, uint32_t epoch, const uint8_t* resp,
                               uint16_t len);
  using PeerMacFn = void (*)(void* ctx, bool has_peer, const uint8_t* peer_uid);

  /// 线程安全的状态灯快照（从原子状态字与单调切槽/反馈序号解码）/ Thread-safe status
  /// snapshot decoded from atomic state words + monotonic sequence numbers.
  struct StatusSnapshot
  {
    uint8_t active_slot = 0U;
    uint8_t valid_mask = 0U;
    uint8_t online_mask = 0U;
    bool host_wireless_active = false;
    Role role = Role::LOCAL;
    RoleSetting role_setting = RoleSetting::AUTO;
    PairState pair_state = PairState::IDLE;
    bool remote_active = false;
    uint32_t slot_switch_seq = 0U;
    bool pure_remote_mode = false;
    bool effective_valid = false;
    ButtonGestureStage gesture_stage = ButtonGestureStage::kIdle;
    bool gesture_slot_valid = false;
    uint32_t clear_feedback_seq = 0U;
    bool clear_feedback_cleared = false;
  };
  /// @param radio 收发器 / The transceiver.
  /// @param exec 执行器：远端经它执行命令，主机经它的转发钩子拿到 USB 命令 / The
  ///        executor: the remote executes commands through it, the host gets USB
  ///        commands through its forwarder hook.
  /// @param store 设置存储 / The settings store.
  /// @param uid 本机芯片 UID，kUidSize 字节 / This chip's UID, kUidSize bytes.
  /// @note 初始化时调用；参数的生命周期需长于本对象 / Call at initialisation; the
  ///       arguments must outlive this object.
  RadioLink(RadioT& radio, ExecT& exec, Store& store, const uint8_t* uid)
      : exec_(exec),
        store_(store),
        uid_(uid),
        port_(radio),
        host_(port_, settings_),
        remote_(port_, exec, &RadioLink::AnswerDoneHook, this),
        pairing_(port_, uid)
  {
  }

  RadioLink(const RadioLink&) = delete;
  RadioLink& operator=(const RadioLink&) = delete;

  /// @brief 注册异步 USB 管道回调，仅在 WindowSize > 1 且处于主机无线会话时使用。
  void SetUsbPipe(TakeUsbFn take, SubmitUsbFn submit, void* ctx)
  {
    usb_take_ = take;
    usb_submit_ = submit;
    usb_ctx_ = ctx;
  }

  /// @brief 注册射频硬件对端单播 MAC 更新钩子（在 Apply / Scan / Pairing
  /// 启动收发器前调用）/
  ///        Register a hook to update the radio driver's peer unicast MAC before
  ///        StartRadio() runs.
  void SetPeerMacHook(PeerMacFn fn, void* ctx)
  {
    peer_mac_fn_ = fn;
    peer_mac_ctx_ = ctx;
  }

  /// @brief 注册或注销无线串口后端；未注册时现有 DAP 路径零开销、零空口额外包 / Attach
  ///        or detach the wireless UART backend; when unset, the DAP path has zero
  ///        behavior change and zero extra air packets.
  void SetUartPort(UartPort* port)
  {
    const bool was_uart_only_auto =
        (setting_ == RoleSetting::AUTO) && !session_wireless_ && uart_wireless_;
    uart_port_ = port;
    uart_channel_.SetPort(port);
    RadioUartChannelBase* ch = (port != nullptr) ? &uart_channel_ : nullptr;
    host_.SetUartChannel(ch);
    remote_.SetUartChannel(ch);
    port_.SetExtraRx(port != nullptr ? &RadioLink::ExtraRxHook : nullptr, this);
    if (port == nullptr)
    {
      uart_active_ = false;
      uart_wireless_ = false;
      uart_probe_attempted_ = false;
      if (was_uart_only_auto && host_.Active())
      {
        if (host_.PeerLost())
        {
          host_.AbandonAndReturnToControl();
        }
        else
        {
          host_.Reset();
        }
      }
      if (!uart_detached_)
      {
        uart_detached_ = true;
        uart_host_epoch_ = host_.LeaseEpoch();
        uart_remote_epoch_ = remote_.LeaseEpoch();
      }
    }
    else
    {
      if (uart_detached_ && (host_.LeaseEpoch() != uart_host_epoch_ ||
                             remote_.LeaseEpoch() != uart_remote_epoch_))
      {
        uart_channel_.ResetSession();
      }
      uart_detached_ = false;
      uart_host_epoch_ = host_.LeaseEpoch();
      uart_remote_epoch_ = remote_.LeaseEpoch();
    }
  }

  /// @brief 通知串口活跃状态（如 CDC DTR 打开或本地流量活跃），允许在无 DAP_Connect 时
  ///        独立建立并维持无线会话 / Notify UART activity (e.g. CDC DTR open or traffic),
  ///        allowing an independent wireless session without DAP_Connect.
  void SetUartActive(bool active)
  {
    if (active && !uart_active_)
    {
      uart_probe_attempted_ = false;
    }
    uart_active_ = active;
  }

  bool UartActive() const { return uart_active_; }

  /// @brief 无线串口当前是否应走远端（false 时上层 UartRouter 回落本板 UART）/ Whether
  ///        UART traffic should route to the wireless peer (false tells UartRouter to
  ///        fall back to local board UART).
  bool UartUseRemote() const
  {
    return uart_port_ != nullptr && port_.Running() && !port_.Pairing() &&
           uart_wireless_ && host_.Active() && !host_.PeerLost() && host_.UartConfirmed();
  }

  /// @brief 向对端异步下发 UART 线缆参数（kUartConfig）/ Queue async UART line config
  ///        sync to peer.
  bool RequestUartConfig(const UartLineConfig& cfg)
  {
    return uart_port_ != nullptr && uart_channel_.RequestConfig(cfg);
  }

  const UartChannelStats& UartStats() const { return uart_channel_.GetStats(); }
  const RadioUartChannelBase& UartChannel() const { return uart_channel_; }
  RadioUartChannelBase& UartChannel() { return uart_channel_; }

  /// @brief 装上转发钩子并按设置启动 / Install the forwarder hook and start from the
  ///        settings.
  /// @param safe_mode 安全模式：不管设置是什么都不启动无线；读写设置仍交给 store，它可以
  ///        拒绝（控制口应答状态 2）/ Safe mode: the radio stays off whatever the
  ///        settings say; reading and writing them is still up to the store, which may
  ///        refuse (status 2 on the control port).
  /// @note 初始化时、命令开始执行之前调用一次 / Call once at initialisation, before
  ///       commands run.
  void Begin(const Settings& settings, bool safe_mode)
  {
    settings_ = settings;
    setting_ = settings.role;
    if constexpr (PeerSlots > 1U)
    {
      mp_.peers = MigrateLegacyPeer(settings);
      mp_.peer_store = nullptr;
      mp_.online_mask = 0U;
      mp_.pair_target_slot = 0U;
      for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
      {
        mp_.slot_rssi[i] = kRssiUnknown;
      }
      CancelActiveGesture();
    }
    safe_mode_ = safe_mode;
    pipe_barrier_pending_ = false;
    pipe_barrier_resp_pending_ = false;
    usb_poisoned_epoch_valid_ = false;
    exec_.SetForwarder(&RadioLink::ForwardHook, this);
    Apply();
  }

  /// @brief 1 对多模式启动：加载 8 槽配对表并与通用设置同步后生效 / Start with a
  ///        persisted 8-slot peer table (PeerSlots > 1 only).
  void BeginWithPeers(const Settings& settings, const PeerTableData& peers,
                      PeerStore& peer_store, bool safe_mode)
  {
    settings_ = settings;
    setting_ = settings.role;
    if constexpr (PeerSlots > 1U)
    {
      mp_.peers = peers;
      mp_.peer_store = &peer_store;
      if (mp_.peers.active_slot >= PeerSlots)
      {
        mp_.peers.active_slot = 0U;
      }
      mp_.pair_target_slot = mp_.peers.active_slot;
      mp_.online_mask = 0U;
      for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
      {
        mp_.slot_rssi[i] = kRssiUnknown;
      }
      mp_.peers_save_dirty = false;
      mp_.usb_reapply_pending = false;
      CancelActiveGesture();
      SyncActivePeerToSettings();
    }
    else
    {
      (void)peers;
      (void)peer_store;
    }
    safe_mode_ = safe_mode;
    pipe_barrier_pending_ = false;
    pipe_barrier_resp_pending_ = false;
    usb_poisoned_epoch_valid_ = false;
    exec_.SetForwarder(&RadioLink::ForwardHook, this);
    Apply();
  }

  /// @brief 通知当前 USB DAP 接口是否已被电脑主机稳定枚举配置；仅控制界面与纯远端模式，
  ///        不覆写持久的 RoleSetting::AUTO / Notify whether USB DAP interface is
  ///        configured by a host PC; selects Host-vs-pure-remote UX without mutating
  ///        RoleSetting::AUTO.
  void SetUsbHostAttached(bool attached)
  {
    if constexpr (PeerSlots > 1U)
    {
      if (attached == mp_.usb_host_attached)
      {
        return;
      }
      const bool was_pure_remote = IsPureRemoteMode();
      const uint8_t prev_eff_slot = EffectiveRadioSlot();
      mp_.usb_host_attached = attached;
      const bool now_pure_remote = IsPureRemoteMode();
      const uint8_t next_eff_slot = EffectiveRadioSlot();
      if (now_pure_remote != was_pure_remote || next_eff_slot != prev_eff_slot)
      {
        ++mp_.slot_table_gen;
        CancelActiveGesture();
        mp_.usb_reapply_pending =
            mp_.usb_reapply_pending || (next_eff_slot != prev_eff_slot);
      }
      if (mp_.usb_reapply_pending)
      {
        TryFlushUsbReapply();
      }
      PublishSnapshot();
    }
    else
    {
      (void)attached;
    }
  }

  /// @brief 由执行上下文统一处理物理按键事件（按下锁存槽位与代次、3 s 就绪、6 s
  ///        清槽/取消、松手执行配对或切槽）/ Handle physical button gesture events in
  ///        the execution context with slot-generation validation.
  void OnButtonEvent(ButtonEventKind kind, uint32_t held_ms = 0U)
  {
    if constexpr (PeerSlots <= 1U)
    {
      if (kind == ButtonEventKind::kHold3s && !port_.Pairing())
      {
        RequestPairing();
      }
      (void)held_ms;
      return;
    }
    else
    {
      if (port_.Pairing() || pair_requested_)
      {
        CancelActiveGesture();
        PublishSnapshot();
        return;
      }
      switch (kind)
      {
        case ButtonEventKind::kPress:
        {
          const bool pure_remote = IsPureRemoteMode();
          const uint8_t slot = pure_remote ? EffectiveRadioSlot() : mp_.peers.active_slot;
          mp_.gesture_active = true;
          mp_.gesture_pure_remote = pure_remote;
          mp_.gesture_slot = slot;
          mp_.gesture_slot_valid = (mp_.peers.slots[slot].valid != 0U);
          mp_.gesture_gen = mp_.slot_table_gen;
          mp_.gesture_stage = ButtonGestureStage::kPressed;
          break;
        }
        case ButtonEventKind::kHold3s:
        {
          if (!GestureStillValid() || mp_.gesture_stage != ButtonGestureStage::kPressed)
          {
            CancelActiveGesture();
            break;
          }
          mp_.gesture_stage = ButtonGestureStage::kReadyToPair;
          break;
        }
        case ButtonEventKind::kHold6s:
        {
          if (!GestureStillValid() ||
              mp_.gesture_stage == ButtonGestureStage::kConsumed6s)
          {
            CancelActiveGesture();
            break;
          }
          const uint8_t slot = mp_.gesture_slot;
          const bool was_valid = mp_.gesture_slot_valid;
          mp_.gesture_active = false;
          mp_.gesture_stage = ButtonGestureStage::kConsumed6s;
          bool cleared = false;
          if (was_valid)
          {
            cleared = ClearSlotInternal(slot, /*from_control_forward=*/false);
            mp_.gesture_active = false;
            mp_.gesture_stage = ButtonGestureStage::kConsumed6s;
          }
          mp_.clear_feedback_cleared = cleared;
          ++mp_.clear_feedback_seq;
          break;
        }
        case ButtonEventKind::kRelease:
        {
          const ButtonGestureStage stage = mp_.gesture_stage;
          const bool pure_remote = mp_.gesture_pure_remote;
          const uint8_t slot = mp_.gesture_slot;
          const bool slot_valid = mp_.gesture_slot_valid;
          const bool still_valid = GestureStillValid();
          CancelActiveGesture();
          if (!still_valid || stage == ButtonGestureStage::kConsumed6s ||
              stage == ButtonGestureStage::kIdle)
          {
            break;
          }
          if (stage == ButtonGestureStage::kReadyToPair && held_ms < 6000U)
          {
            RequestPairingForSlot(pure_remote ? (slot_valid ? slot : 0U) : slot);
          }
          else if (stage == ButtonGestureStage::kPressed && !pure_remote &&
                   held_ms >= 50U && held_ms < 1500U)
          {
            CycleSlot();
          }
          break;
        }
      }
      PublishSnapshot();
    }
  }

  /// @brief 队列溢出等异常恢复时撤销尚未完成的本地物理手势 / Cancel any active button
  ///        gesture (used when the cross-core queue overflows).
  void CancelButtonGesture()
  {
    if constexpr (PeerSlots > 1U)
    {
      CancelActiveGesture();
      PublishSnapshot();
    }
  }

  /// @brief 物理按键短按切换下一槽位（循环 0..PeerSlots-1，防抖写 NVS，零停机立即切换）/
  ///        Cycle active_slot across 0..PeerSlots-1 (physical short-press key), with
  ///        debounced NVS persistence and instant transceiver switch.
  void CycleSlot()
  {
    if constexpr (PeerSlots > 1U)
    {
      const uint8_t next = static_cast<uint8_t>((mp_.peers.active_slot + 1U) % PeerSlots);
      (void)SelectSlot(next, /*defer_nvs_save=*/true, /*from_control_forward=*/false);
    }
  }

  bool PendingPeerSave() const
  {
    if constexpr (PeerSlots > 1U)
    {
      return mp_.peers_save_dirty;
    }
    return false;
  }

  /// @brief 尝试无锁原子读取同代快照；仅当 3 个状态字同代一致时写入 `out` 并返回 true /
  ///        Try reading a consistent same-generation snapshot; updates `out` and returns
  ///        true only on clean seqlock match.
  bool TryReadStatusSnapshot(StatusSnapshot& out) const
  {
    for (int attempt = 0; attempt < 32; ++attempt)
    {
      const uint32_t s1 = snap_seq_.load(std::memory_order_acquire);
      if ((s1 & 1U) != 0U)
      {
        continue;
      }
      const uint32_t w0 = snap_w0_.load(std::memory_order_relaxed);
      const uint32_t w1 = snap_w1_.load(std::memory_order_relaxed);
      const uint32_t w2 = snap_w2_.load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_seq_cst);
      const uint32_t s2 = snap_seq_.load(std::memory_order_relaxed);
      if (s1 == s2)
      {
        StatusSnapshot s{};
        s.active_slot = static_cast<uint8_t>(w0 & 0x07U);
        s.valid_mask = static_cast<uint8_t>((w0 >> 3) & 0xFFU);
        s.online_mask = static_cast<uint8_t>((w0 >> 11) & 0xFFU);
        s.host_wireless_active = ((w0 >> 19) & 0x01U) != 0U;
        s.role = static_cast<Role>((w0 >> 20) & 0x03U);
        s.pair_state = static_cast<PairState>((w0 >> 22) & 0x03U);
        s.remote_active = ((w0 >> 24) & 0x01U) != 0U;
        s.role_setting = static_cast<RoleSetting>((w0 >> 25) & 0x03U);
        s.pure_remote_mode = (w1 & 0x01U) != 0U;
        s.effective_valid = ((w1 >> 1) & 0x01U) != 0U;
        s.gesture_stage = static_cast<ButtonGestureStage>((w1 >> 2) & 0x03U);
        s.gesture_slot_valid = ((w1 >> 4) & 0x01U) != 0U;
        s.clear_feedback_cleared = ((w1 >> 5) & 0x01U) != 0U;
        s.clear_feedback_seq = (w1 >> 6);
        s.slot_switch_seq = w2;
        out = s;
        return true;
      }
    }
    return false;
  }

  StatusSnapshot ReadStatusSnapshot() const
  {
    StatusSnapshot s{};
    for (int retry = 0; retry < 4; ++retry)
    {
      if (TryReadStatusSnapshot(s))
      {
        return s;
      }
    }
    return s;
  }

  /// @brief 主循环每轮调用：配对、远端应答与执行、主机心跳 / Call every round of the main
  ///        loop: pairing, the remote's answers and commands, the host's heartbeat.
  /// @return 无线在用、主循环不应等待时为 true / true while the radio is in use and the
  ///         main loop should not wait.
  bool Service()
  {
    if constexpr (PeerSlots > 1U)
    {
      if (mp_.peers_save_dirty &&
          static_cast<int32_t>(NowUs() - mp_.peers_save_due_us) >= 0)
      {
        const Settings persisted =
            BuildSettingsForSlot(mp_.peers, mp_.peers.active_slot, settings_);
        if (SavePeersAndSettingsNow(mp_.peers, persisted))
        {
          mp_.peers_save_dirty = false;
        }
        else
        {
          mp_.peers_save_due_us = NowUs() + kSlotSaveDebounceUs;
        }
      }
      if (mp_.usb_reapply_pending)
      {
        TryFlushUsbReapply();
      }
    }
    if (pair_requested_ && !port_.Pairing() && !remote_.Answering())
    {
      pair_requested_ = false;
      StartPairing();
    }
    if (port_.Pairing())
    {
      if (pairing_.Serve())
      {
        FinishPairing();
      }
      PublishSnapshot();
      return true;
    }
    if (!port_.Running())
    {
      if (radio_start_failed_ && !safe_mode_ && settings_.paired != 0U &&
          setting_ != RoleSetting::LOCAL)
      {
        port_.Radio().Poll();
        if (static_cast<int32_t>(NowUs() - radio_retry_due_us_) >= 0)
        {
          InvokePeerMacHook(true, settings_.peer_uid);
          if (StartRadio(settings_.rate, PairIdentity(settings_.link_id)))
          {
            port_.SetRunning(true);
            radio_start_failed_ = false;
          }
          else
          {
            radio_retry_due_us_ = NowUs() + kStartRetryIntervalUs;
          }
        }
        PublishSnapshot();
        return true;
      }
      PublishSnapshot();
      return false;
    }
    if (setting_ == RoleSetting::AUTO && session_local_ &&
        NowUs() - last_usb_us_ >= kLocalSessionIdleUs)
    {
      session_local_ = false;
    }
    if constexpr (WindowSize > 1U)
    {
      if (PipelineActive() || InFlight() > 0U)
      {
        PumpUsbPipeline();
      }
    }
    if (uart_port_ != nullptr)
    {
      MaintainUartSession();
    }
    switch (CurrentRole())
    {
      case Role::HOST:
        host_.Serve(NowUs());
        if (uart_port_ != nullptr)
        {
          ReconcileUartHostState();
        }
        break;
      case Role::REMOTE:
        remote_.Serve();
        break;
      case Role::LOCAL:
      default:
        break;
    }
    if constexpr (PeerSlots > 1U)
    {
      if (mp_.usb_reapply_pending)
      {
        TryFlushUsbReapply();
      }
    }
    UpdateLivePeerStatus();
    PublishSnapshot();
    return true;
  }

  bool PipelineActive() const
  {
    return WindowSize > 1U && usb_take_ != nullptr && port_.Running() &&
           !port_.Pairing() &&
           (setting_ == RoleSetting::HOST ||
            (setting_ == RoleSetting::AUTO && session_wireless_));
  }

  uint8_t InFlight() const
  {
    return static_cast<uint8_t>(
        host_.InFlight() +
        ((pipe_barrier_pending_ || pipe_barrier_resp_pending_) ? 1U : 0U));
  }

  bool PipelineHot() const
  {
    return port_.Running() && !port_.Pairing() && host_.HasPendingTx() &&
           !port_.Radio().Sending();
  }

  bool Running() const { return port_.Running(); }
  bool PairingActive() const { return pair_requested_ || port_.Pairing(); }
  uint32_t PairingEpoch() const { return pairing_epoch_.load(std::memory_order_acquire); }
  bool NeedsServiceNow() const
  {
    bool uart_needs = false;
    if (uart_port_ != nullptr && port_.Running() && !port_.Pairing() &&
        !port_.Radio().Sending())
    {
      const uint32_t now = NowUs();
      const uint16_t max_payload = static_cast<uint16_t>(port_.Radio().MaxPayload());
      const Role role = CurrentRole();
      const bool probe_due =
          uart_active_ && !host_.UartConfirmed() && !session_local_ &&
          !remote_.Active() &&
          (setting_ == RoleSetting::AUTO || setting_ == RoleSetting::HOST) &&
          (!host_.Active() || !host_.PeerLost()) &&
          (!uart_probe_attempted_ ||
           static_cast<uint32_t>(now - last_uart_probe_us_) >= kUartProbeIntervalUs);
      const bool host_uart_ready =
          role == Role::HOST && host_.Active() && !host_.PeerLost() &&
          (host_.UartConfirmed() ? uart_channel_.HasImmediateWork(now, max_payload, false)
                                 : host_.UartProbePending());
      const bool remote_uart_ready =
          role == Role::REMOTE && remote_.Active() && remote_.UartConfirmed() &&
          uart_channel_.HasImmediateWork(now, max_payload, true);
      uart_needs = probe_due || host_uart_ready || remote_uart_ready;
    }
    return pair_requested_ || port_.Pairing() || radio_start_failed_ ||
           PipelineActive() || InFlight() > 0U || uart_needs ||
           (!port_.Radio().Sending() &&
            (remote_.Answering() || remote_.HasQueuedAnswer()));
  }

  /// @brief 下一轮 Service()
  /// 开始配对（重新绑定当前活动槽）；若已在配对中则忽略（不排队）/
  ///        Start pairing on the current active slot in the next Service(); ignored when
  ///        already pairing.
  void RequestPairing()
  {
    if (port_.Pairing() || pair_requested_)
    {
      return;
    }
    if constexpr (PeerSlots > 1U)
    {
      mp_.pair_target_slot = mp_.peers.active_slot;
    }
    RequestPairingInternal();
  }

  /// @brief 处理本类的控制口操作（settings.hpp 的 Op）/ Handle this class's control port
  ///        operations (Op in settings.hpp).
  /// @return 是本类的操作、应答已填好时为 true；别的 op 返回 false，由平台处理 / true
  ///         when the op is one of this class's and the answer is filled in; false for
  ///         other ops, which the platform handles.
  bool HandleControl(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
                     uint16_t& out)
  {
    if (req == nullptr || len < 1U || !IsOwnOp(req[0]))
    {
      return false;
    }
    const uint8_t op = req[0];
    if (cap < 2U)
    {
      out = 0U;
      return true;
    }
    // 配对占用着射频或已请求配对（0x21 只读槽位列表也允许查询）。 / Pairing holds the
    // radio or is already pending.
    if ((port_.Pairing() || pair_requested_) && op != Op::kSettings && op != Op::kStats &&
        !(PeerSlots > 1U && op == Op::kPeers))
    {
      out = Reply(resp, op, Status::kBusy, cap);
      return true;
    }
    out = HandleOp(op, req, len, resp, cap);
    return true;
  }

  /// 当前角色 / Current role.
  Role CurrentRole() const
  {
    if (!port_.Running())
    {
      return Role::LOCAL;
    }
    switch (setting_)
    {
      case RoleSetting::LOCAL:
        return Role::LOCAL;
      case RoleSetting::HOST:
        return Role::HOST;
      case RoleSetting::REMOTE:
        return Role::REMOTE;
      case RoleSetting::AUTO:
      default:
      {
        // 主机会话空闲结束（H3）后探针重新服务无线；工具接着发的命令仍然转发，不会落到
        // 本地目标上。 / After the host session ended on idle (H3) the probe serves the
        // radio again; commands a tool sends later are still forwarded and do not reach
        // the local target.
        const bool host_want = session_wireless_ || uart_wireless_;
        return host_want && host_.Active()    ? Role::HOST
               : host_want || !session_local_ ? Role::REMOTE
                                              : Role::LOCAL;
      }
    }
  }

  /// 远端会话打开（对方经无线在用本探针）/ A remote session is open (the peer drives this
  /// probe over the radio).
  bool RemoteActive() const { return port_.Running() && remote_.Active(); }
  /// 远端会话已确认当前主机支持无线 UART 子信道 / Active remote session has confirmed
  /// peer UART subchannel capability.
  bool RemoteUartActive() const { return port_.Running() && remote_.UartConfirmed(); }

  /// 配对状态 / Pairing state.
  PairState Pairing() const { return pair_state_; }

 private:
  // 有线会话这么久没有命令就结束，探针重新服务无线（工具退出时没发 DAP_Disconnect）。
  // A wired session without a command for this long ends, and the probe serves the
  // radio again (a tool that quit without DAP_Disconnect).
  static constexpr uint32_t kLocalSessionIdleUs = 5'000'000;
  static constexpr uint32_t kUsbSubmitTimeoutUs = 100'000U;
  static constexpr uint32_t kUartProbeIntervalUs = 1'000'000U;

  static void ExtraRxHook(void* ctx, const uint8_t* packet, int size, uint32_t now_us)
  {
    auto* self = static_cast<RadioLink*>(ctx);
    if (self->uart_port_ != nullptr)
    {
      (void)self->host_.ReceiveHostUartPacket(packet, size, now_us);
    }
  }

  void MaintainUartSession()
  {
    if (!uart_active_)
    {
      return;
    }
    const uint32_t now = NowUs();
    if (host_.Active() && !host_.PeerLost())
    {
      if (host_.UartConfirmed())
      {
        uart_wireless_ = true;
        host_.KeepAlive(now);
        return;
      }
      if (!uart_probe_attempted_ ||
          static_cast<uint32_t>(now - last_uart_probe_us_) >= kUartProbeIntervalUs)
      {
        last_uart_probe_us_ = now;
        uart_probe_attempted_ = true;
        if (host_.InFlight() > 0U)
        {
          host_.RequestUartProbe();
        }
        else if (host_.ConfirmUartSubchannel())
        {
          uart_wireless_ = true;
          host_.KeepAlive(now);
        }
        else
        {
          uart_wireless_ = false;
          if (setting_ == RoleSetting::AUTO && !session_wireless_)
          {
            host_.Reset();
            uart_channel_.ResetSession();
          }
        }
      }
      return;
    }
    if (host_.Active() && host_.PeerLost())
    {
      if (!session_wireless_ && host_.InFlight() == 0U &&
          (setting_ == RoleSetting::AUTO || setting_ == RoleSetting::HOST))
      {
        host_.AbandonAndReturnToControl();
        uart_wireless_ = false;
        uart_channel_.ResetSession();
      }
      else
      {
        return;
      }
    }
    if (host_.Active() || session_local_ || remote_.Active() ||
        (setting_ != RoleSetting::AUTO && setting_ != RoleSetting::HOST))
    {
      return;
    }
    if (!uart_probe_attempted_ ||
        static_cast<uint32_t>(now - last_uart_probe_us_) >= kUartProbeIntervalUs)
    {
      last_uart_probe_us_ = now;
      uart_probe_attempted_ = true;
      if (host_.ReachPeer())
      {
        uart_channel_.ResetSession();
        if (host_.ConfirmUartSubchannel())
        {
          uart_wireless_ = true;
        }
        else
        {
          host_.Reset();
          uart_wireless_ = false;
        }
      }
      else
      {
        host_.Abandon();
        uart_wireless_ = false;
      }
    }
  }

  void ReconcileUartHostState()
  {
    if (!uart_wireless_)
    {
      return;
    }
    if (!host_.Active())
    {
      uart_wireless_ = false;
      uart_channel_.ResetSession();
      return;
    }
    if (host_.InFlight() > 0U)
    {
      return;
    }
    if (!host_.UartConfirmed() && !host_.UartProbePending())
    {
      uart_wireless_ = false;
    }
    if (setting_ == RoleSetting::AUTO && !session_wireless_ &&
        (host_.PeerLost() || !uart_wireless_))
    {
      if (host_.PeerLost())
      {
        host_.AbandonAndReturnToControl();
      }
      else
      {
        host_.Reset();
      }
      uart_wireless_ = false;
      uart_channel_.ResetSession();
      last_uart_probe_us_ = NowUs();
      uart_probe_attempted_ = true;
    }
    else if (setting_ == RoleSetting::HOST && !session_wireless_ && host_.PeerLost())
    {
      host_.AbandonAndReturnToControl();
      uart_wireless_ = false;
      uart_channel_.ResetSession();
      last_uart_probe_us_ = NowUs();
      uart_probe_attempted_ = true;
    }
  }

  static constexpr uint32_t kSlotSaveDebounceUs = 600'000U;
  static constexpr uint32_t kPeerScanPingUs = 12'000U;
  static constexpr uint32_t kStartRetryIntervalUs = 500'000U;

  void RequestPairingInternal()
  {
    if (port_.Pairing() || pair_requested_)
    {
      return;
    }
    const uint32_t cur = pairing_epoch_.load(std::memory_order_relaxed);
    if ((cur & 1U) == 0U)
    {
      pairing_epoch_.store(cur + 1U, std::memory_order_release);
    }
    pair_requested_ = true;
  }

  void RequestPairingForSlot(uint8_t slot)
  {
    if (port_.Pairing() || pair_requested_)
    {
      return;
    }
    if constexpr (PeerSlots > 1U)
    {
      mp_.pair_target_slot = (slot < PeerSlots) ? slot : mp_.peers.active_slot;
    }
    else
    {
      (void)slot;
    }
    RequestPairingInternal();
  }

  void EndPairingEpoch()
  {
    const uint32_t cur = pairing_epoch_.load(std::memory_order_relaxed);
    if ((cur & 1U) != 0U)
    {
      pairing_epoch_.store(cur + 1U, std::memory_order_release);
    }
  }

  static bool IsOwnOp(uint8_t op)
  {
    if (op == Op::kRole || op == Op::kStats || op == Op::kSettings ||
        op == Op::kSetRole || op == Op::kSetRate || op == Op::kUnpair ||
        op == Op::kChannel || op == Op::kPair || op == Op::kForward)
    {
      return true;
    }
    if constexpr (PeerSlots > 1U)
    {
      return op == Op::kPeers || op == Op::kSelectSlot || op == Op::kSetAlias ||
             op == Op::kClearSlot || op == Op::kScanPeers;
    }
    return false;
  }

  void InvokePeerMacHook(bool has_peer, const uint8_t* peer_uid)
  {
    if (peer_mac_fn_ != nullptr)
    {
      peer_mac_fn_(peer_mac_ctx_, has_peer, peer_uid);
    }
  }

  bool IsPureRemoteMode() const
  {
    if constexpr (PeerSlots > 1U)
    {
      return (setting_ == RoleSetting::REMOTE) ||
             (setting_ == RoleSetting::AUTO && !mp_.usb_host_attached);
    }
    return setting_ == RoleSetting::REMOTE;
  }

  uint8_t EffectiveRadioSlot() const
  {
    if constexpr (PeerSlots > 1U)
    {
      if (IsPureRemoteMode() && mp_.peers.slots[mp_.peers.active_slot].valid == 0U)
      {
        const int first = PeerTableFirstValidSlot(mp_.peers);
        if (first >= 0)
        {
          return static_cast<uint8_t>(first);
        }
      }
      return mp_.peers.active_slot;
    }
    return 0U;
  }

  void CancelActiveGesture()
  {
    if constexpr (PeerSlots > 1U)
    {
      mp_.gesture_active = false;
      mp_.gesture_stage = ButtonGestureStage::kIdle;
    }
  }

  bool GestureStillValid() const
  {
    if constexpr (PeerSlots > 1U)
    {
      return mp_.gesture_active && !port_.Pairing() && !pair_requested_ &&
             mp_.gesture_gen == mp_.slot_table_gen &&
             mp_.gesture_pure_remote == IsPureRemoteMode();
    }
    return false;
  }

  void TryFlushUsbReapply()
  {
    if constexpr (PeerSlots > 1U)
    {
      if (!mp_.usb_reapply_pending || port_.Pairing() || remote_.Active() ||
          remote_.Answering() || host_.Active() || session_local_ || session_wireless_ ||
          uart_wireless_)
      {
        return;
      }
      mp_.usb_reapply_pending = false;
      Apply();
    }
  }

  Settings BuildSettingsForSlot(const PeerTableData& table, uint8_t slot,
                                const Settings& base) const
  {
    Settings s = base;
    if constexpr (PeerSlots > 1U)
    {
      const PeerSlot& ps = table.slots[slot];
      s.paired = (ps.valid != 0U) ? 1U : 0U;
      s.link_id = (ps.valid != 0U) ? ps.link_id : 0U;
      if (ps.valid != 0U)
      {
        std::memcpy(s.peer_uid, ps.peer_uid, kUidSize);
      }
      else
      {
        std::memset(s.peer_uid, 0, kUidSize);
      }
    }
    return s;
  }

  void SyncActivePeerToSettings()
  {
    if constexpr (PeerSlots > 1U)
    {
      const uint8_t eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      settings_ = BuildSettingsForSlot(mp_.peers, eff_slot, settings_);
    }
  }

  bool SavePeersAndSettingsNow(const PeerTableData& table, const Settings& settings)
  {
    if constexpr (PeerSlots > 1U)
    {
      if (mp_.peer_store != nullptr)
      {
        return mp_.peer_store->SavePeersAndSettings(table, settings, store_);
      }
    }
    return store_.Save(settings);
  }

  void UpdateLivePeerStatus()
  {
    if constexpr (PeerSlots > 1U)
    {
      const uint8_t eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      const uint8_t bit = static_cast<uint8_t>(1U << eff_slot);
      if (mp_.peers.slots[eff_slot].valid == 0U)
      {
        mp_.online_mask = static_cast<uint8_t>(mp_.online_mask & ~bit);
        mp_.slot_rssi[eff_slot] = kRssiUnknown;
        return;
      }
      if (host_.Active())
      {
        if (host_.PeerLost())
        {
          mp_.online_mask = static_cast<uint8_t>(mp_.online_mask & ~bit);
          mp_.slot_rssi[eff_slot] = kRssiUnknown;
        }
        else
        {
          mp_.online_mask = static_cast<uint8_t>(mp_.online_mask | bit);
          const int8_t r = RadioPeerRssi<RadioT>::Read(port_.Radio());
          if (r != kRssiUnknown)
          {
            mp_.slot_rssi[eff_slot] = r;
          }
        }
      }
    }
  }

  void PublishSnapshot()
  {
    uint8_t active = 0U;
    uint8_t valid = settings_.paired != 0U ? 1U : 0U;
    uint8_t online = 0U;
    uint32_t ui_packed = 0U;
    if constexpr (PeerSlots > 1U)
    {
      active = mp_.peers.active_slot & 0x07U;
      valid = PeerTableValidMask(mp_.peers);
      online = mp_.online_mask;
      const uint8_t eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      const bool eff_valid = mp_.peers.slots[eff_slot].valid != 0U;
      const bool pure_remote =
          mp_.usb_reapply_pending ? mp_.running_pure_remote : IsPureRemoteMode();
      ui_packed = (pure_remote ? 1U : 0U) | (eff_valid ? (1U << 1) : 0U) |
                  ((static_cast<uint32_t>(mp_.gesture_stage) & 0x03U) << 2) |
                  (mp_.gesture_slot_valid ? (1U << 4) : 0U) |
                  (mp_.clear_feedback_cleared ? (1U << 5) : 0U) |
                  ((mp_.clear_feedback_seq & 0x03FFFFFFU) << 6);
    }
    const bool host_wire =
        port_.Running() && !port_.Pairing() && host_.Active() && !host_.PeerLost() &&
        (setting_ == RoleSetting::HOST || session_wireless_ || uart_wireless_);
    const uint32_t role_bits = static_cast<uint32_t>(CurrentRole()) & 0x03U;
    const uint32_t pair_bits = static_cast<uint32_t>(pair_state_) & 0x03U;
    const uint32_t role_set_bits = static_cast<uint32_t>(setting_) & 0x03U;
    const uint32_t packed =
        static_cast<uint32_t>(active) | (static_cast<uint32_t>(valid) << 3) |
        (static_cast<uint32_t>(online) << 11) | (host_wire ? (1U << 19) : 0U) |
        (role_bits << 20) | (pair_bits << 22) | (RemoteActive() ? (1U << 24) : 0U) |
        (role_set_bits << 25);
    const uint32_t seq = snap_seq_.load(std::memory_order_relaxed);
    snap_seq_.store(seq + 1U, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    snap_w0_.store(packed, std::memory_order_relaxed);
    snap_w1_.store(ui_packed, std::memory_order_relaxed);
    snap_w2_.store(slot_switch_seq_val_, std::memory_order_relaxed);
    snap_seq_.store(seq + 2U, std::memory_order_release);
  }

  bool StartRadio(Rate rate, const Identity& identity)
  {
    remote_.FinishAnswer();
    return port_.Start(rate, identity);
  }

  // 应用设置（或 Op::kRole 临时指定的角色）：未配对、LOCAL 或安全模式时不用无线（R4：
  // 远端会话结束）。
  // Apply the settings (or the role Op::kRole set for the time being): no radio when
  // unpaired, LOCAL or in safe mode (R4: a remote session ends).
  void Apply()
  {
    DrainUsbPipeline();
    ResetSessions();
    setting_ = settings_.role;
    if (role_override_pending_)
    {
      role_override_pending_ = false;
      setting_ = override_role_ == Role::HOST     ? RoleSetting::HOST
                 : override_role_ == Role::REMOTE ? RoleSetting::REMOTE
                                                  : RoleSetting::LOCAL;
    }
    if constexpr (PeerSlots > 1U)
    {
      mp_.usb_reapply_pending = false;
      SyncActivePeerToSettings();
      mp_.running_radio_slot = EffectiveRadioSlot();
      mp_.running_pure_remote = IsPureRemoteMode();
    }
    const bool radio_enabled =
        settings_.paired != 0U && setting_ != RoleSetting::LOCAL && !safe_mode_;
    InvokePeerMacHook(radio_enabled, radio_enabled ? settings_.peer_uid : nullptr);
    if (radio_enabled)
    {
      const bool started = StartRadio(settings_.rate, PairIdentity(settings_.link_id));
      port_.SetRunning(started);
      if (!started)
      {
        radio_start_failed_ = true;
        radio_retry_due_us_ = NowUs() + kStartRetryIntervalUs;
      }
      else
      {
        radio_start_failed_ = false;
      }
    }
    else
    {
      remote_.FinishAnswer();
      port_.SetRunning(false);
      radio_start_failed_ = false;
    }
    remote_.Reset();
    PublishSnapshot();
  }

  void ResetSessions()
  {
    session_wireless_ = false;
    session_local_ = false;
    uart_wireless_ = false;
    host_.Reset();
    uart_channel_.ResetSession();
  }

  static void AnswerDoneHook(void* ctx) { static_cast<RadioLink*>(ctx)->Apply(); }

  // 改设置的请求要先应答：经无线来的等应答发出后再生效，USB 来的立即生效。
  // A request that changes the settings answers first: one from the radio takes effect
  // once its answer is out, one from USB at once.
  void ApplyAfterAnswer()
  {
    if (remote_.Executing())
    {
      remote_.DeferUntilAnswered();
    }
    else
    {
      Apply();
    }
  }

  static bool ForwardHook(void* ctx, Transport t, const uint8_t* req, uint16_t len,
                          uint8_t* resp, uint16_t cap, uint16_t& out)
  {
    return static_cast<RadioLink*>(ctx)->OnUsbCommand(t, req, len, resp, cap, out);
  }

  // USB 来的 DAP 命令：经无线转发并填好应答时为 true；在本地执行时为 false。远端执行的
  // 无线命令也经过这里（Transport::RADIO），一律本地执行。
  // A DAP command from USB: true when it was forwarded over the radio and the answer is
  // filled in; false when it runs locally. Commands the remote executes for the radio
  // pass here too (Transport::RADIO) and always run locally.
  bool OnUsbCommand(Transport t, const uint8_t* req, uint16_t len, uint8_t* resp,
                    uint16_t cap, uint16_t& out)
  {
    if (t != Transport::USB || port_.Pairing() || len == 0U)
    {
      return false;
    }
    if (!port_.Running())
    {
      if (setting_ == RoleSetting::HOST && settings_.paired != 0U && !safe_mode_)
      {
        out = HostLink<RadioT, WindowSize>::FailResponse(req, resp, cap);
        return true;
      }
      return false;
    }
    last_usb_us_ = NowUs();
    switch (setting_)
    {
      case RoleSetting::HOST:
      {
        const bool keep_for_uart =
            uart_port_ != nullptr && uart_active_ && host_.UartConfirmed();
        (void)host_.Forward(req, len, resp, cap, out, false, keep_for_uart);
        if (IsCommand(req, len, DapCmd::DISCONNECT) &&
            (!keep_for_uart || !host_.UartConfirmed()) && host_.Active())
        {
          if (host_.PeerLost())
          {
            host_.AbandonAndReturnToControl();
          }
          else
          {
            host_.Reset();
          }
        }
        return true;
      }
      case RoleSetting::LOCAL:
      case RoleSetting::REMOTE:
        return false;
      case RoleSetting::AUTO:
      default:
        break;
    }
    // DAP_Info 在两块探针上相同；工具连接前就会问。 / DAP_Info is the same on both
    // probes; tools ask it before they connect.
    if (IsCommand(req, len, DapCmd::INFO))
    {
      return false;
    }
    if (IsCommand(req, len, DapCmd::CONNECT))
    {
      // 新会话：上一个会话（如果有）对远端也结束了。 / A new session: the previous one
      // (if any) is over for the remote too.
      ResetSessions();
      session_wireless_ = host_.ReachPeer();
      session_local_ = !session_wireless_;
      if (session_wireless_)
      {
        if (uart_port_ != nullptr)
        {
          uart_channel_.ResetSession();
          if (uart_active_)
          {
            uart_probe_attempted_ = false;
          }
        }
        for (uint8_t i = 0; i < SettingsReplay::kSettings; ++i)
        {
          if (replay_.Size(i) == 0U)
          {
            continue;
          }
          uint8_t ignored[16];
          uint16_t ignored_len = 0;
          (void)host_.Forward(replay_.Data(i), replay_.Size(i), ignored, sizeof(ignored),
                              ignored_len, false);
        }
      }
      else
      {
        host_.Abandon();  // 没人应答：不走无线 / nobody answered
      }
    }
    replay_.Note(req, len);
    if (!session_wireless_)
    {
      if (IsCommand(req, len, DapCmd::DISCONNECT))
      {
        session_local_ = false;
      }
      return false;
    }
    const bool keep_for_uart =
        uart_port_ != nullptr && uart_active_ && host_.UartConfirmed();
    (void)host_.Forward(req, len, resp, cap, out, false, keep_for_uart);
    if (IsCommand(req, len, DapCmd::DISCONNECT))
    {
      session_wireless_ = false;
      if (keep_for_uart && host_.Active() && host_.UartConfirmed())
      {
        uart_wireless_ = true;
      }
      else
      {
        uart_wireless_ = false;
        if (host_.Active())
        {
          if (host_.PeerLost())
          {
            host_.AbandonAndReturnToControl();
          }
          else
          {
            host_.Reset();
          }
        }
      }
    }
    const bool res = true;
    PublishSnapshot();
    return res;
  }

  bool ClearSlotInternal(uint8_t target, bool from_control_forward)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)target;
      (void)from_control_forward;
      return false;
    }
    else
    {
      const uint8_t prev_eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      PeerTableData updated = mp_.peers;
      if (target == 0xFFU)
      {
        for (uint8_t i = 0U; i < PeerSlots; ++i)
        {
          updated.slots[i] = PeerSlot{};
        }
      }
      else if (target < PeerSlots)
      {
        updated.slots[target] = PeerSlot{};
      }
      else
      {
        return false;
      }
      const Settings updated_settings =
          BuildSettingsForSlot(updated, updated.active_slot, settings_);
      if (!SavePeersAndSettingsNow(updated, updated_settings))
      {
        return false;
      }
      mp_.peers_save_dirty = false;
      mp_.peers = updated;
      const uint8_t next_eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      const bool active_affected =
          (target == 0xFFU) || (target == prev_eff_slot) ||
          (!mp_.usb_reapply_pending &&
           (target == mp_.peers.active_slot || next_eff_slot != prev_eff_slot));
      SyncActivePeerToSettings();
      if (target == 0xFFU)
      {
        mp_.online_mask = 0U;
        for (uint8_t i = 0U; i < PeerSlots; ++i)
        {
          mp_.slot_rssi[i] = kRssiUnknown;
        }
      }
      else
      {
        mp_.online_mask = static_cast<uint8_t>(mp_.online_mask & ~(1U << target));
        mp_.slot_rssi[target] = kRssiUnknown;
      }
      ++mp_.slot_table_gen;
      CancelActiveGesture();
      if (active_affected)
      {
        if (from_control_forward)
        {
          ApplyAfterAnswer();
        }
        else
        {
          Apply();
        }
      }
      else
      {
        PublishSnapshot();
      }
      return true;
    }
  }

  bool SelectSlot(uint8_t slot, bool defer_nvs_save, bool from_control_forward)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)slot;
      (void)defer_nvs_save;
      (void)from_control_forward;
      return false;
    }
    else
    {
      if (slot >= PeerSlots || port_.Pairing())
      {
        return false;
      }
      const bool changed = (slot != mp_.peers.active_slot);
      if (defer_nvs_save)
      {
        if (changed)
        {
          DrainUsbPipeline();
          if (host_.Active())
          {
            if (host_.PeerLost())
            {
              host_.Abandon();
            }
            else
            {
              host_.Reset();
            }
          }
          mp_.peers.active_slot = slot;
          SyncActivePeerToSettings();
          ++mp_.slot_table_gen;
          CancelActiveGesture();
          ++slot_switch_seq_val_;
          mp_.peers_save_dirty = true;
          mp_.peers_save_due_us = NowUs() + kSlotSaveDebounceUs;
        }
        Apply();
        return true;
      }
      if (changed || mp_.peers_save_dirty)
      {
        PeerTableData updated = mp_.peers;
        updated.active_slot = slot;
        const Settings updated_settings = BuildSettingsForSlot(updated, slot, settings_);
        if (!SavePeersAndSettingsNow(updated, updated_settings))
        {
          PublishSnapshot();
          return false;
        }
        if (changed)
        {
          DrainUsbPipeline();
          if (host_.Active())
          {
            if (host_.PeerLost())
            {
              host_.Abandon();
            }
            else
            {
              host_.Reset();
            }
          }
          ++mp_.slot_table_gen;
          CancelActiveGesture();
          ++slot_switch_seq_val_;
        }
        mp_.peers_save_dirty = false;
        mp_.peers = updated;
        SyncActivePeerToSettings();
        if (changed)
        {
          if (from_control_forward)
          {
            ApplyAfterAnswer();
          }
          else
          {
            Apply();
          }
        }
        else
        {
          PublishSnapshot();
        }
      }
      else
      {
        PublishSnapshot();
      }
      return true;
    }
  }

  void StartPairing()
  {
    const uint32_t cur_ep = pairing_epoch_.load(std::memory_order_relaxed);
    if ((cur_ep & 1U) == 0U)
    {
      pairing_epoch_.store(cur_ep + 1U, std::memory_order_release);
    }
    if constexpr (PeerSlots > 1U)
    {
      if (mp_.peers_save_dirty)
      {
        const Settings persisted =
            BuildSettingsForSlot(mp_.peers, mp_.peers.active_slot, settings_);
        if (SavePeersAndSettingsNow(mp_.peers, persisted))
        {
          mp_.peers_save_dirty = false;
        }
      }
      CancelActiveGesture();
    }
    DrainUsbPipeline();
    remote_.FinishAnswer();
    ResetSessions();
    remote_.Reset();
    InvokePeerMacHook(false, nullptr);
    if (!StartRadio(Rate::kHigh, DefaultIdentity()))
    {
      port_.SetPairing(false);
      pair_state_ = PairState::FAILED;
      Apply();
      EndPairingEpoch();
      return;
    }
    pair_state_ = PairState::RUNNING;
    port_.SetPairing(true);
    pairing_.Begin();
    PublishSnapshot();
  }

  void FinishPairing()
  {
    port_.SetPairing(false);
    pair_requested_ = false;
    pair_state_ = PairState::FAILED;
    if (pairing_.Done())
    {
      const uint32_t new_link_id = LinkId(uid_, pairing_.Peer());
      Settings settings = settings_;
      settings.paired = 1U;
      settings.link_id = new_link_id;
      settings.rate = Rate::kHigh;
      std::memcpy(settings.peer_uid, pairing_.Peer(), kUidSize);
      if constexpr (PeerSlots > 1U)
      {
        PeerTableData updated = mp_.peers;
        const uint8_t target = (mp_.pair_target_slot < PeerSlots) ? mp_.pair_target_slot
                                                                  : updated.active_slot;
        updated.active_slot = target;
        const int dup = PeerTableFindByUid(updated, pairing_.Peer());
        if (dup >= 0 && static_cast<uint8_t>(dup) != target)
        {
          if (updated.slots[target].alias[0] == '\0' &&
              updated.slots[dup].alias[0] != '\0')
          {
            std::memcpy(updated.slots[target].alias, updated.slots[dup].alias,
                        kPeerAliasMax);
          }
          updated.slots[dup] = PeerSlot{};
        }
        updated.slots[target].valid = 1U;
        updated.slots[target].link_id = new_link_id;
        std::memcpy(updated.slots[target].peer_uid, pairing_.Peer(), kUidSize);
        if (SavePeersAndSettingsNow(updated, settings))
        {
          mp_.peers_save_dirty = false;
          if (dup >= 0 && static_cast<uint8_t>(dup) != target)
          {
            mp_.online_mask = static_cast<uint8_t>(mp_.online_mask &
                                                   ~(1U << static_cast<uint8_t>(dup)));
            mp_.slot_rssi[dup] = kRssiUnknown;
          }
          mp_.peers = updated;
          settings_ = settings;
          mp_.online_mask = static_cast<uint8_t>(mp_.online_mask | (1U << target));
          mp_.slot_rssi[target] = RadioPeerRssi<RadioT>::Read(port_.Radio());
          pair_state_ = PairState::DONE;
          ++mp_.slot_table_gen;
          ++slot_switch_seq_val_;
        }
      }
      else
      {
        if (store_.Save(settings))
        {
          settings_ = settings;
          pair_state_ = PairState::DONE;
        }
      }
    }
    Apply();
    EndPairingEpoch();
  }

  // ---- 控制口 / Control port ----

  uint16_t Reply(uint8_t* resp, uint8_t op, uint8_t status, uint16_t cap)
  {
    return Control::StatusOnly(op, status, resp, cap);
  }

  uint16_t Save(uint8_t* resp, uint8_t op, const Settings& settings, uint16_t cap)
  {
    Settings to_save = settings;
    if constexpr (PeerSlots > 1U)
    {
      to_save = BuildSettingsForSlot(mp_.peers, mp_.peers.active_slot, settings);
      if (!SavePeersAndSettingsNow(mp_.peers, to_save))
      {
        return Reply(resp, op, Status::kError, cap);
      }
      mp_.peers_save_dirty = false;
      ++mp_.slot_table_gen;
      CancelActiveGesture();
      const uint8_t eff_slot =
          mp_.usb_reapply_pending ? mp_.running_radio_slot : EffectiveRadioSlot();
      settings_ = BuildSettingsForSlot(mp_.peers, eff_slot, to_save);
    }
    else
    {
      if (!store_.Save(to_save))
      {
        return Reply(resp, op, Status::kError, cap);
      }
      settings_ = to_save;
    }
    ApplyAfterAnswer();
    return Reply(resp, op, Status::kOk, cap);
  }

  uint16_t HandleOp(uint8_t op, const uint8_t* req, uint16_t len, uint8_t* resp,
                    uint16_t cap)
  {
    switch (op)
    {
      case Op::kRole:
      {
        if (len < 2U || req[1] > static_cast<uint8_t>(Role::REMOTE))
        {
          return Reply(resp, op, Status::kBadRequest, cap);
        }
        if (settings_.paired == 0U && req[1] != static_cast<uint8_t>(Role::LOCAL))
        {
          return Reply(resp, op, Status::kNotPaired, cap);
        }
        // 只改运行中的角色，不保存。 / Changes the running role only; nothing is stored.
        override_role_ = static_cast<Role>(req[1]);
        role_override_pending_ = true;
        if constexpr (PeerSlots > 1U)
        {
          ++mp_.slot_table_gen;
          CancelActiveGesture();
        }
        ApplyAfterAnswer();
        return Reply(resp, op, Status::kOk, cap);
      }
      case Op::kSettings:
      {
        if (cap < sizeof(SettingsAnswer))
        {
          return Reply(resp, op, Status::kBadRequest, cap);
        }
        SettingsAnswer answer{};
        answer.op = op;
        answer.status = Status::kOk;
        answer.role_setting = static_cast<uint8_t>(settings_.role);
        answer.rate = static_cast<uint8_t>(settings_.rate);
        answer.paired = settings_.paired;
        answer.safe_mode = safe_mode_ ? 1U : 0U;
        answer.role = static_cast<uint8_t>(CurrentRole());
        answer.pair_state = static_cast<uint8_t>(pair_state_);
        for (int i = 0; i < 4; ++i)
        {
          answer.link_id[i] = static_cast<uint8_t>(settings_.link_id >> (8 * i));
        }
        std::memcpy(answer.peer_uid, settings_.peer_uid, kUidSize);
        std::memcpy(resp, &answer, sizeof(answer));
        return sizeof(answer);
      }
      case Op::kSetRole:
      {
        if (len < 2U || req[1] > static_cast<uint8_t>(RoleSetting::REMOTE))
        {
          return Reply(resp, op, Status::kBadRequest, cap);
        }
        Settings settings = settings_;
        settings.role = static_cast<RoleSetting>(req[1]);
        return Save(resp, op, settings, cap);
      }
      case Op::kSetRate:
      {
        if (len < 2U || req[1] > static_cast<uint8_t>(Rate::kLow))
        {
          return Reply(resp, op, Status::kBadRequest, cap);
        }
        Settings settings = settings_;
        settings.rate = static_cast<Rate>(req[1]);
        return Save(resp, op, settings, cap);
      }
      case Op::kUnpair:
      {
        if constexpr (PeerSlots > 1U)
        {
          if (!ClearSlotInternal(mp_.peers.active_slot, remote_.Executing()))
          {
            return Reply(resp, op, Status::kError, cap);
          }
          return Reply(resp, op, Status::kOk, cap);
        }
        else
        {
          Settings settings = settings_;
          settings.paired = 0;
          settings.link_id = 0;
          std::memset(settings.peer_uid, 0, sizeof(settings.peer_uid));
          return Save(resp, op, settings, cap);
        }
      }
      case Op::kPair:
      {
        if constexpr (PeerSlots > 1U)
        {
          uint8_t target = mp_.peers.active_slot;
          if (len >= 2U)
          {
            if (len > 2U || req[1] >= PeerSlots)
            {
              return Reply(resp, op, Status::kBadRequest, cap);
            }
            target = req[1];
          }
          if (target != mp_.peers.active_slot || mp_.peers_save_dirty)
          {
            PeerTableData updated = mp_.peers;
            updated.active_slot = target;
            const Settings updated_settings =
                BuildSettingsForSlot(updated, target, settings_);
            if (!SavePeersAndSettingsNow(updated, updated_settings))
            {
              return Reply(resp, op, Status::kError, cap);
            }
            mp_.peers_save_dirty = false;
            const bool slot_changed = (target != mp_.peers.active_slot);
            mp_.peers = updated;
            SyncActivePeerToSettings();
            if (slot_changed)
            {
              ++mp_.slot_table_gen;
              CancelActiveGesture();
              ++slot_switch_seq_val_;
            }
          }
          RequestPairingForSlot(target);
        }
        else
        {
          RequestPairing();
        }
        PublishSnapshot();
        return Reply(resp, op, Status::kOk, cap);
      }
      case Op::kStats:
        return StatsReply(resp, cap);
      case Op::kChannel:
        return ChannelReply(req, len, resp, cap);
      case Op::kPeers:
        return PeersReply(req, len, resp, cap);
      case Op::kSelectSlot:
        return SelectSlotReply(req, len, resp, cap);
      case Op::kSetAlias:
        return SetAliasReply(req, len, resp, cap);
      case Op::kClearSlot:
        return ClearSlotReply(req, len, resp, cap);
      case Op::kScanPeers:
        return ScanPeersReply(req, len, resp, cap);
      case Op::kForward:
      default:
      {
        // 发给对方的请求是其余字节；不转发转发请求。 / The request for the peer is the
        // rest; forwarding a forward is refused.
        if (len < 2U || req[1] == Op::kForward)
        {
          return Reply(resp, op, Status::kBadRequest, cap);
        }
        if (!port_.Running())
        {
          return Reply(resp, op, Status::kNotPaired, cap);
        }
        DrainUsbPipeline();
        uint16_t size = 0;
        const bool answered = host_.Forward(req + 1, static_cast<uint16_t>(len - 1U),
                                            resp, cap, size, true);
        // 探针不是主机角色时，主循环不服务这个会话，也没有 DAP_Disconnect 来结束它：就此
        // 结束，两块探针都回到 F。
        // Outside the host role the main loop does not serve this session and no
        // DAP_Disconnect will end it: end it here, so that both probes return to F.
        if (CurrentRole() != Role::HOST)
        {
          host_.Reset();
        }
        if (!answered)
        {
          return Reply(resp, op, Status::kTimeout, cap);
        }
        return size;
      }
    }
  }

  uint16_t StatsReply(uint8_t* resp, uint16_t cap)
  {
    if (cap < sizeof(StatsAnswer))
    {
      return Reply(resp, Op::kStats, Status::kBadRequest, cap);
    }
    RadioT& radio = port_.Radio();
    const auto& host = host_.Counters();
    StatsAnswer answer{};
    answer.op = Op::kStats;
    answer.status = Status::kOk;
    answer.count = 13;
    answer.radio_tx = radio.TxPackets();
    answer.radio_rx = radio.RxPackets();
    answer.crc_errors = radio.RxErrors();
    answer.tx_timeouts = radio.TxErrors();
    answer.commands = host.commands;
    answer.retries = host.retries;
    answer.failures = host.failures;
    answer.duplicates = remote_.Duplicates();
    answer.last_rtt_us = host.last_rtt_us;
    answer.max_rtt_us = host.max_rtt_us;
    answer.channel = port_.Channel();
    answer.rearms = radio.Rearms();
    answer.restarts = radio.Restarts();
    std::memcpy(resp, &answer, sizeof(answer));
    return sizeof(answer);
  }

  uint16_t ChannelReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if (len >= 3U)
    {
      const uint8_t mode = req[1];
      const uint8_t channel = req[2];
      if (mode > 1U || (mode != 0U && !IsChannel(channel)))
      {
        return Reply(resp, Op::kChannel, Status::kBadRequest, cap);
      }
      if (cap < sizeof(ChannelAnswer))
      {
        return Reply(resp, Op::kChannel, Status::kBadRequest, cap);
      }
      // 只存锁定，不重新应用设置：下次选信道时生效；多槽纯远端回退时按持久槽构造，避免
      // 临时回退身份落盘。
      const uint16_t new_lock = mode == 0U ? 0U : static_cast<uint16_t>(channel + 1U);
      if constexpr (PeerSlots > 1U)
      {
        Settings persisted =
            BuildSettingsForSlot(mp_.peers, mp_.peers.active_slot, settings_);
        persisted.channel_lock = new_lock;
        if (!SavePeersAndSettingsNow(mp_.peers, persisted))
        {
          return Reply(resp, Op::kChannel, Status::kError, cap);
        }
        mp_.peers_save_dirty = false;
      }
      else
      {
        Settings settings = settings_;
        settings.channel_lock = new_lock;
        if (!store_.Save(settings))
        {
          return Reply(resp, Op::kChannel, Status::kError, cap);
        }
      }
      settings_.channel_lock = new_lock;
    }
    else if (len != 1U)
    {
      return Reply(resp, Op::kChannel, Status::kBadRequest, cap);
    }
    else if (cap < sizeof(ChannelAnswer))
    {
      return Reply(resp, Op::kChannel, Status::kBadRequest, cap);
    }
    ChannelAnswer answer{};
    answer.op = Op::kChannel;
    answer.status = Status::kOk;
    answer.channel = port_.Channel();
    answer.lock = host_.LockedChannel();
    std::memcpy(resp, &answer, sizeof(answer));
    return sizeof(answer);
  }

  void FillSummaryAnswer(uint8_t op, PeerSummaryAnswer& answer) const
  {
    answer = PeerSummaryAnswer{};
    answer.op = op;
    answer.status = Status::kOk;
    answer.slot_count = PeerSlots;
    if constexpr (PeerSlots > 1U)
    {
      answer.active_slot = mp_.peers.active_slot;
      answer.valid_mask = PeerTableValidMask(mp_.peers);
      answer.online_mask = mp_.online_mask;
      for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
      {
        answer.rssi[i] =
            ((answer.online_mask & (1U << i)) != 0U) ? mp_.slot_rssi[i] : kRssiUnknown;
      }
    }
  }

  uint16_t PeersReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)req;
      (void)len;
      return Reply(resp, Op::kPeers, Status::kBadRequest, cap);
    }
    else
    {
      if (len == 1U)
      {
        if (cap < sizeof(PeerSummaryAnswer))
        {
          return Reply(resp, Op::kPeers, Status::kBadRequest, cap);
        }
        PeerSummaryAnswer answer{};
        FillSummaryAnswer(Op::kPeers, answer);
        std::memcpy(resp, &answer, sizeof(answer));
        return sizeof(answer);
      }
      if (len != 2U || req[1] >= PeerSlots)
      {
        return Reply(resp, Op::kPeers, Status::kBadRequest, cap);
      }
      if (cap < sizeof(PeerSlotAnswer))
      {
        return Reply(resp, Op::kPeers, Status::kBadRequest, cap);
      }
      const uint8_t idx = req[1];
      const PeerSlot& slot = mp_.peers.slots[idx];
      PeerSlotAnswer answer{};
      answer.op = Op::kPeers;
      answer.status = Status::kOk;
      answer.slot = idx;
      answer.valid = slot.valid;
      answer.active = (idx == mp_.peers.active_slot) ? 1U : 0U;
      answer.online =
          (slot.valid != 0U && (mp_.online_mask & (1U << idx)) != 0U) ? 1U : 0U;
      answer.rssi = answer.online != 0U ? mp_.slot_rssi[idx] : kRssiUnknown;
      if (slot.valid != 0U)
      {
        for (int i = 0; i < 4; ++i)
        {
          answer.link_id[i] = static_cast<uint8_t>(slot.link_id >> (8 * i));
        }
        std::memcpy(answer.peer_uid, slot.peer_uid, kUidSize);
      }
      std::memcpy(answer.alias, slot.alias, kPeerAliasMax);
      std::memcpy(resp, &answer, sizeof(answer));
      return sizeof(answer);
    }
  }

  uint16_t SelectSlotReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)req;
      (void)len;
      return Reply(resp, Op::kSelectSlot, Status::kBadRequest, cap);
    }
    else
    {
      if (len != 2U || req[1] >= PeerSlots || cap < 4U)
      {
        return Reply(resp, Op::kSelectSlot, Status::kBadRequest, cap);
      }
      if (!SelectSlot(req[1], false, remote_.Executing()))
      {
        return Reply(resp, Op::kSelectSlot, Status::kError, cap);
      }
      resp[0] = Op::kSelectSlot;
      resp[1] = Status::kOk;
      resp[2] = mp_.peers.active_slot;
      resp[3] = mp_.peers.slots[mp_.peers.active_slot].valid;
      return 4U;
    }
  }

  uint16_t SetAliasReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)req;
      (void)len;
      return Reply(resp, Op::kSetAlias, Status::kBadRequest, cap);
    }
    else
    {
      if (len < 2U || req[1] >= PeerSlots ||
          len > static_cast<uint16_t>(2U + kPeerAliasMax) || cap < 3U)
      {
        return Reply(resp, Op::kSetAlias, Status::kBadRequest, cap);
      }
      const uint8_t idx = req[1];
      const uint16_t alias_len = static_cast<uint16_t>(len - 2U);
      for (uint16_t i = 0U; i < alias_len; ++i)
      {
        if (req[2U + i] == 0U)
        {
          return Reply(resp, Op::kSetAlias, Status::kBadRequest, cap);
        }
      }
      PeerTableData updated = mp_.peers;
      std::memset(updated.slots[idx].alias, 0, kPeerAliasMax);
      if (alias_len > 0U)
      {
        std::memcpy(updated.slots[idx].alias, req + 2U, alias_len);
      }
      const Settings persisted =
          BuildSettingsForSlot(updated, updated.active_slot, settings_);
      if (!SavePeersAndSettingsNow(updated, persisted))
      {
        return Reply(resp, Op::kSetAlias, Status::kError, cap);
      }
      mp_.peers_save_dirty = false;
      mp_.peers = updated;
      resp[0] = Op::kSetAlias;
      resp[1] = Status::kOk;
      resp[2] = idx;
      return 3U;
    }
  }

  uint16_t ClearSlotReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)req;
      (void)len;
      return Reply(resp, Op::kClearSlot, Status::kBadRequest, cap);
    }
    else
    {
      if (len != 2U || (req[1] >= PeerSlots && req[1] != 0xFFU) || cap < 3U)
      {
        return Reply(resp, Op::kClearSlot, Status::kBadRequest, cap);
      }
      const uint8_t target = req[1];
      if (!ClearSlotInternal(target, remote_.Executing()))
      {
        return Reply(resp, Op::kClearSlot, Status::kError, cap);
      }
      resp[0] = Op::kClearSlot;
      resp[1] = Status::kOk;
      resp[2] = target;
      return 3U;
    }
  }

  uint16_t ScanPeersReply(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap)
  {
    if constexpr (PeerSlots <= 1U)
    {
      (void)req;
      (void)len;
      return Reply(resp, Op::kScanPeers, Status::kBadRequest, cap);
    }
    else
    {
      if (len > 2U)
      {
        return Reply(resp, Op::kScanPeers, Status::kBadRequest, cap);
      }
      if (cap < sizeof(PeerSummaryAnswer))
      {
        return Reply(resp, Op::kScanPeers, Status::kBadRequest, cap);
      }
      if (remote_.Executing() || remote_.Active() || remote_.Answering() ||
          port_.Pairing() || pair_requested_ || PipelineActive() || host_.Active() ||
          host_.InFlight() > 0U || session_wireless_ || session_local_ ||
          uart_wireless_ || (uart_port_ != nullptr && uart_active_))
      {
        return Reply(resp, Op::kScanPeers, Status::kBusy, cap);
      }
      const uint8_t valid_mask = PeerTableValidMask(mp_.peers);
      const uint8_t probe_mask =
          (len == 2U) ? static_cast<uint8_t>(req[1] & valid_mask) : valid_mask;
      if (!safe_mode_ && probe_mask != 0U)
      {
        DrainUsbPipeline();
        ResetSessions();
        remote_.Reset();
        for (uint8_t i = 0U; i < PeerSlots; ++i)
        {
          const uint8_t bit = static_cast<uint8_t>(1U << i);
          if ((probe_mask & bit) == 0U)
          {
            continue;
          }
          const PeerSlot& slot = mp_.peers.slots[i];
          InvokePeerMacHook(true, slot.peer_uid);
          if (StartRadio(settings_.rate, PairIdentity(slot.link_id)))
          {
            port_.SetRunning(true);
            if (port_.PingProbe(kPeerScanPingUs))
            {
              mp_.online_mask = static_cast<uint8_t>(mp_.online_mask | bit);
              mp_.slot_rssi[i] = RadioPeerRssi<RadioT>::Read(port_.Radio());
            }
            else
            {
              mp_.online_mask = static_cast<uint8_t>(mp_.online_mask & ~bit);
              mp_.slot_rssi[i] = kRssiUnknown;
            }
          }
          else
          {
            mp_.online_mask = static_cast<uint8_t>(mp_.online_mask & ~bit);
            mp_.slot_rssi[i] = kRssiUnknown;
          }
        }
        Apply();
      }
      else
      {
        PublishSnapshot();
      }
      PeerSummaryAnswer answer{};
      FillSummaryAnswer(Op::kScanPeers, answer);
      std::memcpy(resp, &answer, sizeof(answer));
      return sizeof(answer);
    }
  }

  static bool SubmitUsbHook(void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len)
  {
    return static_cast<RadioLink*>(ctx)->SubmitUsb(epoch, resp, len);
  }

  bool SubmitUsb(uint32_t epoch, const uint8_t* resp, uint16_t len)
  {
    if (usb_submit_ == nullptr)
    {
      return true;
    }
    if (usb_poisoned_epoch_valid_)
    {
      if (epoch == usb_poisoned_epoch_)
      {
        // 该 USB epoch 已出现不可恢复的提交缺口，禁止再提交同 epoch 后续应答。
        return true;
      }
      usb_poisoned_epoch_valid_ = false;
    }
    return usb_submit_(usb_ctx_, epoch, resp, len);
  }

  bool SubmitBlocking(uint32_t epoch, const uint8_t* resp, uint16_t len)
  {
    if (usb_submit_ == nullptr)
    {
      return true;
    }
    const uint32_t deadline = NowUs() + kUsbSubmitTimeoutUs;
    while (!SubmitUsb(epoch, resp, len))
    {
      port_.Radio().Poll();
      if (static_cast<int32_t>(NowUs() - deadline) >= 0)
      {
        return false;
      }
    }
    return true;
  }

  bool DrainUsbPipeline(bool teardown = true)
  {
    if constexpr (WindowSize <= 1U)
    {
      (void)teardown;
      return true;
    }
    else
    {
      if (teardown)
      {
        if (pipe_barrier_resp_pending_)
        {
          if (!SubmitBlocking(pipe_barrier_epoch_, pipe_resp_, pipe_barrier_resp_len_))
          {
            usb_poisoned_epoch_valid_ = true;
            usb_poisoned_epoch_ = pipe_barrier_epoch_;
          }
          pipe_barrier_resp_pending_ = false;
        }
        if (host_.InFlight() > 0U &&
            !host_.DrainPipeline(&RadioLink::SubmitUsbHook, this, false))
        {
          const uint32_t ep = host_.HeadEpoch();
          usb_poisoned_epoch_valid_ = true;
          usb_poisoned_epoch_ = ep;
          host_.DiscardPipeline();
        }
        if (pipe_barrier_pending_)
        {
          usb_poisoned_epoch_valid_ = true;
          usb_poisoned_epoch_ = pipe_barrier_epoch_;
          pipe_barrier_pending_ = false;
        }
        return !usb_poisoned_epoch_valid_;
      }
      if (host_.InFlight() > 0U)
      {
        return host_.DrainPipeline(&RadioLink::SubmitUsbHook, this, false);
      }
      return true;
    }
  }

  void ExecuteBarrierAndSubmit(uint16_t len, uint32_t epoch)
  {
    uint16_t out = 0U;
    if (!OnUsbCommand(Transport::USB, pipe_req_, len, pipe_resp_, sizeof(pipe_resp_),
                      out))
    {
      exec_.ExecuteHere(Transport::USB, pipe_req_, len, pipe_resp_, sizeof(pipe_resp_),
                        out);
    }
    exec_.ObserveActivity(Transport::USB, pipe_req_, len);
    if (!SubmitBlocking(epoch, pipe_resp_, out))
    {
      pipe_barrier_epoch_ = epoch;
      pipe_barrier_resp_len_ = out;
      pipe_barrier_resp_pending_ = true;
    }
  }

  void PumpUsbPipeline()
  {
    if constexpr (WindowSize <= 1U)
    {
      return;
    }
    else
    {
      if (pipe_barrier_resp_pending_)
      {
        if (!SubmitUsb(pipe_barrier_epoch_, pipe_resp_, pipe_barrier_resp_len_))
        {
          return;
        }
        pipe_barrier_resp_pending_ = false;
      }
      if (host_.InFlight() > 0U)
      {
        (void)host_.PollPipeline(NowUs(), &RadioLink::SubmitUsbHook, this);
      }
      if (pipe_barrier_pending_)
      {
        if (host_.InFlight() > 0U)
        {
          return;
        }
        pipe_barrier_pending_ = false;
        ExecuteBarrierAndSubmit(pipe_barrier_len_, pipe_barrier_epoch_);
        return;
      }
      bool added = false;
      while (PipelineActive() && host_.HasPipelineRoom())
      {
        uint16_t len = 0U;
        uint32_t epoch = 0U;
        if (!usb_take_(usb_ctx_, pipe_req_, sizeof(pipe_req_), len, epoch))
        {
          break;
        }
        last_usb_us_ = NowUs();
        const bool is_info =
            (setting_ == RoleSetting::AUTO) && IsCommand(pipe_req_, len, DapCmd::INFO);
        const bool is_barrier = is_info || IsCommand(pipe_req_, len, DapCmd::CONNECT) ||
                                IsCommand(pipe_req_, len, DapCmd::DISCONNECT);
        if (is_barrier)
        {
          if (!DrainUsbPipeline(false))
          {
            pipe_barrier_pending_ = true;
            pipe_barrier_len_ = len;
            pipe_barrier_epoch_ = epoch;
            return;
          }
          ExecuteBarrierAndSubmit(len, epoch);
          return;
        }
        replay_.Note(pipe_req_, len);
        exec_.ObserveActivity(Transport::USB, pipe_req_, len);
        (void)host_.EnqueueAsync(pipe_req_, len, epoch, &RadioLink::SubmitUsbHook, this);
        added = true;
      }
      if (added && host_.InFlight() > 0U)
      {
        (void)host_.PollPipeline(NowUs(), &RadioLink::SubmitUsbHook, this);
      }
    }
  }

  static constexpr uint16_t kPipeBufSize = (WindowSize > 1U) ? kMaxMessage : 1U;

  ExecT& exec_;
  Store& store_;
  const uint8_t* uid_;

  Settings settings_{};
  RoleSetting setting_ = RoleSetting::AUTO;
  bool safe_mode_ = false;
  Role override_role_ = Role::LOCAL;
  bool role_override_pending_ = false;

  RadioPort<RadioT> port_;
  HostLink<RadioT, WindowSize> host_;
  RemoteLink<RadioT, ExecT, WindowSize> remote_;
  PairingAgent<RadioT> pairing_;

  TakeUsbFn usb_take_ = nullptr;
  SubmitUsbFn usb_submit_ = nullptr;
  void* usb_ctx_ = nullptr;
  uint8_t pipe_req_[kPipeBufSize] = {};
  uint8_t pipe_resp_[kPipeBufSize] = {};
  bool pipe_barrier_pending_ = false;
  uint16_t pipe_barrier_len_ = 0U;
  uint32_t pipe_barrier_epoch_ = 0U;
  bool pipe_barrier_resp_pending_ = false;
  uint16_t pipe_barrier_resp_len_ = 0U;
  bool usb_poisoned_epoch_valid_ = false;
  uint32_t usb_poisoned_epoch_ = 0U;

  bool session_wireless_ = false;
  bool session_local_ = false;
  uint32_t last_usb_us_ = 0;
  SettingsReplay replay_;

  UartPort* uart_port_ = nullptr;
  RadioUartChannelT<UartChunkCap> uart_channel_;
  bool uart_active_ = false;
  bool uart_wireless_ = false;
  bool uart_probe_attempted_ = false;
  uint32_t last_uart_probe_us_ = 0;
  uint32_t uart_host_epoch_ = 0U;
  uint32_t uart_remote_epoch_ = 0U;
  bool uart_detached_ = false;

  PairState pair_state_ = PairState::IDLE;
  bool pair_requested_ = false;
  std::atomic<uint32_t> pairing_epoch_{0U};
  bool radio_start_failed_ = false;
  uint32_t radio_retry_due_us_ = 0U;
  PeerMacFn peer_mac_fn_ = nullptr;
  void* peer_mac_ctx_ = nullptr;
  [[no_unique_address]] std::conditional_t<(PeerSlots > 1U), MultiPeerState,
                                           EmptyMultiPeerState> mp_{};
  uint32_t slot_switch_seq_val_ = 0U;
  std::atomic<uint32_t> snap_seq_{0U};
  std::atomic<uint32_t> snap_w0_{0U};
  std::atomic<uint32_t> snap_w1_{0U};
  std::atomic<uint32_t> snap_w2_{0U};
};

}  // namespace XrDap::Radio
