// SPDX-License-Identifier: Apache-2.0
#pragma once

// 主机一侧：把一条命令发给远端并等应答。会话规则见 session.hpp。
//
// 会话走无线时，主机在 1 s 没有命令后发心跳 PING，DAP_Disconnect 或电脑 5 s 没有命令时
// 结束会话（会话号为 0 的 PING）。转发一条命令时阻塞到应答到达或超时。
//
// The host side: send one command to the remote and wait for the answer. Session rules:
// session.hpp.
//
// While a session runs over the radio the host sends a heartbeat PING after 1 s without a
// command, and ends the session (PING with id 0) on DAP_Disconnect or after 5 s without a
// command from the PC. It blocks while it forwards a command, until the answer arrives or
// the wait runs out.

#include <cstdint>
#include <cstring>

#include "xrdap/protocol/dap_cmd.hpp"
#include "xrdap/radio/channel_picker.hpp"
#include "xrdap/radio/forwarding.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/radio_port.hpp"
#include "xrdap/radio/session.hpp"
#include "xrdap/radio/settings.hpp"
#include "xrdap/radio/uart_channel.hpp"

namespace XrDap::Radio
{

/// @brief 主机一侧 / The host side.
/// @tparam WindowSize 流水线在途命令窗口深度（1 = 原同步停等）/ Pipelined in-flight
///         command window depth (1 = legacy synchronous stop-and-wait).
template <typename RadioT, uint8_t WindowSize = 1>
class HostLink
{
  static_assert(WindowSize >= 1U && WindowSize <= 8U,
                "WindowSize must be between 1 and 8");

 public:
  using SubmitRespFn = bool (*)(void* ctx, uint32_t epoch, const uint8_t* resp,
                                uint16_t len);
  /// 主机的计数，从启动起累计 / The host's counters since start.
  struct Stats
  {
    uint32_t commands = 0;
    uint32_t retries = 0;
    uint32_t failures = 0;
    uint32_t last_rtt_us = 0;
    uint32_t max_rtt_us = 0;
  };

  HostLink(RadioPort<RadioT>& port, const Settings& settings)
      : port_(port), channels_(port, settings, session_)
  {
  }

  /// 可选注册无线串口子信道（nullptr 表示不启用，保持零额外空口开销）/ Optionally
  /// attach the wireless UART subchannel (nullptr disables it with zero overhead).
  void SetUartChannel(RadioUartChannelBase* uart)
  {
    uart_ = uart;
    dap_since_uart_ = 0U;
  }

  /// 刷新会话空闲计时（不推迟 1 s 心跳）/ Refresh session idle timer without deferring
  /// the 1 s heartbeat.
  void KeepAlive(uint32_t now) { session_.Touch(now); }

  bool PeerLost() const { return peer_lost_; }

  /// 确认对端支持无线上行扩展（如收到无线串口子信道包），从 UNKNOWN 或 LEGACY 升级并
  /// 锁定为 SUPPORTED / Confirm that the peer supports extended features (e.g. wireless
  /// UART subchannel packets), upgrading from UNKNOWN or LEGACY to SUPPORTED.
  void NotePeerSupportsRenew() { renew_support_ = RenewSupport::SUPPORTED; }

  /// 确认当前会话的对端支持 Kind 9..12 无线串口子信道并同步锁定 RENEW_ONLY / Confirm
  /// that the peer in the active session supports Kind 9..12 wireless UART subchannel.
  void NotePeerUartConfirmed()
  {
    uart_confirmed_ = true;
    uart_probe_pending_ = false;
    NotePeerSupportsRenew();
  }

  bool UartConfirmed() const { return uart_confirmed_; }
  bool UartProbePending() const { return uart_probe_pending_; }

  void RequestUartProbe()
  {
    if (uart_ != nullptr && port_.Running() && session_.Active() && !peer_lost_ &&
        !uart_confirmed_)
    {
      uart_probe_pending_ = true;
    }
  }

  /// @brief Host 侧接收空口 UART 包：拒绝 kUartConfig，仅在收到带 rx_credit 的
  ///        kUartData/kUartAck 时确认对端支持无线串口 / Host-side UART packet RX:
  ///        rejects kUartConfig and confirms UART capability only on credit-bearing
  ///        kUartData/kUartAck.
  bool ReceiveHostUartPacket(const uint8_t* packet, int size, uint32_t now_us)
  {
    if (uart_ == nullptr || packet == nullptr || size < kHeader ||
        !IsUartPacket(packet[0]))
    {
      return false;
    }
    if (!uart_->OnPacket(packet, size, now_us, false))
    {
      return false;
    }
    if (packet[0] == kUartAck || packet[0] == kUartData)
    {
      NotePeerUartConfirmed();
      return true;
    }
    return false;
  }

  /// @brief 主动探测对端是否支持无线串口子信道（发送零载荷 UART_ACK(ACK_REQ)
  /// 并等待应答）；仅确认成功后才允许切换串口路由；流水线繁忙时转为异步排入调度，不吞掉
  ///        在途 kAnswer / Probe whether the active peer supports wireless UART before
  ///        routing locally; when the pipeline is busy, arm an async probe instead of
  ///        draining RX here.
  bool ConfirmUartSubchannel()
  {
    if (uart_ == nullptr || !port_.Running() || !session_.Active() || peer_lost_)
    {
      return false;
    }
    if (uart_confirmed_)
    {
      return true;
    }
    if (pipe_count_ > 0U)
    {
      RequestUartProbe();
      return false;
    }
    RadioT& radio = port_.Radio();
    const uint16_t cap = static_cast<uint16_t>(radio.MaxPayload());
    const uint8_t plen = uart_->BuildProbeTx(port_.Tx(), cap);
    if (plen == 0U)
    {
      return false;
    }
    uint8_t* const rx = port_.Rx();
    for (uint8_t attempt = 0U; attempt < 2U; ++attempt)
    {
      port_.Transmit(port_.Tx(), plen);
      port_.FinishSending();
      const uint32_t deadline = NowUs() + port_.PingWaitUs();
      while (static_cast<int32_t>(deadline - NowUs()) > 0)
      {
        radio.Poll();
        const int n = radio.Receive(rx);
        if (ReceiveHostUartPacket(rx, n, NowUs()))
        {
          heard_peer_us_ = NowUs();
          return true;
        }
      }
    }
    return false;
  }

  /// 需要时打开会话（H1），并确认对方在 / Open the session if needed (H1) and make sure
  /// the peer is there.
  bool ReachPeer()
  {
    const uint32_t now = NowUs();
    const bool fresh = session_.OnCommand(now);
    if (fresh)
    {
      renew_support_ = RenewSupport::UNKNOWN;
      uart_confirmed_ = false;
      uart_probe_pending_ = false;
      pipe_sync_barrier_ = true;
      ++lease_epoch_;
      if (uart_ != nullptr)
      {
        uart_->ResetSession();
      }
      if (!channels_.Rendezvous())
      {
        return false;
      }
      peer_lost_ = false;
      heard_peer_us_ = NowUs();
      session_.OnSent(heard_peer_us_);
    }
    else if (force_rebuild_)
    {
      if (RebuildSession())
      {
        return true;
      }
      return false;
    }
    else if (peer_lost_ || now - heard_peer_us_ >= kQuietUs)
    {
      using PingResult = typename RadioPort<RadioT>::PingResult;
      // 会话中先在当前信道上做续租检查（对未知版本远端超时则回退一次旧版 2 字节 PING；
      // 一旦确认支持 RENEW_ONLY 则绝不降级）；若远端回报会话号不同或
      // 0，同步重置两端后重建。
      PingResult res = PingRenew(port_.kPingBudgetUs, false, true);
      if (res == PingResult::TIMEOUT)
      {
        res = RendezvousRenew(true);
      }
      if (res == PingResult::PEER_RESET)
      {
        return RebuildSession();
      }
      if (res != PingResult::OK)
      {
        return false;
      }
      peer_lost_ = false;
      heard_peer_us_ = NowUs();
      session_.OnSent(heard_peer_us_);
    }
    return true;
  }

  /// @brief 转发一条命令或控制请求 / Forward one command or control request.
  /// @return 拿到应答时为 true；否则 out 是失败应答 / true with the answer; otherwise out
  ///         holds a failure answer.
  bool Forward(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
               uint16_t& out, bool control, bool keep_session_on_disconnect = false)
  {
    // 控制请求不是 DAP 命令：没有 SWJ 时钟要记，也没有 DAP_Disconnect 结束会话。
    // A control request is not a DAP command: no SWJ clock to note, and no DAP_Disconnect
    // to end the session.
    const uint32_t hz = control ? 0U : SwjClockHz(req, len);
    if (hz != 0U)
    {
      swd_hz_ = hz;
    }
    const bool disconnect = !control && IsCommand(req, len, DapCmd::DISCONNECT);
    if (!ReachPeer())
    {
      peer_lost_ = true;
      if (disconnect && !keep_session_on_disconnect && session_.OnDisconnect())
      {
        AbandonAndReturnToControl();
      }
      out = Fail(req, resp, cap);
      return false;
    }
    if (!Exchange(req, len, resp, cap, out,
                  control ? kControlExecutionUs : ExecutionUs(req, len, swd_hz_),
                  !disconnect, control))
    {
      if (disconnect && !keep_session_on_disconnect && session_.OnDisconnect())
      {
        AbandonAndReturnToControl();
      }
      out = Fail(req, resp, cap);
      return false;
    }
    heard_peer_us_ = NowUs();
    session_.OnSent(heard_peer_us_);
    if (disconnect && !keep_session_on_disconnect && session_.OnDisconnect())
    {
      EndSession();  // H3
    }
    else if (channels_.TakeReselect())
    {
      const auto res = ReselectRenew(true);
      if (res == RadioPort<RadioT>::PingResult::PEER_RESET)
      {
        (void)RebuildSession();
      }
      else if (res == RadioPort<RadioT>::PingResult::TIMEOUT)
      {
        peer_lost_ = true;
      }
    }
    return true;
  }

  /// 主循环每轮调用：心跳和空闲结束（H2、H3），以及空闲期无线串口收发 / Call every
  /// round of the main loop: heartbeat, idle end (H2, H3), and idle wireless UART I/O.
  void Serve(uint32_t now)
  {
    if (pipe_count_ > 0U)
    {
      return;
    }
    if (uart_ != nullptr && session_.Active())
    {
      RadioT& radio = port_.Radio();
      uint8_t* const rx = port_.Rx();
      while (true)
      {
        radio.Poll();
        const int n = radio.Receive(rx);
        if (n <= 0)
        {
          break;
        }
        now = NowUs();
        if (!peer_lost_ && n >= kHeader && IsUartPacket(rx[0]) &&
            uart_->OnPacket(rx, n, now, false))
        {
          heard_peer_us_ = now;
          if (rx[0] == kUartAck || rx[0] == kUartData)
          {
            NotePeerUartConfirmed();
          }
        }
      }
    }
    switch (session_.Tick(now))
    {
      case HostSession::Action::HEARTBEAT:  // H2
      {
        const auto ping_res =
            PingRenew(uart_ != nullptr ? port_.kPingBudgetUs : port_.kPingOnceUs,
                      uart_ != nullptr && !peer_lost_, true);
        if (ping_res == RadioPort<RadioT>::PingResult::OK)
        {
          heard_peer_us_ = NowUs();
          peer_lost_ = false;
        }
        else if (ping_res == RadioPort<RadioT>::PingResult::PEER_RESET)
        {
          (void)RebuildSession();
        }
        else
        {
          peer_lost_ = true;
        }
        break;
      }
      case HostSession::Action::END:  // H3
        EndSession();
        break;
      case HostSession::Action::NONE:
      default:
        break;
    }
    if (uart_ != nullptr && session_.Active() && !peer_lost_)
    {
      if (uart_confirmed_)
      {
        (void)TrySendUartPacket(NowUs());
      }
      else if (uart_probe_pending_)
      {
        (void)TrySendUartProbe(NowUs());
      }
    }
  }

  bool HasPipelineRoom() const
  {
    if constexpr (WindowSize <= 1U)
    {
      return false;
    }
    else
    {
      return pipe_count_ < WindowSize;
    }
  }

  uint8_t InFlight() const { return pipe_count_; }
  uint32_t HeadEpoch() const { return pipe_count_ > 0U ? slots_[pipe_head_].epoch : 0U; }

  void DiscardPipeline()
  {
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      slots_[i].state = PipeSlot::State::FREE;
    }
    pipe_head_ = 0U;
    pipe_tail_ = 0U;
    pipe_count_ = 0U;
  }

  bool HasPendingTx() const
  {
    for (uint8_t off = 0U; off < pipe_count_; ++off)
    {
      if (slots_[(pipe_head_ + off) % WindowSize].state == PipeSlot::State::PENDING_TX)
      {
        return true;
      }
    }
    return false;
  }

  /// @brief 异步入队一条待转发命令，不等应答 / Enqueue one command asynchronously.
  bool EnqueueAsync(const uint8_t* req, uint16_t len, uint32_t epoch,
                    SubmitRespFn submit_fn, void* ctx)
  {
    if constexpr (WindowSize <= 1U)
    {
      (void)req;
      (void)len;
      (void)epoch;
      (void)submit_fn;
      (void)ctx;
      return false;
    }
    else
    {
      if (!port_.Running() || req == nullptr || len == 0U || len > kMaxMessage ||
          pipe_count_ >= WindowSize)
      {
        return false;
      }
      const uint32_t hz = SwjClockHz(req, len);
      if (hz != 0U)
      {
        swd_hz_ = hz;
      }
      bool peer_ok = true;
      if (pipe_count_ == 0U || peer_lost_)
      {
        peer_ok = ReachPeer();
      }
      else
      {
        (void)session_.OnCommand(NowUs());
      }
      if (!peer_ok)
      {
        peer_lost_ = true;
        if (pipe_count_ == 0U && submit_fn != nullptr)
        {
          uint8_t fail_resp[2] = {};
          const uint16_t flen = Fail(req, fail_resp, sizeof(fail_resp));
          if (submit_fn(ctx, epoch, fail_resp, flen))
          {
            return false;
          }
        }
        PipeSlot& slot = slots_[pipe_tail_];
        slot.state = PipeSlot::State::DONE;
        // 本地生成的 DONE(ERROR) 从未发上空口，不消耗空口序号以保持同租约恢复时的连续性。
        slot.seq = 0U;
        slot.epoch = epoch;
        slot.req_len = len;
        std::memcpy(slot.req, req, len);
        slot.resp_len = Fail(req, slot.resp, sizeof(slot.resp));
        slot.sends = 0U;
        slot.tx_frag = 0U;
        slot.tx_count = 0U;
        slot.deaf_reset = false;
        slot.reassembler.Reset();
        pipe_tail_ = static_cast<uint8_t>((pipe_tail_ + 1U) % WindowSize);
        ++pipe_count_;
        ++stats_.commands;
        ++stats_.failures;
        return true;
      }
      const uint32_t now = NowUs();
      PipeSlot& slot = slots_[pipe_tail_];
      slot.state = PipeSlot::State::PENDING_TX;
      slot.seq = port_.NextCommandSequence();
      slot.epoch = epoch;
      slot.req_len = len;
      std::memcpy(slot.req, req, len);
      slot.resp_len = 0U;
      slot.begin_us = now;
      slot.sent_us = now;
      slot.execution_us = ExecutionUs(req, len, swd_hz_);
      slot.wait_us = kPipeBaseWaitUs + slot.execution_us;
      slot.sends = 0U;
      slot.tx_frag = 0U;
      slot.tx_count = FragmentCount(len, port_.Fragment());
      slot.deaf_reset = false;
      slot.reassembler.Reset();
      pipe_tail_ = static_cast<uint8_t>((pipe_tail_ + 1U) % WindowSize);
      ++pipe_count_;
      ++stats_.commands;
      return true;
    }
  }

  /// @brief 推进异步流水线：收包、按序提交应答、超时重传、非阻塞发包 / Advance pipeline.
  bool PollPipeline(uint32_t now, SubmitRespFn submit_fn, void* ctx)
  {
    if constexpr (WindowSize <= 1U)
    {
      (void)now;
      (void)submit_fn;
      (void)ctx;
      return false;
    }
    else
    {
      bool progressed = false;
      RadioT& radio = port_.Radio();
      uint8_t* const rx = port_.Rx();

      // Step A: Drain RX (bounded per poll; only slot progress updates stall timer)
      for (uint8_t rx_iter = 0U; rx_iter < 16U; ++rx_iter)
      {
        radio.Poll();
        const int n = radio.Receive(rx);
        if (n == 0)
        {
          break;
        }
        if (n < 0)
        {
          continue;
        }
        now = NowUs();
        heard_peer_us_ = now;
        if (n < kHeader || rx[0] != kAnswer)
        {
          if (uart_ != nullptr && !peer_lost_ && n >= kHeader && IsUartPacket(rx[0]) &&
              uart_->OnPacket(rx, n, now, false))
          {
            if (rx[0] == kUartAck || rx[0] == kUartData)
            {
              NotePeerUartConfirmed();
            }
          }
          continue;
        }
        const uint8_t seq = rx[1];
        for (uint8_t off = 0U; off < pipe_count_; ++off)
        {
          PipeSlot& slot = slots_[(pipe_head_ + off) % WindowSize];
          if (slot.seq == seq && slot.state != PipeSlot::State::DONE)
          {
            const auto res = slot.reassembler.Add(rx, n, port_.Fragment());
            if (res == Reassembler::Result::COMPLETE)
            {
              pipe_sync_barrier_ = false;
              slot.resp_len = slot.reassembler.Size();
              slot.state = PipeSlot::State::DONE;
              if (slot.sends > 1U)
              {
                stats_.retries += slot.sends - 1U;
              }
              const uint32_t rtt = now - slot.begin_us;
              stats_.last_rtt_us = rtt;
              if (rtt > stats_.max_rtt_us)
              {
                stats_.max_rtt_us = rtt;
              }
              channels_.NoteExchange(slot.sends > 1U);
              session_.OnSent(now);
              progressed = true;
            }
            else if (res == Reassembler::Result::INCOMPLETE &&
                     slot.reassembler.LastFragmentNew())
            {
              slot.sent_us = now;
              slot.wait_us = kPacketWaitUs;
              progressed = true;
            }
            break;
          }
        }
      }

      // Step B: In-order FIFO delivery to USB
      while (pipe_count_ > 0U && slots_[pipe_head_].state == PipeSlot::State::DONE)
      {
        PipeSlot& head = slots_[pipe_head_];
        if (submit_fn != nullptr && !submit_fn(ctx, head.epoch, head.resp, head.resp_len))
        {
          break;
        }
        head.state = PipeSlot::State::FREE;
        pipe_head_ = static_cast<uint8_t>((pipe_head_ + 1U) % WindowSize);
        --pipe_count_;
        if (uart_ != nullptr && dap_since_uart_ < kDapPerUartQuota)
        {
          ++dap_since_uart_;
        }
        progressed = true;
        now = NowUs();
        if (pipe_count_ > 0U && slots_[pipe_head_].state == PipeSlot::State::IN_FLIGHT &&
            slots_[pipe_head_].sends == 1U)
        {
          slots_[pipe_head_].begin_us = now;
          slots_[pipe_head_].sent_us = now;
        }
      }
      if (pipe_count_ == 0U)
      {
        if (channels_.TakeReselect())
        {
          const auto res = ReselectRenew(true);
          if (res == RadioPort<RadioT>::PingResult::PEER_RESET)
          {
            (void)RebuildSession();
          }
          else if (res == RadioPort<RadioT>::PingResult::TIMEOUT)
          {
            peer_lost_ = true;
          }
        }
      }

      // Step C: Head-of-line timeout & retransmit
      if (pipe_count_ > 0U && slots_[pipe_head_].state == PipeSlot::State::IN_FLIGHT)
      {
        now = NowUs();
        PipeSlot& oldest = slots_[pipe_head_];
        const uint32_t budget = kBudgetUs + oldest.execution_us;
        if (now - oldest.begin_us >= budget)
        {
          peer_lost_ = true;
          channels_.NoteExchange(true);
          for (uint8_t off = 0U; off < pipe_count_; ++off)
          {
            PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
            if (s.state != PipeSlot::State::DONE)
            {
              if (s.sends > 1U)
              {
                stats_.retries += s.sends - 1U;
              }
              ++stats_.failures;
              s.resp_len = Fail(s.req, s.resp, sizeof(s.resp));
              s.state = PipeSlot::State::DONE;
            }
          }
          progressed = true;
        }
        else if (now - oldest.sent_us >= oldest.wait_us)
        {
          bool should_retransmit = true;
          if (!oldest.deaf_reset && oldest.sends >= kDeafSends &&
              now - heard_peer_us_ >= kDeafUs)
          {
            oldest.deaf_reset = true;
            port_.FinishSending();
            using PingResult = typename RadioPort<RadioT>::PingResult;
            PingResult rdv = PingResult::TIMEOUT;
            if (port_.Channel() != kControlChannel &&
                channels_.LockedChannel() == kNoChannel)
            {
              if (renew_support_ == RenewSupport::LEGACY)
              {
                channels_.NoteStray(port_.Channel(), session_.Session());
                rdv = PingResult::PEER_RESET;
              }
              else
              {
                rdv = ReselectRenew(false);
                if (rdv == PingResult::TIMEOUT)
                {
                  peer_lost_ = true;
                  rdv = RendezvousRenew(false);
                }
              }
            }
            else
            {
              if (port_.Restart())
              {
                rdv = PingRenew(port_.kPingBudgetUs, false, false);
              }
              else
              {
                rdv = PingResult::TIMEOUT;
              }
            }
            if (rdv == PingResult::OK)
            {
              peer_lost_ = false;
            }
            else if (rdv == PingResult::PEER_RESET)
            {
              // 仅匹配旧租约的 RENEW_ONLY 应答才能授权继续重传；PEER_RESET 或 LEGACY
              // 必须旋转会话号重建，失败已发未答请求并重置保留槽位到分片 0（加序列同
              // 步栅栏等待新会话首包获答）。
              const bool rebuilt = RebuildSession();
              bool has_surviving = false;
              const uint32_t rebuild_now = NowUs();
              for (uint8_t off = 0U; off < pipe_count_; ++off)
              {
                PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
                if (s.state == PipeSlot::State::DONE)
                {
                  continue;
                }
                if (s.sends > 0U || !rebuilt)
                {
                  if (s.sends > 1U)
                  {
                    stats_.retries += s.sends - 1U;
                  }
                  ++stats_.failures;
                  s.resp_len = Fail(s.req, s.resp, sizeof(s.resp));
                  s.state = PipeSlot::State::DONE;
                }
                else
                {
                  s.state = PipeSlot::State::PENDING_TX;
                  s.tx_frag = 0U;
                  s.reassembler.Reset();
                  s.begin_us = rebuild_now;
                  s.sent_us = rebuild_now;
                  s.wait_us = kPipeBaseWaitUs + s.execution_us;
                  s.deaf_reset = false;
                  has_surviving = true;
                }
              }
              if (has_surviving)
              {
                pipe_sync_barrier_ = true;
              }
              peer_lost_ = !rebuilt;
              channels_.NoteExchange(true);
              should_retransmit = false;
              progressed = true;
            }
            else
            {
              // 恢复探测超时：无法确认旧租约连续性，绝不继续重传未知结果请求；保留锁
              // 定信道状态，失败所有未完成槽位。
              peer_lost_ = true;
              for (uint8_t off = 0U; off < pipe_count_; ++off)
              {
                PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
                if (s.state != PipeSlot::State::DONE)
                {
                  if (s.sends > 1U)
                  {
                    stats_.retries += s.sends - 1U;
                  }
                  ++stats_.failures;
                  s.resp_len = Fail(s.req, s.resp, sizeof(s.resp));
                  s.state = PipeSlot::State::DONE;
                }
              }
              channels_.NoteExchange(true);
              should_retransmit = false;
              progressed = true;
            }
            heard_peer_us_ = NowUs();
          }
          if (should_retransmit)
          {
            oldest.wait_us =
                oldest.wait_us * 2U < kMaxWaitUs ? oldest.wait_us * 2U : kMaxWaitUs;
            for (uint8_t off = 0U; off < pipe_count_; ++off)
            {
              PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
              if (s.state != PipeSlot::State::DONE)
              {
                s.state = PipeSlot::State::PENDING_TX;
                s.tx_frag = 0U;
              }
            }
            progressed = true;
          }
        }
      }

      // Step D: Non-blocking TX pump (DAP priority, 1-in-8 anti-starvation UART quota)
      if (uart_ != nullptr && !peer_lost_ && !radio.Sending())
      {
        if (uart_confirmed_)
        {
          if (dap_since_uart_ >= kDapPerUartQuota && TrySendUartPacket(NowUs()))
          {
            dap_since_uart_ = 0U;
            return true;
          }
        }
        else if (uart_probe_pending_ && TrySendUartProbe(NowUs()))
        {
          return true;
        }
      }
      for (uint8_t off = 0U; !peer_lost_ && off < pipe_count_; ++off)
      {
        PipeSlot& slot = slots_[(pipe_head_ + off) % WindowSize];
        if (slot.state == PipeSlot::State::DONE)
        {
          continue;
        }
        if (slot.state != PipeSlot::State::PENDING_TX)
        {
          if (pipe_sync_barrier_)
          {
            break;
          }
          continue;
        }
        radio.Poll();
        if (radio.Sending())
        {
          break;
        }
        if (slot.tx_frag == 0U && slot.sends == 0U)
        {
          slot.begin_us = NowUs();
        }
        const uint16_t pkt_len =
            BuildFragment(kCommand, slot.seq, slot.req, slot.req_len, port_.Fragment(),
                          slot.tx_frag, port_.Tx());
        const auto tx_err =
            radio.Send(port_.Tx(), static_cast<decltype(radio.MaxPayload())>(pkt_len));
        if (tx_err == LibXR::ErrorCode::OK)
        {
          ++slot.tx_frag;
          progressed = true;
          if (slot.tx_frag >= slot.tx_count)
          {
            slot.state = PipeSlot::State::IN_FLIGHT;
            ++slot.sends;
            slot.sent_us = NowUs();
            if (slot.sends == 1U)
            {
              slot.wait_us = kPipeBaseWaitUs + slot.execution_us;
            }
          }
        }
        else if (tx_err != LibXR::ErrorCode::BUSY)
        {
          // 硬件发包失败会让 RemoteLink::expected_seq_ 留在旧序号；失败当前未完成窗口并
          // 强制下次重建会话旋转 session_id，避免序号永久失步。
          peer_lost_ = true;
          force_rebuild_ = true;
          for (uint8_t k = 0U; k < pipe_count_; ++k)
          {
            PipeSlot& s = slots_[(pipe_head_ + k) % WindowSize];
            if (s.state == PipeSlot::State::DONE)
            {
              continue;
            }
            if (s.sends > 1U)
            {
              stats_.retries += s.sends - 1U;
            }
            ++stats_.failures;
            s.resp_len = Fail(s.req, s.resp, sizeof(s.resp));
            s.state = PipeSlot::State::DONE;
          }
          channels_.NoteExchange(true);
          progressed = true;
        }
        break;
      }

      return progressed;
    }
  }

  bool DrainPipeline(SubmitRespFn submit_fn, void* ctx, bool discard_on_usb_block = false)
  {
    if constexpr (WindowSize <= 1U)
    {
      (void)submit_fn;
      (void)ctx;
      (void)discard_on_usb_block;
      return true;
    }
    else
    {
      uint32_t max_exec_us = 0U;
      for (uint8_t off = 0U; off < pipe_count_; ++off)
      {
        const PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
        if (s.execution_us > max_exec_us)
        {
          max_exec_us = s.execution_us;
        }
      }
      const uint32_t drain_begin_us = NowUs();
      const uint32_t overall_limit_us =
          kBudgetUs + max_exec_us + RadioPort<RadioT>::kTransmitBusyTimeoutUs;
      uint32_t stall_start_us = drain_begin_us;
      bool usb_blocked = false;
      while (pipe_count_ > 0U)
      {
        const uint32_t now = NowUs();
        const bool overall_stalled = (now - drain_begin_us >= overall_limit_us);
        if (!overall_stalled && PollPipeline(now, submit_fn, ctx))
        {
          stall_start_us = now;
          continue;
        }
        const typename PipeSlot::State head_state = slots_[pipe_head_].state;
        const bool head_stalled =
            (head_state == PipeSlot::State::DONE ||
             head_state == PipeSlot::State::PENDING_TX) &&
            (now - stall_start_us >= RadioPort<RadioT>::kTransmitBusyTimeoutUs);
        if (head_stalled || overall_stalled)
        {
          bool dropped_non_done = false;
          for (uint8_t off = 0U; off < pipe_count_; ++off)
          {
            PipeSlot& s = slots_[(pipe_head_ + off) % WindowSize];
            if (s.state != PipeSlot::State::DONE)
            {
              dropped_non_done = true;
              ++stats_.failures;
              s.resp_len = Fail(s.req, s.resp, sizeof(s.resp));
              s.state = PipeSlot::State::DONE;
            }
          }
          if (dropped_non_done)
          {
            peer_lost_ = true;
            force_rebuild_ = true;
          }
          while (pipe_count_ > 0U)
          {
            PipeSlot& head = slots_[pipe_head_];
            if (submit_fn != nullptr &&
                !submit_fn(ctx, head.epoch, head.resp, head.resp_len))
            {
              // 保持严格 USB FIFO：队头提交失败后保留该槽及后续已就绪应答，绝不跳过。
              usb_blocked = true;
              break;
            }
            head.state = PipeSlot::State::FREE;
            pipe_head_ = static_cast<uint8_t>((pipe_head_ + 1U) % WindowSize);
            --pipe_count_;
          }
          if (usb_blocked && discard_on_usb_block)
          {
            DiscardPipeline();
          }
          break;
        }
      }
      (void)port_.FinishSending();
      return !usb_blocked;
    }
  }

  /// 结束会话，回到 F / End the session and return to F.
  void Reset()
  {
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      slots_[i].state = PipeSlot::State::FREE;
    }
    pipe_head_ = 0U;
    pipe_tail_ = 0U;
    pipe_count_ = 0U;
    peer_lost_ = false;
    force_rebuild_ = false;
    renew_support_ = RenewSupport::UNKNOWN;
    uart_confirmed_ = false;
    uart_probe_pending_ = false;
    pipe_sync_barrier_ = false;
    ++lease_epoch_;
    if (session_.OnDisconnect())
    {
      EndSession();
    }
    else if (port_.Running())
    {
      port_.TuneTo(kControlChannel);
    }
  }

  /// 放弃已失联会话并直接回控制信道 F（不发 PING 0）/ Drop a lost session and return
  /// directly to control channel F without sending PING(0).
  void AbandonAndReturnToControl()
  {
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      slots_[i].state = PipeSlot::State::FREE;
    }
    pipe_head_ = 0U;
    pipe_tail_ = 0U;
    pipe_count_ = 0U;
    peer_lost_ = false;
    force_rebuild_ = false;
    dap_since_uart_ = 0U;
    renew_support_ = RenewSupport::UNKNOWN;
    uart_confirmed_ = false;
    uart_probe_pending_ = false;
    pipe_sync_barrier_ = false;
    ++lease_epoch_;
    (void)session_.OnDisconnect();
    if (port_.Running())
    {
      port_.TuneTo(kControlChannel);
    }
  }

  /// 放弃刚打开的会话：没人应答，不发 PING / Give up a session just opened: nobody
  /// answered, so no PING goes out.
  void Abandon()
  {
    force_rebuild_ = false;
    renew_support_ = RenewSupport::UNKNOWN;
    uart_confirmed_ = false;
    uart_probe_pending_ = false;
    pipe_sync_barrier_ = false;
    ++lease_epoch_;
    (void)session_.OnDisconnect();
  }

  bool Active() const { return session_.Active(); }
  uint32_t LeaseEpoch() const { return lease_epoch_; }
  uint8_t LockedChannel() const { return channels_.LockedChannel(); }
  const Stats& Counters() const { return stats_; }

  static uint16_t FailResponse(const uint8_t* req, uint8_t* resp, uint16_t cap)
  {
    return Fail(req, resp, cap);
  }

 private:
  // 主机等待：第一次等命令的执行加第一个应答包，之后每次加倍，至多 kMaxWaitUs，直到总共
  // 过了 kBudgetUs 加执行时间。每到一个应答包就再等 kPacketWaitUs，长应答不会被截断。
  // 远端还在执行时重发的命令无害：远端从缓存应答。
  // Host waits: the first wait covers the command's execution plus the first answer
  // packet; every further wait doubles, up to kMaxWaitUs, until kBudgetUs (plus the
  // execution) has passed. Each answer packet that arrives extends the wait by
  // kPacketWaitUs, so a long answer is not cut off. A command sent again while the
  // remote still executes it is harmless: the remote answers it from its cache.
  static constexpr uint32_t kPipeBaseWaitUs = 6'000;
  static constexpr uint32_t kMaxWaitUs = 200'000;
  static constexpr uint32_t kBudgetUs = 1'000'000;
  // 控制请求可能让远端保存设置，写 Flash 时它听不到也不应答。第一次等待要盖住这段时间，
  // 否则下面的规则会在它还在写时换信道。应答一到就结束等待，不必等满。
  // A control request may make the remote store its settings; while it writes flash it
  // neither hears nor answers. The first wait covers that time, or the rule below changes
  // channel while it writes. The answer ends the wait as soon as it arrives.
  static constexpr uint32_t kControlExecutionUs = 250'000;
  // 收不到包的接收机：收发器可能停止接收而发射照常（在 SX1281 上见过）：它停在接收、什么
  // 都收不到，远端却听到每次重发并应答；重新进入接收没用，复位有用。信道被堵时表现相同。发了
  // kDeafSends 次、kDeafUs 内一个包（好坏都算）都没收到时，转发在数据信道上换信道，
  // 在 F 或锁定的信道上复位射频，一次之后继续。
  // A deaf receiver: a transceiver can stop receiving while its transmit still works
  // (seen on SX1281): it stays in receive and gets nothing, while the remote hears every
  // resend and answers it; entering receive again does not help, a reset does. A jammed
  // channel looks the same. After kDeafSends sends and kDeafUs without any packet, good
  // or bad, the forward changes channel when on a data channel, and resets the radio on F
  // or on a locked channel, once, and goes on.
  static constexpr uint32_t kDeafSends = 3;
  static constexpr uint32_t kDeafUs = 60'000;
  // 这么久没听到对方，下一条命令先 PING。 / After this long without hearing the peer,
  // the next command pings first.
  static constexpr uint32_t kQuietUs = 1'000'000;

  // DAP_ExecuteCommands 的子命令可能只剩一两个字节的空间。 / A sub-command of
  // DAP_ExecuteCommands may have only a byte or two of room left.
  static uint16_t Fail(const uint8_t* req, uint8_t* resp, uint16_t cap)
  {
    if (req != nullptr && req[0] == Byte(DapCmd::TRANSFER_ABORT))
    {
      return 0U;
    }
    if (cap >= 1U)
    {
      resp[0] = req[0];
    }
    if (cap >= 2U)
    {
      resp[1] = Byte(DapStatus::ERROR);
    }
    return cap < 2U ? cap : 2U;
  }

  // 转发一条命令并等应答；1 s 加 execution_us 内收到完整应答时为 true。more 表示之后还有
  // 命令，应答到达后射频提前准备发射。
  // Forward one command and wait for its answer; true with a complete answer within 1 s
  // plus execution_us. `more` means more commands follow: the radio prepares to transmit
  // once the answer is in.
  bool Exchange(const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
                uint16_t& out, uint32_t execution_us, bool more, bool control)
  {
    if (!port_.Running() || len == 0U || len > kMaxMessage)
    {
      return false;
    }
    const uint8_t sequence = port_.NextCommandSequence();
    ++stats_.commands;
    const uint32_t budget = kBudgetUs + execution_us;
    Reassembler answers(resp, cap);
    uint32_t wait = kPacketWaitUs + execution_us;
    const uint32_t begin = NowUs();
    uint32_t sends = 0;
    uint32_t heard = begin;  // 上一个包，好坏都算 / last packet, good or bad
    bool reset = false;
    RadioT& radio = port_.Radio();
    uint8_t* const rx = port_.Rx();
    while (NowUs() - begin < budget)
    {
      port_.SendMessage(control ? kControl : kCommand, sequence, req, len);
      ++sends;
      uint32_t deadline = NowUs() + wait;
      while (static_cast<int32_t>(deadline - NowUs()) > 0)
      {
        radio.Poll();
        const int n = radio.Receive(rx);
        if (n != 0)
        {
          heard = NowUs();
        }
        if (n < kHeader || rx[0] != kAnswer || rx[1] != sequence)
        {
          if (uart_ != nullptr && !peer_lost_ && n >= kHeader && IsUartPacket(rx[0]) &&
              uart_->OnPacket(rx, n, NowUs(), false))
          {
            if (rx[0] == kUartAck || rx[0] == kUartData)
            {
              NotePeerUartConfirmed();
            }
          }
          continue;
        }
        const auto res = answers.Add(rx, n, port_.Fragment());
        if (res == Reassembler::Result::COMPLETE)
        {
          pipe_sync_barrier_ = false;
          // 会话的下一条命令不必再从接收切出来。 / The next command of the session
          // goes out without the switch out of receive.
          if (more)
          {
            radio.PrepareSend();
          }
          out = answers.Size();
          stats_.retries += sends - 1U;
          stats_.last_rtt_us = NowUs() - begin;
          if (stats_.last_rtt_us > stats_.max_rtt_us)
          {
            stats_.max_rtt_us = stats_.last_rtt_us;
          }
          channels_.NoteExchange(sends > 1U);
          return true;
        }
        if (res == Reassembler::Result::INCOMPLETE && answers.LastFragmentNew())
        {
          deadline = NowUs() + kPacketWaitUs;
        }
      }
      if (!reset && sends >= kDeafSends && NowUs() - heard >= kDeafUs)
      {
        reset = true;
        using PingResult = typename RadioPort<RadioT>::PingResult;
        PingResult rdv = PingResult::TIMEOUT;
        if (port_.Channel() != kControlChannel && channels_.LockedChannel() == kNoChannel)
        {
          if (renew_support_ == RenewSupport::LEGACY)
          {
            channels_.NoteStray(port_.Channel(), session_.Session());
            rdv = PingResult::PEER_RESET;
          }
          else
          {
            rdv = ReselectRenew(false);
            if (rdv == PingResult::TIMEOUT)
            {
              peer_lost_ = true;
              rdv = RendezvousRenew(false);
            }
          }
        }
        else
        {
          if (port_.Restart())
          {
            rdv = PingRenew(port_.kPingBudgetUs, false, false);
          }
          else
          {
            rdv = PingResult::TIMEOUT;
          }
        }
        if (rdv == PingResult::OK)
        {
          peer_lost_ = false;
        }
        else if (rdv == PingResult::PEER_RESET)
        {
          // 远端失联且检测到 PEER_RESET 或处于 LEGACY 模式：用新会话号重建，失败返回以
          // 免二次执行未知结果命令。
          const bool rebuilt = RebuildSession();
          peer_lost_ = !rebuilt;
          stats_.retries += sends - 1U;
          ++stats_.failures;
          channels_.NoteExchange(true);
          return false;
        }
        else
        {
          // 恢复探测超时：无法确认旧租约连续性，绝不重传未知结果命令；保留锁定信道并
          // 失败返回。
          peer_lost_ = true;
          stats_.retries += sends - 1U;
          ++stats_.failures;
          channels_.NoteExchange(true);
          return false;
        }
        heard = NowUs();
      }
      wait = wait * 2U < kMaxWaitUs ? wait * 2U : kMaxWaitUs;
    }
    peer_lost_ = true;
    stats_.retries += sends - 1U;
    ++stats_.failures;
    channels_.NoteExchange(true);
    return false;
  }

  enum class RenewSupport : uint8_t
  {
    UNKNOWN = 0,
    SUPPORTED = 1,
    LEGACY = 2,
  };

  typename RadioPort<RadioT>::PingResult PingRenew(uint32_t timeout_us,
                                                   bool allow_extra_rx,
                                                   bool allow_legacy_fallback)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    const uint16_t sess = session_.Session();
    if (renew_support_ == RenewSupport::LEGACY)
    {
      if (!allow_legacy_fallback)
      {
        if (port_.Channel() != kControlChannel)
        {
          channels_.NoteStray(port_.Channel(), sess);
        }
        return PingResult::PEER_RESET;
      }
      return port_.PingEx(sess, timeout_us, allow_extra_rx, false);
    }
    const PingResult res = port_.PingEx(sess, timeout_us, allow_extra_rx, true);
    if (res == PingResult::OK || res == PingResult::PEER_RESET)
    {
      NotePeerSupportsRenew();
      return res;
    }
    if (allow_legacy_fallback && renew_support_ == RenewSupport::UNKNOWN)
    {
      const PingResult legacy = port_.PingEx(sess, timeout_us, allow_extra_rx, false);
      if (legacy == PingResult::OK)
      {
        if (renew_support_ == RenewSupport::UNKNOWN)
        {
          renew_support_ = RenewSupport::LEGACY;
        }
        return PingResult::OK;
      }
    }
    return PingResult::TIMEOUT;
  }

  typename RadioPort<RadioT>::PingResult RendezvousRenew(bool allow_legacy_fallback)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    if (renew_support_ == RenewSupport::LEGACY)
    {
      return allow_legacy_fallback ? channels_.RendezvousEx(false)
                                   : PingResult::PEER_RESET;
    }
    bool renew_confirmed = false;
    bool legacy_used = false;
    const bool allow_legacy =
        allow_legacy_fallback && renew_support_ == RenewSupport::UNKNOWN;
    const PingResult res =
        channels_.RendezvousEx(true, &renew_confirmed, allow_legacy, &legacy_used);
    if (renew_confirmed)
    {
      NotePeerSupportsRenew();
    }
    if (legacy_used && renew_support_ == RenewSupport::UNKNOWN)
    {
      renew_support_ = RenewSupport::LEGACY;
    }
    if (res == PingResult::OK || res == PingResult::PEER_RESET)
    {
      return res;
    }
    return PingResult::TIMEOUT;
  }

  typename RadioPort<RadioT>::PingResult ReselectRenew(bool allow_legacy_fallback)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    if (renew_support_ == RenewSupport::LEGACY)
    {
      return allow_legacy_fallback ? channels_.ReselectEx(false) : PingResult::PEER_RESET;
    }
    bool renew_confirmed = false;
    bool legacy_used = false;
    const bool allow_legacy =
        allow_legacy_fallback && renew_support_ == RenewSupport::UNKNOWN;
    const PingResult res =
        channels_.ReselectEx(true, &renew_confirmed, allow_legacy, &legacy_used);
    if (renew_confirmed)
    {
      NotePeerSupportsRenew();
    }
    if (legacy_used && renew_support_ == RenewSupport::UNKNOWN)
    {
      renew_support_ = RenewSupport::LEGACY;
    }
    if (res == PingResult::OK || res == PingResult::PEER_RESET)
    {
      return res;
    }
    return PingResult::TIMEOUT;
  }

  bool RebuildSession()
  {
    const bool reconfirm_uart = uart_confirmed_;
    const uint8_t prev_channel = port_.Channel();
    const uint16_t prev_session = session_.Session();
    peer_lost_ = true;
    renew_support_ = RenewSupport::UNKNOWN;
    uart_confirmed_ = false;
    uart_probe_pending_ = false;
    pipe_sync_barrier_ = true;
    ++lease_epoch_;
    if (uart_ != nullptr)
    {
      uart_->ResetSession();
    }
    if (prev_channel != kControlChannel)
    {
      channels_.NoteStray(prev_channel, prev_session);
    }
    session_.Rotate();
    if (!channels_.Rendezvous())
    {
      return false;
    }
    peer_lost_ = false;
    heard_peer_us_ = NowUs();
    session_.OnSent(heard_peer_us_);
    if (reconfirm_uart && uart_ != nullptr)
    {
      (void)ConfirmUartSubchannel();
    }
    force_rebuild_ = false;
    return true;
  }

  // 结束会话（PING 0，H3）并回 F。在数据信道上重发到对方应答，免得它留在那里等沉默超时；
  // F 上发一次。
  // End the session (PING 0, H3) and return to F. On a data channel it is sent until the
  // peer answers, so that the peer does not stay there until its silence timeout; on F it
  // is sent once.
  void EndSession()
  {
    renew_support_ = RenewSupport::UNKNOWN;
    uart_confirmed_ = false;
    uart_probe_pending_ = false;
    pipe_sync_barrier_ = false;
    ++lease_epoch_;
    const uint8_t from = port_.Channel();
    if (!port_.Ping(0,
                    from != kControlChannel ? port_.kPingBudgetUs : port_.kPingOnceUs) &&
        from != kControlChannel)
    {
      channels_.NoteStray(from, 0);
    }
    port_.TuneTo(kControlChannel);
  }

  bool TrySendUartProbe(uint32_t now)
  {
    (void)now;
    if (uart_ == nullptr || !session_.Active() || peer_lost_ || uart_confirmed_)
    {
      uart_probe_pending_ = false;
      return false;
    }
    RadioT& radio = port_.Radio();
    radio.Poll();
    if (radio.Sending())
    {
      return false;
    }
    const uint16_t cap = static_cast<uint16_t>(radio.MaxPayload());
    const uint8_t plen = uart_->BuildProbeTx(port_.Tx(), cap);
    if (plen == 0U)
    {
      uart_probe_pending_ = false;
      return false;
    }
    if (radio.Send(port_.Tx(), static_cast<decltype(radio.MaxPayload())>(plen)) !=
        LibXR::ErrorCode::OK)
    {
      return false;
    }
    uart_probe_pending_ = false;
    return true;
  }

  /// 流水线繁忙时每完成多少个 DAP 包至多插入 1 个无线串口包（防饿死且不抢占 DAP）/
  /// Anti-starvation quota while the DAP pipeline is busy: at most 1 UART packet per
  /// 8 completed DAP packets.
  static constexpr uint8_t kDapPerUartQuota = 8U;

  bool TrySendUartPacket(uint32_t now)
  {
    if (uart_ == nullptr || !uart_->Enabled() || !uart_confirmed_)
    {
      return false;
    }
    RadioT& radio = port_.Radio();
    radio.Poll();
    if (radio.Sending())
    {
      return false;
    }
    const uint16_t max_payload = static_cast<uint16_t>(radio.MaxPayload());
    (void)uart_->PollTx(now, max_payload);
    const uint16_t pkt_len =
        uart_->BuildNextTx(now, max_payload, port_.Tx(), max_payload);
    if (pkt_len == 0U)
    {
      return false;
    }
    if (radio.Send(port_.Tx(), static_cast<decltype(radio.MaxPayload())>(pkt_len)) !=
        LibXR::ErrorCode::OK)
    {
      return false;
    }
    return true;
  }

  static constexpr uint16_t kPipeBufSize = (WindowSize > 1U) ? kMaxMessage : 1U;

  struct PipeSlot
  {
    enum class State : uint8_t
    {
      FREE = 0,
      PENDING_TX,
      IN_FLIGHT,
      DONE,
    };

    State state = State::FREE;
    uint8_t seq = 0;
    uint32_t epoch = 0;
    uint16_t req_len = 0;
    uint16_t resp_len = 0;
    uint32_t begin_us = 0;
    uint32_t sent_us = 0;
    uint32_t wait_us = 0;
    uint32_t execution_us = 0;
    uint32_t sends = 0;
    uint8_t tx_frag = 0;
    uint8_t tx_count = 0;
    bool deaf_reset = false;
    uint8_t req[kPipeBufSize] = {};
    uint8_t resp[kPipeBufSize] = {};
    Reassembler reassembler{resp, sizeof(resp)};
  };

  RadioPort<RadioT>& port_;
  HostSession session_;
  ChannelPicker<RadioT> channels_;
  bool peer_lost_ = false;
  bool force_rebuild_ = false;
  uint32_t heard_peer_us_ = 0;
  uint32_t swd_hz_ = kDefaultSwdHz;
  Stats stats_;
  PipeSlot slots_[WindowSize]{};
  uint8_t pipe_head_ = 0U;
  uint8_t pipe_tail_ = 0U;
  uint8_t pipe_count_ = 0U;
  RadioUartChannelBase* uart_ = nullptr;
  uint8_t dap_since_uart_ = 0U;
  RenewSupport renew_support_ = RenewSupport::UNKNOWN;
  bool uart_confirmed_ = false;
  bool uart_probe_pending_ = false;
  bool pipe_sync_barrier_ = false;
  uint32_t lease_epoch_ = 0U;
};

}  // namespace XrDap::Radio
