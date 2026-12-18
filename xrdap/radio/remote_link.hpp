// SPDX-License-Identifier: Apache-2.0
#pragma once

// 远端一侧：接收命令、执行、发应答。会话规则见 session.hpp。
//
// 远端收到会话号为 0 的 PING、新会话号或 3 s 没有包时结束会话，并停止会话开始的采样。在
// 数据信道上 2.5 s 没听到主机，或会话结束时，自己回到控制信道。这两个时间都不算命令执行的
// 时间。应答逐包发出，不阻塞主循环。
//
// The remote side: receive commands, execute them, send the answers. Session rules:
// session.hpp.
//
// The remote ends a session on a PING with id 0, on a new id, or after 3 s without a
// packet, and then stops the sampling the session started. It returns to the control
// channel on its own after 2.5 s on a data channel without hearing the host, and when a
// session ends. Neither time counts the execution of a command. Answers go out packet by
// packet without blocking the main loop.

#include <cstdint>

#include "xrdap/radio/channel.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/radio_port.hpp"
#include "xrdap/radio/session.hpp"
#include "xrdap/radio/uart_channel.hpp"
#include "xrdap/session/transport.hpp"

namespace XrDap::Radio
{

/// @brief 远端一侧 / The remote side.
/// @tparam ExecT 命令执行器（Executor<DapT>）/ Command executor (Executor<DapT>).
/// @tparam WindowSize 应答缓存与发送窗口深度（1 = 原停等行为）/ Answer cache & TX
///         window depth (1 = legacy stop-and-wait).
template <typename RadioT, typename ExecT, uint8_t WindowSize = 1>
class RemoteLink
{
  static_assert(WindowSize >= 1U && WindowSize <= 8U,
                "WindowSize must be between 1 and 8");

 public:
  /// 应答发出后要做的事（等着的设置变更）/ What to do once an answer is out (a pending
  /// settings change).
  using AnswerDone = void (*)(void* ctx);

  RemoteLink(RadioPort<RadioT>& port, ExecT& exec, AnswerDone answer_done, void* ctx)
      : port_(port), exec_(exec), answer_done_(answer_done), ctx_(ctx)
  {
  }

  /// 可选注册无线串口子信道（nullptr 表示不启用）/ Optionally attach the wireless UART
  /// subchannel (nullptr disables it).
  void SetUartChannel(RadioUartChannelBase* uart)
  {
    uart_ = uart;
    dap_answers_since_uart_ = 0U;
  }

  /// 主循环每轮调用 / Call every round of the main loop.
  void Serve()
  {
    const bool tx_busy = PumpAnswer();
    if constexpr (WindowSize == 1U)
    {
      if (tx_busy)
      {
        return;
      }
    }
    else
    {
      // WindowSize > 1 时，只要当前包已交给底层发射（answer_index_ >= answer_count_）、
      // 没有挂起的控制应用回调、且发送队列未满、下一个缓存槽没被发射占用，就继续收下一条
      // 命令并与空中发射重叠执行 SWD。
      const bool active_done_pending =
          done_pending_ || (answering_ && cache_[answer_slot_].done_pending);
      if ((answering_ && (answer_index_ < answer_count_ || active_done_pending)) ||
          tx_q_count_ >= WindowSize || SlotBusyForTx(cache_next_))
      {
        return;
      }
      (void)tx_busy;
    }
    RadioT& radio = port_.Radio();
    uint8_t* const rx = port_.Rx();
    radio.Poll();
    const int n = radio.Receive(rx);
    const uint32_t now = NowUs();
    auto maintain_idle_state = [&](bool send_uart)
    {
      if (lease_.Tick(now) == RemoteLease::Event::ENDED)
      {
        const bool had_deferred = HasPendingDone();
        EndSession();
        if (had_deferred)
        {
          answer_done_(ctx_);
        }
      }
      if (port_.Channel() != kControlChannel && now - heard_host_us_ >= kChannelSilenceUs)
      {
        // 主机不在这个信道上了 / The host left this channel.
        port_.TuneTo(kControlChannel);
      }
      if (send_uart && uart_ != nullptr && UartConfirmed() && !answering_ &&
          tx_q_count_ == 0U && !radio.Sending())
      {
        (void)TrySendUartPacket(now);
      }
    };
    if (n < kHeader)
    {
      maintain_idle_state(true);
      return;
    }
    const uint8_t sequence = rx[1];
    if (rx[0] == kChannel)
    {
      if (ChangeChannel(n, sequence, now))
      {
        heard_host_us_ = now;
      }
      else
      {
        maintain_idle_state(false);
      }
      return;
    }
    if (rx[0] == kPing)
    {
      if (AnswerPing(n, sequence, now))
      {
        heard_host_us_ = now;
      }
      else
      {
        maintain_idle_state(false);
      }
      return;
    }
    if (IsUartPacket(rx[0]))
    {
      if (uart_ != nullptr && lease_.Active() && uart_->OnPacket(rx, n, now) &&
          lease_.OnCommand(now))
      {
        heard_host_us_ = now;
        uart_confirmed_ = true;
        if (!answering_ && tx_q_count_ == 0U && !radio.Sending())
        {
          (void)TrySendUartPacket(NowUs());
        }
      }
      else
      {
        maintain_idle_state(false);
      }
      return;
    }
    const bool control = rx[0] == kCommand ? false : (rx[0] == kControl);
    if ((rx[0] != kCommand && !control) || !lease_.OnCommand(now))  // R5
    {
      maintain_idle_state(false);
      return;
    }
    heard_host_us_ = now;
    if (!ReceiveCommand(n))
    {
      return;
    }
    const uint8_t cmd_seq = commands_.Sequence();
    const int cached_idx = FindCached(cmd_seq);
    if (cached_idx >= 0)
    {
      // 主机没收到应答：重发缓存，不再执行一次。 / The host did not get the answer:
      // send it again instead of executing twice.
      ++duplicates_;
      EnqueueAnswer(static_cast<uint8_t>(cached_idx));
      (void)PumpAnswer();
      return;
    }
    if (WindowSize > 1U && has_expected_seq_ && cmd_seq != expected_seq_)
    {
      // 窗口内前面的命令可能丢包了，不越序执行后续 SWD 命令；主机很快会按序重发。
      // Do not execute an out-of-order command ahead of a lost packet in the window.
      return;
    }
    radio.PrepareSend();  // 切到 FS 与执行重叠 / the switch to FS overlaps the execution
    const uint8_t slot_idx = cache_next_;
    AnswerSlot& slot = cache_[slot_idx];
    executing_ = true;
    uint16_t size = 0;
    if (control)
    {
      exec_.ControlHere(command_, commands_.Size(), slot.data, sizeof(slot.data), size);
    }
    else
    {
      exec_.ExecuteHere(Transport::RADIO, command_, commands_.Size(), slot.data,
                        sizeof(slot.data), size, &link_token_);
    }
    executing_ = false;
    // 执行时听不到主机，这段时间不算它沉默：长命令执行完，主机还在等应答（R3）。 /
    // The host cannot be heard during execution, so that time is not its silence: after a
    // long command the host is still waiting for the answer (R3).
    heard_host_us_ = NowUs();
    (void)lease_.OnCommand(heard_host_us_);
    slot.seq = cmd_seq;
    slot.size = size;
    slot.valid = true;
    slot.done_pending = done_pending_;
    done_pending_ = false;
    cache_next_ = static_cast<uint8_t>((slot_idx + 1U) % WindowSize);
    expected_seq_ = static_cast<uint8_t>(cmd_seq + 1U);
    has_expected_seq_ = true;
    EnqueueAnswer(slot_idx);
    (void)PumpAnswer();
  }

  /// 重启或停用射频前，先发完还在路上的应答（带单调超时上限以防卡死）/ Before the
  /// radio restarts or stops, finish pending answers (bounded by kTransmitBusyTimeoutUs).
  void FinishAnswer()
  {
    if (!port_.Running() && !port_.Pairing())
    {
      return;
    }
    if (!PumpAnswer() && tx_q_count_ == 0U && !port_.Radio().Sending())
    {
      return;
    }
    const uint32_t deadline = NowUs() + RadioPort<RadioT>::kTransmitBusyTimeoutUs;
    while (PumpAnswer() || tx_q_count_ > 0U || port_.Radio().Sending())
    {
      port_.Radio().Poll();
      if (static_cast<int32_t>(NowUs() - deadline) >= 0)
      {
        answering_ = false;
        answer_packet_ = 0U;
        answer_index_ = answer_count_;
        tx_q_head_ = 0U;
        tx_q_count_ = 0U;
        done_pending_ = false;
        answer_failed_ = false;
        break;
      }
    }
  }

  /// R4：清掉会话留下的东西 / R4: drop what a session left behind.
  void Reset()
  {
    if (lease_.OnPing(0, NowUs()) != RemoteLease::Event::NONE)
    {
      EndSession();
    }
    commands_.Reset();
    ClearCache();
    has_expected_seq_ = false;
    answering_ = false;
    answer_failed_ = false;
    done_pending_ = false;
    tx_q_head_ = 0U;
    tx_q_count_ = 0U;
    dap_answers_since_uart_ = 0U;
    uart_confirmed_ = false;
    ++lease_epoch_;
    if (uart_ != nullptr)
    {
      uart_->ResetSession();
    }
  }

  /// 应答发出后再调用 AnswerDone / Call AnswerDone once the answer is out.
  void DeferUntilAnswered() { done_pending_ = true; }

  /// 正在执行一条经无线来的请求 / A request from the radio is being executed.
  bool Executing() const { return executing_; }
  bool Answering() const { return answering_; }
  bool HasQueuedAnswer() const { return tx_q_count_ > 0U; }
  /// 会话打开（对方经无线在用本探针）/ A session is open (the peer drives this probe over
  /// the radio).
  bool Active() const { return lease_.Active(); }
  /// 对端已在当前租约内发送过合法串口包（确认支持 UART 子信道）/ Peer sent a valid
  /// UART subchannel packet within the active lease.
  bool UartConfirmed() const { return lease_.Active() && uart_confirmed_; }
  uint32_t LeaseEpoch() const { return lease_epoch_; }
  /// 从缓存应答的次数 / Answers sent from the cache.
  uint32_t Duplicates() const { return duplicates_; }

 private:
  // 在数据信道上这么久没听到主机就回 F：长于心跳（1 s）加一次扫描，短于租期（3 s），所以
  // 回 F 不结束会话。
  // Return to F after this long on a data channel without hearing the host: longer than
  // the heartbeat (1 s) plus a scan, shorter than the lease (3 s), so that returning to F
  // does not end the session.
  static constexpr uint32_t kChannelSilenceUs = 2'500'000;

  // R4：清掉结束的会话留下的东西，连接在无线上时作废。 / R4: drop what the ended session
  // left behind; a connection on the radio lapses.
  void EndSession()
  {
    commands_.Reset();
    ClearCache();
    has_expected_seq_ = false;
    answering_ = false;
    answer_failed_ = false;
    done_pending_ = false;
    tx_q_head_ = 0U;
    tx_q_count_ = 0U;
    dap_answers_since_uart_ = 0U;
    uart_confirmed_ = false;
    ++lease_epoch_;
    if (uart_ != nullptr)
    {
      uart_->ResetSession();
    }
    const uint32_t lost = link_token_;
    link_token_ = 0U;
    exec_.LinkLost(Transport::RADIO, lost);
    port_.TuneTo(kControlChannel);
  }

  bool HasPendingDone() const
  {
    if (done_pending_)
    {
      return true;
    }
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      if (cache_[i].valid && cache_[i].done_pending)
      {
        return true;
      }
    }
    return false;
  }

  bool ChangeChannel(int n, uint8_t sequence, uint32_t now)
  {
    uint16_t session = 0;
    uint8_t channel = kNoChannel;
    if (!ParseChannel(port_.Rx(), n, session, channel) || !IsChannel(channel) ||
        session != lease_.Session() || !lease_.OnCommand(now))
    {
      return false;
    }
    FinishAnswer();
    port_.Transmit(port_.Tx(),
                   BuildChannel(kChannelAck, sequence, session, channel, port_.Tx()));
    port_.FinishSending();
    port_.TuneTo(channel);
    return true;
  }

  bool AnswerPing(int n, uint8_t sequence, uint32_t now)
  {
    uint16_t session = 0;
    bool renew_only = false;
    if (!ParsePing(port_.Rx(), n, session, renew_only))
    {
      return false;
    }
    const bool same_session = (session != 0U && session == lease_.Session());
    // 仅续租心跳（RENEW_ONLY）绝不新建或重建已丢失/不同的租约；直接回报当前会话号
    // （如 0），让主机同步重置后再以新会话号重建。 / A RENEW_ONLY PING must never
    // recreate a lost or differing lease; echo our actual session id (e.g. 0) so the host
    // resets in lockstep and opens a fresh session.
    if (renew_only && !same_session)
    {
      port_.FinishSending();
      port_.SendPing(kPong, sequence, lease_.Session());
      return false;
    }
    if (same_session)
    {
      FinishAnswer();
    }
    else
    {
      port_.FinishSending();
      answering_ = false;
      tx_q_head_ = 0U;
      tx_q_count_ = 0U;
    }
    if (!same_session)
    {
      has_expected_seq_ = false;
      ++lease_epoch_;
    }
    const bool changed = lease_.OnPing(session, now) != RemoteLease::Event::NONE;
    // 先在 PING 来的信道上应答，再结束会话（结束时回 F）。 / Answer on the channel the
    // PING came on first, then end the session (which returns to F).
    port_.SendPing(kPong, sequence, lease_.Session());
    if (changed)
    {
      const bool had_deferred = HasPendingDone();
      EndSession();
      if (had_deferred)
      {
        answer_done_(ctx_);
      }
    }
    return true;
  }

  // 收下命令的一个分片；其余分片紧跟着到，在这里接着收，不等主循环下一圈。命令齐了、这一串
  // 也发完了（到了最后一片，或 kPacketWaitUs 没有下一片）时为 true：重发可能在中途就把
  // 命令拼齐，而主机发射时听不到应答。
  // Take one fragment of a command; the others follow right behind it and are received
  // here instead of on the next turns of the main loop. True once the command is complete
  // and the burst is over (its last fragment arrived, or none for kPacketWaitUs): a
  // resend can complete the command halfway, and the host cannot hear an answer while it
  // transmits.
  bool ReceiveCommand(int n)
  {
    RadioT& radio = port_.Radio();
    uint8_t* const rx = port_.Rx();
    const uint8_t kind = rx[0];
    auto added = commands_.Add(rx, n, port_.Fragment());
    bool complete = IsComplete(added);
    bool last = IsLastFragment(rx);
    uint32_t deadline = NowUs() + kPacketWaitUs;
    while ((complete ? !last : added == Reassembler::Result::INCOMPLETE) &&
           static_cast<int32_t>(deadline - NowUs()) > 0)
    {
      radio.Poll();
      const int m = radio.Receive(rx);
      if (m < kHeader || rx[0] != kind || !lease_.OnCommand(NowUs()))
      {
        continue;
      }
      // 已拼齐的命令还在缓冲里等执行，别的消息不能覆盖它；主机会重发那条消息。
      // The completed command waits in the buffer and another message must not overwrite
      // it; the host sends that message again.
      if (complete && !commands_.IsSameMessage(rx))
      {
        break;
      }
      added = commands_.Add(rx, m, port_.Fragment());
      complete = complete || IsComplete(added);
      last = IsLastFragment(rx);
      deadline = NowUs() + kPacketWaitUs;
    }
    return complete;
  }

  // 拼齐了，或者是刚拼齐的消息的重发（从缓存应答）。 / Complete, or a resend of the
  // message just completed (answered from the cache).
  static bool IsComplete(Reassembler::Result result)
  {
    return result == Reassembler::Result::COMPLETE ||
           result == Reassembler::Result::DUPLICATE;
  }

  int FindCached(uint8_t seq) const
  {
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      if (cache_[i].valid && cache_[i].seq == seq)
      {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  void ClearCache()
  {
    for (uint8_t i = 0U; i < WindowSize; ++i)
    {
      cache_[i].valid = false;
      cache_[i].done_pending = false;
    }
    cache_next_ = 0U;
  }

  bool SlotBusyForTx(uint8_t slot_idx) const
  {
    if (answering_ && answer_slot_ == slot_idx)
    {
      return true;
    }
    for (uint8_t i = 0U; i < tx_q_count_; ++i)
    {
      const uint8_t q_pos = static_cast<uint8_t>((tx_q_head_ + i) % WindowSize);
      if (tx_q_[q_pos] == slot_idx)
      {
        return true;
      }
    }
    return false;
  }

  void EnqueueAnswer(uint8_t slot_idx)
  {
    if (answering_ && answer_slot_ == slot_idx && answer_index_ == 0U)
    {
      return;
    }
    for (uint8_t i = 0U; i < tx_q_count_; ++i)
    {
      const uint8_t q_pos = static_cast<uint8_t>((tx_q_head_ + i) % WindowSize);
      if (tx_q_[q_pos] == slot_idx)
      {
        return;
      }
    }
    if (tx_q_count_ < WindowSize)
    {
      const uint8_t tail = static_cast<uint8_t>((tx_q_head_ + tx_q_count_) % WindowSize);
      tx_q_[tail] = slot_idx;
      ++tx_q_count_;
    }
  }

  void StartAnswer(uint8_t slot_idx)
  {
    answer_slot_ = slot_idx;
    answer_index_ = 0;
    answer_packet_ = 0;
    answer_count_ = FragmentCount(cache_[slot_idx].size, port_.Fragment());
    answer_failed_ = false;
    answering_ = true;
  }

  // 推进应答：上一包发完就发下一包，中间不回接收；全部发出后从队列取下一条或做等着的事。
  // 返回 true 表示当前还有未发出或正在发射的数据。
  bool PumpAnswer()
  {
    RadioT& radio = port_.Radio();
    while (true)
    {
      if (!answering_)
      {
        if (tx_q_count_ == 0U)
        {
          return false;
        }
        if (uart_ != nullptr && UartConfirmed() &&
            dap_answers_since_uart_ >= kDapPerUartQuota && !radio.Sending())
        {
          if (TrySendUartPacket(NowUs()))
          {
            dap_answers_since_uart_ = 0U;
            return true;
          }
        }
        const uint8_t slot_idx = tx_q_[tx_q_head_];
        tx_q_head_ = static_cast<uint8_t>((tx_q_head_ + 1U) % WindowSize);
        --tx_q_count_;
        StartAnswer(slot_idx);
      }
      if (answer_index_ < answer_count_)
      {
        const AnswerSlot& slot = cache_[answer_slot_];
        if (answer_packet_ == 0U)
        {
          answer_packet_ = BuildFragment(kAnswer, slot.seq, slot.data, slot.size,
                                         port_.Fragment(), answer_index_, port_.Tx());
        }
        const auto tx_err = radio.Send(
            port_.Tx(), static_cast<decltype(radio.MaxPayload())>(answer_packet_));
        if (tx_err == LibXR::ErrorCode::OK)
        {
          answer_packet_ = 0;
          ++answer_index_;
        }
        else if (tx_err != LibXR::ErrorCode::BUSY)
        {
          answer_packet_ = 0;
          answer_index_ = answer_count_;
          answer_failed_ = true;
        }
        return true;
      }
      if (radio.Sending())
      {
        radio.Poll();
        if (radio.Sending())
        {
          return true;
        }
      }
      answering_ = false;
      if (uart_ != nullptr && dap_answers_since_uart_ < kDapPerUartQuota)
      {
        ++dap_answers_since_uart_;
      }
      const bool failed = answer_failed_;
      answer_failed_ = false;
      if (!failed && cache_[answer_slot_].done_pending)
      {
        cache_[answer_slot_].done_pending = false;
        answer_done_(ctx_);
      }
    }
  }

  static constexpr uint8_t kDapPerUartQuota = 8U;

  bool TrySendUartPacket(uint32_t now)
  {
    if (uart_ == nullptr || !uart_->Enabled() || !UartConfirmed())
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
    (void)uart_->PollTx(now, max_payload, true);
    const uint16_t pkt_len =
        uart_->BuildNextTx(now, max_payload, port_.Tx(), max_payload, true);
    if (pkt_len == 0U)
    {
      return false;
    }
    return radio.Send(port_.Tx(), static_cast<decltype(radio.MaxPayload())>(pkt_len)) ==
           LibXR::ErrorCode::OK;
  }

  struct AnswerSlot
  {
    uint8_t seq = 0;
    uint16_t size = 0;
    bool valid = false;
    bool done_pending = false;
    uint8_t data[kMaxMessage] = {};
  };

  RadioPort<RadioT>& port_;
  ExecT& exec_;
  AnswerDone answer_done_;
  void* ctx_;

  uint8_t command_[kMaxMessage] = {};
  AnswerSlot cache_[WindowSize]{};
  uint8_t cache_next_ = 0U;
  uint8_t tx_q_[WindowSize]{};
  uint8_t tx_q_head_ = 0U;
  uint8_t tx_q_count_ = 0U;
  bool has_expected_seq_ = false;
  uint8_t expected_seq_ = 0U;

  Reassembler commands_{command_, sizeof(command_)};
  RemoteLease lease_;
  uint32_t heard_host_us_ = 0;  // 上一个主机的包 / last packet from the host
  uint32_t duplicates_ = 0;
  bool executing_ = false;
  bool done_pending_ = false;
  bool answer_failed_ = false;
  bool answering_ = false;
  uint8_t answer_slot_ = 0;
  uint8_t answer_index_ = 0;
  uint8_t answer_count_ = 0;
  // Tx() 里待发的应答包长，0 为还没生成。 / Size of the answer packet waiting in Tx(), 0
  // before it is built.
  uint16_t answer_packet_ = 0;
  RadioUartChannelBase* uart_ = nullptr;
  bool uart_confirmed_ = false;
  uint32_t lease_epoch_ = 0U;
  uint8_t dap_answers_since_uart_ = 0U;
  uint32_t link_token_ = 0U;
};

}  // namespace XrDap::Radio
