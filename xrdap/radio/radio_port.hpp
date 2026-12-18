// SPDX-License-Identifier: Apache-2.0
#pragma once

// 探针自己的射频：启动和换信道、发包、等应答。主机、远端和配对都经它用收发器。
//
// The probe's own radio: start-up and channel changes, sending, waiting for answers. The
// host, the remote and pairing all use the transceiver through it.

#include <cstdint>
#include <cstring>

#include "timebase.hpp"
#include "xrdap/radio/channel.hpp"
#include "xrdap/radio/identity.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/settings.hpp"
#include "xrdap/radio/transceiver.hpp"

namespace XrDap::Radio
{

inline uint32_t NowUs()
{
  return static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds());
}

/// 不回绕的时间，给隔很久还要比较的记录用 / Time that does not wrap, for records compared
/// long afterwards.
inline uint64_t NowUs64() { return LibXR::Timebase::GetMicroseconds(); }

/// @brief 探针自己的射频 / The probe's own radio.
/// @tparam RadioT 收发器驱动（transceiver.hpp）/ Transceiver driver (transceiver.hpp).
template <typename RadioT>
class RadioPort
{
 public:
  using ExtraRxFn = void (*)(void* ctx, const uint8_t* packet, int size, uint32_t now_us);

  explicit RadioPort(RadioT& radio) : radio_(radio) {}

  /// @brief 可选：注册在等待 PING 应答期间收到的无线串口包回调 / Optional callback for
  ///        wireless UART packets arriving while waiting for a PING reply.
  void SetExtraRx(ExtraRxFn fn, void* ctx)
  {
    extra_rx_ = fn;
    extra_rx_ctx_ = ctx;
  }

  /// 按速率和身份启动，在控制信道上；成功返回 true / Start with this rate and
  /// identity on the control channel; true on success.
  bool Start(Rate rate, const Identity& identity)
  {
    params_.rate = rate;
    params_.frequency_hz = ChannelHz(kControlChannel);
    params_.crc_seed = identity.crc_seed;
    std::memcpy(params_.address, identity.address, sizeof(params_.address));
    const bool ok = radio_.Start(params_) == LibXR::ErrorCode::OK;
    channel_ = kControlChannel;
    return ok;
  }

  /// 复位射频，留在当前信道；成功返回 true / Reset the radio and stay on the current
  /// channel; true on success.
  bool Restart()
  {
    params_.frequency_hz = ChannelHz(channel_);
    return radio_.Start(params_) == LibXR::ErrorCode::OK;
  }

  bool TuneTo(uint8_t channel)
  {
    if (channel == channel_)
    {
      return true;
    }
    if (!running_ && !pairing_)
    {
      channel_ = channel;  // 射频没在用，下次启动在 F / radio off; it starts on F
      return true;
    }
    if (!FinishSending() || radio_.Tune(ChannelHz(channel)) != LibXR::ErrorCode::OK)
    {
      return false;
    }
    channel_ = channel;
    return true;
  }

  /// 发出一包：上一包还在发射时等待（带单调超时上限以防卡死），成功返回 true / Send one
  /// packet: wait while the previous one is on air (bounded by `kTransmitBusyTimeoutUs`),
  /// returning true when accepted or false on failure/timeout.
  static constexpr uint32_t kTransmitBusyTimeoutUs = 100'000U;
  bool Transmit(const uint8_t* packet, uint16_t size)
  {
    const auto payload_len = static_cast<decltype(radio_.MaxPayload())>(size);
    const auto first = radio_.Send(packet, payload_len);
    if (first == LibXR::ErrorCode::OK)
    {
      return true;
    }
    if (first != LibXR::ErrorCode::BUSY)
    {
      return false;
    }
    const uint32_t deadline = NowUs() + kTransmitBusyTimeoutUs;
    for (;;)
    {
      const auto res = radio_.Send(packet, payload_len);
      if (res == LibXR::ErrorCode::OK)
      {
        return true;
      }
      if (res != LibXR::ErrorCode::BUSY)
      {
        return false;
      }
      if (static_cast<int32_t>(NowUs() - deadline) >= 0)
      {
        return false;
      }
    }
  }

  /// 等最后一包发完，转回接收（带单调超时上限以防卡死）/ Wait for the last packet and
  /// return to receive (bounded by `kTransmitBusyTimeoutUs`).
  bool FinishSending()
  {
    if (!radio_.Sending())
    {
      return true;
    }
    const uint32_t deadline = NowUs() + kTransmitBusyTimeoutUs;
    while (radio_.Sending())
    {
      radio_.Poll();
      if (static_cast<int32_t>(NowUs() - deadline) >= 0)
      {
        return false;
      }
    }
    return true;
  }

  void SendMessage(uint8_t kind, uint8_t sequence, const uint8_t* data, uint16_t size)
  {
    const uint16_t fragment = Fragment();
    const uint8_t count = FragmentCount(size, fragment);
    for (uint8_t i = 0; i < count; ++i)
    {
      if (!Transmit(tx_, BuildFragment(kind, sequence, data, size, fragment, i, tx_)))
      {
        return;
      }
    }
    (void)FinishSending();
  }

  void SendPing(uint8_t kind, uint8_t sequence, uint16_t session, bool renew_only = false)
  {
    if (Transmit(tx_, BuildPing(kind, sequence, session, tx_, renew_only)))
    {
      (void)FinishSending();
    }
  }

  /// @brief PING 握手结果 / Outcome of a PING handshake.
  enum class PingResult : uint8_t
  {
    TIMEOUT = 0,     ///< 超时未收到同序号 PONG / No matching PONG before timeout
    OK = 1,          ///< 收到 PONG 且会话号一致 / PONG echoed our session
    PEER_RESET = 2,  ///< 远端回报了不同或为 0 的会话号（已重启或过期）/ Peer echoed 0 or
                     ///< a different session (rebooted or lease expired)
  };

  /// 主机：发 PING(session)，等待同序号 PONG。若 renew_only=true 且远端已丢租约，PONG
  /// 回报实际持有的会话号（如 0）时立刻返回 PEER_RESET，以便主机同步重置两边后再开新会话
  /// / Host: send PING(session) and wait for PONG. When renew_only=true and the peer
  /// echoes a different/0 session, return PEER_RESET so both sides reset in lockstep.
  PingResult PingEx(uint16_t session, uint32_t timeout_us, bool allow_extra_rx = false,
                    bool renew_only = false)
  {
    if (!running_)
    {
      return PingResult::TIMEOUT;
    }
    const uint8_t sequence = NextSequence();
    const uint32_t begin = NowUs();
    do
    {
      SendPing(kPing, sequence, session, renew_only);
      const uint32_t deadline = NowUs() + PingWaitUs();
      while (static_cast<int32_t>(deadline - NowUs()) > 0)
      {
        radio_.Poll();
        uint16_t echoed = 0;
        const int n = radio_.Receive(rx_);
        if (n > 0 && rx_[0] == kPong && rx_[1] == sequence && ParsePing(rx_, n, echoed))
        {
          if (echoed == session)
          {
            return PingResult::OK;
          }
          if (renew_only && session != 0U)
          {
            return PingResult::PEER_RESET;
          }
        }
        if (allow_extra_rx && session != 0U && extra_rx_ != nullptr && n >= kHeader &&
            IsUartPacket(rx_[0]))
        {
          extra_rx_(extra_rx_ctx_, rx_, n, NowUs());
        }
      }
    } while (NowUs() - begin < timeout_us);
    return PingResult::TIMEOUT;
  }

  /// 主机：发 PING(session)，timeout_us 内对方回 PONG 时为 true；每 PingWaitUs() 重发 /
  /// Host: send PING(session); true when the peer answers with a PONG within timeout_us;
  /// repeats every PingWaitUs().
  bool Ping(uint16_t session, uint32_t timeout_us, bool allow_extra_rx = false)
  {
    return PingEx(session, timeout_us, allow_extra_rx, false) == PingResult::OK;
  }

  /// @brief 主机：无破坏性在线探测（发 `PING(0, renew_only=true)`，远端收到只回 `PONG` 不
  ///        重建也不终止其当前会话；收到匹配序号的任意 `PONG` 即返回 true）/
  ///        Non-destructive peer liveness probe (`PING(0, renew_only=true)`): remote
  ///        echoes its session without mutating any lease; any matching-sequence `PONG`
  ///        returns true.
  bool PingProbe(uint32_t timeout_us)
  {
    if (!running_)
    {
      return false;
    }
    const uint8_t sequence = NextSequence();
    const uint32_t begin = NowUs();
    do
    {
      SendPing(kPing, sequence, 0U, true);
      const uint32_t deadline = NowUs() + PingWaitUs();
      while (static_cast<int32_t>(deadline - NowUs()) > 0)
      {
        radio_.Poll();
        uint16_t echoed = 0U;
        const int n = radio_.Receive(rx_);
        if (n > 0 && rx_[0] == kPong && rx_[1] == sequence && ParsePing(rx_, n, echoed))
        {
          return true;
        }
      }
    } while (NowUs() - begin < timeout_us);
    return false;
  }

  /// 主机：wait_us 内等一个 kind 类型、序号为 sequence 的包，收到时它在 Rx() 里 / Host:
  /// wait up to wait_us for a packet of `kind` with `sequence`; it is in Rx() then.
  int AwaitReply(uint8_t kind, uint8_t sequence, uint32_t wait_us)
  {
    const uint32_t deadline = NowUs() + wait_us;
    while (static_cast<int32_t>(deadline - NowUs()) > 0)
    {
      radio_.Poll();
      const int n = radio_.Receive(rx_);
      if (n >= kHeader && rx_[0] == kind && rx_[1] == sequence)
      {
        return n;
      }
    }
    return 0;
  }

  /// 主机发出的下一个序号 / The next sequence the host sends.
  uint8_t NextSequence() { return ++host_sequence_; }
  /// 主机发出的下一条命令/控制请求序号 / The next command/control sequence.
  uint8_t NextCommandSequence() { return ++cmd_sequence_; }

  uint16_t Fragment() const
  {
    return static_cast<uint16_t>(radio_.MaxPayload() - kHeader);
  }
  uint8_t Channel() const { return channel_; }

  /// 按设置在用无线 / The radio is in use according to the settings.
  bool Running() const { return running_; }
  void SetRunning(bool running) { running_ = running; }
  /// 配对占用着射频 / Pairing holds the radio.
  bool Pairing() const { return pairing_; }
  void SetPairing(bool pairing) { pairing_ = pairing; }

  RadioT& Radio() { return radio_; }
  const RadioT& Radio() const { return radio_; }
  uint8_t* Tx() { return tx_; }
  uint8_t* Rx() { return rx_; }

  /// 等一个 PING 的应答多久：kPacketWaitUs 加一段每次不同的偏移，让同时找对方的几对不会
  /// 一直撞在一起 / How long to wait for the answer of a PING: kPacketWaitUs plus an
  /// offset that changes every time, which keeps pairs looking for their peers at the
  /// same time from colliding again and again.
  uint32_t PingWaitUs() const
  {
    return kPacketWaitUs + ((NowUs() >> 3) ^ params_.crc_seed) % kPingOffsetUs;
  }

  static constexpr uint32_t kPingOffsetUs = 1'024;
  /// 发一次、不重发的 PING：心跳和 F 上的结束会话 / A PING sent once: the heartbeat and
  /// ending a session on F.
  static constexpr uint32_t kPingOnceUs = 0;
  /// PING 至多重发这么久 / A PING is sent again for up to this long.
  static constexpr uint32_t kPingBudgetUs = 30'000;

 private:
  static constexpr uint16_t kBufSize = RadioMaxPayload<RadioT>::value;

  RadioT& radio_;
  LinkParams params_{};
  uint8_t channel_ = kControlChannel;  // 射频现在所在的信道 / the channel the radio is on
  uint8_t host_sequence_ = 0;
  uint8_t cmd_sequence_ = 0;
  bool running_ = false;
  bool pairing_ = false;
  ExtraRxFn extra_rx_ = nullptr;
  void* extra_rx_ctx_ = nullptr;
  uint8_t tx_[kBufSize] = {};
  uint8_t rx_[kBufSize] = {};
};

}  // namespace XrDap::Radio
