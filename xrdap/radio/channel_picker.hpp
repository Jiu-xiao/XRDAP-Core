// SPDX-License-Identifier: Apache-2.0
#pragma once

// 主机怎么选数据信道、怎么把对方一起带过去。选点的纯逻辑在 channel.hpp。
//
// 配对和建立会话都在控制信道 F 上。主机在 F 上找到对方后选一个数据信道（锁定的、或扫描里
// 最好的；第一次建立时先扫描），在 F 上发 CHANNEL，收到 CHANNEL_ACK 后双方一起换过去，再
// PING 一次确认。只有主机扫描。会话中重发率过高或接收机“聋了”时，主机拉黑这个信道，换到
// 下一个最好的点；不成就回 F 重新建立。
//
// How the host picks a data channel and takes the peer along. The pure logic of choosing
// a point is in channel.hpp.
//
// Pairing and opening a session happen on the control channel F. Once the host has
// reached its peer on F it picks a data channel (the locked one, or the best of a scan;
// the first session scans first), sends CHANNEL on F, and on CHANNEL_ACK both move there
// and confirm with a PING. Only the host scans. When a session sees too many resends or a
// deaf receiver, the host bans the channel and moves to the next best point, or opens the
// session on F again when that fails.

#include <cstdint>

#include "xrdap/radio/channel.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/radio_port.hpp"
#include "xrdap/radio/session.hpp"
#include "xrdap/radio/settings.hpp"
#include "xrdap/radio/transceiver.hpp"

namespace XrDap::Radio
{

/// @brief 主机选信道 / The host's choice of channel.
template <typename RadioT>
class ChannelPicker
{
  using Profile = RadioChannelProfile<RadioT>;
  static_assert(Profile::kScanCount > 0U && Profile::kScanPasses > 0U &&
                    Profile::kBanSpan > 0U && Profile::ScanChannel(0U) < kChannels &&
                    Profile::ScanChannel(Profile::kScanCount - 1U) < kChannels,
                "invalid RadioChannelProfile");

 public:
  /// @param settings 探针的设置（锁定的信道）/ The probe's settings (the locked channel).
  /// @param session 主机的会话 / The host's session.
  ChannelPicker(RadioPort<RadioT>& port, const Settings& settings,
                const HostSession& session)
      : port_(port), settings_(settings), session_(session)
  {
  }

  /// 锁定的信道，自动时为 kNoChannel / The locked channel, kNoChannel when automatic.
  uint8_t LockedChannel() const
  {
    return settings_.channel_lock != 0U && settings_.channel_lock <= kChannels
               ? static_cast<uint8_t>(settings_.channel_lock - 1U)
               : kNoChannel;
  }

  /// @brief 找到对方（第一次先扫描），需要时换到数据信道（支持区分仅续租与重建）/ Find
  ///        the peer and move to the data channel, preserving PEER_RESET when
  ///        `renew_only` discovers a peer whose lease expired or rebooted, and recording
  ///        whether any valid RENEW_ONLY PONG already confirmed capability.
  typename RadioPort<RadioT>::PingResult RendezvousEx(bool renew_only = false,
                                                      bool* renew_confirmed = nullptr,
                                                      bool allow_legacy_confirm = false,
                                                      bool* legacy_used = nullptr)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    bool find_legacy = false;
    const PingResult find =
        FindPeerEx(renew_only, renew_confirmed, allow_legacy_confirm, &find_legacy);
    if (find != PingResult::OK)
    {
      if (find_legacy && legacy_used != nullptr)
      {
        *legacy_used = true;
      }
      return find;
    }
    if (find_legacy && legacy_used != nullptr)
    {
      *legacy_used = true;
    }
    if (port_.Channel() != kControlChannel)
    {
      return PingResult::OK;  // 对方还在数据信道上，接着用 / peer still on a data channel
    }
    if (LockedChannel() == kNoChannel && !channels_.Scanned())
    {
      if (!ScanAll())
      {
        return PingResult::TIMEOUT;
      }
    }
    const uint8_t target = ChooseChannel();
    const bool sw_renew = renew_only && !find_legacy;
    const bool already_confirmed = (renew_confirmed != nullptr && *renew_confirmed);
    bool sw_legacy = false;
    const PingResult sw =
        SwitchToEx(target, sw_renew, renew_confirmed,
                   sw_renew && allow_legacy_confirm && !already_confirmed, &sw_legacy);
    if (sw_legacy && legacy_used != nullptr)
    {
      *legacy_used = true;
    }
    if (sw == PingResult::OK)
    {
      return PingResult::OK;
    }
    channels_.Ban(target, NowUs64());
    if (sw == PingResult::PEER_RESET)
    {
      return PingResult::PEER_RESET;
    }
    const bool post_confirmed = (renew_confirmed != nullptr && *renew_confirmed);
    return FindPeerEx(sw_renew && !sw_legacy, renew_confirmed,
                      sw_renew && !sw_legacy && allow_legacy_confirm && !post_confirmed,
                      legacy_used);
  }

  bool Rendezvous() { return RendezvousEx(false) == RadioPort<RadioT>::PingResult::OK; }

  /// @brief 会话中当前数据信道变差：拉黑它，换到下一个最好的点；不成就回 F / The data
  ///        channel turned bad during a session: ban it and move to the next best point;
  ///        when that fails, return to F (propagating PEER_RESET if the peer rebooted).
  typename RadioPort<RadioT>::PingResult ReselectEx(bool renew_only = false,
                                                    bool* renew_confirmed = nullptr,
                                                    bool allow_legacy_confirm = false,
                                                    bool* legacy_used = nullptr)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    channels_.Ban(port_.Channel(), NowUs64());
    retries_.Reset();
    if (LockedChannel() != kNoChannel)
    {
      return PingResult::OK;  // 锁定时不换 / a locked channel stays
    }
    const uint8_t from = port_.Channel();
    const uint8_t target = ChooseChannel();
    stray_ = kNoChannel;
    stray_alt_ = kNoChannel;
    const PingResult sw = SwitchToEx(target, renew_only, renew_confirmed,
                                     allow_legacy_confirm, legacy_used);
    if (sw == PingResult::OK)
    {
      return PingResult::OK;
    }
    channels_.Ban(target, NowUs64());
    if (sw == PingResult::PEER_RESET)
    {
      return PingResult::PEER_RESET;
    }
    if (stray_ == kNoChannel && from != kControlChannel)
    {
      NoteStray(from, session_.Session());
    }
    (void)port_.TuneTo(kControlChannel);
    return PingResult::TIMEOUT;
  }

  bool Reselect() { return ReselectEx(false) == RadioPort<RadioT>::PingResult::OK; }

  /// 记下对方可能还留着的数据信道。对方要到沉默超时才回 F，这段时间里 F 上找不到它 / Note
  /// a data channel the peer may still be on. It returns to F only after its silence
  /// timeout, and until then F does not find it.
  void NoteStray(uint8_t channel, uint16_t session)
  {
    stray_ = channel;
    stray_session_ = session;
  }

  void NoteStrayAlt(uint8_t channel, uint16_t session)
  {
    stray_alt_ = channel;
    stray_alt_session_ = session;
  }

  /// 记一次往返 / Note one exchange.
  void NoteExchange(bool retried) { reselect_ = retries_.Add(retried) || reselect_; }

  /// 重发率过高，该换信道了（只报一次）/ Too many resends, time to change channel
  /// (reported once).
  bool TakeReselect()
  {
    const bool reselect = reselect_;
    reselect_ = false;
    return reselect;
  }

 private:
  // 在 F 上找对方：DAP_Connect 和回退重建给这么久。F 忙碌 40% 时，3 ms 一次的 PING 在
  // 这段时间里全部失败的可能可以忽略。
  // Reaching the peer on F: DAP_Connect and a fallback get this long. With F busy 40% of
  // the time, a PING every 3 ms practically never fails for this long.
  static constexpr uint32_t kRendezvousUs = 300'000;
  // 换信道：CHANNEL 至多重发这么久；每 kSwitchProbe 次没有 ACK，就到目标信道上 PING
  // 一次（对方可能已经换过去，只是 ACK 丢了）。
  // Changing channel: CHANNEL is sent again for up to this long; after every
  // kSwitchProbe sends without an ACK the host pings on the target channel once (the peer
  // may have moved and only the ACK was lost).
  static constexpr uint32_t kSwitchUs = 100'000;
  static constexpr uint32_t kSwitchProbe = 4;
  // 扫描按 RadioChannelProfile<RadioT>（Profile）进行：每点先等 Profile::kSettleUs 再读
  // Profile::kDwellUs，共扫 Profile::kScanPasses 遍，每个点留最差的一遍。首次扫描在
  // DAP_Connect 里，总耗时需短于工具的 USB 超时（OpenOCD 1 s）。
  // Scan uses RadioChannelProfile<RadioT> (`Profile`): each point is read for
  // Profile::kDwellUs after Profile::kSettleUs over Profile::kScanPasses passes, keeping
  // the worst pass of each point. The first scan runs inside DAP_Connect and must stay
  // below the tools' USB timeout (OpenOCD: 1 s).

  // 测一个点；调用方之后回到原信道。 / Measure one point; the caller returns to its
  // channel afterwards.
  bool Measure(uint8_t channel, ChannelSample& out)
  {
    if (!port_.TuneTo(channel))
    {
      return false;
    }
    LibXR::Timebase::DelayMicroseconds(Profile::kSettleUs);
    RssiMeter meter;
    const uint32_t begin = NowUs();
    do
    {
      meter.Add(port_.Radio().RssiInstant());
    } while (NowUs() - begin < Profile::kDwellUs);
    out = meter.Result();
    return true;
  }

  bool ScanAll()
  {
    const uint8_t back = port_.Channel();
    channels_.ClearSamples();
    for (uint8_t pass = 0; pass < Profile::kScanPasses; ++pass)
    {
      for (uint8_t idx = 0; idx < Profile::kScanCount; ++idx)
      {
        const uint8_t channel = Profile::ScanChannel(idx);
        ChannelSample sample{};
        if (IsChannel(channel) && Measure(channel, sample))
        {
          channels_.Merge(channel, sample);
        }
      }
    }
    if (!port_.TuneTo(back))
    {
      channels_.ClearSamples();
      return false;
    }
    return true;
  }

  // 该用的数据信道：锁定的，或扫描里最好的（按 link_id 分散平局起点）；都没有时为 F。
  // The data channel to use: the locked one or the best of the scan (tie-broken from a
  // link_id-dependent start index); F when there is none.
  uint8_t ChooseChannel()
  {
    const uint8_t locked = LockedChannel();
    if (locked != kNoChannel)
    {
      return locked;
    }
    const uint32_t id = settings_.link_id;
    const uint8_t start = (id == 0U)
                              ? Profile::ScanChannel(0U)
                              : Profile::ScanChannel(static_cast<uint8_t>(
                                    ((id * 2654435761U) >> 24) % Profile::kScanCount));
    const uint8_t best = channels_.Best(NowUs64(), Profile::kBanSpan, start);
    return best != kNoChannel ? best : kControlChannel;
  }

  // 在当前信道上让对方换到 target，双方都换过去并 PING 通时为 true。失败时主机留在当前
  // 信道或 F 上，对方可能已在 target 上，它沉默超时后会回 F。
  // Make the peer move to `target` from the current channel; true once both are there and
  // a PING went through. On failure the host stays on the current channel or F; the peer
  // may be on `target` already and returns to F after its silence timeout.
  typename RadioPort<RadioT>::PingResult SwitchToEx(uint8_t target,
                                                    bool renew_only = false,
                                                    bool* renew_confirmed = nullptr,
                                                    bool allow_legacy_confirm = false,
                                                    bool* legacy_used = nullptr)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    if (target == port_.Channel())
    {
      return PingResult::OK;
    }
    bool use_renew = renew_only;
    // 在发送 CHANNEL 移动对端前，优先在本信道确认未知远端是否支持 RENEW_ONLY；若已确认则
    // 跳过，否则使用完整 kPingBudgetUs（避免单包丢失把支持的远端误降为 LEGACY），避免旧
    // 远端切去 target 后再忽略三字节 PING。
    const bool already_confirmed = (renew_confirmed != nullptr && *renew_confirmed);
    if (use_renew && allow_legacy_confirm && !already_confirmed)
    {
      const PingResult pre =
          port_.PingEx(session_.Session(), port_.kPingBudgetUs, false, true);
      if (pre == PingResult::OK)
      {
        if (renew_confirmed != nullptr)
        {
          *renew_confirmed = true;
        }
        allow_legacy_confirm = false;
      }
      else if (pre == PingResult::PEER_RESET)
      {
        if (renew_confirmed != nullptr)
        {
          *renew_confirmed = true;
        }
        return PingResult::PEER_RESET;
      }
      else if (port_.PingEx(session_.Session(), port_.kPingBudgetUs, false, false) ==
               PingResult::OK)
      {
        use_renew = false;
        if (legacy_used != nullptr)
        {
          *legacy_used = true;
        }
      }
    }
    const uint16_t session = session_.Session();
    const uint8_t from = port_.Channel();
    const uint32_t begin = NowUs();
    for (uint32_t sends = 1; NowUs() - begin < kSwitchUs; ++sends)
    {
      const uint8_t sequence = port_.NextSequence();
      port_.Transmit(port_.Tx(),
                     BuildChannel(kChannel, sequence, session, target, port_.Tx()));
      port_.FinishSending();
      uint16_t echoed = 0;
      uint8_t channel = kNoChannel;
      const int n = port_.AwaitReply(kChannelAck, sequence, port_.PingWaitUs());
      const bool acked = n > 0 && ParseChannel(port_.Rx(), n, echoed, channel) &&
                         echoed == session && channel == target;
      if (!acked && sends % kSwitchProbe != 0U)
      {
        continue;
      }
      if (!port_.TuneTo(target))
      {
        if (acked)
        {
          NoteStray(target, session);
          return PingResult::TIMEOUT;
        }
        continue;
      }
      const uint32_t ping_budget = acked ? port_.kPingBudgetUs : port_.kPingOnceUs;
      const PingResult confirmed = port_.PingEx(session, ping_budget, false, use_renew);
      if (confirmed == PingResult::OK)
      {
        if (use_renew && renew_confirmed != nullptr)
        {
          *renew_confirmed = true;
        }
        return PingResult::OK;
      }
      const bool allow_legacy_here =
          allow_legacy_confirm && (renew_confirmed == nullptr || !*renew_confirmed);
      if (confirmed == PingResult::TIMEOUT && use_renew && allow_legacy_here && acked)
      {
        if (port_.PingEx(session, ping_budget, false, false) == PingResult::OK)
        {
          if (legacy_used != nullptr)
          {
            *legacy_used = true;
          }
          return PingResult::OK;
        }
      }
      if (!port_.TuneTo(from))
      {
        if (acked)
        {
          NoteStray(target, session);
        }
        return PingResult::TIMEOUT;
      }
      if (confirmed == PingResult::PEER_RESET)
      {
        if (use_renew && renew_confirmed != nullptr)
        {
          *renew_confirmed = true;
        }
        return PingResult::PEER_RESET;
      }
      if (acked)
      {
        // 对方换过去了却不通。 / The peer moved but does not answer.
        NoteStray(target, session);
        return PingResult::TIMEOUT;
      }
    }
    // 对方可能收到了 CHANNEL，只是 ACK 丢了：若原在 F，记录目标信道供下次先查；若已在
    // 某条数据信道上且未收到 ACK，记录 target 为备选探测线索（ReselectEx 同时记下
    // from）。
    if (from == kControlChannel)
    {
      NoteStray(target, session);
    }
    else
    {
      NoteStrayAlt(target, session);
    }
    return PingResult::TIMEOUT;
  }

  bool SwitchTo(uint8_t target)
  {
    return SwitchToEx(target, false) == RadioPort<RadioT>::PingResult::OK;
  }

  // 找到对方。先试它可能留着的数据信道；同一个会话时它留在那里，别的会话号让它结束旧会话
  // 回 F。再试 F。
  // Find the peer. First the data channel it may have stayed on: with the same session it
  // stays there, and another id makes it end the old session and return to F. Then F.
  typename RadioPort<RadioT>::PingResult FindPeerEx(bool renew_only,
                                                    bool* renew_confirmed = nullptr,
                                                    bool allow_legacy_confirm = false,
                                                    bool* legacy_used = nullptr)
  {
    using PingResult = typename RadioPort<RadioT>::PingResult;
    const bool already_confirmed = (renew_confirmed != nullptr && *renew_confirmed);
    const bool allow_legacy = allow_legacy_confirm && !already_confirmed;
    const uint16_t session = session_.Session();
    const uint8_t left = port_.Channel();
    const uint8_t stray = stray_;
    const uint16_t stray_session = stray_session_;
    const uint8_t stray_alt = stray_alt_;
    const uint16_t stray_alt_session = stray_alt_session_;
    stray_ = kNoChannel;
    stray_alt_ = kNoChannel;
    auto probe_stray = [&](uint8_t ch, uint16_t hint_session, bool& hit) -> PingResult
    {
      hit = false;
      if (!port_.TuneTo(ch))
      {
        return PingResult::TIMEOUT;
      }
      const bool same = (hint_session == session);
      const PingResult res =
          port_.PingEx(session, port_.kPingBudgetUs, false, same && renew_only);
      if (same && (res == PingResult::OK || res == PingResult::PEER_RESET))
      {
        if (renew_only && renew_confirmed != nullptr)
        {
          *renew_confirmed = true;
        }
        hit = true;
        return res;
      }
      if (same && renew_only && allow_legacy &&
          port_.PingEx(session, port_.kPingBudgetUs, false, false) == PingResult::OK)
      {
        if (legacy_used != nullptr)
        {
          *legacy_used = true;
        }
        hit = true;
        return PingResult::OK;
      }
      return PingResult::TIMEOUT;
    };
    if (stray != kNoChannel)
    {
      bool hit = false;
      const PingResult res = probe_stray(stray, stray_session, hit);
      if (hit)
      {
        return res;
      }
    }
    if (stray_alt != kNoChannel && stray_alt != stray)
    {
      bool hit = false;
      const PingResult res = probe_stray(stray_alt, stray_alt_session, hit);
      if (hit)
      {
        return res;
      }
    }
    if (!port_.TuneTo(kControlChannel))
    {
      if (left != kControlChannel)
      {
        NoteStray(left, session);
      }
      return PingResult::TIMEOUT;
    }
    const PingResult res = port_.PingEx(session, kRendezvousUs, false, renew_only);
    if (res == PingResult::OK || res == PingResult::PEER_RESET)
    {
      if (renew_only && renew_confirmed != nullptr)
      {
        *renew_confirmed = true;
      }
      return res;
    }
    if (renew_only && allow_legacy &&
        port_.PingEx(session, kRendezvousUs, false, false) == PingResult::OK)
    {
      if (legacy_used != nullptr)
      {
        *legacy_used = true;
      }
      return PingResult::OK;
    }
    if (left != kControlChannel)
    {
      NoteStray(left, session);
    }
    return PingResult::TIMEOUT;
  }

  bool FindPeer() { return FindPeerEx(false) == RadioPort<RadioT>::PingResult::OK; }

  RadioPort<RadioT>& port_;
  const Settings& settings_;
  const HostSession& session_;
  ChannelTable channels_;
  RetryWindow retries_;
  uint8_t stray_ = kNoChannel;  // 对方可能留着的信道 / channel the peer may be on
  uint16_t stray_session_ = 0;  // 记下时的会话号 / the session noted with it
  uint8_t stray_alt_ =
      kNoChannel;  // 换信道切换目标线索 / target hint on lost CHANNEL ACK
  uint16_t stray_alt_session_ = 0;
  bool reselect_ = false;  // 重发率过高，命令之后换信道 / too many resends
};

}  // namespace XrDap::Radio
