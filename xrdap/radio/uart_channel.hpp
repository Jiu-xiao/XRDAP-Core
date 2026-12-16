// SPDX-License-Identifier: Apache-2.0
#pragma once

// 2.4 GHz 无线串口子信道（Kind 9..12）：纯逻辑、零堆分配、无 RTOS 依赖，兼容 ESP32 双核
// 与 CH32 裸机单循环。
//
// 特性：
//   - 发送聚合：字节数达到阈值 min(256, max_chunk) 或首字节驻留 >= 2 ms 时打包发出；
//     单包零分片，上限 min(512, MaxPayload() - 6 - 8)，适配 S3（1032 B）和
//     SX1281（127/255 B）。
//   - 可靠有序与窗口流控：16 位包序号（回绕安全）、15 ms 超时重传、rx_credit 窗口限流、
//     重复包去重、双向捎带 ACK 与单向静默 ACK 节流。
//   - 绝不阻塞执行线程：本地写满或对端信用长时间耗尽时温和丢字节并累加 rx_drop /
//   tx_drop。
//   - kUartConfig 异步下发与重试直至收到 kUartConfigAck。
//
// 2.4 GHz wireless UART subchannel (Kind 9..12): pure logic, zero heap allocation, no
// RTOS dependency, compatible with both dual-core ESP32 and bare-metal single-loop CH32.
//
// Features:
//   - TX coalescing: flushes when buffered bytes reach min(256, max_chunk) or the oldest
//     byte has waited >= 2 ms; single unfragmented packet capped at
//     min(512, MaxPayload() - 6 - 8), fitting S3 (1032 B) and SX1281 (127/255 B).
//   - Reliable in-order delivery and credit flow control: 16-bit wrap-safe packet
//     sequence, 15 ms retransmit timeout, rx_credit backpressure, duplicate suppression,
//     piggybacked ACK on bidirectional traffic and throttled standalone ACK otherwise.
//   - Never blocks the execution thread: gently drops bytes and increments rx_drop /
//     tx_drop when local RX space or peer credit is exhausted.
//   - Asynchronous kUartConfig sync with retry until kUartConfigAck arrives.

#include <cstdint>
#include <cstring>

#include "xrdap/control/control.hpp"
#include "xrdap/radio/packet.hpp"

namespace XrDap::Radio
{

/// UART 线缆参数（与 Control::UartConfig 统一）/ UART line parameters (shared with
/// Control::UartConfig).
using UartLineConfig = Control::UartConfig;

/// 无线串口子信道累计统计 / Cumulative counters of the wireless UART subchannel.
struct UartChannelStats
{
  uint32_t tx_bytes = 0;    ///< 从本地读取进入发送路径的字节 / bytes read from local TX
  uint32_t rx_bytes = 0;    ///< 成功写入本地接收端的字节 / bytes delivered to local RX
  uint32_t tx_packets = 0;  ///< 首次发出的 UART_DATA 包数 / initial UART_DATA packets
  uint32_t rx_packets = 0;  ///< 按序接收的去重 UART_DATA 包数 / unique in-order packets
  uint32_t tx_retries = 0;  ///< UART_DATA 超时重传次数 / UART_DATA retransmissions
  uint32_t rx_duplicates = 0;  ///< 忽略的重复/旧序号包 / duplicate/old packets ignored
  uint32_t tx_drop = 0;  ///< 发送端温和丢弃的字节数 / TX bytes dropped on stall/loss
  uint32_t rx_drop = 0;  ///< 接收端本地缓冲满丢弃的字节数 / RX bytes dropped on full sink
  uint32_t ack_tx = 0;   ///< 独立发出的 UART_ACK 包数 / standalone UART_ACK packets
  uint32_t cfg_tx = 0;   ///< 发出的 UART_CONFIG 包数 / UART_CONFIG packets sent
  uint32_t cfg_ack_rx = 0;  ///< 收到的 UART_CONFIG_ACK 数 / UART_CONFIG_ACK received
};

/// @brief 平台无关的串口后端适配器接口（全部非阻塞）/ Platform-independent non-blocking
///        UART backend adapter interface.
class UartPort
{
 public:
  /// @brief 非阻塞读取待经无线发送的本地字节 / Non-blocking read of local bytes to send
  ///        over the radio.
  virtual uint16_t ReadTx(uint8_t* dst, uint16_t cap) = 0;

  /// @brief 非阻塞写入从无线收到的字节，返回实际接收字节数 / Non-blocking write of
  ///        bytes received from the radio; returns bytes accepted.
  virtual uint16_t WriteRx(const uint8_t* src, uint16_t len) = 0;

  /// @brief 本地接收缓冲当前剩余空间（字节），作为 rx_credit 通告对端 / Free space
  ///        (bytes) in the local RX sink, advertised to the peer as rx_credit.
  virtual uint16_t AvailableRxSpace() const = 0;

  /// @brief 应用对端同步来的 UART 参数，返回状态码（0 为成功）并写出实际波特率 / Apply
  ///        UART config received from the peer; return status (0 = OK) and write the
  ///        actually applied baud rate.
  virtual uint8_t ApplyConfig(const UartLineConfig& cfg, uint32_t& applied_baud)
  {
    applied_baud = cfg.baud;
    return Control::kStatusOk;
  }

  /// @brief 可选快速提示：本地是否有未读待发字节 / Optional fast hint: whether local TX
  ///        has unread bytes waiting.
  virtual bool HasTxData() const { return false; }

 protected:
  ~UartPort() = default;
};

/// @brief 无线串口子信道协议状态机基类 / Wireless UART subchannel state machine base.
/// @note 只在执行上下文里调用，无需锁；由 RadioUartChannelT 提供定长缓冲区 /
///       Called in the execution context only; lock-free. Fixed storage comes from
///       RadioUartChannelT.
class RadioUartChannelBase
{
 public:
  /// 默认发送聚合字节阈值 / Default TX coalescing byte threshold.
  static constexpr uint16_t kDefaultCoalesceBytes = 256U;
  /// 发送聚合最大驻留时间（2 ms）/ Maximum TX coalescing wait (2 ms).
  static constexpr uint32_t kCoalesceUs = 2'000U;
  /// 数据包重传超时（15 ms）/ Data packet retransmit timeout (15 ms).
  static constexpr uint32_t kRetryUs = 15'000U;
  /// 收到对端数据包且本端有未确认在途包时，允许提前捎带重传的最小间隔（2 ms）/
  /// Minimum age before piggybacking an in-flight retry right after receiving peer data
  /// (turns half-duplex collisions into collision-free ping-pong).
  static constexpr uint32_t kPiggybackRetryMinUs = 2'000U;
  /// 远端重试抖动偏移（避免半双工双向同时撞包后同步重传）/ Remote retry offset to break
  /// synchronized half-duplex collision loops.
  static constexpr uint32_t kRemoteRetryOffsetUs = 3'500U;
  /// 参数包重传超时（15 ms）/ Config packet retransmit timeout (15 ms).
  static constexpr uint32_t kConfigRetryUs = 15'000U;
  /// 单向静默独立 ACK 最小间隔（1 ms）/ Minimum interval between standalone ACKs (1 ms).
  static constexpr uint32_t kAckThrottleUs = 1'000U;
  /// 对端信用为 0 时的窗口探测间隔（50 ms）/ Credit probe interval when peer credit is 0.
  static constexpr uint32_t kCreditProbeUs = 50'000U;
  /// 对端信用持续为 0 超过此时长后温和丢弃滞留数据（200 ms）/ Drop staged bytes if peer
  /// credit stays zero for this long (200 ms).
  static constexpr uint32_t kCreditDropUs = 200'000U;
  /// 单包最大连续重传次数 / Maximum consecutive retries before gently dropping a packet.
  static constexpr uint8_t kMaxRetries = 20U;
  /// 参数同步最大发送次数 / Maximum config transmissions before giving up.
  static constexpr uint8_t kConfigMaxRetries = 20U;
  /// 新会话收到对端首包前的乐观初始信用 / Optimistic initial peer credit before the
  /// first packet arrives.
  static constexpr uint16_t kInitialPeerCredit = kUartMaxChunk;
  /// 低水位与恢复水位：用于主动发窗口更新 ACK / Low/recover credit watermarks for
  /// proactive window-update ACKs.
  static constexpr uint16_t kCreditLowWater = 64U;
  static constexpr uint16_t kCreditRecoverWater = 128U;

  /// 计算当前空口最大包长允许的单包 UART 有效载荷上限 / Compute the max single-packet
  /// UART chunk for a given transceiver max payload.
  static constexpr uint16_t MaxChunkForPayload(uint16_t max_payload)
  {
    if (max_payload <= static_cast<uint16_t>(kHeader + kUartDataHeader))
    {
      return 0U;
    }
    const uint16_t avail = static_cast<uint16_t>(max_payload - kHeader - kUartDataHeader);
    return avail < kUartMaxChunk ? avail : kUartMaxChunk;
  }

  /// 计算当前空口最大包长与本实例缓冲上限允许的单包 UART 有效载荷上限 / Compute the max
  /// single-packet UART chunk allowed by max_payload and this channel's buffer cap.
  uint16_t EffectiveMaxChunk(uint16_t max_payload) const
  {
    const uint16_t avail = MaxChunkForPayload(max_payload);
    return avail < buf_cap_ ? avail : buf_cap_;
  }

  /// 回绕安全的 16 位序号差 / Wrap-safe 16-bit sequence difference.
  static constexpr int16_t SeqDiff(uint16_t a, uint16_t b)
  {
    return static_cast<int16_t>(a - b);
  }

  /// 注册或注销串口后端 / Attach or detach the UART backend.
  void SetPort(UartPort* port)
  {
    if (port == nullptr)
    {
      stats_.tx_drop += static_cast<uint32_t>(stage_len_) + inflight_len_;
      if (inflight_active_)
      {
        tx_resync_ = true;
      }
      stage_len_ = 0U;
      inflight_active_ = false;
      inflight_len_ = 0U;
      inflight_retries_ = 0U;
      inflight_resync_ = false;
      credit_stall_active_ = false;
      has_credit_probe_ = false;
      ack_needed_ = false;
      ack_urgent_ = false;
      cfg_ack_pending_ = false;
    }
    else if (port != port_)
    {
      rx_cfg_valid_ = false;
      if (rx_synced_ || zero_credit_advertised_)
      {
        ack_needed_ = true;
        ack_urgent_ = true;
      }
    }
    port_ = port;
  }

  UartPort* Port() const { return port_; }
  bool Enabled() const { return port_ != nullptr; }

  /// @brief 重置会话级序号与在途状态（新无线会话或会话结束时调用）/ Reset
  ///        session-scoped sequence and in-flight state (on new or ended session).
  void ResetSession()
  {
    stats_.tx_drop += static_cast<uint32_t>(stage_len_);
    tx_seq_ = 0U;
    rx_expected_seq_ = 0U;
    rx_synced_ = false;
    inflight_active_ = false;
    inflight_seq_ = 0U;
    inflight_len_ = 0U;
    inflight_retries_ = 0U;
    inflight_resync_ = false;
    tx_resync_ = false;
    stage_len_ = 0U;
    ack_needed_ = false;
    ack_urgent_ = false;
    has_ack_tx_ = false;
    peer_rx_credit_ = buf_cap_;
    last_advertised_credit_ = buf_cap_;
    zero_credit_advertised_ = false;
    credit_stall_active_ = false;
    has_credit_probe_ = false;
    rx_cfg_valid_ = false;
    cfg_ack_pending_ = false;
    cfg_blocked_ = false;
    cfg_sent_ = false;
    has_acked_cfg_ = false;
    last_acked_cfg_seq_ = 0U;
    has_unacked_cfg_ = false;
    last_unacked_cfg_seq_ = 0U;
    if (has_desired_cfg_)
    {
      ++cfg_seq_;
      pending_cfg_ = desired_cfg_;
      cfg_pending_ = true;
      cfg_sent_ = false;
      cfg_retries_ = 0U;
      cfg_sent_us_ = 0U;
    }
    else if (cfg_pending_)
    {
      cfg_retries_ = 0U;
    }
  }

  /// @brief 请求向对端异步同步 UART 线缆参数 / Request async UART config sync to peer.
  bool RequestConfig(const UartLineConfig& cfg)
  {
    if (!Control::IsValidUartConfig(cfg))
    {
      return false;
    }
    ++cfg_seq_;
    while ((has_acked_cfg_ && cfg_seq_ == last_acked_cfg_seq_) ||
           (has_unacked_cfg_ && cfg_seq_ == last_unacked_cfg_seq_))
    {
      // 跳过刚确认过或仍在途未确认的 8 位序号，防止 256 次本地更新回绕碰撞 / Skip
      // last acknowledged or unacked 8-bit seq to avoid 256-update wrap collisions.
      ++cfg_seq_;
    }
    desired_cfg_ = cfg;
    has_desired_cfg_ = true;
    pending_cfg_ = cfg;
    cfg_pending_ = true;
    cfg_sent_ = false;
    cfg_blocked_ = false;
    cfg_retries_ = 0U;
    cfg_sent_us_ = 0U;
    return true;
  }

  bool ConfigPending() const { return cfg_pending_; }
  bool ConfigBlocked() const { return cfg_blocked_; }
  uint8_t LastConfigStatus() const { return last_cfg_status_; }
  uint32_t LastAppliedBaud() const { return last_applied_baud_; }
  uint16_t PeerRxCredit() const { return peer_rx_credit_; }
  bool HasInFlight() const { return inflight_active_; }

  /// @brief 构造一包零载荷 UART_ACK(ACK_REQ) 探测帧以验证对端是否支持无线串口子信道 /
  /// Build
  ///        a standalone zero-payload UART_ACK(ACK_REQ) probe packet to confirm peer UART
  ///        subchannel support.
  uint8_t BuildProbeTx(uint8_t* out, uint16_t out_cap) const
  {
    if (port_ == nullptr || out == nullptr)
    {
      return 0U;
    }
    const uint16_t rx_credit = port_->AvailableRxSpace();
    const uint8_t n =
        BuildUartAck(rx_expected_seq_, rx_credit, BuildFlags(false, true), out, out_cap);
    if (n != 0U)
    {
      last_advertised_credit_ = rx_credit;
      zero_credit_advertised_ = (rx_credit == 0U);
    }
    return n;
  }
  uint16_t StagedBytes() const { return stage_len_; }

  const UartChannelStats& GetStats() const { return stats_; }
  void ResetStats() { stats_ = UartChannelStats{}; }

  /// @brief 从本地端口拉取待发字节到聚合缓冲，并检查本地 RX 信用恢复 / Pull pending TX
  ///        bytes into the coalescing buffer and check local RX credit recovery.
  /// @return 本地聚合缓冲非空或本轮拉到数据时为 true / true if TX data is staged.
  bool PollTx(uint32_t now_us, uint16_t max_payload, bool is_remote = false)
  {
    if (port_ == nullptr)
    {
      return false;
    }
    const bool tx_cfg_blocked = !is_remote && cfg_blocked_;
    const uint16_t max_chunk = EffectiveMaxChunk(max_payload);
    if (!tx_cfg_blocked && max_chunk > stage_len_)
    {
      const uint16_t room = static_cast<uint16_t>(max_chunk - stage_len_);
      const uint16_t got = port_->ReadTx(stage_buf_ + stage_len_, room);
      if (got > 0U)
      {
        const uint16_t clamped = got <= room ? got : room;
        if (stage_len_ == 0U)
        {
          stage_first_us_ = now_us;
        }
        stage_len_ = static_cast<uint16_t>(stage_len_ + clamped);
        stats_.tx_bytes += clamped;
      }
    }

    if (rx_synced_ || zero_credit_advertised_)
    {
      const uint16_t avail = port_->AvailableRxSpace();
      if ((zero_credit_advertised_ && avail > 0U) ||
          (last_advertised_credit_ == 0U && avail > 0U) ||
          (last_advertised_credit_ < kCreditLowWater && avail >= kCreditRecoverWater))
      {
        ack_needed_ = true;
        ack_urgent_ = true;
      }
    }
    return stage_len_ > 0U;
  }

  /// @brief 当前是否有需要立即发射的包（不修改状态）/ Whether a packet is ready to
  ///        transmit right now (const query).
  bool HasImmediateWork(uint32_t now_us, uint16_t max_payload,
                        bool is_remote = false) const
  {
    if (port_ == nullptr)
    {
      return false;
    }
    const bool tx_cfg_pending = !is_remote && cfg_pending_;
    const bool tx_cfg_blocked = !is_remote && cfg_blocked_;
    if (cfg_ack_pending_)
    {
      return true;
    }
    if (!inflight_active_ && tx_cfg_pending &&
        (cfg_retries_ == 0U ||
         static_cast<uint32_t>(now_us - cfg_sent_us_) >= kConfigRetryUs))
    {
      return true;
    }
    if (inflight_active_)
    {
      const uint32_t age = static_cast<uint32_t>(now_us - inflight_sent_us_);
      if (age >= RetryIntervalUs(is_remote) ||
          (inflight_retries_ < kMaxRetries && ack_needed_ && age >= kPiggybackRetryMinUs))
      {
        return true;
      }
    }
    else if (!tx_cfg_pending && !tx_cfg_blocked && stage_len_ > 0U &&
             peer_rx_credit_ > 0U)
    {
      const uint16_t max_chunk = EffectiveMaxChunk(max_payload);
      const uint16_t send_cap = max_chunk < peer_rx_credit_ ? max_chunk : peer_rx_credit_;
      const uint16_t threshold =
          max_chunk < kDefaultCoalesceBytes ? max_chunk : kDefaultCoalesceBytes;
      const uint16_t flush_at = threshold < send_cap ? threshold : send_cap;
      if (send_cap > 0U &&
          (stage_len_ >= flush_at ||
           static_cast<uint32_t>(now_us - stage_first_us_) >= kCoalesceUs))
      {
        return true;
      }
    }
    else if (!tx_cfg_pending && !tx_cfg_blocked && stage_len_ > 0U &&
             peer_rx_credit_ == 0U &&
             (!has_credit_probe_ ||
              static_cast<uint32_t>(now_us - last_credit_probe_us_) >= kCreditProbeUs))
    {
      return true;
    }
    if (ack_needed_ &&
        (!has_ack_tx_ || ack_urgent_ ||
         static_cast<uint32_t>(now_us - last_ack_tx_us_) >= kAckThrottleUs))
    {
      return true;
    }
    if (rx_synced_ || zero_credit_advertised_)
    {
      const uint16_t avail = port_->AvailableRxSpace();
      if ((zero_credit_advertised_ && avail > 0U) ||
          (last_advertised_credit_ == 0U && avail > 0U) ||
          (last_advertised_credit_ < kCreditLowWater && avail >= kCreditRecoverWater))
      {
        return true;
      }
    }
    const uint16_t max_chunk = EffectiveMaxChunk(max_payload);
    return !tx_cfg_blocked && stage_len_ < max_chunk && port_->HasTxData();
  }

  /// @brief 按优先级生成下一包待发射的无线串口帧（零阻塞）/ Build the next outgoing
  ///        radio UART packet by priority (non-blocking).
  /// @param is_remote 远端侧设为 true 以与主机错开重传相位 / true on the remote side to
  ///        stagger retry timing against the host on half-duplex air.
  /// @return 生成的包字节数；当前无包可发时返回 0 / Packet size in bytes, or 0 when
  ///         nothing is due.
  uint16_t BuildNextTx(uint32_t now_us, uint16_t max_payload, uint8_t* out,
                       uint16_t out_cap, bool is_remote = false)
  {
    if (port_ == nullptr || out == nullptr)
    {
      return 0U;
    }
    const uint16_t cap = out_cap < max_payload ? out_cap : max_payload;
    const uint16_t max_chunk = EffectiveMaxChunk(cap);
    if (max_chunk == 0U)
    {
      return 0U;
    }

    // 信用耗尽保护：长时间为 0 时温和丢弃滞留数据，防止永久死锁。
    // Credit-exhaustion guard: drop staged bytes if peer credit remains 0 too long.
    if (!inflight_active_ && stage_len_ > 0U && peer_rx_credit_ == 0U)
    {
      if (!credit_stall_active_)
      {
        credit_stall_active_ = true;
        credit_stall_since_us_ = now_us;
      }
      else if (static_cast<uint32_t>(now_us - credit_stall_since_us_) >= kCreditDropUs)
      {
        stats_.tx_drop += stage_len_;
        stage_len_ = 0U;
        credit_stall_active_ = false;
      }
    }
    else if (peer_rx_credit_ > 0U)
    {
      credit_stall_active_ = false;
    }

    const bool tx_cfg_pending = !is_remote && cfg_pending_;
    const bool tx_cfg_blocked = !is_remote && cfg_blocked_;

    // 1. kUartConfigAck（最高优先级，仅 12 B）
    if (cfg_ack_pending_)
    {
      const UartConfigAckPacket ack{rx_cfg_seq_, rx_cfg_status_, rx_cfg_applied_baud_};
      const uint8_t n = BuildUartConfigAck(ack, out, cap);
      if (n != 0U)
      {
        cfg_ack_pending_ = false;
      }
      return n;
    }

    // 2. kUartConfig 下发与重试（仅 Host 侧发往 Remote；先排空在途旧线参 kUartData）
    if (!inflight_active_ && tx_cfg_pending &&
        (cfg_retries_ == 0U ||
         static_cast<uint32_t>(now_us - cfg_sent_us_) >= kConfigRetryUs))
    {
      if (cfg_retries_ >= kConfigMaxRetries)
      {
        cfg_pending_ = false;
        cfg_blocked_ = true;
        last_cfg_status_ = 1U;  // timeout
        stats_.tx_drop += static_cast<uint32_t>(stage_len_);
        stage_len_ = 0U;
      }
      else
      {
        const UartConfigPacket pkt{cfg_seq_,
                                   pending_cfg_.data_bits,
                                   pending_cfg_.parity,
                                   pending_cfg_.stop_bits,
                                   pending_cfg_.baud,
                                   pending_cfg_.line_state};
        const uint8_t n = BuildUartConfig(pkt, out, cap);
        if (n != 0U)
        {
          cfg_sent_ = true;
          has_unacked_cfg_ = true;
          last_unacked_cfg_seq_ = cfg_seq_;
          ++cfg_retries_;
          ++stats_.cfg_tx;
          cfg_sent_us_ = now_us;
          return n;
        }
      }
    }

    // 3. 在途 kUartData 超时重传（或刚收到对端包后顺势捎带重传打破半双工碰撞）
    if (inflight_active_)
    {
      const uint32_t age = static_cast<uint32_t>(now_us - inflight_sent_us_);
      const bool due_timeout = age >= RetryIntervalUs(is_remote);
      const bool due_piggyback =
          inflight_retries_ < kMaxRetries && ack_needed_ && age >= kPiggybackRetryMinUs;
      if (due_timeout || due_piggyback)
      {
        if (inflight_retries_ >= kMaxRetries)
        {
          stats_.tx_drop += inflight_len_;
          inflight_active_ = false;
          inflight_len_ = 0U;
          inflight_retries_ = 0U;
          inflight_resync_ = false;
          tx_resync_ = true;
        }
        else
        {
          ++inflight_retries_;
          ++stats_.tx_retries;
          inflight_sent_us_ = now_us;
          const uint16_t rx_credit = port_->AvailableRxSpace();
          const uint8_t flags = BuildFlags(inflight_resync_, true);
          const uint16_t n = BuildUartData(inflight_seq_, rx_expected_seq_, rx_credit,
                                           flags, inflight_buf_, inflight_len_, out, cap);
          if (n != 0U)
          {
            last_advertised_credit_ = rx_credit;
            zero_credit_advertised_ = (rx_credit == 0U);
            ack_needed_ = false;
            ack_urgent_ = false;
            last_ack_tx_us_ = now_us;
            has_ack_tx_ = true;
          }
          return n;
        }
      }
    }

    // 4. 新 kUartData（满足字节阈值或 2 ms 聚合超时，且受 peer_rx_credit_ 限流；Host
    // 侧若有待
    //    确认或已失败的线参数，阻断新数据以免在错误串口参数下污染目标）
    if (!tx_cfg_pending && !tx_cfg_blocked && !inflight_active_ && stage_len_ > 0U &&
        peer_rx_credit_ > 0U)
    {
      const uint16_t send_cap = max_chunk < peer_rx_credit_ ? max_chunk : peer_rx_credit_;
      const uint16_t threshold =
          max_chunk < kDefaultCoalesceBytes ? max_chunk : kDefaultCoalesceBytes;
      const uint16_t flush_at = threshold < send_cap ? threshold : send_cap;
      if (send_cap > 0U &&
          (stage_len_ >= flush_at ||
           static_cast<uint32_t>(now_us - stage_first_us_) >= kCoalesceUs))
      {
        const uint16_t chunk = stage_len_ < send_cap ? stage_len_ : send_cap;
        std::memcpy(inflight_buf_, stage_buf_, chunk);
        if (stage_len_ > chunk)
        {
          std::memmove(stage_buf_, stage_buf_ + chunk, stage_len_ - chunk);
          stage_len_ = static_cast<uint16_t>(stage_len_ - chunk);
          stage_first_us_ = now_us;
        }
        else
        {
          stage_len_ = 0U;
        }
        inflight_seq_ = tx_seq_;
        tx_seq_ = static_cast<uint16_t>(tx_seq_ + 1U);
        inflight_len_ = chunk;
        inflight_active_ = true;
        inflight_retries_ = 0U;
        inflight_resync_ = tx_resync_;
        inflight_sent_us_ = now_us;
        ++stats_.tx_packets;

        const uint16_t rx_credit = port_->AvailableRxSpace();
        const uint8_t flags = BuildFlags(inflight_resync_, false);
        const uint16_t n = BuildUartData(inflight_seq_, rx_expected_seq_, rx_credit,
                                         flags, inflight_buf_, inflight_len_, out, cap);
        if (n != 0U)
        {
          last_advertised_credit_ = rx_credit;
          zero_credit_advertised_ = (rx_credit == 0U);
          ack_needed_ = false;
          ack_urgent_ = false;
          last_ack_tx_us_ = now_us;
          has_ack_tx_ = true;
        }
        return n;
      }
    }

    // 5. 独立 kUartAck（单向静默节流，或零信用窗口探测）
    if (ack_needed_ &&
        (!has_ack_tx_ || ack_urgent_ ||
         static_cast<uint32_t>(now_us - last_ack_tx_us_) >= kAckThrottleUs))
    {
      const uint16_t rx_credit = port_->AvailableRxSpace();
      const uint8_t n =
          BuildUartAck(rx_expected_seq_, rx_credit, BuildFlags(false, false), out, cap);
      if (n != 0U)
      {
        last_advertised_credit_ = rx_credit;
        zero_credit_advertised_ = (rx_credit == 0U);
        ack_needed_ = false;
        ack_urgent_ = false;
        last_ack_tx_us_ = now_us;
        has_ack_tx_ = true;
        ++stats_.ack_tx;
      }
      return n;
    }

    if (!tx_cfg_pending && !tx_cfg_blocked && !inflight_active_ && stage_len_ > 0U &&
        peer_rx_credit_ == 0U &&
        (!has_credit_probe_ ||
         static_cast<uint32_t>(now_us - last_credit_probe_us_) >= kCreditProbeUs))
    {
      const uint16_t rx_credit = port_->AvailableRxSpace();
      const uint8_t n =
          BuildUartAck(rx_expected_seq_, rx_credit, BuildFlags(false, true), out, cap);
      if (n != 0U)
      {
        last_advertised_credit_ = rx_credit;
        zero_credit_advertised_ = (rx_credit == 0U);
        last_credit_probe_us_ = now_us;
        has_credit_probe_ = true;
        ++stats_.ack_tx;
      }
      return n;
    }

    return 0U;
  }

  /// @brief 处理收到的空口包；属于 Kind 9..12 时消费并返回 true / Handle an incoming
  ///        air packet; consumes Kind 9..12 and returns true.
  /// @param allow_rx_config 是否接受对端发来的 kUartConfig（Host 侧应传 false）/
  ///        Whether incoming kUartConfig is accepted (Host passes false).
  bool OnPacket(const uint8_t* packet, int size, uint32_t now_us,
                bool allow_rx_config = true)
  {
    (void)now_us;
    if (port_ == nullptr || packet == nullptr || size < kHeader ||
        !IsUartPacket(packet[0]))
    {
      return false;
    }

    switch (packet[0])
    {
      case kUartData:
      {
        UartDataPacket pkt{};
        if (!ParseUartData(packet, size, pkt))
        {
          return false;
        }
        HandleAck(pkt.ack, pkt.rx_credit, pkt.flags);
        if (!rx_synced_)
        {
          rx_expected_seq_ = pkt.seq;
          rx_synced_ = true;
        }
        int16_t diff = SeqDiff(pkt.seq, rx_expected_seq_);
        if (diff > 0 && (pkt.flags & kUartFlagReset) != 0U)
        {
          rx_expected_seq_ = pkt.seq;
          diff = 0;
        }
        if (diff == 0)
        {
          if (pkt.data_len != 0U)
          {
            const uint16_t written = port_->WriteRx(pkt.data, pkt.data_len);
            stats_.rx_bytes += written;
            if (written < pkt.data_len)
            {
              stats_.rx_drop += static_cast<uint32_t>(pkt.data_len - written);
            }
          }
          ++stats_.rx_packets;
          rx_expected_seq_ = static_cast<uint16_t>(rx_expected_seq_ + 1U);
          ack_needed_ = true;
        }
        else if (diff < 0)
        {
          ++stats_.rx_duplicates;
          ack_needed_ = true;
        }
        else
        {
          // 乱序未来包：不写载荷，回报期望序号 / Future packet: ignore payload and ACK
          // expected seq.
          ack_needed_ = true;
        }
        if ((pkt.flags & kUartFlagAckReq) != 0U)
        {
          ack_urgent_ = true;
        }
        return true;
      }

      case kUartAck:
      {
        UartAckPacket pkt{};
        if (!ParseUartAck(packet, size, pkt))
        {
          return false;
        }
        HandleAck(pkt.ack, pkt.rx_credit, pkt.flags);
        if ((pkt.flags & kUartFlagAckReq) != 0U)
        {
          ack_needed_ = true;
          ack_urgent_ = true;
        }
        return true;
      }

      case kUartConfig:
      {
        if (!allow_rx_config)
        {
          return false;
        }
        UartConfigPacket pkt{};
        if (!ParseUartConfig(packet, size, pkt))
        {
          return false;
        }
        UartLineConfig cfg{};
        cfg.baud = pkt.baud;
        cfg.data_bits = pkt.data_bits;
        cfg.parity = pkt.parity;
        cfg.stop_bits = pkt.stop_bits;
        cfg.line_state = pkt.line_state;
        const bool same_cfg =
            rx_cfg_valid_ && pkt.cfg_seq == rx_cfg_seq_ && ConfigEqual(cfg, rx_last_cfg_);
        if (!same_cfg)
        {
          if (!Control::IsValidUartConfig(cfg))
          {
            rx_cfg_status_ = Control::kStatusBadRequest;
            rx_cfg_applied_baud_ = 0U;
          }
          else
          {
            uint32_t applied = cfg.baud;
            rx_cfg_status_ = port_->ApplyConfig(cfg, applied);
            rx_cfg_applied_baud_ = applied;
          }
          rx_cfg_seq_ = pkt.cfg_seq;
          rx_last_cfg_ = cfg;
          rx_cfg_valid_ = true;
        }
        cfg_ack_pending_ = true;
        return true;
      }

      case kUartConfigAck:
      {
        UartConfigAckPacket pkt{};
        if (!ParseUartConfigAck(packet, size, pkt))
        {
          return false;
        }
        if (cfg_pending_ && cfg_sent_ && pkt.cfg_seq == cfg_seq_)
        {
          cfg_pending_ = false;
          cfg_sent_ = false;
          has_unacked_cfg_ = false;
          has_acked_cfg_ = true;
          last_acked_cfg_seq_ = pkt.cfg_seq;
          last_cfg_status_ = pkt.status;
          last_applied_baud_ = pkt.applied_baud;
          ++stats_.cfg_ack_rx;
          cfg_blocked_ = (pkt.status != Control::kStatusOk);
          if (cfg_blocked_)
          {
            stats_.tx_drop += static_cast<uint32_t>(stage_len_);
            stage_len_ = 0U;
          }
        }
        return true;
      }

      default:
        return false;
    }
  }

 protected:
  RadioUartChannelBase(uint8_t* inflight_buf, uint8_t* stage_buf, uint16_t buf_cap)
      : inflight_buf_(inflight_buf),
        stage_buf_(stage_buf),
        buf_cap_(buf_cap),
        peer_rx_credit_(buf_cap),
        last_advertised_credit_(buf_cap)
  {
  }

  ~RadioUartChannelBase() = default;

 private:
  static bool ConfigEqual(const UartLineConfig& a, const UartLineConfig& b)
  {
    return a.baud == b.baud && a.data_bits == b.data_bits && a.parity == b.parity &&
           a.stop_bits == b.stop_bits && a.line_state == b.line_state;
  }

  uint32_t RetryIntervalUs(bool is_remote) const
  {
    if (!is_remote)
    {
      return kRetryUs + static_cast<uint32_t>((inflight_retries_ * 1'733U) % 4'000U);
    }
    return kRetryUs + kRemoteRetryOffsetUs +
           static_cast<uint32_t>((inflight_retries_ * 2'311U) % 5'000U);
  }

  uint8_t BuildFlags(bool reset, bool ack_req) const
  {
    uint8_t flags = 0U;
    if (rx_synced_)
    {
      flags = static_cast<uint8_t>(flags | kUartFlagAckValid);
    }
    if (reset)
    {
      flags = static_cast<uint8_t>(flags | kUartFlagReset);
    }
    if (ack_req)
    {
      flags = static_cast<uint8_t>(flags | kUartFlagAckReq);
    }
    return flags;
  }

  void HandleAck(uint16_t ack, uint16_t rx_credit, uint8_t flags)
  {
    peer_rx_credit_ = rx_credit;
    if (rx_credit > 0U)
    {
      credit_stall_active_ = false;
    }
    if (inflight_active_ && (flags & kUartFlagAckValid) != 0U)
    {
      const uint16_t expected_ack = static_cast<uint16_t>(inflight_seq_ + 1U);
      if (ack == expected_ack)
      {
        inflight_active_ = false;
        inflight_len_ = 0U;
        inflight_retries_ = 0U;
        inflight_resync_ = false;
        tx_resync_ = false;
      }
    }
  }

  UartPort* port_ = nullptr;
  UartChannelStats stats_{};

  // 发送与重传状态 / TX and retransmission state
  uint16_t tx_seq_ = 0U;
  uint16_t inflight_seq_ = 0U;
  uint16_t inflight_len_ = 0U;
  uint32_t inflight_sent_us_ = 0U;
  uint8_t inflight_retries_ = 0U;
  bool inflight_active_ = false;
  bool inflight_resync_ = false;
  bool tx_resync_ = false;
  uint8_t* const inflight_buf_;

  // 发送聚合缓冲 / TX coalescing staging buffer
  uint16_t stage_len_ = 0U;
  uint32_t stage_first_us_ = 0U;
  uint8_t* const stage_buf_;
  const uint16_t buf_cap_;

  // 接收去重与 ACK 节流状态 / RX dedup and ACK throttling state
  uint16_t rx_expected_seq_ = 0U;
  bool rx_synced_ = false;
  bool ack_needed_ = false;
  bool ack_urgent_ = false;
  bool has_ack_tx_ = false;
  uint32_t last_ack_tx_us_ = 0U;

  // 信用流控状态 / Credit flow control state
  uint16_t peer_rx_credit_ = kInitialPeerCredit;
  mutable uint16_t last_advertised_credit_ = kInitialPeerCredit;
  mutable bool zero_credit_advertised_ = false;
  bool credit_stall_active_ = false;
  uint32_t credit_stall_since_us_ = 0U;
  bool has_credit_probe_ = false;
  uint32_t last_credit_probe_us_ = 0U;

  // 配置同步状态 / Config sync state
  uint8_t cfg_seq_ = 0U;
  UartLineConfig desired_cfg_{};
  bool has_desired_cfg_ = false;
  UartLineConfig pending_cfg_{};
  bool cfg_pending_ = false;
  bool cfg_sent_ = false;
  bool cfg_blocked_ = false;
  bool has_acked_cfg_ = false;
  uint8_t last_acked_cfg_seq_ = 0U;
  bool has_unacked_cfg_ = false;
  uint8_t last_unacked_cfg_seq_ = 0U;
  uint8_t cfg_retries_ = 0U;
  uint32_t cfg_sent_us_ = 0U;
  uint8_t last_cfg_status_ = Control::kStatusOk;
  uint32_t last_applied_baud_ = 0U;

  // 收到的配置应答缓存 / Cached reply for received config
  bool rx_cfg_valid_ = false;
  uint8_t rx_cfg_seq_ = 0U;
  UartLineConfig rx_last_cfg_{};
  uint8_t rx_cfg_status_ = Control::kStatusOk;
  uint32_t rx_cfg_applied_baud_ = 0U;
  bool cfg_ack_pending_ = false;
};

/// @brief 带固定长度收发缓冲的无线串口子信道模板 / Fixed-storage wireless UART
///        subchannel template (allows smaller buffers on RAM-tight SX1281 targets).
template <uint16_t MaxChunk = kUartMaxChunk>
class RadioUartChannelT final : public RadioUartChannelBase
{
  static_assert(MaxChunk > 0U && MaxChunk <= kUartMaxChunk,
                "RadioUartChannelT MaxChunk must be in 1..kUartMaxChunk");

 public:
  RadioUartChannelT() : RadioUartChannelBase(inflight_storage_, stage_storage_, MaxChunk)
  {
  }
  RadioUartChannelT(const RadioUartChannelT&) = delete;
  RadioUartChannelT& operator=(const RadioUartChannelT&) = delete;
  RadioUartChannelT(RadioUartChannelT&&) = delete;
  RadioUartChannelT& operator=(RadioUartChannelT&&) = delete;

 private:
  uint8_t inflight_storage_[MaxChunk] = {};
  uint8_t stage_storage_[MaxChunk] = {};
};

using RadioUartChannel = RadioUartChannelT<kUartMaxChunk>;

}  // namespace XrDap::Radio
