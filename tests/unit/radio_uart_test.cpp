// SPDX-License-Identifier: Apache-2.0
// 无线串口子信道（Kind 9..12）、RadioUartChannel 纯逻辑与 RadioLink 双端端到端仿真测试。
//
// Tests for wireless UART subchannel packets (Kind 9..12), RadioUartChannel pure logic,
// and end-to-end dual-probe RadioLink simulation (independent keepalive, offline
// fallback, strict DAP priority under pipelined load, and 100% bidirectional byte
// integrity).
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <vector>

#include "check.hpp"
#include "radio_fakes.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/uart_channel.hpp"

using namespace XrDap;
using namespace XrDap::Radio;
using namespace RadioTest;

namespace
{
using Bytes = std::vector<uint8_t>;

// 内存串口替身：可配置接收上限、模拟本地消费速率与参数应用 / In-memory UartPort fake
// with configurable RX capacity and config-apply tracking.
class FakeUartPort final : public UartPort
{
 public:
  uint16_t rx_cap = 2048U;
  uint16_t max_write_once = 2048U;
  uint8_t apply_status = Control::kStatusOk;
  uint32_t apply_calls = 0U;
  UartLineConfig last_cfg{};
  std::deque<uint8_t> tx_q;
  std::vector<uint8_t> rx_log;
  uint16_t rx_occupied = 0U;

  void PushTx(const Bytes& data) { tx_q.insert(tx_q.end(), data.begin(), data.end()); }

  void DrainRx(uint16_t n)
  {
    rx_occupied = n >= rx_occupied ? 0U : static_cast<uint16_t>(rx_occupied - n);
  }

  uint16_t ReadTx(uint8_t* dst, uint16_t cap) override
  {
    uint16_t n = 0U;
    while (n < cap && !tx_q.empty())
    {
      dst[n++] = tx_q.front();
      tx_q.pop_front();
    }
    return n;
  }

  uint16_t WriteRx(const uint8_t* src, uint16_t len) override
  {
    const uint16_t space = AvailableRxSpace();
    uint16_t take = std::min(len, std::min(space, max_write_once));
    rx_log.insert(rx_log.end(), src, src + take);
    rx_occupied = static_cast<uint16_t>(rx_occupied + take);
    return take;
  }

  uint16_t AvailableRxSpace() const override
  {
    return rx_occupied < rx_cap ? static_cast<uint16_t>(rx_cap - rx_occupied) : 0U;
  }

  uint8_t ApplyConfig(const UartLineConfig& cfg, uint32_t& applied_baud) override
  {
    ++apply_calls;
    last_cfg = cfg;
    applied_baud = cfg.baud;
    return apply_status;
  }

  bool HasTxData() const override { return !tx_q.empty(); }
};

Bytes Pattern(size_t n, uint8_t seed)
{
  Bytes out(n);
  for (size_t i = 0; i < n; ++i)
  {
    out[i] = static_cast<uint8_t>((i * 31U + seed) & 0xFFU);
  }
  return out;
}

// 交替推进双端主循环 us 微秒 / Step both probes' Service() alternately for `us`.
template <typename LinkA, typename LinkB>
void PumpBoth(LinkA& a, LinkB& b, uint32_t us)
{
  const uint32_t start = NowUs();
  while (static_cast<uint32_t>(NowUs() - start) < us)
  {
    (void)a.Service();
    (void)b.Service();
  }
}

// 仿 ESP32-S3 802.11 raw CSMA/CA 收发器：1032 B 最大载荷，信道忙时顺延发包而非硬撞毁
// CSMA-aware 1032 B transceiver stand-in matching ESP32-S3 802.11 raw radio.
struct CsmaBus
{
  struct Frame
  {
    const void* from;
    uint32_t freq;
    uint64_t end_us;
    Bytes data;
  };
  uint64_t medium_free_us = 0U;
  std::vector<Frame> in_air;
};

class FakeCsmaRadio
{
 public:
  static constexpr uint16_t kMaxPayload = 1032U;

  explicit FakeCsmaRadio(CsmaBus& bus) : bus_(bus) {}

  LibXR::ErrorCode Start(const LinkParams& params)
  {
    params_ = params;
    rx_.clear();
    tx_end_us_ = 0U;
    ++starts_;
    return LibXR::ErrorCode::OK;
  }

  uint16_t MaxPayload() const { return kMaxPayload; }

  LibXR::ErrorCode Send(const uint8_t* data, uint16_t size)
  {
    CHECK(size >= 1U && size <= kMaxPayload);
    Deliver();
    const uint64_t now = VirtualClock::Read();
    if (now < tx_end_us_)
    {
      return LibXR::ErrorCode::BUSY;
    }
    const uint64_t start = std::max(now, bus_.medium_free_us);
    const uint64_t air_us = 80U + size;  // ~8 Mbps raw 802.11
    tx_end_us_ = start + air_us;
    bus_.medium_free_us = tx_end_us_;
    ++sent_;
    bus_.in_air.push_back(
        {this, params_.frequency_hz, tx_end_us_, Bytes(data, data + size)});
    return LibXR::ErrorCode::OK;
  }

  bool Sending() const { return VirtualClock::Read() < tx_end_us_; }

  void Poll()
  {
    Deliver();
    if (on_poll)
    {
      on_poll();
    }
  }

  int Receive(uint8_t* out)
  {
    Deliver();
    if (rx_.empty())
    {
      return 0;
    }
    const Bytes pkt = std::move(rx_.front());
    rx_.pop_front();
    ++received_;
    std::memcpy(out, pkt.data(), pkt.size());
    return static_cast<int>(pkt.size());
  }

  LibXR::ErrorCode Tune(uint32_t frequency_hz)
  {
    CHECK(!Sending());
    Deliver();
    params_.frequency_hz = frequency_hz;
    rx_.clear();
    return LibXR::ErrorCode::OK;
  }

  int16_t RssiInstant() { return -200; }
  void PrepareSend() {}

  uint32_t TxPackets() const { return sent_; }
  uint32_t TxErrors() const { return 0U; }
  uint32_t RxPackets() const { return received_; }
  uint32_t RxErrors() const { return 0U; }
  uint32_t Rearms() const { return 0U; }
  uint32_t Restarts() const { return starts_; }

  void SetPeer(FakeCsmaRadio* peer) { peer_ = peer; }
  std::function<void()> on_poll;

 private:
  void Deliver()
  {
    const uint64_t now = VirtualClock::Read();
    for (size_t i = 0; i < bus_.in_air.size();)
    {
      if (bus_.in_air[i].end_us > now)
      {
        ++i;
        continue;
      }
      const auto frame = std::move(bus_.in_air[i]);
      bus_.in_air.erase(bus_.in_air.begin() + static_cast<std::ptrdiff_t>(i));
      if (frame.from == this && peer_ != nullptr &&
          peer_->params_.frequency_hz == frame.freq)
      {
        peer_->rx_.push_back(frame.data);
      }
      else if (frame.from == peer_ && params_.frequency_hz == frame.freq)
      {
        rx_.push_back(frame.data);
      }
    }
  }

  CsmaBus& bus_;
  FakeCsmaRadio* peer_ = nullptr;
  LinkParams params_{};
  uint64_t tx_end_us_ = 0U;
  std::deque<Bytes> rx_;
  uint32_t sent_ = 0U;
  uint32_t received_ = 0U;
  uint32_t starts_ = 0U;
};

}  // namespace

// ---- 1. packet Kind 9..12 编解码与畸形包拒绝 ----

TEST(radio_uart_packet_codecs_and_wire_layout)
{
  // kUartData (Kind 9): 6-byte common header + 8-byte subheader + payload
  const uint8_t payload[] = {0xDE, 0xAD, 0xBE, 0xEF};
  uint8_t pkt[600] = {};
  const uint16_t dlen = BuildUartData(0x1234U, 0x5678U, 0x0400U, kUartFlagAckValid,
                                      payload, sizeof(payload), pkt, sizeof(pkt));
  CHECK_EQ(dlen, 6U + 8U + 4U);
  CHECK((Bytes{pkt, pkt + dlen} == Bytes{0x09, 0x34, 0x00, 0x01, 0x0C, 0x00, 0x34, 0x12,
                                         0x78, 0x56, 0x00, 0x04, 0x01, 0x00, 0xDE, 0xAD,
                                         0xBE, 0xEF}));
  UartDataPacket dp{};
  CHECK(ParseUartData(pkt, dlen, dp));
  CHECK_EQ(dp.seq, 0x1234U);
  CHECK_EQ(dp.ack, 0x5678U);
  CHECK_EQ(dp.rx_credit, 0x0400U);
  CHECK_EQ(dp.flags, kUartFlagAckValid);
  CHECK_EQ(dp.rsv, 0U);
  CHECK_EQ(dp.data_len, 4U);
  CHECK(std::memcmp(dp.data, payload, sizeof(payload)) == 0);

  // 最大 512 字节单包与 0 字节数据 / Max 512-byte chunk and 0-byte chunk.
  const Bytes full = Pattern(kUartMaxChunk, 7);
  const uint16_t flen =
      BuildUartData(0xFFFFU, 0U, 512U, 0U, full.data(), kUartMaxChunk, pkt, sizeof(pkt));
  CHECK_EQ(flen, 6U + 8U + kUartMaxChunk);
  CHECK(ParseUartData(pkt, flen, dp));
  CHECK_EQ(dp.seq, 0xFFFFU);
  CHECK_EQ(dp.data_len, kUartMaxChunk);
  CHECK(std::memcmp(dp.data, full.data(), kUartMaxChunk) == 0);
  CHECK_EQ(
      BuildUartData(0U, 0U, 0U, 0U, full.data(), kUartMaxChunk + 1U, pkt, sizeof(pkt)),
      0U);
  CHECK_EQ(BuildUartData(0U, 0U, 0U, 0U, payload, 4U, pkt, 17U), 0U);  // cap too small

  // kUartAck (Kind 10)
  const uint8_t alen = BuildUartAck(0xABCDU, 0x0200U, kUartFlagAckValid | kUartFlagAckReq,
                                    pkt, sizeof(pkt));
  CHECK_EQ(alen, 12U);
  CHECK((Bytes{pkt, pkt + alen} ==
         Bytes{0x0A, 0xCD, 0x00, 0x01, 0x06, 0x00, 0xCD, 0xAB, 0x00, 0x02, 0x05, 0x00}));
  UartAckPacket ap{};
  CHECK(ParseUartAck(pkt, alen, ap));
  CHECK_EQ(ap.ack, 0xABCDU);
  CHECK_EQ(ap.rx_credit, 0x0200U);
  CHECK_EQ(ap.flags, static_cast<uint8_t>(kUartFlagAckValid | kUartFlagAckReq));
  CHECK_EQ(BuildUartAck(0U, 0U, 0U, pkt, 11U), 0U);

  // kUartConfig (Kind 11)
  const UartConfigPacket cfg{5U, 8U, 2U, 0U, 921600U, 3U};
  const uint8_t clen = BuildUartConfig(cfg, pkt, sizeof(pkt));
  CHECK_EQ(clen, 15U);
  CHECK((Bytes{pkt, pkt + clen} == Bytes{0x0B, 0x05, 0x00, 0x01, 0x09, 0x00, 0x05, 0x08,
                                         0x02, 0x00, 0x00, 0x10, 0x0E, 0x00, 0x03}));
  UartConfigPacket cp{};
  CHECK(ParseUartConfig(pkt, clen, cp));
  CHECK_EQ(cp.cfg_seq, 5U);
  CHECK_EQ(cp.data_bits, 8U);
  CHECK_EQ(cp.parity, 2U);
  CHECK_EQ(cp.stop_bits, 0U);
  CHECK_EQ(cp.baud, 921600U);
  CHECK_EQ(cp.line_state, 3U);

  // kUartConfigAck (Kind 12)
  const UartConfigAckPacket cack{5U, 0U, 921600U};
  const uint8_t kalen = BuildUartConfigAck(cack, pkt, sizeof(pkt));
  CHECK_EQ(kalen, 12U);
  CHECK((Bytes{pkt, pkt + kalen} ==
         Bytes{0x0C, 0x05, 0x00, 0x01, 0x06, 0x00, 0x05, 0x00, 0x00, 0x10, 0x0E, 0x00}));
  UartConfigAckPacket kap{};
  CHECK(ParseUartConfigAck(pkt, kalen, kap));
  CHECK_EQ(kap.cfg_seq, 5U);
  CHECK_EQ(kap.status, 0U);
  CHECK_EQ(kap.applied_baud, 921600U);
}

TEST(radio_uart_packet_rejects_malformed)
{
  uint8_t pkt[600] = {};
  UartDataPacket dp{};
  UartAckPacket ap{};
  UartConfigPacket cp{};
  UartConfigAckPacket kap{};

  CHECK(!ParseUartData(nullptr, 14, dp));
  CHECK(!ParseUartAck(nullptr, 12, ap));
  CHECK(!ParseUartConfig(nullptr, 15, cp));
  CHECK(!ParseUartConfigAck(nullptr, 12, kap));

  // 长度错、分片字段非 (0,1)、total 与实际不符、超 512 B 载荷均拒绝
  const uint8_t payload[4] = {1, 2, 3, 4};
  const uint16_t dlen =
      BuildUartData(1U, 0U, 100U, 0U, payload, sizeof(payload), pkt, sizeof(pkt));
  CHECK(!ParseUartData(pkt, dlen - 1, dp));  // truncated
  CHECK(!ParseUartData(pkt, dlen + 1, dp));  // trailing garbage
  pkt[0] = kUartAck;
  CHECK(!ParseUartData(pkt, dlen, dp));  // wrong kind
  pkt[0] = kUartData;
  pkt[2] = 1U;
  CHECK(!ParseUartData(pkt, dlen, dp));  // non-zero index
  pkt[2] = 0U;
  pkt[3] = 2U;
  CHECK(!ParseUartData(pkt, dlen, dp));  // fragmented
  pkt[3] = 1U;
  pkt[4] = 7U;  // total < kUartDataHeader
  pkt[5] = 0U;
  CHECK(!ParseUartData(pkt, 6 + 7, dp));
  // 513 字节数据超上限 / 513-byte payload exceeds kUartMaxChunk.
  pkt[4] = static_cast<uint8_t>((8 + 513) & 0xFFU);
  pkt[5] = static_cast<uint8_t>((8 + 513) >> 8U);
  CHECK(!ParseUartData(pkt, 6 + 8 + 513, dp));

  // Ack / Config / ConfigAck wrong length
  const uint8_t alen = BuildUartAck(1U, 100U, 0U, pkt, sizeof(pkt));
  CHECK(!ParseUartAck(pkt, alen - 1, ap));
  CHECK(!ParseUartAck(pkt, alen + 1, ap));
  const uint8_t clen = BuildUartConfig({1, 8, 0, 0, 115200, 0}, pkt, sizeof(pkt));
  CHECK(!ParseUartConfig(pkt, clen - 1, cp));
  CHECK(!ParseUartConfig(pkt, clen + 1, cp));
  const uint8_t kalen = BuildUartConfigAck({1, 0, 115200}, pkt, sizeof(pkt));
  CHECK(!ParseUartConfigAck(pkt, kalen - 1, kap));
  CHECK(!ParseUartConfigAck(pkt, kalen + 1, kap));

  // Reserved flags/rsv bits rejected on build & parse
  CHECK_EQ(BuildUartData(1U, 0U, 512U, 0x08U, nullptr, 0U, pkt, sizeof(pkt)), 0U);
  CHECK_EQ(BuildUartAck(1U, 512U, 0x80U, pkt, sizeof(pkt)), 0U);
  const uint16_t good_dlen =
      BuildUartData(1U, 0U, 512U, kUartFlagAckValid, nullptr, 0U, pkt, sizeof(pkt));
  CHECK(good_dlen > 0U);
  pkt[kHeader + 6] = 0x08U;
  CHECK(!ParseUartData(pkt, good_dlen, dp));
  pkt[kHeader + 6] = kUartFlagAckValid;
  pkt[kHeader + 7] = 0x01U;
  CHECK(!ParseUartData(pkt, good_dlen, dp));
  CHECK_EQ(BuildUartAck(1U, 512U, kUartFlagAckReq, pkt, sizeof(pkt)), alen);
  pkt[kHeader + 4] = 0x10U;
  CHECK(!ParseUartAck(pkt, alen, ap));
  pkt[kHeader + 4] = kUartFlagAckReq;
  pkt[kHeader + 5] = 0x02U;
  CHECK(!ParseUartAck(pkt, alen, ap));
}

// ---- 2. RadioUartChannel 纯逻辑测试 ----

TEST(radio_uart_channel_coalescing_threshold_and_2ms_timeout)
{
  // 检查不同收发器包长的动态分块上限 / Check dynamic chunk caps across transceivers.
  CHECK_EQ(RadioUartChannel::MaxChunkForPayload(127U), 113U);
  CHECK_EQ(RadioUartChannel::MaxChunkForPayload(255U), 241U);
  CHECK_EQ(RadioUartChannel::MaxChunkForPayload(1032U), 512U);

  FakeUartPort port;
  RadioUartChannel ch;
  ch.SetPort(&port);
  uint8_t out[1032] = {};

  // 1032 B (S3): 少量字节在 < 2000 us 内不发，到达 2000 us（含 32 位回绕）才发
  // Small chunk waits < 2000 us and flushes at >= 2000 us (across 32-bit wrap).
  const uint32_t t0 = 0xFFFFF800U;
  port.PushTx(Pattern(32, 1));
  CHECK(ch.PollTx(t0, 1032U));
  CHECK_EQ(ch.BuildNextTx(t0 + 1'999U, 1032U, out, sizeof(out)), 0U);
  const uint16_t n1 = ch.BuildNextTx(t0 + 2'000U, 1032U, out, sizeof(out));
  CHECK_EQ(n1, 6U + 8U + 32U);
  UartDataPacket dp{};
  CHECK(ParseUartData(out, n1, dp));
  CHECK_EQ(dp.seq, 0U);
  CHECK_EQ(dp.data_len, 32U);

  // ACK 释放后，>= 256 字节立刻发出，不等 2 ms / >= 256 bytes flushes immediately.
  uint8_t ack_pkt[16] = {};
  const uint8_t alen =
      BuildUartAck(1U, 1024U, kUartFlagAckValid, ack_pkt, sizeof(ack_pkt));
  CHECK(ch.OnPacket(ack_pkt, alen, t0 + 2'100U));
  port.PushTx(Pattern(256, 2));
  CHECK(ch.PollTx(t0 + 2'200U, 1032U));
  const uint16_t n2 = ch.BuildNextTx(t0 + 2'200U, 1032U, out, sizeof(out));
  CHECK_EQ(n2, 6U + 8U + 256U);
  CHECK(ParseUartData(out, n2, dp));
  CHECK_EQ(dp.seq, 1U);
  CHECK_EQ(dp.data_len, 256U);

  // 127 B (SX1281 低速率): 阈值自动缩为 113 B 并立刻发出
  ch.ResetSession();
  port.tx_q.clear();
  port.PushTx(Pattern(113, 3));
  CHECK(ch.PollTx(10'000U, 127U));
  const uint16_t n3 = ch.BuildNextTx(10'000U, 127U, out, 127U);
  CHECK_EQ(n3, 127U);
  CHECK(ParseUartData(out, n3, dp));
  CHECK_EQ(dp.data_len, 113U);
}

TEST(radio_uart_channel_retry_dedup_and_seq_wrap)
{
  FakeUartPort tx_port;
  FakeUartPort rx_port;
  RadioUartChannel tx_ch;
  RadioUartChannel rx_ch;
  tx_ch.SetPort(&tx_port);
  rx_ch.SetPort(&rx_port);

  uint8_t pkt[600] = {};
  uint8_t ack[600] = {};
  uint32_t now = 10'000U;

  // 发送一包，丢掉对端 ACK -> 15 ms 后重传 -> 接收端去重，只交付一次
  const Bytes msg = Pattern(40, 9);
  tx_port.PushTx(msg);
  tx_ch.PollTx(now, 255U);
  now += 2'000U;
  const uint16_t n1 = tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(n1, 6U + 8U + 40U);
  CHECK(rx_ch.OnPacket(pkt, n1, now));
  CHECK(rx_port.rx_log == msg);
  CHECK_EQ(rx_ch.GetStats().rx_packets, 1U);
  CHECK_EQ(rx_ch.GetStats().rx_duplicates, 0U);

  // 未到 15 ms 不重传 / No retry before 15 ms.
  CHECK_EQ(tx_ch.BuildNextTx(now + 14'999U, 255U, pkt, sizeof(pkt)), 0U);
  // 15 ms 触发重传 / 15 ms triggers retransmit.
  now += 15'000U;
  const uint16_t n2 = tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(n2, n1);
  CHECK_EQ(tx_ch.GetStats().tx_retries, 1U);
  // 接收端收到重复包：忽略载荷、rx_duplicates 递增、回 ACK
  CHECK(rx_ch.OnPacket(pkt, n2, now));
  CHECK(rx_port.rx_log == msg);  // 未重复写入 / not delivered twice
  CHECK_EQ(rx_ch.GetStats().rx_duplicates, 1U);
  const uint16_t a1 = rx_ch.BuildNextTx(now, 255U, ack, sizeof(ack));
  CHECK_EQ(a1, 12U);
  CHECK(tx_ch.OnPacket(ack, a1, now));
  CHECK(!tx_ch.HasInFlight());

  // 16 位包序号跨越 0xFFFF -> 0x0000 回绕及回绕后重复包去重
  // Direct seq wrap test around 0xFFFE -> 0xFFFF -> 0x0000 -> 0x0001.
  RadioUartChannel wrap_rx;
  FakeUartPort wrap_port;
  wrap_rx.SetPort(&wrap_port);
  const Bytes b0 = {0x11, 0x22};
  const Bytes b1 = {0x33, 0x44};
  const Bytes b2 = {0x55, 0x66};
  const Bytes b3 = {0x77, 0x88};
  uint16_t len = BuildUartData(0xFFFEU, 0U, 512U, 0U, b0.data(), 2U, pkt, sizeof(pkt));
  CHECK(wrap_rx.OnPacket(pkt, len, 100U));
  len = BuildUartData(0xFFFFU, 0U, 512U, 0U, b1.data(), 2U, pkt, sizeof(pkt));
  CHECK(wrap_rx.OnPacket(pkt, len, 200U));
  len = BuildUartData(0x0000U, 0U, 512U, 0U, b2.data(), 2U, pkt, sizeof(pkt));
  CHECK(wrap_rx.OnPacket(pkt, len, 300U));
  // 重复的 0xFFFF 在已推进到 0x0001 后必须被判为重复包
  len = BuildUartData(0xFFFFU, 0U, 512U, 0U, b1.data(), 2U, pkt, sizeof(pkt));
  CHECK(wrap_rx.OnPacket(pkt, len, 400U));
  len = BuildUartData(0x0001U, 0U, 512U, 0U, b3.data(), 2U, pkt, sizeof(pkt));
  CHECK(wrap_rx.OnPacket(pkt, len, 500U));
  CHECK((wrap_port.rx_log == Bytes{0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88}));
  CHECK_EQ(wrap_rx.GetStats().rx_packets, 4U);
  CHECK_EQ(wrap_rx.GetStats().rx_duplicates, 1U);
}

TEST(radio_uart_channel_credit_backpressure_and_drop_stats)
{
  FakeUartPort tx_port;
  FakeUartPort rx_port;
  rx_port.rx_cap = 64U;  // 小接收缓冲 / Small RX sink.
  RadioUartChannel tx_ch;
  RadioUartChannel rx_ch;
  tx_ch.SetPort(&tx_port);
  rx_ch.SetPort(&rx_port);

  uint8_t pkt[600] = {};
  uint32_t now = 1'000U;

  // 先用 ACK 把对端 64 B 信用告诉发送端 / Advertise 64 B credit first.
  const uint8_t init_ack =
      BuildUartAck(0U, rx_port.AvailableRxSpace(), 0U, pkt, sizeof(pkt));
  CHECK(tx_ch.OnPacket(pkt, init_ack, now));
  CHECK_EQ(tx_ch.PeerRxCredit(), 64U);

  // 发送端入队 128 B：受信用限制，首包只发 64 B
  const Bytes total = Pattern(128, 5);
  tx_port.PushTx(total);
  tx_ch.PollTx(now, 255U);
  const uint16_t n1 = tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(n1, 6U + 8U + 64U);
  CHECK(rx_ch.OnPacket(pkt, n1, now));
  CHECK_EQ(rx_port.AvailableRxSpace(), 0U);
  // 接收端回 ACK(rx_credit = 0)
  const uint16_t a1 = rx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(a1, 12U);
  CHECK(tx_ch.OnPacket(pkt, a1, now));
  CHECK_EQ(tx_ch.PeerRxCredit(), 0U);

  // 信用为 0 时绝不发下一包 kUartData / Must not send kUartData while credit == 0.
  now += 5'000U;
  const uint16_t probe = tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK(probe == 0U || pkt[0] == kUartAck);

  // 接收端消费 64 B -> PollTx 感知信用恢复 -> 主动发窗口更新 ACK -> 发送端恢复发后 64 B
  rx_port.DrainRx(64U);
  rx_ch.PollTx(now, 255U);
  const uint16_t wu = rx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(wu, 12U);
  CHECK_EQ(pkt[0], kUartAck);
  CHECK(tx_ch.OnPacket(pkt, wu, now));
  CHECK_EQ(tx_ch.PeerRxCredit(), 64U);

  const uint16_t n2 = tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(n2, 6U + 8U + 64U);
  CHECK(rx_ch.OnPacket(pkt, n2, now));
  CHECK(rx_port.rx_log == total);
  CHECK_EQ(rx_ch.GetStats().rx_drop, 0U);
  CHECK_EQ(tx_ch.GetStats().tx_drop, 0U);

  // 接收端本地缓冲满时强制写入溢出：温和丢字节并累加 rx_drop，不阻塞
  // Force overflow on full RX sink: gentle drop + rx_drop increment, non-blocking.
  const Bytes over = Pattern(30, 11);
  const uint16_t over_len =
      BuildUartData(2U, 0U, 512U, 0U, over.data(), 30U, pkt, sizeof(pkt));
  CHECK(rx_ch.OnPacket(pkt, over_len, now));
  CHECK_EQ(rx_ch.GetStats().rx_drop, 30U);

  // 对端信用持续为 0 超过 kCreditDropUs（200 ms）：温和丢弃滞留发送字节并累加 tx_drop
  const uint8_t zero_ack = BuildUartAck(2U, 0U, kUartFlagAckValid, pkt, sizeof(pkt));
  CHECK(tx_ch.OnPacket(pkt, zero_ack, now));
  tx_port.PushTx(Pattern(50, 13));
  tx_ch.PollTx(now, 255U);
  (void)tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  now += RadioUartChannel::kCreditDropUs;
  (void)tx_ch.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(tx_ch.GetStats().tx_drop, 50U);
  CHECK_EQ(tx_ch.StagedBytes(), 0U);
}

TEST(radio_uart_channel_ack_throttle_and_config_sync)
{
  FakeUartPort port_a;
  FakeUartPort port_b;
  RadioUartChannel ch_a;
  RadioUartChannel ch_b;
  ch_a.SetPort(&port_a);
  ch_b.SetPort(&port_b);

  uint8_t pkt[256] = {};
  uint32_t now = 100'000U;

  // 单向静默 ACK 节流：静止时 0 ACK；连续重复包在 kAckThrottleUs (1 ms) 内只发 1 个 ACK
  uint8_t data_pkt[64] = {};
  CHECK_EQ(ch_b.BuildNextTx(now, 255U, pkt, sizeof(pkt)), 0U);
  const Bytes payload = {1, 2, 3};
  const uint16_t d =
      BuildUartData(0U, 0U, 512U, 0U, payload.data(), 3U, data_pkt, sizeof(data_pkt));
  CHECK(ch_b.OnPacket(data_pkt, d, now));
  CHECK_EQ(ch_b.BuildNextTx(now, 255U, pkt, sizeof(pkt)), 12U);
  CHECK_EQ(ch_b.GetStats().ack_tx, 1U);
  // 200 us 后又来重复包：节流期内不发第二个独立 ACK
  CHECK(ch_b.OnPacket(data_pkt, d, now + 200U));
  CHECK_EQ(ch_b.BuildNextTx(now + 200U, 255U, pkt, sizeof(pkt)), 0U);
  // 过 1000 us 后放行
  CHECK_EQ(ch_b.BuildNextTx(now + 1'000U, 255U, pkt, sizeof(pkt)), 12U);
  CHECK_EQ(ch_b.GetStats().ack_tx, 2U);

  // kUartConfig 异步下发、丢包重试、对端去重应用一次并回 kUartConfigAck
  const UartLineConfig cfg{921600U, 8U, Control::kUartParityEven, Control::kUartStopBits1,
                           Control::kUartLineDtr};
  CHECK(ch_a.RequestConfig(cfg));
  CHECK(ch_a.ConfigPending());
  const uint16_t c1 = ch_a.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(c1, 15U);
  CHECK_EQ(pkt[0], kUartConfig);
  CHECK(ch_b.OnPacket(pkt, c1, now));
  CHECK_EQ(port_b.apply_calls, 1U);
  CHECK_EQ(port_b.last_cfg.baud, 921600U);
  // 假设第一次 kUartConfigAck 丢了：15 ms 后 ch_a 重发 kUartConfig，ch_b 不重复
  // ApplyConfig
  uint8_t dropped[32] = {};
  CHECK_EQ(ch_b.BuildNextTx(now, 255U, dropped, sizeof(dropped)), 12U);
  CHECK_EQ(dropped[0], kUartConfigAck);
  now += RadioUartChannel::kConfigRetryUs;
  const uint16_t c2 = ch_a.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(c2, 15U);
  CHECK(ch_b.OnPacket(pkt, c2, now));
  CHECK_EQ(port_b.apply_calls, 1U);  // 去重：不重复配置硬件 / deduped!
  const uint16_t ka = ch_b.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(ka, 12U);
  CHECK_EQ(pkt[0], kUartConfigAck);
  CHECK(ch_a.OnPacket(pkt, ka, now));
  CHECK(!ch_a.ConfigPending());
  CHECK_EQ(ch_a.LastConfigStatus(), Control::kStatusOk);
  CHECK_EQ(ch_a.LastAppliedBaud(), 921600U);

  // 8 位 cfg_seq 回绕（连续请求 256 次且均未发出）：新请求仍被接收端应用，不被当成重传 /
  // 8-bit cfg_seq wrap (256 local updates before send): receiver still applies config.
  for (int i = 0; i < 256; ++i)
  {
    CHECK(ch_a.RequestConfig(cfg));
  }
  const uint16_t c3 = ch_a.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(c3, 15U);
  CHECK(ch_b.OnPacket(pkt, c3, now));
  CHECK_EQ(port_b.apply_calls, 2U);
  const uint16_t ka2 = ch_b.BuildNextTx(now, 255U, pkt, sizeof(pkt));
  CHECK_EQ(ka2, 12U);
  CHECK(ch_a.OnPacket(pkt, ka2, now));
  CHECK(!ch_a.ConfigPending());

  // 同序号下若参数本身不同也必须应用（防御无 ACK 情况下的 256 次回绕）/ Same seq
  // with different config parameters also applies safely.
  UartConfigPacket diff_pkt{};
  diff_pkt.cfg_seq = pkt[kHeader];
  diff_pkt.baud = 460800U;
  diff_pkt.data_bits = 8U;
  const uint8_t c4 = BuildUartConfig(diff_pkt, pkt, sizeof(pkt));
  CHECK(ch_b.OnPacket(pkt, c4, now));
  CHECK_EQ(port_b.apply_calls, 3U);
  CHECK_EQ(port_b.last_cfg.baud, 460800U);
}

// ---- 3. RadioLink 端到端双端仿真测试 ----

// 仅开串口无 DAP：AUTO 下自动建链、1 s 心跳保活超 5 s、双向收发 100% 完整（含丢包重传）、
// 配置同步、停用串口 5 s 后自动 EndSession 回 F。
TEST(radio_link_uart_only_session_keepalive_and_bidirectional_integrity)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_a.rx_cap = 8192U;
  uart_b.rx_cap = 8192U;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  CHECK(!p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::REMOTE);

  // 打开串口（无 DAP_Connect）-> 建立无线会话
  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::HOST);
  CHECK(p.b.RemoteActive());

  // 串口活跃期间超过 5 s 仍保持会话（靠 1 s 心跳续命）
  const uint32_t sent_before_hb = p.radio_a.sent;
  PumpBoth(p.a, p.b, 6'200'000U);
  CHECK(p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::HOST);
  CHECK(p.b.RemoteActive());
  CHECK(p.radio_a.sent - sent_before_hb >= 5U);

  // 同步 UART 参数（故意丢掉第一包 kUartConfig 验证重试）
  uint32_t cfg_seen = 0U;
  p.air.lose = [&cfg_seen](const Flight& f)
  {
    if (!f.data.empty() && f.data[0] == kUartConfig)
    {
      return cfg_seen++ == 0U;
    }
    return false;
  };
  CHECK(p.a.RequestUartConfig({460800U, 8U, Control::kUartParityOdd,
                               Control::kUartStopBits1, Control::kUartLineDtr}));
  PumpBoth(p.a, p.b, 60'000U);
  CHECK(!p.a.UartChannel().ConfigPending());
  CHECK_EQ(uart_b.last_cfg.baud, 460800U);
  CHECK_EQ(uart_b.apply_calls, 1U);

  // 双向各发 2048 B，注入周期性 10% 空口丢包 -> 必须 100% 逐字节完整到达！
  uint32_t uart_pkt_cnt = 0U;
  p.air.lose = [&uart_pkt_cnt](const Flight& f)
  {
    if (!f.data.empty() && (f.data[0] == kUartData || f.data[0] == kUartAck))
    {
      return (++uart_pkt_cnt % 10U) == 0U;
    }
    return false;
  };
  const Bytes a_to_b = Pattern(2048, 0x21);
  const Bytes b_to_a = Pattern(2048, 0x73);
  uart_a.PushTx(a_to_b);
  uart_b.PushTx(b_to_a);
  PumpBoth(p.a, p.b, 600'000U);
  p.air.lose = nullptr;

  CHECK(uart_b.rx_log == a_to_b);
  CHECK(uart_a.rx_log == b_to_a);
  CHECK_EQ(p.a.UartStats().tx_drop, 0U);
  CHECK_EQ(p.a.UartStats().rx_drop, 0U);
  CHECK_EQ(p.b.UartStats().tx_drop, 0U);
  CHECK_EQ(p.b.UartStats().rx_drop, 0U);

  // 等最后一包尾部的 ACK 收敛后再关闭活跃标志，确保 5 s 空闲计时从 SetUartActive(false)
  // 起算
  PumpBoth(p.a, p.b, 50'000U);

  // 关闭串口活跃标志：4.5 s 内仍在线，超过 5 s 空闲后自动 EndSession 并回到控制信道 F
  p.a.SetUartActive(false);
  PumpBoth(p.a, p.b, 4'500'000U);
  CHECK(p.a.UartUseRemote());
  PumpBoth(p.a, p.b, 1'000'000U);
  CHECK(!p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::REMOTE);
  CHECK(!p.b.RemoteActive());
  CHECK_EQ(p.radio_a.Frequency(), ChannelHz(kControlChannel));
  CHECK_EQ(p.radio_b.Frequency(), ChannelHz(kControlChannel));
}

// 对端离线时回落本地 UART；会话中对端失联时经心跳检出并回落；对端上线后自动重连
TEST(radio_link_uart_offline_fallback_and_recovery)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  // 1) 初始对端离线 -> UartUseRemote() 保持 false（回落本地 UART）
  p.air.lose = [](const Flight&) { return true; };
  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(!p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::REMOTE);

  // 2) 对端上线 -> 1 s 探测间隔后自动连上
  p.air.lose = nullptr;
  PumpBoth(p.a, p.b, 1'200'000U);
  CHECK(p.a.UartUseRemote());
  CHECK(p.b.RemoteActive());

  // 3) 会话中对端突然掉电/离线 -> 下一次心跳失败后立刻回落本地 UART
  p.air.lose = [](const Flight&) { return true; };
  PumpBoth(p.a, p.b, 1'300'000U);
  CHECK(!p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::REMOTE);
  CHECK_EQ(p.radio_a.Frequency(), ChannelHz(kControlChannel));

  // 4) 对端恢复在线 -> 下一次探测自动重连，数据继续 100% 到达
  p.air.lose = nullptr;
  PumpBoth(p.a, p.b, 3'500'000U);  // 让 B 租期结束回到 F 并让 A 重新探测
  CHECK(p.a.UartUseRemote());
  const Bytes msg = Pattern(64, 0x55);
  uart_a.PushTx(msg);
  PumpBoth(p.a, p.b, 50'000U);
  CHECK(uart_b.rx_log == msg);
}

// DAP_Disconnect 发生在串口仍活跃时：远端 DAP 正常断开，无线会话不断开留给串口使用
TEST(radio_link_dap_disconnect_preserves_active_uart_session)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(p.exec_a.Usb(connect) == Expected(connect));
  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());

  const auto disconnect = Command(Byte(DapCmd::DISCONNECT), 1);
  CHECK(p.exec_a.Usb(disconnect) == Expected(disconnect));
  // 无线会话保持打开供 UART 使用 / Radio session stays up for UART.
  CHECK(p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::HOST);
  CHECK(p.b.RemoteActive());

  const Bytes ping_bytes = Pattern(80, 0x33);
  uart_a.PushTx(ping_bytes);
  PumpBoth(p.a, p.b, 50'000U);
  CHECK(uart_b.rx_log == ping_bytes);
}

// 满载 4-deep DAP 流水线压测下（仿 S3 1032 B CSMA 收发器）：严格 DAP 优先、绝不阻塞、
// 防饿死配额生效、双向 UART 最终 100% 完整
TEST(radio_link_pipelined_dap_priority_with_concurrent_uart)
{
  CsmaBus bus;
  FakeCsmaRadio radio_a(bus);
  FakeCsmaRadio radio_b(bus);
  radio_a.SetPeer(&radio_b);
  radio_b.SetPeer(&radio_a);
  FakeExec exec_a;
  FakeExec exec_b;
  FakeStore store_a;
  FakeStore store_b;
  uint8_t uid_a[kUidSize];
  uint8_t uid_b[kUidSize];
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);

  using PipeLink = RadioLink<FakeCsmaRadio, FakeExec, 4>;
  PipeLink a(radio_a, exec_a, store_a, uid_a);
  PipeLink b(radio_b, exec_b, store_b, uid_b);

  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Settings s{};
  s.paired = 1;
  s.link_id = LinkId(uid_a, uid_b);
  s.rate = Rate::kHigh;
  a.Begin(s, false);
  b.Begin(s, false);

  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_a.rx_cap = 8192U;
  uart_b.rx_cap = 8192U;
  a.SetUartPort(&uart_a);
  b.SetUartPort(&uart_b);

  // 模拟异步 USB 命令队列（64 条背靠背 DAP 命令）
  struct PipeUsbCtx
  {
    std::deque<Bytes> pending;
    std::vector<Bytes> answers;
  } usb_ctx;

  a.SetUsbPipe(
      +[](void* ctx, uint8_t* out, uint16_t cap, uint16_t& len, uint32_t& epoch) -> bool
      {
        auto* u = static_cast<PipeUsbCtx*>(ctx);
        if (u->pending.empty() || u->pending.front().size() > cap)
        {
          return false;
        }
        const Bytes& front = u->pending.front();
        std::memcpy(out, front.data(), front.size());
        len = static_cast<uint16_t>(front.size());
        epoch = 1U;
        u->pending.pop_front();
        return true;
      },
      +[](void* ctx, uint32_t, const uint8_t* resp, uint16_t len) -> bool
      {
        auto* u = static_cast<PipeUsbCtx*>(ctx);
        u->answers.emplace_back(resp, resp + len);
        return true;
      },
      &usb_ctx);

  // 先建立无线 DAP 会话与无线串口子信道确认（阻塞握手/探测期间让 b 跑并推进虚拟时钟）
  radio_a.on_poll = [&b]
  {
    VirtualClock::Advance(50U);
    (void)b.Service();
  };
  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(exec_a.Usb(connect) == Expected(connect));

  a.SetUartActive(true);
  (void)a.Service();
  radio_a.on_poll = nullptr;
  CHECK(a.UartUseRemote());

  // 压入 64 条流水线 DAP 命令 + 双向各 1024 B UART 数据
  constexpr size_t kDapCount = 64U;
  std::vector<Bytes> expected_dap;
  expected_dap.reserve(kDapCount);
  for (size_t i = 0; i < kDapCount; ++i)
  {
    Bytes cmd = Command(Byte(DapCmd::TRANSFER), 32);
    cmd[1] = static_cast<uint8_t>(i);
    expected_dap.push_back(Expected(cmd));
    usb_ctx.pending.push_back(std::move(cmd));
  }
  const Bytes u_ab = Pattern(1024, 0x11);
  const Bytes u_ba = Pattern(1024, 0x89);
  uart_a.PushTx(u_ab);
  uart_b.PushTx(u_ba);

  // 记录 DAP 完成期间 UART 是否得到防饿死推进且 DAP 优先完成
  uint32_t uart_pkts_during_dap = 0U;
  uint32_t max_steps = 200'000U;
  while (usb_ctx.answers.size() < kDapCount && max_steps-- > 0U)
  {
    (void)a.Service();
    (void)b.Service();
    if (usb_ctx.answers.size() < kDapCount)
    {
      uart_pkts_during_dap = a.UartStats().tx_packets + b.UartStats().tx_packets;
    }
  }
  CHECK_EQ(usb_ctx.answers.size(), kDapCount);
  for (size_t i = 0; i < kDapCount; ++i)
  {
    CHECK(usb_ctx.answers[i] == expected_dap[i]);
  }
  // 严格 DAP 优先：64 条 DAP 期间 UART 既未饿死（>= 1 包），也受配额约束（远少于 DAP
  // 包数）
  CHECK(uart_pkts_during_dap >= 1U);
  CHECK(uart_pkts_during_dap <= kDapCount);

  // 继续跑完剩余 UART 流量 -> 双向 100% 逐字节完整
  PumpBoth(a, b, 200'000U);
  CHECK(uart_b.rx_log == u_ab);
  CHECK(uart_a.rx_log == u_ba);
  CHECK_EQ(a.UartStats().tx_drop, 0U);
  CHECK_EQ(a.UartStats().rx_drop, 0U);
  CHECK_EQ(b.UartStats().tx_drop, 0U);
  CHECK_EQ(b.UartStats().rx_drop, 0U);
}

// 半双工停等模式（WindowSize = 1，仿 CH32 SX1281）：同步 DAP 连续转发夹杂双向 UART 流量
TEST(radio_link_half_duplex_dap_with_concurrent_uart)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_a.rx_cap = 4096U;
  uart_b.rx_cap = 4096U;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(p.exec_a.Usb(connect) == Expected(connect));
  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());

  const Bytes u_ab = Pattern(512, 0x42);
  const Bytes u_ba = Pattern(512, 0x99);
  uart_a.PushTx(u_ab);
  uart_b.PushTx(u_ba);

  for (int i = 0; i < 16; ++i)
  {
    Bytes cmd = Command(Byte(DapCmd::TRANSFER), 32);
    cmd[1] = static_cast<uint8_t>(i);
    CHECK(p.exec_a.Usb(cmd) == Expected(cmd));
    PumpBoth(p.a, p.b, 2'000U);
  }
  PumpBoth(p.a, p.b, 300'000U);
  CHECK(uart_b.rx_log == u_ab);
  CHECK(uart_a.rx_log == u_ba);
  CHECK_EQ(p.a.UartStats().tx_drop, 0U);
  CHECK_EQ(p.b.UartStats().tx_drop, 0U);
}

// 回归测试 [P1-1]：非对称丢包（B->A 每 3 ms 持续来包，A->B 全部丢包）下，
// piggyback 达到 kMaxRetries 后必须停止续命并在超时后温和 tx_drop +
// resync，绝不无限重传。
TEST(radio_uart_asymmetric_loss_drops_instead_of_infinite_piggyback)
{
  FakeUartPort port_a;
  RadioUartChannel ch_a;
  ch_a.SetPort(&port_a);

  uint8_t tx_pkt[256] = {};
  uint8_t rx_pkt[256] = {};
  uint32_t now = 10'000U;

  const Bytes stuck = Pattern(64, 0x3A);
  port_a.PushTx(stuck);
  ch_a.PollTx(now, 255U);
  now += 2'000U;
  CHECK(ch_a.BuildNextTx(now, 255U, tx_pkt, sizeof(tx_pkt)) > 0U);
  CHECK(ch_a.HasInFlight());

  // 模拟 B->A 每 3 ms 持续来新包（不带对 A 的有效 ACK），A->B 全部丢包
  uint16_t b_seq = 0U;
  const uint8_t b_byte = 0x5AU;
  for (int i = 0; i < 60 && ch_a.HasInFlight(); ++i)
  {
    now += 3'000U;
    const uint16_t n =
        BuildUartData(b_seq++, 0U, 512U, 0U, &b_byte, 1U, rx_pkt, sizeof(rx_pkt));
    CHECK(ch_a.OnPacket(rx_pkt, n, now));
    (void)ch_a.BuildNextTx(now, 255U, tx_pkt, sizeof(tx_pkt));
  }
  CHECK(!ch_a.HasInFlight());
  CHECK_EQ(ch_a.GetStats().tx_drop, 64U);
  CHECK_EQ(ch_a.GetStats().tx_retries, RadioUartChannel::kMaxRetries);
}

// 回归测试 [P1-2]：主机 SetUartActive(false) 后，即使远端持续打印日志或发 kUartAck 探测，
// 主机必须在 5 s 空闲后 EndSession() 并回到控制信道 F。
TEST(radio_link_uart_idle_ends_even_when_peer_keeps_sending)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_a.rx_cap = 128U;  // 故意小缓冲，促使远端发 kUartData + 信用探测 kUartAck
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());
  CHECK(p.b.RemoteActive());

  p.a.SetUartActive(false);
  // 期间远端持续塞日志，超过 5 s 后主机必须断链
  const uint32_t begin = NowUs();
  while (static_cast<uint32_t>(NowUs() - begin) < 5'600'000U)
  {
    if (uart_b.tx_q.size() < 64U)
    {
      uart_b.PushTx(Pattern(32, 0x77));
    }
    (void)p.a.Service();
    (void)p.b.Service();
  }
  CHECK(!p.a.UartUseRemote());
  CHECK(p.a.CurrentRole() == Role::REMOTE);
  CHECK(!p.b.RemoteActive());
  CHECK_EQ(p.radio_a.Frequency(), ChannelHz(kControlChannel));
  CHECK_EQ(p.radio_b.Frequency(), ChannelHz(kControlChannel));
}

// 回归测试 [P2-3]：HasImmediateWork() 在聚合缓冲已满且正等待 ACK / 零信用期间不返回
// true， 防止 NeedsServiceNow() 空转 CPU。
TEST(radio_uart_channel_has_immediate_work_does_not_spin_when_staged_full)
{
  FakeUartPort port;
  RadioUartChannel ch;
  ch.SetPort(&port);

  uint8_t out[256] = {};
  const uint32_t now = 50'000U;
  // 推入 600 B：首包 241 B 发出成为 inflight，第二批 241 B 填满 stage_buf_，port 仍有剩余
  port.PushTx(Pattern(600, 0x12));
  ch.PollTx(now, 255U);
  CHECK(ch.BuildNextTx(now, 255U, out, sizeof(out)) > 0U);
  CHECK(ch.HasInFlight());
  ch.PollTx(now, 255U);
  CHECK_EQ(ch.StagedBytes(), RadioUartChannel::MaxChunkForPayload(255U));
  CHECK(port.HasTxData());
  // 此时重传未到期且 stage_buf_ 已满 -> HasImmediateWork 必须为 false（不空转）
  CHECK(!ch.HasImmediateWork(now + 100U, 255U));
  // 到达重传时间 -> HasImmediateWork 变为 true
  CHECK(ch.HasImmediateWork(now + RadioUartChannel::kRetryUs, 255U));
}

// 回归测试 [P2-4]：DAP_Connect 重建新会话期间，即使有旧会话残留 kUartData(seq=42) 混入
// PING 窗口，新会话建链后主机必须重置串口序号，远端新会话 seq=0 不得被误判为重复包。
TEST(radio_link_dap_connect_resets_uart_seq_despite_stale_packet_in_ping)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());

  // 在 DAP_Connect 的 PING 期间，向主机注入旧会话残留 kUartData(seq=42) 与 kUartConfig
  bool injected = false;
  p.radio_a.on_poll = [&]
  {
    (void)p.b.Service();
    if (!injected)
    {
      injected = true;
      auto inject_raw = [&](const uint8_t* frame, uint8_t len)
      {
        while (p.radio_b.Send(frame, len) == LibXR::ErrorCode::BUSY)
        {
        }
        while (p.radio_b.Sending())
        {
        }
      };
      uint8_t stale[32] = {};
      const uint8_t dummy[2] = {0xEE, 0xFF};
      const uint16_t n =
          BuildUartData(42U, 0U, 512U, 0U, dummy, sizeof(dummy), stale, sizeof(stale));
      // 从远端射频直接注入滞留包（模拟旧会话在途包撞进 PING 窗口）
      inject_raw(stale, static_cast<uint8_t>(n));
      UartConfigPacket stale_cfg{};
      stale_cfg.cfg_seq = 9U;
      stale_cfg.baud = 9600U;
      const uint8_t cfg_n = BuildUartConfig(stale_cfg, stale, sizeof(stale));
      inject_raw(stale, cfg_n);
    }
  };
  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(p.exec_a.Usb(connect) == Expected(connect));
  p.radio_a.on_poll = [&p] { (void)p.b.Service(); };
  // 新会话确认并复位前，PING 窗口内滞留的旧会话 UART 数据与配置不得产生副作用
  CHECK(uart_a.rx_log.empty());
  CHECK_EQ(uart_a.apply_calls, 0U);
  uart_a.rx_log.clear();

  // 新会话下远端从 seq=0 发包：主机必须完整接收而非丢弃为 rx_duplicates
  const Bytes fresh = Pattern(32, 0x61);
  uart_b.PushTx(fresh);
  PumpBoth(p.a, p.b, 80'000U);
  CHECK(uart_a.rx_log == fresh);
  CHECK_EQ(p.a.UartStats().rx_duplicates, 0U);
}

// 回归测试 [R3-P2]：peer_lost_ 为 true 期间 Serve() 不得接受未确认的 UART 包，也不得清除
// peer_lost_ 恢复 UartUseRemote()。
TEST(radio_link_peer_lost_ignores_unconfirmed_uart_packets)
{
  Pair p(true);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  p.a.SetUartPort(&uart_a);
  p.b.SetUartPort(&uart_b);

  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(p.exec_a.Usb(connect) == Expected(connect));
  p.a.SetUartActive(true);
  (void)p.a.Service();
  CHECK(p.a.UartUseRemote());

  // 丢包越过一次 1 s 心跳：session_wireless_ 保持 HOST，但 peer_lost_ 置位
  p.air.lose = [](const Flight&) { return true; };
  PumpBoth(p.a, p.b, 1'200'000U);
  CHECK(p.a.CurrentRole() == Role::HOST);
  CHECK(!p.a.UartUseRemote());

  // 失联期间从对端空口注入 kUartData 与 kUartConfig：必须丢弃，不得写入/改参/清除
  // peer_lost_
  p.air.lose = nullptr;
  auto inject_raw = [&](const uint8_t* frame, uint8_t len)
  {
    while (p.radio_b.Send(frame, len) == LibXR::ErrorCode::BUSY)
    {
    }
    while (p.radio_b.Sending())
    {
    }
  };
  uint8_t raw[32] = {};
  const uint8_t dummy[3] = {0xAA, 0xBB, 0xCC};
  const uint16_t dn =
      BuildUartData(0U, 0U, 512U, kUartFlagReset, dummy, sizeof(dummy), raw, sizeof(raw));
  inject_raw(raw, static_cast<uint8_t>(dn));
  UartConfigPacket cfg{};
  cfg.cfg_seq = 1U;
  cfg.baud = 9600U;
  inject_raw(raw, BuildUartConfig(cfg, raw, sizeof(raw)));
  uart_a.PushTx({0x55U, 0x66U});
  (void)p.a.Service();

  CHECK(!p.a.UartUseRemote());
  CHECK(uart_a.rx_log.empty());
  CHECK_EQ(uart_a.apply_calls, 0U);
  CHECK_EQ(p.a.UartStats().tx_packets, 0U);

  // Receive() 返回负值（坏包）时 Serve() 必须立即退出收包循环，不能阻塞 / Serve()
  // must break cleanly when Receive() returns negative (bad packet).
  struct PersistentBadRadio
  {
    static LibXR::ErrorCode Start(const LinkParams&) { return LibXR::ErrorCode::OK; }
    static uint16_t MaxPayload() { return 255U; }
    LibXR::ErrorCode Send(const uint8_t* data, uint16_t len)
    {
      if (len >= kHeader + kPingPayload && data[0] == kPing)
      {
        pong_len = BuildPing(
            kPong, data[1],
            static_cast<uint16_t>(data[kHeader] | (data[kHeader + 1] << 8U)), pong_pkt);
        pong_queued = true;
      }
      else if (len >= kHeader + kChannelPayload && data[0] == kChannel)
      {
        pong_len =
            BuildChannel(kChannelAck, data[1],
                         static_cast<uint16_t>(data[kHeader] | (data[kHeader + 1] << 8U)),
                         data[kHeader + 2], pong_pkt);
        pong_queued = true;
      }
      return LibXR::ErrorCode::OK;
    }
    static bool Sending() { return false; }
    static void Poll() {}
    int Receive(uint8_t* out)
    {
      ++rx_calls;
      if (pong_queued)
      {
        pong_queued = false;
        std::memcpy(out, pong_pkt, pong_len);
        return pong_len;
      }
      return -1;
    }
    static LibXR::ErrorCode Tune(uint32_t) { return LibXR::ErrorCode::OK; }
    static int16_t RssiInstant() { return -200; }
    static void PrepareSend() {}
    static uint32_t TxPackets() { return 0U; }
    static uint32_t TxErrors() { return 0U; }
    static uint32_t RxPackets() { return 0U; }
    static uint32_t RxErrors() { return 0U; }
    static uint32_t Rearms() { return 0U; }
    static uint32_t Restarts() { return 0U; }
    uint32_t rx_calls = 0U;
    bool pong_queued = false;
    uint8_t pong_pkt[16] = {};
    uint8_t pong_len = 0U;
  } bad_radio;
  RadioPort<PersistentBadRadio> bad_port(bad_radio);
  bad_port.SetRunning(true);
  Settings s{};
  s.paired = 1U;
  s.channel_lock = 10U;
  HostLink<PersistentBadRadio, 1> bad_host(bad_port, s);
  FakeUartPort bad_uart;
  RadioUartChannel bad_ch;
  bad_ch.SetPort(&bad_uart);
  bad_host.SetUartChannel(&bad_ch);
  CHECK(bad_host.ReachPeer());
  bad_radio.rx_calls = 0U;
  bad_host.Serve(NowUs());
  CHECK_EQ(bad_radio.rx_calls, 1U);
}

// 回归测试 [R4-P2]：HostLink::Exchange() 与 PollPipeline() 在 peer_lost_ 为 true 期间
// 仍消费空口包但必须忽略 UART 包且禁止 UART 发送。
TEST(radio_host_exchange_and_pipeline_peer_lost_ignore_uart)
{
  auto make_uid_pair = [](uint8_t* a, uint8_t* b)
  {
    std::memcpy(a, kUidA, kUidSize);
    std::memcpy(b, kUidB, kUidSize);
  };
  auto send_raw_uart = [](RadioPort<FakeRadio>& tx_port, uint8_t target_ch)
  {
    tx_port.TuneTo(target_ch);
    auto push = [&](const uint8_t* frame, uint8_t len)
    {
      while (tx_port.Radio().Send(frame, len) == LibXR::ErrorCode::BUSY)
      {
      }
      while (tx_port.Radio().Sending())
      {
      }
    };
    uint8_t raw[32] = {};
    const uint8_t dummy[3] = {0xAA, 0xBB, 0xCC};
    const uint16_t dn = BuildUartData(0U, 0U, 512U, kUartFlagReset, dummy, sizeof(dummy),
                                      raw, sizeof(raw));
    push(raw, static_cast<uint8_t>(dn));
    UartConfigPacket cfg{};
    cfg.cfg_seq = 1U;
    cfg.baud = 9600U;
    push(raw, BuildUartConfig(cfg, raw, sizeof(raw)));
  };

  // 1) Exchange() (WindowSize = 1)
  {
    VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
    Air air;
    FakeRadio ra(air);
    FakeRadio rb(air);
    FakeExec exec_b;
    RadioPort<FakeRadio> pa(ra);
    RadioPort<FakeRadio> pb(rb);
    uint8_t uid_a[kUidSize]{};
    uint8_t uid_b[kUidSize]{};
    make_uid_pair(uid_a, uid_b);
    Settings s{};
    s.paired = 1;
    s.link_id = LinkId(uid_a, uid_b);
    s.rate = Rate::kHigh;
    const Identity id = PairIdentity(s.link_id);
    pa.Start(s.rate, id);
    pb.Start(s.rate, id);
    pa.SetRunning(true);
    pb.SetRunning(true);

    HostLink<FakeRadio, 1> host(pa, s);
    exec_b.SetForwarder(
        +[](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
            uint16_t&) -> bool { return false; },
        nullptr);
    RemoteLink<FakeRadio, FakeExec, 1> remote(pb, exec_b, +[](void*) {}, nullptr);
    FakeUartPort uart_a;
    RadioUartChannel ch_a;
    ch_a.SetPort(&uart_a);
    host.SetUartChannel(&ch_a);

    bool injected = false;
    bool inject_armed = false;
    ra.on_poll = [&]()
    {
      if (!inject_armed)
      {
        remote.Serve();
        return;
      }
      if (!injected && host.PeerLost())
      {
        injected = true;
        send_raw_uart(pb, pa.Channel());
      }
    };

    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t resp[64] = {};
    uint16_t out = 0U;
    CHECK(host.Forward(connect.data(), static_cast<uint16_t>(connect.size()), resp,
                       sizeof(resp), out, false));

    // 使 a 发往 b 的包全丢，触发 Exchange() 内部 Reselect/Rendezvous 失败并置 peer_lost_
    inject_armed = true;
    air.lose = [&](const Flight& f) { return f.from == &ra; };
    const auto cmd = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(!host.Forward(cmd.data(), static_cast<uint16_t>(cmd.size()), resp, sizeof(resp),
                        out, false));
    CHECK(injected);
    CHECK(host.PeerLost());
    CHECK(uart_a.rx_log.empty());
    CHECK_EQ(uart_a.apply_calls, 0U);
  }

  // 2) PollPipeline() (WindowSize = 4)
  {
    VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
    Air air;
    FakeRadio ra(air);
    FakeRadio rb(air);
    FakeExec exec_b;
    RadioPort<FakeRadio> pa(ra);
    RadioPort<FakeRadio> pb(rb);
    uint8_t uid_a[kUidSize]{};
    uint8_t uid_b[kUidSize]{};
    make_uid_pair(uid_a, uid_b);
    Settings s{};
    s.paired = 1;
    s.link_id = LinkId(uid_a, uid_b);
    s.rate = Rate::kHigh;
    const Identity id = PairIdentity(s.link_id);
    pa.Start(s.rate, id);
    pb.Start(s.rate, id);
    pa.SetRunning(true);
    pb.SetRunning(true);

    HostLink<FakeRadio, 4> host(pa, s);
    exec_b.SetForwarder(
        +[](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
            uint16_t&) -> bool { return false; },
        nullptr);
    RemoteLink<FakeRadio, FakeExec, 4> remote(pb, exec_b, +[](void*) {}, nullptr);
    FakeUartPort uart_a;
    RadioUartChannel ch_a;
    ch_a.SetPort(&uart_a);
    host.SetUartChannel(&ch_a);

    auto submit = +[](void*, uint32_t, const uint8_t*, uint16_t) -> bool { return true; };
    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    auto pump_pair = [&](uint32_t limit_iters)
    {
      for (uint32_t i = 0U; i < limit_iters; ++i)
      {
        remote.Serve();
        (void)host.PollPipeline(NowUs(), submit, nullptr);
        if (host.InFlight() == 0U)
        {
          return true;
        }
      }
      return false;
    };

    // 先正常完成 8 条流水线命令，使 dap_since_uart_ 达到 kDapPerUartQuota
    ra.on_poll = [&]() { remote.Serve(); };
    CHECK(host.EnqueueAsync(connect.data(), static_cast<uint16_t>(connect.size()), 1U,
                            submit, nullptr));
    CHECK(pump_pair(2000U));
    ra.on_poll = nullptr;
    const auto cmd = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    for (int i = 0; i < 8; ++i)
    {
      CHECK(host.EnqueueAsync(cmd.data(), static_cast<uint16_t>(cmd.size()),
                              static_cast<uint32_t>(i + 2), submit, nullptr));
      CHECK(pump_pair(2000U));
    }

    // 丢掉 a 的发射直到 PollPipeline() Step C 超时把 peer_lost_ 置位（槽位留在 DONE）
    air.lose = [&](const Flight& f) { return f.from == &ra; };
    CHECK(host.EnqueueAsync(cmd.data(), static_cast<uint16_t>(cmd.size()), 10U, submit,
                            nullptr));
    for (uint32_t i = 0U; i < 20000U && !host.PeerLost(); ++i)
    {
      VirtualClock::Advance(1000U);
      (void)host.PollPipeline(NowUs(), submit, nullptr);
    }
    CHECK(host.PeerLost());
    CHECK(host.InFlight() > 0U);

    // 仍在 PollPipeline()（尚有 DONE 槽位等待提交，且 dap_since_uart_ 已满）：注入 UART
    // 包与本地 TX
    send_raw_uart(pb, pa.Channel());
    VirtualClock::Advance(300U);
    uart_a.PushTx({0x55U, 0x66U});
    (void)host.PollPipeline(NowUs(), submit, nullptr);

    CHECK(host.PeerLost());
    CHECK(uart_a.rx_log.empty());
    CHECK_EQ(uart_a.apply_calls, 0U);
    CHECK_EQ(ch_a.GetStats().tx_packets, 0U);
  }
}

TEST(radio_uart_channel_custom_cap_bounds_chunk)
{
  // 验证窄缓冲实例（如 SX1281 linkw 的 237 B）即使对端给出更大 max_payload 也绝不越界
  RadioUartChannelT<237U> ch;
  CHECK_EQ(sizeof(RadioUartChannelT<237U>) + 550U < sizeof(RadioUartChannel), true);
  FakeUartPort port;
  ch.SetPort(&port);
  CHECK_EQ(ch.PeerRxCredit(), 237U);
  CHECK_EQ(ch.EffectiveMaxChunk(1032U), 237U);
  port.PushTx(Pattern(400U, 0x3AU));
  uint32_t now = 1'000'000U;
  CHECK(ch.PollTx(now, 1032U));
  CHECK_EQ(ch.StagedBytes(), 237U);
  uint8_t out[1032] = {};
  const uint16_t plen = ch.BuildNextTx(now, 1032U, out, sizeof(out));
  CHECK_EQ(plen, static_cast<uint16_t>(6U + 8U + 237U));
  UartDataPacket dp{};
  CHECK(ParseUartData(out, plen, dp));
  CHECK_EQ(dp.data_len, 237U);
  CHECK_EQ(dp.rx_credit, port.rx_cap);
}

TEST(radio_uart_channel_ignores_stale_future_ack_beyond_expected)
{
  RadioUartChannel ch;
  FakeUartPort port;
  ch.SetPort(&port);
  port.PushTx({0x11U, 0x22U, 0x33U});
  uint32_t now = 1'000'000U;
  CHECK(ch.PollTx(now, 255U));
  now += 2'500U;
  uint8_t out[255] = {};
  const uint16_t plen = ch.BuildNextTx(now, 255U, out, sizeof(out));
  CHECK(plen > 0U);
  UartDataPacket dp{};
  CHECK(ParseUartData(out, plen, dp));
  CHECK_EQ(dp.seq, 0U);

  // Simulate host from prior session still at rx_expected_seq=8 echoing ACK 8 -> must
  // NOT falsely confirm seq 0 (expected_ack=1) and drop its bytes!
  uint8_t stale_ack[32] = {};
  const uint8_t alen =
      BuildUartAck(8U, 1024U, kUartFlagAckValid, stale_ack, sizeof(stale_ack));
  CHECK(ch.OnPacket(stale_ack, alen, now + 100U));
  CHECK(ch.HasInFlight());
  CHECK_EQ(ch.GetStats().tx_drop, 0U);

  // Exact ack == 1 confirms seq 0 cleanly.
  const uint8_t ok_ack_len =
      BuildUartAck(1U, 1024U, kUartFlagAckValid, stale_ack, sizeof(stale_ack));
  CHECK(ch.OnPacket(stale_ack, ok_ack_len, now + 200U));
  CHECK(!ch.HasInFlight());
}

TEST(radio_link_remote_reboot_synchronously_resets_uart_without_dropping_new_data)
{
  CsmaBus bus;
  FakeCsmaRadio radio_a(bus);
  FakeCsmaRadio radio_b(bus);
  radio_a.SetPeer(&radio_b);
  radio_b.SetPeer(&radio_a);
  FakeExec exec_a;
  FakeExec exec_b;
  FakeStore store_a;
  FakeStore store_b;
  uint8_t uid_a[kUidSize];
  uint8_t uid_b[kUidSize];
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);

  using Link = RadioLink<FakeCsmaRadio, FakeExec, 4>;
  Link a(radio_a, exec_a, store_a, uid_a);
  auto b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);

  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Settings s{};
  s.paired = 1;
  s.link_id = LinkId(uid_a, uid_b);
  s.rate = Rate::kHigh;
  s.channel_lock = 0U;
  a.Begin(s, false);
  b->Begin(s, false);

  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_a.rx_cap = 8192U;
  uart_b.rx_cap = 8192U;
  a.SetUartPort(&uart_a);
  b->SetUartPort(&uart_b);
  radio_a.on_poll = [&]
  {
    VirtualClock::Advance(50U);
    if (b)
    {
      (void)b->Service();
    }
  };
  radio_b.on_poll = [&] { VirtualClock::Advance(50U); };
  auto pump_us = [&](uint32_t us)
  {
    for (uint32_t elapsed = 0U; elapsed < us; elapsed += 200U)
    {
      VirtualClock::Advance(200U);
      (void)a.Service();
      (void)b->Service();
    }
  };

  a.SetUartActive(true);
  (void)a.Service();
  CHECK(a.UartUseRemote());
  CHECK(b->RemoteActive());

  // Advance TX/RX seq >= 8 on both probes by exchanging distinct UART bursts.
  Bytes expected_b;
  Bytes expected_a;
  for (int i = 0; i < 10; ++i)
  {
    const Bytes chunk_ab = Pattern(24, static_cast<uint8_t>(0x10 + i));
    const Bytes chunk_ba = Pattern(24, static_cast<uint8_t>(0x80 + i));
    expected_b.insert(expected_b.end(), chunk_ab.begin(), chunk_ab.end());
    expected_a.insert(expected_a.end(), chunk_ba.begin(), chunk_ba.end());
    uart_a.PushTx(chunk_ab);
    uart_b.PushTx(chunk_ba);
    pump_us(40'000U);
  }
  CHECK(uart_b.rx_log == expected_b);
  CHECK(uart_a.rx_log == expected_a);

  // Reboot remote probe B (cold reset to F, zero session & seq=0) while A retains its
  // active UART session.
  b.reset();
  b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);
  b->Begin(s, false);
  b->SetUartPort(&uart_b);

  // Trigger A's 1 s RENEW_ONLY heartbeat -> B replies PONG(0) -> A rotates session,
  // resets local UART channel, re-handshakes on F, and resets B via new session id.
  pump_us(1'200'000U);
  CHECK(a.UartUseRemote());
  CHECK(b->RemoteActive());

  // Send new bidirectional data from seq=0 after reboot: zero silent drops on either
  // side!
  const Bytes post_ab = Pattern(160, 0x5A);
  const Bytes post_ba = Pattern(160, 0xC3);
  expected_b.insert(expected_b.end(), post_ab.begin(), post_ab.end());
  expected_a.insert(expected_a.end(), post_ba.begin(), post_ba.end());
  uart_a.PushTx(post_ab);
  uart_b.PushTx(post_ba);
  pump_us(200'000U);

  CHECK(uart_b.rx_log == expected_b);
  CHECK(uart_a.rx_log == expected_a);
  CHECK_EQ(a.UartStats().tx_drop, 0U);
  CHECK_EQ(b->UartStats().tx_drop, 0U);
}

TEST(radio_host_falls_back_to_legacy_2byte_ping_and_confirmed_renew_survives_blackout)
{
  // 1. New HostLink + Legacy Remote that strictly rejects 3-byte PING packets:
  //    First heartbeat probe times out on 3-byte PING, falls back once to 2-byte PING,
  //    locks LEGACY for the session, and keeps heartbeat & DAP forwarding healthy.
  {
    Pair p(true);
    p.air.lose = [](const Flight& f)
    { return f.data.size() > kHeader + kPingPayload && f.data[0] == kPing; };
    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(p.exec_a.Usb(connect) == Expected(connect));
    CHECK(p.a.CurrentRole() == Role::HOST);

    PumpBoth(p.a, p.b, 2'500'000U);  // spans multiple 1 s heartbeats
    const auto cmd = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(p.exec_a.Usb(cmd) == Expected(cmd));
    const auto disc = Command(Byte(DapCmd::DISCONNECT), 1);
    CHECK(p.exec_a.Usb(disc) == Expected(disc));
  }

  // 2. Once UART traffic confirms a new remote, an RF blackout followed by remote reboot
  //    must NOT downgrade to legacy 2-byte PING; it must still detect PONG(0) and
  //    synchronously reset both UART channels.
  {
    CsmaBus bus;
    FakeCsmaRadio radio_a(bus);
    FakeCsmaRadio radio_b(bus);
    radio_a.SetPeer(&radio_b);
    radio_b.SetPeer(&radio_a);
    FakeExec exec_a;
    FakeExec exec_b;
    FakeStore store_a;
    FakeStore store_b;
    uint8_t uid_a[kUidSize];
    uint8_t uid_b[kUidSize];
    std::memcpy(uid_a, kUidA, kUidSize);
    std::memcpy(uid_b, kUidB, kUidSize);

    using Link = RadioLink<FakeCsmaRadio, FakeExec, 4>;
    Link a(radio_a, exec_a, store_a, uid_a);
    auto b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);

    VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
    Settings s{};
    s.paired = 1;
    s.link_id = LinkId(uid_a, uid_b);
    s.rate = Rate::kHigh;
    s.channel_lock = static_cast<uint8_t>(kControlChannel + 1U);
    a.Begin(s, false);
    b->Begin(s, false);

    FakeUartPort uart_a;
    FakeUartPort uart_b;
    uart_a.rx_cap = 8192U;
    uart_b.rx_cap = 8192U;
    a.SetUartPort(&uart_a);
    b->SetUartPort(&uart_b);
    bool blackout = false;
    radio_a.on_poll = [&]
    {
      VirtualClock::Advance(50U);
      if (b && !blackout)
      {
        (void)b->Service();
      }
    };
    radio_b.on_poll = [&] { VirtualClock::Advance(50U); };
    auto pump_us = [&](uint32_t us)
    {
      for (uint32_t elapsed = 0U; elapsed < us; elapsed += 200U)
      {
        VirtualClock::Advance(200U);
        (void)a.Service();
        if (!blackout)
        {
          (void)b->Service();
        }
      }
    };

    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(exec_a.Usb(connect) == Expected(connect));
    a.SetUartActive(true);
    (void)a.Service();

    // Confirmed UART packet exchange -> locks RenewSupport::SUPPORTED.
    const Bytes init_ab = Pattern(32, 0x12);
    uart_a.PushTx(init_ab);
    pump_us(60'000U);
    CHECK(uart_b.rx_log == init_ab);

    // Simulate RF blackout + missed heartbeat (session_wireless_ keeps Host session),
    // then reboot B while blackout ends.
    blackout = true;
    pump_us(1'200'000U);
    blackout = false;
    b.reset();
    b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);
    b->Begin(s, false);
    b->SetUartPort(&uart_b);

    // Next DAP command runs ReachPeer() -> must send RENEW_ONLY (never fallback), detect
    // PONG(0), rebuild session & reset UART, and deliver post-reboot bytes cleanly.
    const auto cmd = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(exec_a.Usb(cmd) == Expected(cmd));
    const Bytes post_ba = Pattern(64, 0x99);
    uart_b.PushTx(post_ba);
    pump_us(120'000U);
    CHECK(uart_a.rx_log == post_ba);
  }
}

TEST(radio_legacy_remote_keeps_local_uart_and_uart_rx_upgrades_legacy_renew)
{
  // 1. Legacy remote (ignores 3-byte PING and Kind 9..12 UART packets):
  //    UartUseRemote() must stay false even when SetUartActive(true) is set, keeping
  //    local UART and dropping zero TX bytes, while DAP forwarding works cleanly.
  {
    Pair p(true);
    FakeUartPort uart_a;
    p.a.SetUartPort(&uart_a);
    // Do NOT attach UART port on b (or drop all Kind 9..12 + 3-byte PING packets).
    p.air.lose = [](const Flight& f)
    {
      return !f.data.empty() &&
             (IsUartPacket(f.data[0]) ||
              (f.data[0] == kPing && f.data.size() > kHeader + kPingPayload));
    };

    p.a.SetUartActive(true);
    uart_a.PushTx({0xAAU, 0xBBU});
    (void)p.a.Service();
    CHECK(!p.a.UartUseRemote());
    CHECK_EQ(p.a.UartStats().tx_packets, 0U);
    CHECK_EQ(p.a.UartStats().tx_drop, 0U);

    // Even during an active DAP session against a legacy remote, UartUseRemote() stays
    // false while DAP commands and heartbeats continue cleanly.
    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(p.exec_a.Usb(connect) == Expected(connect));
    PumpBoth(p.a, p.b, 1'500'000U);
    CHECK(!p.a.UartUseRemote());
    const auto clk = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(p.exec_a.Usb(clk) == Expected(clk));
    CHECK_EQ(p.a.UartStats().tx_packets, 0U);
  }

  // 2. If a single 3-byte RENEW_ONLY probe was lost on the air so heartbeat fell back
  //    to LEGACY, a subsequent valid UART packet must upgrade LEGACY -> SUPPORTED so a
  //    later remote reboot is still caught by PONG(0) without dropping seq=0 UART data.
  {
    CsmaBus bus;
    FakeCsmaRadio radio_a(bus);
    FakeCsmaRadio radio_b(bus);
    radio_a.SetPeer(&radio_b);
    radio_b.SetPeer(&radio_a);
    FakeExec exec_a;
    FakeExec exec_b;
    FakeStore store_a;
    FakeStore store_b;
    uint8_t uid_a[kUidSize];
    uint8_t uid_b[kUidSize];
    std::memcpy(uid_a, kUidA, kUidSize);
    std::memcpy(uid_b, kUidB, kUidSize);

    using Link = RadioLink<FakeCsmaRadio, FakeExec, 4>;
    Link a(radio_a, exec_a, store_a, uid_a);
    auto b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);

    VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
    Settings s{};
    s.paired = 1;
    s.link_id = LinkId(uid_a, uid_b);
    s.rate = Rate::kHigh;
    s.channel_lock = static_cast<uint8_t>(kControlChannel + 1U);
    a.Begin(s, false);
    b->Begin(s, false);

    FakeUartPort uart_a;
    FakeUartPort uart_b;
    a.SetUartPort(&uart_a);
    b->SetUartPort(&uart_b);
    bool drop_3byte_ping = false;
    radio_a.on_poll = [&]
    {
      VirtualClock::Advance(50U);
      if (drop_3byte_ping)
      {
        bus.in_air.erase(std::remove_if(bus.in_air.begin(), bus.in_air.end(),
                                        [](const CsmaBus::Frame& f)
                                        {
                                          return !f.data.empty() && f.data[0] == kPing &&
                                                 f.data.size() > kHeader + kPingPayload;
                                        }),
                         bus.in_air.end());
      }
      if (b)
      {
        (void)b->Service();
      }
    };
    radio_b.on_poll = [&] { VirtualClock::Advance(50U); };
    auto pump_us = [&](uint32_t us)
    {
      for (uint32_t elapsed = 0U; elapsed < us; elapsed += 200U)
      {
        VirtualClock::Advance(200U);
        (void)a.Service();
        (void)b->Service();
      }
    };

    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(exec_a.Usb(connect) == Expected(connect));

    // Drop the 1 s 3-byte PING heartbeat -> Host falls back to 2-byte PING (LEGACY).
    drop_3byte_ping = true;
    pump_us(1'200'000U);
    drop_3byte_ping = false;

    // Now activate UART and exchange data >= 8 packets -> upgrades LEGACY -> SUPPORTED.
    a.SetUartActive(true);
    (void)a.Service();
    CHECK(a.UartUseRemote());
    Bytes exp_b;
    for (int i = 0; i < 10; ++i)
    {
      const Bytes chunk = Pattern(16, static_cast<uint8_t>(0x30 + i));
      exp_b.insert(exp_b.end(), chunk.begin(), chunk.end());
      uart_a.PushTx(chunk);
      pump_us(30'000U);
    }
    CHECK(uart_b.rx_log == exp_b);

    // Reboot B: Host is SUPPORTED (not stuck in LEGACY), detects PONG(0), resets UART.
    b.reset();
    b = std::make_unique<Link>(radio_b, exec_b, store_b, uid_b);
    b->Begin(s, false);
    b->SetUartPort(&uart_b);
    pump_us(1'200'000U);
    CHECK(a.UartUseRemote());

    const Bytes after = Pattern(48, 0xE1);
    exp_b.insert(exp_b.end(), after.begin(), after.end());
    uart_a.PushTx(after);
    pump_us(100'000U);
    CHECK(uart_b.rx_log == exp_b);
  }
}

TEST(radio_host_fails_unknown_outcome_commands_on_peer_reset)
{
  // 1. Synchronous Exchange(): if remote executed DAP_ResetTarget, answer was lost, and
  //    remote rebooted before host deaf-check, host detects PEER_RESET, rebuilds session,
  //    and FAILS the request instead of re-executing DAP_ResetTarget in the new session.
  {
    Pair p(true);
    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(p.exec_a.Usb(connect) == Expected(connect));
    const uint32_t exec_before = p.exec_b.executed;

    const auto rst = Command(Byte(DapCmd::RESET_TARGET), 1);
    bool dropped_and_rebooted = false;
    p.air.lose = [&](const Flight& f)
    {
      if (!f.data.empty() && f.data[0] == kAnswer && f.from == &p.radio_b)
      {
        if (!dropped_and_rebooted)
        {
          dropped_and_rebooted = true;
          p.a.CurrentRole();  // no-op anchor
        }
        return true;
      }
      return false;
    };
    // Simulate remote rebooting right after executing rst once and losing its answer:
    p.radio_a.on_poll = [&]
    {
      (void)p.b.Service();
      if (dropped_and_rebooted)
      {
        dropped_and_rebooted = false;
        Settings reboot_s{};
        reboot_s.paired = 1;
        reboot_s.link_id = LinkId(p.uid_a, p.uid_b);
        reboot_s.rate = Rate::kHigh;
        p.b.Begin(reboot_s, false);  // clears RemoteLease + AnswerCache cleanly
      }
    };
    const Bytes rst_resp = p.exec_a.Usb(rst);
    CHECK_EQ(rst_resp.size(), 2U);
    CHECK_EQ(rst_resp[0], Byte(DapCmd::RESET_TARGET));
    CHECK_EQ(rst_resp[1], Byte(DapStatus::ERROR));
    CHECK_EQ(p.exec_b.executed, exec_before + 1U);  // NOT re-executed after reboot!

    // New session works cleanly for subsequent commands.
    p.air.lose = nullptr;
    const auto clk = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(p.exec_a.Usb(clk) == Expected(clk));
  }

  // 2. Pipelined PollPipeline(): preserve already DONE replies in-order while failing
  //    already-sent in-flight commands whose outcome became unknown on PEER_RESET.
  {
    VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
    uint8_t uid_a[kUidSize]{};
    uint8_t uid_b[kUidSize]{};
    std::memcpy(uid_a, kUidA, kUidSize);
    std::memcpy(uid_b, kUidB, kUidSize);
    Settings s{};
    s.paired = 1;
    s.link_id = LinkId(uid_a, uid_b);
    s.rate = Rate::kHigh;
    s.channel_lock = static_cast<uint8_t>(kControlChannel + 1U);

    Air air;
    FakeRadio ra(air);
    FakeRadio rb(air);
    RadioPort<FakeRadio> pa(ra);
    RadioPort<FakeRadio> pb(rb);
    const Identity id = PairIdentity(s.link_id);
    pa.Start(s.rate, id);
    pb.Start(s.rate, id);
    pa.SetRunning(true);
    pb.SetRunning(true);

    HostLink<FakeRadio, 4> host(pa, s);
    FakeExec exec_b;
    exec_b.SetForwarder(
        +[](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
            uint16_t&) -> bool { return false; },
        nullptr);
    RemoteLink<FakeRadio, FakeExec, 4> remote(pb, exec_b, +[](void*) {}, nullptr);
    ra.on_poll = [&]() { remote.Serve(); };

    struct Rec
    {
      uint32_t epoch;
      Bytes resp;
    };
    std::vector<Rec> delivered;
    bool block_submit = false;
    auto submit =
        +[](void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len) -> bool
    {
      auto* self = static_cast<std::pair<bool*, std::vector<Rec>*>*>(ctx);
      if (*self->first)
      {
        return false;
      }
      self->second->push_back({epoch, Bytes(resp, resp + len)});
      return true;
    };
    std::pair<bool*, std::vector<Rec>*> sub_ctx{&block_submit, &delivered};

    const auto connect = Command(Byte(DapCmd::CONNECT), 2);
    CHECK(host.EnqueueAsync(connect.data(), static_cast<uint16_t>(connect.size()), 1U,
                            submit, &sub_ctx));
    for (int i = 0; i < 2000 && host.InFlight() > 0U; ++i)
    {
      remote.Serve();
      (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
    }
    CHECK_EQ(delivered.size(), 1U);
    delivered.clear();

    // Enqueue cmd1 (RESET_TARGET) and cmd2 (SWJ_CLOCK); drop ONLY cmd1's kAnswer so
    // cmd1 remains IN_FLIGHT at pipe_head_ while cmd2 completes and enters DONE behind
    // it, keeping cmd2 buffered until Step B runs.
    const auto cmd1 = Command(Byte(DapCmd::RESET_TARGET), 1);
    const auto cmd2 = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    const uint32_t exec_before_rst = exec_b.executed;
    bool has_cmd1_seq = false;
    uint8_t cmd1_seq = 0U;
    air.lose = [&](const Flight& f)
    {
      if (!has_cmd1_seq && f.from == &ra && f.data.size() >= 2U && f.data[0] == kCommand)
      {
        cmd1_seq = f.data[1];
        has_cmd1_seq = true;
      }
      return f.from == &rb && f.data.size() >= 2U && f.data[0] == kAnswer &&
             has_cmd1_seq && f.data[1] == cmd1_seq;
    };
    CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 2U, submit,
                            &sub_ctx));
    for (int i = 0; i < 400 && exec_b.executed < exec_before_rst + 1U; ++i)
    {
      remote.Serve();
      (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(exec_b.executed, exec_before_rst + 1U);
    CHECK(host.EnqueueAsync(cmd2.data(), static_cast<uint16_t>(cmd2.size()), 3U, submit,
                            &sub_ctx));
    for (int i = 0; i < 1000 && exec_b.executed < exec_before_rst + 2U; ++i)
    {
      remote.Serve();
      (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(exec_b.executed, exec_before_rst + 2U);
    // Pump briefly so cmd2's kAnswer finishes arriving (slots_[1] = DONE) while cmd1 is
    // still IN_FLIGHT blocking FIFO delivery.
    for (int i = 0; i < 20; ++i)
    {
      remote.Serve();
      (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
      VirtualClock::Advance(200U);
    }
    CHECK_EQ(delivered.size(), 0U);
    CHECK_EQ(host.InFlight(), 2U);

    // Reboot remote while cmd1 is still IN_FLIGHT and cmd2 is DONE behind it.
    remote.Reset();
    air.lose = nullptr;

    // Advance to Step C deaf-check -> Host detects PEER_RESET, fails cmd1, preserves
    // cmd2's already-DONE reply across the rebuild, and delivers [Fail(cmd1), cmd2]
    // in strict FIFO order without re-executing either command!
    for (int i = 0; i < 4000 && delivered.size() < 2U; ++i)
    {
      remote.Serve();
      (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(delivered.size(), 2U);
    CHECK_EQ(delivered[0].epoch, 2U);
    CHECK_EQ(delivered[0].resp[0], Byte(DapCmd::RESET_TARGET));
    CHECK_EQ(delivered[0].resp[1], Byte(DapStatus::ERROR));
    CHECK_EQ(delivered[1].epoch, 3U);
    CHECK(delivered[1].resp == Expected(cmd2));
    CHECK_EQ(exec_b.executed, exec_before_rst + 2U);
  }
}

TEST(radio_host_legacy_recovery_never_replays_unknown_outcome_commands)
{
  Pair p(true);
  auto drop_renew_ping = [](const Flight& f, FakeRadio* from)
  {
    return f.from == from && f.data.size() >= kHeader + kPingWithFlagsPayload &&
           f.data[0] == kPing &&
           (f.data[kHeader + kPingPayload] & kPingFlagRenewOnly) != 0U;
  };
  p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };

  CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
        Expected(Command(Byte(DapCmd::CONNECT), 2)));
  // Trigger idle H2 heartbeat -> RENEW_ONLY fails against legacy peer -> Host falls back
  // to 2-byte PING and locks LEGACY.
  VirtualClock::Advance(kHeartbeatUs + 10'000U);
  CHECK(p.a.Service());

  const auto rst = Command(Byte(DapCmd::RESET_TARGET), 1);
  const uint32_t exec_before = p.exec_b.executed;
  bool dropped_answer = false;
  p.air.lose = [&](const Flight& f)
  {
    if (drop_renew_ping(f, &p.radio_a))
    {
      return true;
    }
    if (f.from == &p.radio_b && !f.data.empty() && f.data[0] == kAnswer)
    {
      dropped_answer = true;
      return true;
    }
    return false;
  };
  p.radio_a.on_poll = [&]
  {
    (void)p.b.Service();
    if (dropped_answer)
    {
      dropped_answer = false;
      Settings reboot_s{};
      reboot_s.paired = 1;
      reboot_s.link_id = LinkId(p.uid_a, p.uid_b);
      reboot_s.rate = Rate::kHigh;
      p.b.Begin(reboot_s, false);
    }
  };
  const Bytes resp = p.exec_a.Usb(rst);
  CHECK_EQ(resp[0], Byte(DapCmd::RESET_TARGET));
  CHECK_EQ(resp[1], Byte(DapStatus::ERROR));
  CHECK_EQ(p.exec_b.executed, exec_before + 1U);

  p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };
  const auto clk = Command(Byte(DapCmd::SWJ_CLOCK), 4);
  CHECK(p.exec_a.Usb(clk) == Expected(clk));
}

TEST(radio_pipeline_rebuild_resets_partial_frag_and_enforces_in_order_sync_barrier)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  uint8_t uid_a[kUidSize]{};
  uint8_t uid_b[kUidSize]{};
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);
  Settings s{};
  s.paired = 1;
  s.link_id = LinkId(uid_a, uid_b);
  s.rate = Rate::kHigh;
  s.channel_lock = 0U;

  Air air;
  FakeRadio ra(air);
  FakeRadio rb(air);
  RadioPort<FakeRadio> pa(ra);
  RadioPort<FakeRadio> pb(rb);
  const Identity id = PairIdentity(s.link_id);
  pa.Start(s.rate, id);
  pb.Start(s.rate, id);
  pa.SetRunning(true);
  pb.SetRunning(true);

  HostLink<FakeRadio, 4> host(pa, s);
  FakeExec exec_b;
  std::vector<uint8_t> exec_order;
  struct ExecHookCtx
  {
    std::vector<uint8_t>* order;
  } hook_ctx{&exec_order};
  exec_b.SetForwarder(
      +[](void* ctx, Transport, const uint8_t* req, uint16_t, uint8_t*, uint16_t,
          uint16_t&) -> bool
      {
        static_cast<ExecHookCtx*>(ctx)->order->push_back(req[0]);
        return false;
      },
      &hook_ctx);
  RemoteLink<FakeRadio, FakeExec, 4> remote(pb, exec_b, +[](void*) {}, nullptr);
  ra.on_poll = [&]() { remote.Serve(); };

  struct Rec
  {
    uint32_t epoch;
    Bytes resp;
  };
  std::vector<Rec> delivered;
  auto submit = +[](void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len) -> bool
  {
    static_cast<std::vector<Rec>*>(ctx)->push_back({epoch, Bytes(resp, resp + len)});
    return true;
  };

  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(host.EnqueueAsync(connect.data(), static_cast<uint16_t>(connect.size()), 1U,
                          submit, &delivered));
  for (int i = 0; i < 2000 && host.InFlight() > 0U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &delivered);
  }
  CHECK_EQ(delivered.size(), 1U);
  delivered.clear();
  exec_order.clear();

  // cmd1 (RESET_TARGET) executes once; its answer is dropped. Before deaf reset fires,
  // enqueue multi-fragment cmd2 (TRANSFER_BLOCK) and single-fragment cmd3 (SWJ_CLOCK),
  // advance JUST ONE TX step so cmd2 sends fragment 0 (tx_frag == 1, sends == 0),
  // then reboot Remote and trigger deaf-reset rebuild!
  auto cmd1 = Command(Byte(DapCmd::SWJ_SEQUENCE), 4);
  auto cmd2 = Command(Byte(DapCmd::TRANSFER_BLOCK), pa.Fragment() * 2U + 10U);
  cmd2[2] = 0U;
  cmd2[3] = 0U;
  const auto cmd3 = Command(Byte(DapCmd::SWJ_CLOCK), 4);
  CHECK(cmd2.size() > pa.Fragment() * 2U);

  air.lose = [&](const Flight& f)
  { return f.from == &rb && !f.data.empty() && f.data[0] == kAnswer; };
  const uint32_t sent_before_cmd1 = ra.sent;
  CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 2U, submit,
                          &delivered));
  // Wait until cmd1 executes once and reaches >= kDeafSends (3) TX attempts without
  // crossing kDeafUs yet (~30 ms < 60 ms).
  for (int i = 0; i < 400 && ra.sent < sent_before_cmd1 + 3U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &delivered);
    VirtualClock::Advance(500U);
  }
  CHECK_EQ(ra.sent >= sent_before_cmd1 + 3U, true);
  CHECK_EQ(exec_order.size(), 1U);
  if (!exec_order.empty())
  {
    CHECK_EQ(exec_order[0], Byte(DapCmd::SWJ_SEQUENCE));
  }
  pa.FinishSending();
  for (int i = 0; i < 8; ++i)
  {
    VirtualClock::Advance(200U);
    remote.Serve();
  }

  // Enqueue multi-fragment cmd2 and cmd3, transmit ONLY frag 0 of cmd2 (tx_frag = 1,
  // sends = 0), then reboot Remote and jump past wait_us + kDeafUs so the very next
  // PollPipeline hits Step C deaf-reset BEFORE Step D sends any more fragments.
  CHECK(host.EnqueueAsync(cmd2.data(), static_cast<uint16_t>(cmd2.size()), 3U, submit,
                          &delivered));
  CHECK(host.EnqueueAsync(cmd3.data(), static_cast<uint16_t>(cmd3.size()), 4U, submit,
                          &delivered));
  const uint32_t sent_before_frag0 = ra.sent;
  for (int i = 0; i < 50 && ra.sent == sent_before_frag0; ++i)
  {
    (void)host.PollPipeline(NowUs(), submit, &delivered);
    VirtualClock::Advance(200U);
  }
  CHECK_EQ(ra.sent, sent_before_frag0 + 1U);
  pa.FinishSending();
  remote.Serve();
  CHECK_EQ(exec_order.size(), 1U);
  remote.Reset();
  air.lose = nullptr;
  VirtualClock::Advance(65'000U);

  // Track exact TX/completion timing on the new session to verify pipe_sync_barrier_
  // does not put cmd3 (SWJ_CLOCK) on air until cmd2 (TRANSFER_BLOCK) is received &
  // accepted by Host (delivered.size() >= 2).
  bool cmd3_tx_before_cmd2_delivered = false;
  air.lose = [&](const Flight& f)
  {
    if (f.from == &ra && f.data.size() > kHeader && f.data[0] == kCommand &&
        f.data[kHeader] == Byte(DapCmd::SWJ_CLOCK))
    {
      if (delivered.size() < 2U)
      {
        cmd3_tx_before_cmd2_delivered = true;
      }
    }
    return false;
  };

  // Pump until rebuild fails cmd1 and executes surviving cmd2 BEFORE cmd3 in strict
  // FIFO order (cmd2 reassembles completely from frag 0, barrier holds cmd3 until
  // Host completes & delivers cmd2's answer).
  for (int i = 0; i < 4000 && delivered.size() < 3U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &delivered);
    VirtualClock::Advance(500U);
  }
  CHECK(!cmd3_tx_before_cmd2_delivered);
  CHECK_EQ(delivered.size(), 3U);
  if (delivered.size() >= 3U)
  {
    CHECK_EQ(delivered[0].resp[0], Byte(DapCmd::SWJ_SEQUENCE));
    CHECK_EQ(delivered[0].resp[1], Byte(DapStatus::ERROR));
    CHECK(delivered[1].resp == Expected(cmd2));
    CHECK(delivered[2].resp == Expected(cmd3));
  }
  CHECK_EQ(exec_order.size(), 3U);
  if (exec_order.size() >= 3U)
  {
    CHECK_EQ(exec_order[0], Byte(DapCmd::SWJ_SEQUENCE));
    CHECK_EQ(exec_order[1], Byte(DapCmd::TRANSFER_BLOCK));
    CHECK_EQ(exec_order[2], Byte(DapCmd::SWJ_CLOCK));
  }

  // Subcase B: Empty-window RebuildSession() in Serve() + PollPipeline() when
  // pipe_count_ == 0 must preserve pipe_sync_barrier_ so dropping first command of new
  // session never lets second command execute out of order; also verify long SWJ_PINS
  // followed by SWJ_CLOCK refreshes begin_us on head promotion.
  delivered.clear();
  exec_order.clear();
  remote.Reset();
  VirtualClock::Advance(kHeartbeatUs + 10'000U);
  host.Serve(NowUs());
  (void)host.PollPipeline(NowUs(), submit, &delivered);  // pipe_count_ == 0U
  uint32_t drop_seq_cmd = 0U;
  air.lose = [&](const Flight& f)
  {
    if (f.from == &ra && f.data.size() > kHeader && f.data[0] == kCommand &&
        f.data[kHeader] == Byte(DapCmd::SWJ_SEQUENCE))
    {
      return (++drop_seq_cmd <= 2U);
    }
    return false;
  };
  CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 10U, submit,
                          &delivered));
  CHECK(host.EnqueueAsync(cmd3.data(), static_cast<uint16_t>(cmd3.size()), 11U, submit,
                          &delivered));
  for (int i = 0; i < 4000 && delivered.size() < 2U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &delivered);
    VirtualClock::Advance(500U);
  }
  air.lose = nullptr;
  CHECK_EQ(exec_order.size(), 2U);
  if (exec_order.size() >= 2U)
  {
    CHECK_EQ(exec_order[0], Byte(DapCmd::SWJ_SEQUENCE));
    CHECK_EQ(exec_order[1], Byte(DapCmd::SWJ_CLOCK));
  }

  // Long SWJ_PINS (wait = 1.5s) ahead of SWJ_CLOCK: after SWJ_PINS finishes (>1s),
  // promoted SWJ_CLOCK must receive fresh begin_us and succeed cleanly.
  delivered.clear();
  exec_order.clear();
  Bytes long_pins = {Byte(DapCmd::SWJ_PINS), 0x00U, 0x00U, 0xE0U, 0x93U, 0x04U, 0x00U};
  CHECK(long_pins.size() == 7U);
  exec_b.execute_us = 0U;
  auto* exec_ptr = &exec_b;
  struct PinsHook
  {
    std::vector<uint8_t>* order;
    FakeExec* exec;
  } pins_hook{&exec_order, exec_ptr};
  exec_b.SetForwarder(
      +[](void* ctx, Transport, const uint8_t* req, uint16_t, uint8_t*, uint16_t,
          uint16_t&) -> bool
      {
        auto* h = static_cast<PinsHook*>(ctx);
        h->order->push_back(req[0]);
        if (req[0] == Byte(DapCmd::SWJ_PINS))
        {
          VirtualClock::Advance(350'000U);
        }
        return false;
      },
      &pins_hook);
  CHECK(host.EnqueueAsync(long_pins.data(), static_cast<uint16_t>(long_pins.size()), 12U,
                          submit, &delivered));
  CHECK(host.EnqueueAsync(cmd3.data(), static_cast<uint16_t>(cmd3.size()), 13U, submit,
                          &delivered));
  for (int i = 0; i < 4000 && delivered.size() < 2U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &delivered);
    VirtualClock::Advance(500U);
  }
  CHECK_EQ(delivered.size(), 2U);
  if (delivered.size() >= 2U)
  {
    CHECK(delivered[0].resp == Expected(long_pins));
    CHECK(delivered[1].resp == Expected(cmd3));
  }
}

TEST(radio_locked_channel_reselect_and_auto_switch_do_not_break_unknown_legacy_peer)
{
  // 1. Locked channel ReselectEx with UNKNOWN peer must not promote to SUPPORTED.
  {
    Pair p(true);
    {
      const uint8_t lock_req[3] = {Op::kChannel, 1U, 40U};
      uint8_t lock_resp[128]{};
      uint16_t lock_out = 0U;
      CHECK(p.a.HandleControl(lock_req, 3U, lock_resp, sizeof(lock_resp), lock_out));
      CHECK_EQ(lock_resp[1], Status::kOk);
    }
    auto drop_renew_ping = [](const Flight& f, FakeRadio* from)
    {
      return f.from == from && f.data.size() >= kHeader + kPingWithFlagsPayload &&
             f.data[0] == kPing &&
             (f.data[kHeader + kPingPayload] & kPingFlagRenewOnly) != 0U;
    };
    p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };

    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));

    // Fill RetryWindow::kWindow (200) exchanges with >10 retried commands so
    // TakeReselect() actually fires on locked channel while remaining UNKNOWN/LEGACY.
    int answer_seen = 0;
    p.air.lose = [&](const Flight& f)
    {
      if (drop_renew_ping(f, &p.radio_a))
      {
        return true;
      }
      if (f.from == &p.radio_b && !f.data.empty() && f.data[0] == kAnswer)
      {
        ++answer_seen;
        if ((answer_seen % 2) == 1 && answer_seen <= 24)
        {
          return true;
        }
      }
      return false;
    };
    for (int i = 0; i < 200; ++i)
    {
      CHECK(p.exec_a.Usb(Command(Byte(DapCmd::SWJ_CLOCK), 4)) ==
            Expected(Command(Byte(DapCmd::SWJ_CLOCK), 4)));
    }
    p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };
    // Subsequent heartbeat must still fall back to 2-byte PING cleanly instead of
    // timing out because of a false SUPPORTED lock!
    VirtualClock::Advance(kHeartbeatUs + 10'000U);
    CHECK(p.a.Service());
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::SWJ_CLOCK), 4)) ==
          Expected(Command(Byte(DapCmd::SWJ_CLOCK), 4)));
  }

  // 2. Auto channel switch in UNKNOWN state confirms legacy format cleanly and keeps
  //    both sides on the same target channel.
  {
    Pair p(true);  // unlocked channel selection
    auto drop_renew_ping = [](const Flight& f, FakeRadio* from)
    {
      return f.from == from && f.data.size() >= kHeader + kPingWithFlagsPayload &&
             f.data[0] == kPing &&
             (f.data[kHeader + kPingPayload] & kPingFlagRenewOnly) != 0U;
    };
    p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };

    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    auto read_chan = [](Link& link)
    {
      const uint8_t q = Op::kChannel;
      uint8_t buf[128]{};
      uint16_t out = 0U;
      CHECK(link.HandleControl(&q, 1U, buf, sizeof(buf), out));
      ChannelAnswer ca{};
      std::memcpy(&ca, buf, sizeof(ca));
      return ca.channel;
    };
    const uint8_t ch_before = read_chan(p.a);
    int answer_seen = 0;
    p.air.lose = [&](const Flight& f)
    {
      if (drop_renew_ping(f, &p.radio_a))
      {
        return true;
      }
      if (f.from == &p.radio_b && !f.data.empty() && f.data[0] == kAnswer)
      {
        ++answer_seen;
        if ((answer_seen % 2) == 1 && answer_seen <= 24)
        {
          return true;
        }
      }
      return false;
    };
    for (int i = 0; i < 200; ++i)
    {
      CHECK(p.exec_a.Usb(Command(Byte(DapCmd::SWJ_CLOCK), 4)) ==
            Expected(Command(Byte(DapCmd::SWJ_CLOCK), 4)));
    }
    p.air.lose = [&](const Flight& f) { return drop_renew_ping(f, &p.radio_a); };
    // Channel actually switched away from ch_before and legacy peer moved along!
    const uint8_t ch_a = read_chan(p.a);
    const uint8_t ch_b = read_chan(p.b);
    CHECK(ch_a != ch_before);
    CHECK_EQ(ch_a, ch_b);
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::SWJ_CLOCK), 4)) ==
          Expected(Command(Byte(DapCmd::SWJ_CLOCK), 4)));
  }
}

TEST(radio_pipelined_uart_probe_preserves_inflight_dap_answers)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  CsmaBus bus;
  FakeCsmaRadio radio_a(bus);
  FakeCsmaRadio radio_b(bus);
  radio_a.SetPeer(&radio_b);
  radio_b.SetPeer(&radio_a);
  FakeExec exec_a;
  FakeExec exec_b;
  FakeStore store_a;
  FakeStore store_b;
  uint8_t uid_a[kUidSize]{};
  uint8_t uid_b[kUidSize]{};
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);
  RadioLink<FakeCsmaRadio, FakeExec, 4> a(radio_a, exec_a, store_a, uid_a);
  RadioLink<FakeCsmaRadio, FakeExec, 4> b(radio_b, exec_b, store_b, uid_b);
  Settings s{};
  s.paired = 1;
  s.link_id = LinkId(uid_a, uid_b);
  s.rate = Rate::kHigh;
  a.Begin(s, false);
  b.Begin(s, false);

  FakeUartPort uart_a;
  FakeUartPort uart_b;
  a.SetUartPort(&uart_a);
  b.SetUartPort(&uart_b);

  struct UsbPipeState
  {
    std::deque<std::pair<uint32_t, Bytes>> reqs;
    std::vector<std::pair<uint32_t, Bytes>> resps;
  } pipe;
  a.SetUsbPipe(
      +[](void* ctx, uint8_t* out, uint16_t cap, uint16_t& len, uint32_t& epoch) -> bool
      {
        auto* st = static_cast<UsbPipeState*>(ctx);
        if (st->reqs.empty() || st->reqs.front().second.size() > cap)
        {
          return false;
        }
        epoch = st->reqs.front().first;
        len = static_cast<uint16_t>(st->reqs.front().second.size());
        std::memcpy(out, st->reqs.front().second.data(), len);
        st->reqs.pop_front();
        return true;
      },
      +[](void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len) -> bool
      {
        static_cast<UsbPipeState*>(ctx)->resps.push_back(
            {epoch, Bytes(resp, resp + len)});
        return true;
      },
      &pipe);

  radio_a.on_poll = [&b]
  {
    VirtualClock::Advance(50U);
    (void)b.Service();
  };
  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(exec_a.Usb(connect) == Expected(connect));
  radio_a.on_poll = nullptr;

  // Enqueue an async DAP command AND arm SetUartActive(true) while it is IN_FLIGHT;
  // Service() must schedule the UART probe through the pipeline without swallowing
  // the in-flight kAnswer!
  const auto cmd = Command(Byte(DapCmd::SWJ_CLOCK), 4);
  pipe.reqs.push_back({2U, cmd});
  a.SetUartActive(true);
  for (int i = 0; i < 800 && (!a.UartUseRemote() || pipe.resps.empty()); ++i)
  {
    (void)a.Service();
    (void)b.Service();
    VirtualClock::Advance(200U);
  }
  CHECK_EQ(pipe.resps.size(), 1U);
  if (!pipe.resps.empty())
  {
    CHECK(pipe.resps[0].second == Expected(cmd));
  }
  CHECK(a.UartUseRemote());
  CHECK(b.RemoteUartActive());
  {
    const uint8_t sreq = Op::kStats;
    uint8_t sbuf[128]{};
    uint16_t sout = 0U;
    CHECK(a.HandleControl(&sreq, 1U, sbuf, sizeof(sbuf), sout));
    StatsAnswer sa{};
    std::memcpy(&sa, sbuf, sizeof(sa));
    CHECK_EQ(sa.retries, 0U);
  }
}

TEST(radio_dap_disconnect_unconfirmed_uart_closes_host_lease_and_remote_uart_gating)
{
  // 1. Unconfirmed UART with SetUartActive(true) must NOT keep Host active after
  //    DAP_Disconnect.
  {
    Pair p(true);
    FakeUartPort uart_a;
    p.a.SetUartPort(&uart_a);
    // Remote b has NO UartPort attached -> drops all UART packets.
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    p.a.SetUartActive(true);
    for (int i = 0; i < 40; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK(!p.a.UartUseRemote());
    const auto disc = Command(Byte(DapCmd::DISCONNECT), 1);
    CHECK(p.exec_a.Usb(disc) == Expected(disc));
    CHECK_EQ(p.a.CurrentRole(), Role::REMOTE);
    const uint8_t q_req = Op::kChannel;
    uint8_t buf[128]{};
    uint16_t out = 0U;
    CHECK(p.a.HandleControl(&q_req, 1U, buf, sizeof(buf), out));
    ChannelAnswer ca{};
    std::memcpy(&ca, buf, sizeof(ca));
    CHECK_EQ(ca.channel, kControlChannel);
  }

  // 2. New Remote inside legacy host DAP lease stays RemoteUartActive() == false and
  //    does NOT emit/drop UART TX packets until Host sends a valid UART packet.
  {
    Pair p(true);
    FakeUartPort uart_a;
    FakeUartPort uart_b;
    // Host has NO UartPort initially (simulating legacy host that doesn't know UART).
    p.b.SetUartPort(&uart_b);
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    CHECK(!p.b.RemoteUartActive());

    uart_b.PushTx({'H', 'I'});  // local UART bytes waiting on remote
    for (int i = 0; i < 30; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(2'000U);
    }
    CHECK(!p.b.RemoteUartActive());
    CHECK_EQ(p.b.UartStats().tx_packets, 0U);
    CHECK_EQ(p.b.UartStats().tx_drop, 0U);

    // Once Host attaches UART and probes, Remote confirms UART and delivers "HI"!
    p.a.SetUartPort(&uart_a);
    p.a.SetUartActive(true);
    for (int i = 0; i < 500 && uart_a.rx_log.size() < 2U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.b.RemoteUartActive());
    CHECK_EQ(uart_a.rx_log, (Bytes{'H', 'I'}));
  }
}

TEST(radio_uart_channel_lease_seq_reattach_config_replay_and_stats)
{
  // 1. Unit checks: BuildProbeTx pre-sync flags, urgent credit recovery, ResetSession
  //    staged tx_drop.
  {
    FakeUartPort port_a;
    RadioUartChannel ch_a;
    ch_a.SetPort(&port_a);
    uint8_t pkt[32]{};
    const uint8_t probe_len = ch_a.BuildProbeTx(pkt, sizeof(pkt));
    CHECK_EQ(probe_len, 12U);
    CHECK_EQ(pkt[kHeader + 4U], kUartFlagAckReq);  // pre-sync must NOT set ACK_VALID

    // Credit recovery across watermark sets ack_urgent_ -> bypasses 1ms throttle.
    uint8_t sync_pkt[32]{};
    const uint16_t sync_n = BuildUartData(0U, 0U, 512U, 0U, nullptr, 0U, sync_pkt, 32U);
    CHECK(ch_a.OnPacket(sync_pkt, sync_n, 1'000U));
    port_a.rx_occupied = port_a.rx_cap;
    (void)ch_a.PollTx(1'000U, 255U);
    CHECK_EQ(ch_a.BuildNextTx(1'000U, 255U, pkt, sizeof(pkt)),
             12U);  // advertises credit=0
    port_a.DrainRx(256U);
    (void)ch_a.PollTx(1'200U, 255U);  // only 200 us later (< 1000 us throttle)
    CHECK(ch_a.HasImmediateWork(1'200U, 255U));
    CHECK_EQ(ch_a.BuildNextTx(1'200U, 255U, pkt, sizeof(pkt)), 12U);  // urgent ACK sent!

    port_a.PushTx({'A', 'B', 'C'});
    (void)ch_a.PollTx(2'000U, 255U);
    ch_a.ResetSession();
    CHECK_EQ(ch_a.GetStats().tx_drop, 3U);
  }

  // 2. End-to-end: NeedsServiceNow zero-spin gating, config replay after remote reboot,
  //    and mid-lease SetUartPort(nullptr) re-attach preserving sequence lockstep.
  {
    Pair p(true);
    FakeUartPort uart_a1;
    FakeUartPort uart_a2;
    FakeUartPort uart_b;
    p.a.SetUartPort(&uart_a1);
    p.b.SetUartPort(&uart_b);

    // Before SetUartActive, RequestUartConfig stages pending config while unconfirmed:
    // NeedsServiceNow() must remain false (no spin on unconfirmed pending config).
    const UartLineConfig cfg{921600U, 8U, Control::kUartParityEven,
                             Control::kUartStopBits1, Control::kUartLineDtr};
    CHECK(p.a.RequestUartConfig(cfg));
    CHECK(!p.a.NeedsServiceNow());

    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    // Still unconfirmed while SetUartActive(false) -> no spin!
    CHECK(!p.a.NeedsServiceNow());

    p.a.SetUartActive(true);
    CHECK(p.a.NeedsServiceNow());  // probe_due
    for (int i = 0; i < 600 && (!p.a.UartUseRemote() || uart_b.apply_calls < 1U); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.a.UartUseRemote());
    CHECK_EQ(uart_b.apply_calls, 1U);
    CHECK_EQ(uart_b.last_cfg.baud, 921600U);

    // Mid-lease SetUartPort(nullptr) and re-attach uart_a2 on same open lease -> new
    // bytes arrive on uart_b instead of being dropped as duplicate seq=0!
    uart_a1.PushTx({'1', '2'});
    for (int i = 0; i < 200 && uart_b.rx_log.size() < 2U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b.rx_log, (Bytes{'1', '2'}));

    p.a.SetUartPort(nullptr);
    p.a.SetUartPort(&uart_a2);
    p.a.SetUartActive(true);
    uart_a2.PushTx({'3', '4'});
    for (int i = 0; i < 300 && uart_b.rx_log.size() < 4U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b.rx_log, (Bytes{'1', '2', '3', '4'}));

    // Remote reboots mid-session; next DAP command triggers ReachPeer() ->
    // RebuildSession(), reconfirms UART, replays desired 921600 config BEFORE sending new
    // kUartData!
    Settings reboot_s{};
    reboot_s.paired = 1;
    reboot_s.link_id = LinkId(p.uid_a, p.uid_b);
    reboot_s.rate = Rate::kHigh;
    p.b.Begin(reboot_s, false);
    VirtualClock::Advance(1'000'000U + 10'000U);
    const uint32_t cfg_ack_rx_before = p.a.UartStats().cfg_ack_rx;
    bool data_before_cfg_accepted = false;
    p.air.lose = [&](const Flight& f)
    {
      if (f.from == &p.radio_a && f.data.size() > kHeader + kUartDataHeader &&
          f.data[0] == kUartData &&
          (p.a.UartStats().cfg_ack_rx == cfg_ack_rx_before ||
           p.a.UartChannel().ConfigPending()))
      {
        data_before_cfg_accepted = true;
      }
      return false;
    };
    const auto clk = Command(Byte(DapCmd::SWJ_CLOCK), 4);
    CHECK(p.exec_a.Usb(clk) == Expected(clk));
    uart_a2.PushTx({'5', '6'});
    for (int i = 0; i < 800 && (uart_b.apply_calls < 2U || uart_b.rx_log.size() < 6U);
         ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    p.air.lose = nullptr;
    CHECK(!data_before_cfg_accepted);
    CHECK(p.a.UartStats().cfg_ack_rx > cfg_ack_rx_before);
    CHECK(!p.a.UartChannel().ConfigPending());
    CHECK_EQ(uart_b.apply_calls, 2U);
    CHECK_EQ(uart_b.last_cfg.baud, 921600U);
    CHECK_EQ(uart_b.rx_log, (Bytes{'1', '2', '3', '4', '5', '6'}));
  }
}

TEST(radio_pipeline_bad_frame_before_answer_and_peer_lost_enqueue_fifo)
{
  // 1. Corrupted (-1) frame ahead of valid kAnswer near budget must not starve Step A
  //    or fail the slot; new EnqueueAsync behind buffered DONE slots obeys peer_lost_.
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  uint8_t uid_a[kUidSize]{};
  uint8_t uid_b[kUidSize]{};
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);
  Settings s{};
  s.paired = 1;
  s.link_id = LinkId(uid_a, uid_b);
  s.rate = Rate::kHigh;

  Air air;
  FakeRadio ra(air);
  FakeRadio rb(air);
  FakeRadio noise_tx(air);
  RadioPort<FakeRadio> pa(ra);
  RadioPort<FakeRadio> pb(rb);
  const Identity id = PairIdentity(s.link_id);
  pa.Start(s.rate, id);
  pb.Start(s.rate, id);
  pa.SetRunning(true);
  pb.SetRunning(true);
  LinkParams bad_params{};
  bad_params.frequency_hz = ChannelHz(0U);
  bad_params.rate = Rate::kHigh;
  std::memcpy(bad_params.address, id.address, 4U);
  bad_params.crc_seed = static_cast<uint16_t>(id.crc_seed ^ 0xFFFFU);

  HostLink<FakeRadio, 4> host(pa, s);
  FakeExec exec_b;
  exec_b.SetForwarder(
      +[](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
          uint16_t&) -> bool { return false; },
      nullptr);
  RemoteLink<FakeRadio, FakeExec, 4> remote(pb, exec_b, +[](void*) {}, nullptr);
  ra.on_poll = [&]() { remote.Serve(); };

  struct Rec
  {
    uint32_t epoch;
    Bytes resp;
  };
  std::vector<Rec> delivered;
  bool block_submit = false;
  auto submit = +[](void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len) -> bool
  {
    auto* st = static_cast<std::pair<bool*, std::vector<Rec>*>*>(ctx);
    if (*st->first)
    {
      return false;
    }
    st->second->push_back({epoch, Bytes(resp, resp + len)});
    return true;
  };
  std::pair<bool*, std::vector<Rec>*> sub_ctx{&block_submit, &delivered};

  const auto connect = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(host.EnqueueAsync(connect.data(), static_cast<uint16_t>(connect.size()), 1U,
                          submit, &sub_ctx));
  for (int i = 0; i < 2000 && host.InFlight() > 0U; ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
  }
  CHECK_EQ(delivered.size(), 1U);
  delivered.clear();

  // Inject corrupted (-1) frame DIRECTLY ahead of live kAnswer in ra's RX queue and
  // jump past kBudgetUs: a SINGLE PollPipeline call must skip -1 and accept kAnswer in
  // Step A (old `n <= 0` would stop and immediately fail cmd1 on budget in Step C).
  ra.on_poll = nullptr;
  const auto cmd1 = Command(Byte(DapCmd::SWJ_CLOCK), 4);
  CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 2U, submit,
                          &sub_ctx));
  const uint32_t sent_before_cmd1 = ra.sent;
  for (int i = 0; i < 50 && ra.sent == sent_before_cmd1; ++i)
  {
    (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
    VirtualClock::Advance(200U);
  }
  CHECK_EQ(ra.sent, sent_before_cmd1 + 1U);
  pa.FinishSending();
  VirtualClock::Advance(500U);
  bad_params.frequency_hz = ChannelHz(pa.Channel());
  const uint64_t t_junk = VirtualClock::Read();
  const std::vector<uint8_t> junk(10U, 0x5AU);
  air.Launch({&noise_tx, bad_params, t_junk, t_junk + 10ULL, false, false, junk});
  VirtualClock::Advance(50ULL);
  for (int i = 0; i < 50 && exec_b.executed < 2U; ++i)
  {
    remote.Serve();
    VirtualClock::Advance(200U);
  }
  CHECK_EQ(exec_b.executed, 2U);
  pb.FinishSending();
  VirtualClock::Advance(200'000U);
  CHECK(host.PollPipeline(NowUs(), submit, &sub_ctx));
  CHECK_EQ(delivered.size(), 1U);
  if (!delivered.empty())
  {
    CHECK(delivered[0].resp == Expected(cmd1));
  }
  delivered.clear();
  ra.on_poll = [&]() { remote.Serve(); };

  // 2. When peer_lost_ is true while a DONE slot stays buffered (submit blocked),
  //    EnqueueAsync must NOT bypass ReachPeer() or send commands while peer_lost_.
  block_submit = true;
  const auto cmd_lost = Command(Byte(DapCmd::SWJ_SEQUENCE), 4);
  CHECK(host.EnqueueAsync(cmd_lost.data(), static_cast<uint16_t>(cmd_lost.size()), 3U,
                          submit, &sub_ctx));
  air.lose = [&](const Flight& f) { return f.from == &rb; };
  for (int i = 0; i < 4000 && !host.PeerLost(); ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
    VirtualClock::Advance(1'000U);
  }
  CHECK_EQ(exec_b.executed, 3U);
  CHECK(host.PeerLost());
  CHECK_EQ(host.InFlight(), 1U);

  bool saw_after_cmd = false;
  air.lose = [&](const Flight& f)
  {
    if (f.from == &ra && f.data.size() > kHeader && f.data[0] == kCommand &&
        f.data[kHeader] == Byte(DapCmd::TRANSFER))
    {
      saw_after_cmd = true;
    }
    return true;
  };
  const auto cmd_after = Command(Byte(DapCmd::TRANSFER), 4);
  CHECK(host.EnqueueAsync(cmd_after.data(), static_cast<uint16_t>(cmd_after.size()), 4U,
                          submit, &sub_ctx));
  block_submit = false;
  for (int i = 0; i < 20 && delivered.size() < 2U; ++i)
  {
    (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
  }
  CHECK(!saw_after_cmd);
  CHECK_EQ(delivered.size(), 2U);
  if (delivered.size() >= 2U)
  {
    CHECK_EQ(delivered[0].epoch, 3U);
    CHECK_EQ(delivered[0].resp[0], Byte(DapCmd::SWJ_SEQUENCE));
    CHECK_EQ(delivered[0].resp[1], Byte(DapStatus::ERROR));
    CHECK_EQ(delivered[1].epoch, 4U);
    CHECK_EQ(delivered[1].resp[0], Byte(DapCmd::TRANSFER));
    CHECK_EQ(delivered[1].resp[1], Byte(DapStatus::ERROR));
  }
  // Recover same Remote lease without seq gap after local DONE(ERROR) slot: let Remote
  // return to control channel F on silence (< 3s lease) and verify next command is NOT
  // rejected as out-of-order. Also verify empty-window USB busy failure buffers
  // DONE(ERROR) instead of dropping.
  delivered.clear();
  air.lose = nullptr;
  for (int i = 0; i < 60 && pb.Channel() != kControlChannel; ++i)
  {
    VirtualClock::Advance(50'000U);
    remote.Serve();
  }
  CHECK(remote.Active());
  CHECK_EQ(pb.Channel(), kControlChannel);
  const auto cmd_recover = Command(Byte(DapCmd::SWJ_CLOCK), 4);
  CHECK(host.EnqueueAsync(cmd_recover.data(), static_cast<uint16_t>(cmd_recover.size()),
                          5U, submit, &sub_ctx));
  for (int i = 0; i < 400 && delivered.empty(); ++i)
  {
    remote.Serve();
    (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
    VirtualClock::Advance(500U);
  }
  CHECK_EQ(delivered.size(), 1U);
  if (!delivered.empty())
  {
    CHECK(delivered[0].resp == Expected(cmd_recover));
  }
  delivered.clear();
  air.lose = [](const Flight&) { return true; };
  block_submit = true;
  // Wait for kDeafUs/kQuietUs so next EnqueueAsync runs ReachPeer() while pipe_count_==0.
  VirtualClock::Advance(1'500'000U);
  const auto cmd_busy = Command(Byte(DapCmd::SWJ_SEQUENCE), 4);
  CHECK(host.EnqueueAsync(cmd_busy.data(), static_cast<uint16_t>(cmd_busy.size()), 6U,
                          submit, &sub_ctx));
  CHECK_EQ(host.InFlight(), 1U);
  block_submit = false;
  (void)host.PollPipeline(NowUs(), submit, &sub_ctx);
  CHECK_EQ(delivered.size(), 1U);
  if (!delivered.empty())
  {
    CHECK_EQ(delivered[0].epoch, 6U);
    CHECK_EQ(delivered[0].resp[1], Byte(DapStatus::ERROR));
  }
  air.lose = nullptr;
}

TEST(radio_detach_uart_across_lease_rotation_and_config_reject_blocks_data)
{
  // 1. Packet codecs reject outer/inner seq mismatch & Remote keeps RemoteUartActive()
  //    across mid-lease SetUartPort(nullptr) -> reattach, while resetting UART seq if
  //    lease rotated while detached!
  {
    uint8_t pkt[32]{};
    const uint8_t dlen = BuildUartData(0x1234U, 0U, 100U, 0U, nullptr, 0U, pkt, 32U);
    CHECK(dlen > 0U);
    pkt[1] ^= 0x01U;
    UartDataPacket dp{};
    CHECK(!ParseUartData(pkt, dlen, dp));

    const uint8_t alen = BuildUartAck(0x1234U, 100U, kUartFlagAckValid, pkt, 32U);
    CHECK(alen > 0U);
    pkt[1] ^= 0x01U;
    UartAckPacket ap{};
    CHECK(!ParseUartAck(pkt, alen, ap));
  }

  // 2. Unsynced pre-data BuildProbeTx with rx_credit=0 arms zero_credit_advertised_ so
  //    PollTx triggers urgent ACK when space recovers; failed CONFIG_ACK blocks DATA.
  {
    FakeUartPort port_a;
    port_a.rx_occupied = port_a.rx_cap;
    RadioUartChannel ch_a;
    ch_a.SetPort(&port_a);
    uint8_t pkt[32]{};
    CHECK_EQ(ch_a.BuildProbeTx(pkt, sizeof(pkt)), 12U);
    port_a.DrainRx(256U);
    CHECK(ch_a.HasImmediateWork(1'000U, 255U));
    (void)ch_a.PollTx(1'000U, 255U);
    CHECK_EQ(ch_a.BuildNextTx(1'000U, 255U, pkt, sizeof(pkt)), 12U);

    // Failed CONFIG_ACK (status != kStatusOk) sets ConfigBlocked() and drops/withholds
    // kUartData rather than streaming with mismatched baudrate!
    ch_a.ResetSession();
    FakeUartPort port_b;
    port_b.apply_status = Control::kStatusBadRequest;
    RadioUartChannel ch_b;
    ch_b.SetPort(&port_b);
    CHECK(ch_a.RequestConfig({921600U, 8U, 0U, 0U, 0U}));
    const uint16_t cfg_len = ch_a.BuildNextTx(2'000U, 255U, pkt, sizeof(pkt));
    CHECK(ch_b.OnPacket(pkt, cfg_len, 2'000U));
    const uint16_t ack_len = ch_b.BuildNextTx(2'000U, 255U, pkt, sizeof(pkt));
    CHECK(ch_a.OnPacket(pkt, ack_len, 2'000U));
    CHECK(ch_a.ConfigBlocked());
    port_a.PushTx({'X', 'Y'});
    (void)ch_a.PollTx(3'000U, 255U);
    CHECK(!ch_a.HasImmediateWork(3'000U, 255U));
    CHECK_EQ(ch_a.BuildNextTx(3'000U, 255U, pkt, sizeof(pkt)), 0U);
  }

  // 3. Mid-lease detach + lease rotation while host UART is detached -> re-attach
  //    resets UART session cleanly; Remote re-attach inside same lease preserves
  //    RemoteUartActive() == true.
  {
    Pair p(true);
    FakeUartPort uart_a1;
    FakeUartPort uart_a2;
    FakeUartPort uart_b1;
    FakeUartPort uart_b2;
    p.a.SetUartPort(&uart_a1);
    p.b.SetUartPort(&uart_b1);
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    p.a.SetUartActive(true);
    for (int i = 0; i < 400 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.a.UartUseRemote());
    CHECK(p.b.RemoteUartActive());

    uart_a1.PushTx({'A', 'B'});
    for (int i = 0; i < 200 && uart_b1.rx_log.size() < 2U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b1.rx_log, (Bytes{'A', 'B'}));

    p.a.SetUartPort(nullptr);
    const auto disc = Command(Byte(DapCmd::DISCONNECT), 1);
    CHECK(p.exec_a.Usb(disc) == Expected(disc));
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    p.a.SetUartPort(&uart_a2);
    p.a.SetUartActive(true);
    for (int i = 0; i < 400 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.a.UartUseRemote());
    uart_a2.PushTx({'C', 'D'});
    p.b.SetUartPort(nullptr);
    p.b.SetUartPort(&uart_b2);
    CHECK(p.b.RemoteUartActive());
    uart_b2.PushTx({'E', 'F'});
    for (int i = 0; i < 400 && (uart_b2.rx_log.size() < 2U || uart_a2.rx_log.size() < 2U);
         ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b2.rx_log, (Bytes{'C', 'D'}));
    CHECK_EQ(uart_a2.rx_log, (Bytes{'E', 'F'}));
  }
}

TEST(radio_uart_config_retries_wrap_and_backend_swap_contracts)
{
  // 1. kConfigMaxRetries timeout exhaustion marks ConfigBlocked(), status 1, and accounts
  //    staged TX bytes in tx_drop.
  {
    FakeUartPort port_a;
    RadioUartChannel ch_a;
    ch_a.SetPort(&port_a);
    port_a.PushTx({'A', 'B', 'C'});
    (void)ch_a.PollTx(1'000U, 255U);
    CHECK(ch_a.RequestConfig({460800U, 8U, 0U, 0U, 0U}));
    uint8_t pkt[255]{};
    uint32_t now = 2'000U;
    for (uint8_t i = 0U; i < RadioUartChannelBase::kConfigMaxRetries; ++i)
    {
      CHECK(ch_a.HasImmediateWork(now, 255U));
      const uint16_t len = ch_a.BuildNextTx(now, 255U, pkt, sizeof(pkt));
      CHECK(len > 0U);
      CHECK_EQ(pkt[0], kUartConfig);
      now += RadioUartChannelBase::kConfigRetryUs + 100U;
    }
    CHECK(ch_a.HasImmediateWork(now, 255U));
    CHECK_EQ(ch_a.BuildNextTx(now, 255U, pkt, sizeof(pkt)), 0U);
    CHECK(!ch_a.ConfigPending());
    CHECK(ch_a.ConfigBlocked());
    CHECK_EQ(ch_a.LastConfigStatus(), 1U);
    CHECK_EQ(ch_a.GetStats().tx_drop, 3U);
  }

  // 2. Late CONFIG_ACK before new TX is ignored (!cfg_sent_), 256-update wrap skips
  //    last unacked seq, in-flight old-baud DATA retransmit drains before kUartConfig,
  //    and physical backend swap clears rx_cfg_valid_ so ApplyConfig runs on the new
  //    port.
  {
    FakeUartPort port_a;
    FakeUartPort port_b1;
    FakeUartPort port_b2;
    RadioUartChannel ch_a;
    RadioUartChannel ch_b;
    ch_a.SetPort(&port_a);
    ch_b.SetPort(&port_b1);
    uint8_t pkt[255]{};
    uint8_t ack1_pkt[64]{};

    CHECK(ch_a.RequestConfig({115200U, 8U, 0U, 0U, 0U}));
    const uint16_t cfg1_len = ch_a.BuildNextTx(1'000U, 255U, pkt, sizeof(pkt));
    CHECK(cfg1_len > 0U);
    CHECK_EQ(pkt[0], kUartConfig);
    const uint8_t first_seq = pkt[1];
    CHECK(ch_b.OnPacket(pkt, cfg1_len, 1'000U));
    CHECK_EQ(port_b1.apply_calls, 1U);
    const uint16_t ack1_len = ch_b.BuildNextTx(1'000U, 255U, ack1_pkt, sizeof(ack1_pkt));
    CHECK(ack1_len > 0U);
    CHECK_EQ(ack1_pkt[0], kUartConfigAck);

    // RequestConfig 256 times before ACK arrives: must never wrap onto unacked first_seq,
    // and late ACK(first_seq) BEFORE BuildNextTx sends new config must NOT clear pending.
    for (int i = 0; i < 256; ++i)
    {
      CHECK(ch_a.RequestConfig({230400U, 8U, 0U, 0U, 0U}));
    }
    CHECK(ch_a.ConfigPending());
    uint8_t forged_ack[64]{};
    const uint8_t flen = BuildUartConfigAck({first_seq, Control::kStatusOk, 115200U},
                                            forged_ack, sizeof(forged_ack));
    CHECK(flen > 0U);
    CHECK(ch_a.OnPacket(forged_ack, flen, 2'000U));
    CHECK(ch_a.ConfigPending());
    CHECK(ch_a.OnPacket(ack1_pkt, ack1_len, 2'000U));
    CHECK(ch_a.ConfigPending());
    const uint16_t cfg2_len = ch_a.BuildNextTx(2'000U, 255U, pkt, sizeof(pkt));
    CHECK(cfg2_len > 0U);
    CHECK_EQ(pkt[0], kUartConfig);
    CHECK(pkt[1] != first_seq);
    CHECK(ch_b.OnPacket(pkt, cfg2_len, 2'000U));
    CHECK_EQ(port_b1.apply_calls, 2U);
    const uint16_t ack2_len = ch_b.BuildNextTx(2'000U, 255U, pkt, sizeof(pkt));
    CHECK(ch_a.OnPacket(pkt, ack2_len, 2'000U));
    CHECK(!ch_a.ConfigPending());

    // Swapping ch_b to a new physical backend port_b2 clears dedup cache so identical
    // config still runs ApplyConfig on port_b2.
    ch_b.SetPort(&port_b2);
    CHECK(ch_b.OnPacket(pkt, 0U, 2'000U) == false);
    CHECK(ch_a.RequestConfig({230400U, 8U, 0U, 0U, 0U}));
    const uint16_t cfg3_len = ch_a.BuildNextTx(3'000U, 255U, pkt, sizeof(pkt));
    CHECK(ch_b.OnPacket(pkt, cfg3_len, 3'000U));
    CHECK_EQ(port_b2.apply_calls, 1U);
    const uint16_t ack3_len = ch_b.BuildNextTx(3'000U, 255U, pkt, sizeof(pkt));
    CHECK(ch_a.OnPacket(pkt, ack3_len, 3'000U));

    // In-flight old-baud DATA retransmit drains BEFORE new RequestConfig transmits
    // kUartConfig!
    port_a.PushTx({'O', 'L', 'D'});
    CHECK(ch_a.PollTx(10'000U, 255U));
    const uint16_t data_len = ch_a.BuildNextTx(13'000U, 255U, pkt, sizeof(pkt));
    CHECK(data_len > 0U);
    CHECK_EQ(pkt[0], kUartData);
    CHECK(ch_a.HasInFlight());
    CHECK(ch_a.RequestConfig({921600U, 8U, 0U, 0U, 0U}));
    const uint32_t retry_at = 13'000U + RadioUartChannelBase::kRetryUs + 100U;
    CHECK(ch_a.HasImmediateWork(retry_at, 255U));
    const uint16_t retx_len = ch_a.BuildNextTx(retry_at, 255U, pkt, sizeof(pkt));
    CHECK(retx_len > 0U);
    CHECK_EQ(pkt[0], kUartData);
    CHECK(ch_b.OnPacket(pkt, retx_len, retry_at));
    const uint16_t dack_len = ch_b.BuildNextTx(retry_at, 255U, pkt, sizeof(pkt));
    CHECK(ch_a.OnPacket(pkt, dack_len, retry_at));
    CHECK(!ch_a.HasInFlight());
    const uint16_t cfg4_len = ch_a.BuildNextTx(retry_at + 100U, 255U, pkt, sizeof(pkt));
    CHECK(cfg4_len > 0U);
    CHECK_EQ(pkt[0], kUartConfig);
  }
}

TEST(radio_r18_link_state_edge_cases)
{
  // 1. Repeated SetUartPort(nullptr) across lease rotation must not overwrite first
  //    snapshot so re-attach still resets TX/RX seq cleanly.
  {
    Pair p(true);
    FakeUartPort uart_a1;
    FakeUartPort uart_a2;
    FakeUartPort uart_b1;
    p.a.SetUartPort(&uart_a1);
    p.b.SetUartPort(&uart_b1);
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    p.a.SetUartActive(true);
    for (int i = 0; i < 400 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.a.UartUseRemote());
    uart_a1.PushTx({'1', '2'});
    for (int i = 0; i < 200 && uart_b1.rx_log.size() < 2U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b1.rx_log, (Bytes{'1', '2'}));

    p.a.SetUartPort(nullptr);
    const auto disc = Command(Byte(DapCmd::DISCONNECT), 1);
    CHECK(p.exec_a.Usb(disc) == Expected(disc));
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    p.a.SetUartPort(nullptr);
    p.a.SetUartPort(&uart_a2);
    p.a.SetUartActive(true);
    for (int i = 0; i < 400 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    uart_a2.PushTx({'X', 'Y'});
    for (int i = 0; i < 300 && uart_b1.rx_log.size() < 4U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b1.rx_log, (Bytes{'1', '2', 'X', 'Y'}));
  }

  // 2. RoleSetting::HOST with uart_wireless_ == true and Step C PeerLost must deliver
  //    DONE(ERROR) to USB instead of ReconcileUartHostState() wiping slots_[].
  {
    Air air;
    FakeRadio radio_a(air);
    FakeRadio radio_b(air);
    FakeExec exec_a;
    FakeExec exec_b;
    FakeStore store_a;
    FakeStore store_b;
    uint8_t uid_a[kUidSize]{};
    uint8_t uid_b[kUidSize]{};
    std::memcpy(uid_a, kUidA, kUidSize);
    std::memcpy(uid_b, kUidB, kUidSize);
    RadioLink<FakeRadio, FakeExec, 4> a(radio_a, exec_a, store_a, uid_a);
    RadioLink<FakeRadio, FakeExec, 4> b(radio_b, exec_b, store_b, uid_b);
    Settings sa{};
    sa.role = RoleSetting::HOST;
    sa.paired = 1;
    sa.link_id = LinkId(uid_a, uid_b);
    sa.rate = Rate::kHigh;
    Settings sb = sa;
    sb.role = RoleSetting::AUTO;
    a.Begin(sa, false);
    b.Begin(sb, false);
    FakeUartPort uart_a;
    FakeUartPort uart_b;
    a.SetUartPort(&uart_a);
    b.SetUartPort(&uart_b);

    struct PipeState
    {
      std::deque<std::pair<uint32_t, Bytes>> reqs;
      std::vector<std::pair<uint32_t, Bytes>> resps;
      bool block_submit = false;
    } pipe;
    a.SetUsbPipe(
        +[](void* ctx, uint8_t* out, uint16_t cap, uint16_t& len, uint32_t& epoch) -> bool
        {
          auto* st = static_cast<PipeState*>(ctx);
          if (st->reqs.empty() || st->reqs.front().second.size() > cap)
          {
            return false;
          }
          epoch = st->reqs.front().first;
          len = static_cast<uint16_t>(st->reqs.front().second.size());
          std::memcpy(out, st->reqs.front().second.data(), len);
          st->reqs.pop_front();
          return true;
        },
        +[](void* ctx, uint32_t epoch, const uint8_t* resp, uint16_t len) -> bool
        {
          auto* st = static_cast<PipeState*>(ctx);
          if (st->block_submit)
          {
            return false;
          }
          st->resps.push_back({epoch, Bytes(resp, resp + len)});
          return true;
        },
        &pipe);

    radio_a.on_poll = [&]()
    {
      VirtualClock::Advance(50U);
      (void)b.Service();
    };
    a.SetUartActive(true);
    for (int i = 0; i < 600 && !a.UartUseRemote(); ++i)
    {
      (void)a.Service();
      (void)b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(a.UartUseRemote());

    // Send pipelined command under HOST role, cut air and block USB submit on Step C tick
    // so ReconcileUartHostState runs while DONE slot sits in HostLink.
    pipe.block_submit = true;
    pipe.reqs.push_back({7U, Command(Byte(DapCmd::SWJ_CLOCK), 4)});
    air.lose = [&](const Flight& f) { return f.from == &radio_a; };
    radio_a.on_poll = nullptr;
    for (int i = 0; i < 600; ++i)
    {
      (void)a.Service();
      VirtualClock::Advance(1'000U);
    }
    pipe.block_submit = false;
    for (int i = 0; i < 10 && pipe.resps.empty(); ++i)
    {
      (void)a.Service();
      VirtualClock::Advance(200U);
    }
    CHECK_EQ(pipe.resps.size(), 1U);
    if (!pipe.resps.empty())
    {
      CHECK_EQ(pipe.resps[0].first, 7U);
      CHECK_EQ(pipe.resps[0].second[1], Byte(DapStatus::ERROR));
    }
  }

  // 3. AUTO pure-UART RebuildSession() with failed UART re-probe drops back to REMOTE
  //    and recovers when Remote re-attaches its UartPort.
  {
    Pair p(true);
    FakeUartPort uart_a;
    FakeUartPort uart_b1;
    FakeUartPort uart_b2;
    p.a.SetUartPort(&uart_a);
    p.b.SetUartPort(&uart_b1);
    p.a.SetUartActive(true);
    for (int i = 0; i < 600 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(1'000U);
    }
    CHECK(p.a.UartUseRemote());
    CHECK_EQ(p.a.CurrentRole(), Role::HOST);

    p.b.SetUartPort(nullptr);
    Settings rb{};
    rb.paired = 1;
    rb.link_id = LinkId(p.uid_a, p.uid_b);
    rb.rate = Rate::kHigh;
    p.b.Begin(rb, false);
    VirtualClock::Advance(kHeartbeatUs + 50'000U);
    p.radio_a.on_poll = [&]() { (void)p.b.Service(); };
    (void)p.a.Service();
    (void)p.a.Service();
    p.radio_a.on_poll = nullptr;
    CHECK(!p.a.UartUseRemote());
    CHECK_EQ(p.a.CurrentRole(), Role::REMOTE);

    // Wait past Remote lease expiry (3s), re-attach uart_b2, restore radio_a poll hook,
    // and ensure AUTO pure-UART recovers cleanly!
    VirtualClock::Advance(kLeaseUs + 200'000U);
    (void)p.b.Service();
    p.b.SetUartPort(&uart_b2);
    p.radio_a.on_poll = [&]() { (void)p.b.Service(); };
    for (int i = 0; i < 600 && !p.a.UartUseRemote(); ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(5'000U);
    }
    CHECK(p.a.UartUseRemote());
    uart_a.PushTx({'R', 'E'});
    for (int i = 0; i < 200 && uart_b2.rx_log.size() < 2U; ++i)
    {
      (void)p.a.Service();
      (void)p.b.Service();
      VirtualClock::Advance(500U);
    }
    CHECK_EQ(uart_b2.rx_log, (Bytes{'R', 'E'}));
  }

  // 4. RemoteLink::Serve continuous rejected frames must NOT prevent lease expiry or
  //    return to control channel F.
  {
    Pair p(true);
    CHECK(p.exec_a.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    CHECK(p.b.RemoteActive());
    const uint8_t q_chan = Op::kChannel;
    auto read_b_chan = [&]()
    {
      uint8_t buf[128]{};
      uint16_t out = 0U;
      CHECK(p.b.HandleControl(&q_chan, 1U, buf, sizeof(buf), out));
      ChannelAnswer ca{};
      std::memcpy(&ca, buf, sizeof(ca));
      return ca.channel;
    };
    const uint8_t data_ch = read_b_chan();
    CHECK(data_ch != kControlChannel);

    // Feed rejected kUartData / invalid kChannel packets every 100 ms past kLeaseUs.
    LinkParams b_params{};
    b_params.frequency_hz = ChannelHz(data_ch);
    b_params.rate = Rate::kHigh;
    const Identity id = PairIdentity(LinkId(p.uid_a, p.uid_b));
    std::memcpy(b_params.address, id.address, 4U);
    b_params.crc_seed = id.crc_seed;
    std::vector<uint8_t> bad_uart(kHeader + 4U, 0U);
    bad_uart[0] = kUartData;
    bad_uart[1] = 9U;
    for (int i = 0; i < 32; ++i)
    {
      VirtualClock::Advance(100'000U);
      const uint64_t t = VirtualClock::Read();
      p.air.Launch({&p.radio_a, b_params, t, t + 10ULL, false, false, bad_uart});
      VirtualClock::Advance(20ULL);
      (void)p.b.Service();
    }
    CHECK(!p.b.RemoteActive());
    CHECK_EQ(read_b_chan(), kControlChannel);
  }

  // 5. ChannelPicker: ReselectEx lost CHANNEL_ACK (Peer moved to target) is recovered
  //    via stray_alt_ immediately, and SwitchToEx pre == OK never falls back to short
  //    PING.
  {
    Air air;
    FakeRadio ra(air);
    FakeRadio rb(air);
    RadioPort<FakeRadio> pa(ra);
    RadioPort<FakeRadio> pb(rb);
    Settings s{};
    s.paired = 1;
    s.link_id = 0x11223344U;
    s.rate = Rate::kHigh;
    const Identity id = PairIdentity(s.link_id);
    pa.Start(s.rate, id);
    pb.Start(s.rate, id);
    pa.SetRunning(true);
    pb.SetRunning(true);
    FakeExec exec_b;
    exec_b.SetForwarder(
        +[](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
            uint16_t&) -> bool { return false; },
        nullptr);
    RemoteLink<FakeRadio, FakeExec> remote(pb, exec_b, +[](void*) {}, nullptr);
    ra.on_poll = [&]() { remote.Serve(); };

    HostSession session;
    (void)session.OnCommand(NowUs());
    ChannelPicker<FakeRadio> picker(pa, s, session);
    bool renew_ok = false;
    CHECK(picker.Rendezvous());
    const uint8_t ch_first = pa.Channel();
    CHECK(ch_first != kControlChannel);

    // Drop kChannelAck from rb and target PINGs during SwitchToEx inside ReselectEx so
    // Peer lands on target while Host leaves ReselectEx with TIMEOUT and both stray_ and
    // stray_alt_ armed. Also verify no short 2-byte PING leaves ra.
    bool saw_short_ping = false;
    bool drop_switch_pings = false;
    air.lose = [&](const Flight& f)
    {
      if (f.from == &ra && f.data.size() == kHeader + kPingPayload && f.data[0] == kPing)
      {
        saw_short_ping = true;
      }
      if (f.from == &rb && !f.data.empty() && f.data[0] == kChannelAck)
      {
        drop_switch_pings = true;
        return true;
      }
      if (drop_switch_pings && f.from == &ra && !f.data.empty() && f.data[0] == kPing)
      {
        return true;
      }
      return false;
    };
    CHECK(picker.ReselectEx(true, &renew_ok, true) ==
          RadioPort<FakeRadio>::PingResult::TIMEOUT);
    CHECK(renew_ok);
    CHECK(!saw_short_ping);
    const uint8_t peer_moved_ch = pb.Channel();
    CHECK(peer_moved_ch != ch_first);
    CHECK(peer_moved_ch != kControlChannel);

    // Clear loss (BEFORE 2.5s silence expires!): RendezvousEx (FindPeerEx) finds Peer
    // immediately on peer_moved_ch via stray_alt_!
    air.lose = nullptr;
    CHECK(picker.RendezvousEx(true, &renew_ok, false) ==
          RadioPort<FakeRadio>::PingResult::OK);
    CHECK_EQ(pa.Channel(), peer_moved_ch);
  }
}

TEST(radio_role_reversal_stale_config_does_not_preempt_credit_handshake)
{
  // Bugfix regression: if Node B previously acted as UART Host (setting
  // has_desired_cfg_), switching back to Remote retains cfg_pending_=true across
  // ResetSession(). Remote must never transmit kUartConfig (nor block TX on stale
  // cfg_pending_/cfg_blocked_), and Host must only confirm UART handshake on
  // credit-bearing kUartAck/kUartData. Otherwise Host opens with optimistic
  // peer_rx_credit_=237 and overflows a 128 B Remote UART buffer (237 - 128 = 109 B).
  Air air;
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  FakeRadio ra(air);
  FakeRadio rb(air);
  FakeExec exec_a;
  FakeExec exec_b;
  FakeStore store_a;
  FakeStore store_b;
  uint8_t uid_a[kUidSize]{};
  uint8_t uid_b[kUidSize]{};
  std::memcpy(uid_a, kUidA, kUidSize);
  std::memcpy(uid_b, kUidB, kUidSize);
  RadioLink<FakeRadio, FakeExec, 2, 237U> a(ra, exec_a, store_a, uid_a);
  RadioLink<FakeRadio, FakeExec, 2, 237U> b(rb, exec_b, store_b, uid_b);
  Settings sa{};
  sa.paired = 1;
  sa.link_id = LinkId(uid_a, uid_b);
  sa.rate = Rate::kHigh;
  Settings sb = sa;
  a.Begin(sa, false);
  b.Begin(sb, false);
  FakeUartPort uart_a;
  FakeUartPort uart_b;
  uart_b.rx_cap = 128U;
  a.SetUartPort(&uart_a);
  b.SetUartPort(&uart_b);

  // 1. Node B runs a brief UART Host session and records desired config 921600,
  //    then closes and reverts to idle AUTO (leaving has_desired_cfg_ set in B).
  rb.on_poll = [&]() { (void)a.Service(); };
  b.SetUartActive(true);
  for (int i = 0; i < 600 && !b.UartUseRemote(); ++i)
  {
    (void)b.Service();
    (void)a.Service();
    VirtualClock::Advance(1'000U);
  }
  CHECK(b.UartUseRemote());
  CHECK(b.RequestUartConfig({921600U, 8U, 0U, 0U, Control::kUartLineDtr}));
  PumpBoth(a, b, 30'000U);
  b.SetUartActive(false);
  PumpBoth(a, b, 5'500'000U);
  CHECK(!b.UartUseRemote());
  rb.on_poll = nullptr;

  // Trigger Role::LOCAL -> AUTO on B via control ops (reproduces Step A -> Step B flow)
  // so B's ResetSession() re-arms cfg_pending_ = true while uart_a.apply_calls stays 0.
  const uint8_t req_local[2] = {Op::kRole, static_cast<uint8_t>(Role::LOCAL)};
  uint8_t ctrl_resp[64] = {};
  uint16_t ctrl_out = 0;
  CHECK(b.HandleControl(req_local, sizeof(req_local), ctrl_resp, sizeof(ctrl_resp),
                        ctrl_out));
  CHECK_EQ(ctrl_resp[1], Status::kOk);
  const uint8_t req_auto[2] = {Op::kSetRole, static_cast<uint8_t>(RoleSetting::AUTO)};
  CHECK(b.HandleControl(req_auto, sizeof(req_auto), ctrl_resp, sizeof(ctrl_resp),
                        ctrl_out));
  CHECK_EQ(ctrl_resp[1], Status::kOk);
  CHECK(b.UartChannel().ConfigPending());
  const uint32_t a_apply_before = uart_a.apply_calls;

  // 2. Now Node A opens wireless UART while B has cfg_pending_=true and rx_cap=128.
  ra.on_poll = [&]() { (void)b.Service(); };
  bool saw_remote_uart_cfg = false;
  air.lose = [&](const Flight& f)
  {
    if (f.from == &rb && !f.data.empty() && f.data[0] == kUartConfig)
    {
      saw_remote_uart_cfg = true;
    }
    return false;
  };
  a.SetUartActive(true);
  for (int i = 0; i < 1500 && !a.UartUseRemote(); ++i)
  {
    (void)a.Service();
    (void)b.Service();
    VirtualClock::Advance(1'000U);
  }
  CHECK(!saw_remote_uart_cfg);
  CHECK(a.UartUseRemote());
  CHECK(b.RemoteUartActive());
  CHECK_EQ(a.UartChannel().PeerRxCredit(), 128U);
  CHECK_EQ(uart_a.apply_calls, a_apply_before);

  // 3. Push 512 B from A -> B (128 B cap, slow DMA drain + physical TX->RX loopback)
  //    and confirm 512/512 B return to A with ZERO drops on either side.
  const Bytes payload = Pattern(512U, 19U);
  uart_a.PushTx(payload);
  size_t b_forwarded = 0U;
  for (int tick = 0; tick < 2000 && uart_a.rx_log.size() < payload.size(); ++tick)
  {
    (void)a.Service();
    (void)b.Service();
    if (uart_b.rx_log.size() > b_forwarded)
    {
      uart_b.PushTx(
          Bytes(uart_b.rx_log.begin() + static_cast<std::ptrdiff_t>(b_forwarded),
                uart_b.rx_log.end()));
      b_forwarded = uart_b.rx_log.size();
    }
    // Simulate 115200 baud draining ~11 B per 1 ms tick from B's UART DMA TX buffer.
    if ((tick % 2) == 1)
    {
      uart_b.DrainRx(22U);
    }
    uart_a.DrainRx(2048U);
    VirtualClock::Advance(1'000U);
  }
  CHECK_EQ(a.UartStats().tx_drop, 0U);
  CHECK_EQ(b.UartStats().rx_drop, 0U);
  CHECK_EQ(b.UartStats().tx_drop, 0U);
  CHECK_EQ(a.UartStats().rx_drop, 0U);
  CHECK_EQ(uart_a.rx_log.size(), payload.size());
  CHECK(uart_a.rx_log == payload);
  CHECK_EQ(uart_a.apply_calls, a_apply_before);
}
