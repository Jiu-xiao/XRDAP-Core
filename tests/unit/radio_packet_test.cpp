// SPDX-License-Identifier: Apache-2.0
// 无线链路的纯逻辑。判据：docs/protocol.md 第 8 节的数字，判据里不引用产品代码的常量 /
// Pure logic of the radio link. Oracle: the numbers in docs/protocol.md section 8; the
// checks do not quote the product code's constants.
#include <cstring>
#include <vector>

#include "check.hpp"
#include "xrdap/radio/channel.hpp"
#include "xrdap/radio/forwarding.hpp"
#include "xrdap/radio/identity.hpp"
#include "xrdap/radio/packet.hpp"
#include "xrdap/radio/session.hpp"

using namespace XrDap::Radio;
using Result = Reassembler::Result;

namespace
{
// 分片长度：255 和 127 字节的包减 6 字节包头 / Fragment sizes: packets of 255 and 127
// bytes less the 6-byte header.
constexpr uint8_t kLong = 249;
constexpr uint8_t kShort = 121;

std::vector<uint8_t> Message(uint16_t size, uint8_t salt)
{
  std::vector<uint8_t> m(size);
  for (uint16_t i = 0; i < size; ++i)
  {
    m[i] = static_cast<uint8_t>(i * 7U + salt);
  }
  return m;
}

std::vector<std::vector<uint8_t>> Fragments(const std::vector<uint8_t>& m, uint8_t kind,
                                            uint8_t sequence, uint8_t fragment)
{
  std::vector<std::vector<uint8_t>> out;
  const uint16_t total = static_cast<uint16_t>(m.size());
  for (uint8_t i = 0; i < FragmentCount(total, fragment); ++i)
  {
    std::vector<uint8_t> p(kHeader + fragment);
    p.resize(BuildFragment(kind, sequence, m.data(), total, fragment, i, p.data()));
    out.push_back(p);
  }
  return out;
}

Result Add(Reassembler& r, const std::vector<uint8_t>& p, uint8_t fragment)
{
  return r.Add(p.data(), static_cast<int>(p.size()), fragment);
}
}  // namespace

TEST(radio_fragment_count)
{
  CHECK_EQ(FragmentCount(0, kLong), 1);
  CHECK_EQ(FragmentCount(kLong, kLong), 1);
  CHECK_EQ(FragmentCount(kLong + 1, kLong), 2);
  CHECK_EQ(FragmentCount(1024, kLong), 5);
  CHECK_EQ(FragmentCount(1024, kShort), 9);
  CHECK_EQ(kMaxFragments, 9);
}

// 消息逐字节还原，分片顺序不限；COMMAND 和 CONTROL 同样分片 / A message comes back byte
// for byte in any fragment order; COMMAND and CONTROL fragment alike.
TEST(radio_round_trip)
{
  for (uint8_t kind : {kCommand, kControl})
  {
    for (uint8_t fragment : {kLong, kShort})
    {
      for (uint16_t size : {0, 1, 121, 122, 249, 250, 1024})
      {
        const auto m = Message(size, 3);
        const auto frags = Fragments(m, kind, 9, fragment);
        for (bool reversed : {false, true})
        {
          uint8_t buffer[kMaxMessage];
          Reassembler r(buffer, sizeof(buffer));
          Result last = Result::INCOMPLETE;
          for (size_t k = 0; k < frags.size(); ++k)
          {
            CHECK_EQ(frags[k][0], kind);
            last = Add(r, frags[reversed ? frags.size() - 1 - k : k], fragment);
          }
          CHECK(last == Result::COMPLETE);
          CHECK_EQ(r.Size(), size);
          CHECK_EQ(r.Sequence(), 9);
          CHECK(size == 0 || std::memcmp(buffer, m.data(), size) == 0);
        }
      }
    }
  }
}

// 与总长对不上的分片丢弃，不会拼成消息 / Fragments that do not cover the total exactly
// are dropped, never completed.
TEST(radio_reassembly_rejects)
{
  uint8_t buffer[kMaxMessage];
  Reassembler r(buffer, sizeof(buffer));
  uint8_t p[255] = {kCommand, 1, 0, 1, 500 & 0xFF, 500 >> 8};
  CHECK(r.Add(p, kHeader + 10, kLong) ==
        Result::REJECTED);  // 声称 500 只带 10 / claims 500, carries 10
  p[3] = 2;
  p[4] = 100;
  p[5] = 0;
  CHECK(r.Add(p, kHeader + 100, kLong) ==
        Result::REJECTED);  // 一片装得下却说两片 / two for one
  p[4] = 300 & 0xFF;
  p[5] = 300 >> 8;
  CHECK(r.Add(p, kHeader + 100, kLong) ==
        Result::REJECTED);  // 非末片太短 / short non-last
  p[2] = 2;
  CHECK(r.Add(p, kHeader + 51, kLong) == Result::REJECTED);  // 序号超出 / index out
  Reassembler small(buffer, 100);
  p[2] = 0;
  p[3] = 1;
  p[4] = 101;
  p[5] = 0;
  CHECK(small.Add(p, kHeader + 101, kLong) ==
        Result::REJECTED);                        // 超过缓冲 / above buffer
  CHECK(r.Add(p, 3, kLong) == Result::REJECTED);  // 短于包头 / short header
}

// 拼齐后同一消息的分片都是重复的，第 0 片也一样；序号变了才开始新消息 / After a message
// completes all its fragments are duplicates, fragment 0 too; another sequence starts a
// new message.
TEST(radio_reassembly_resend_tail)
{
  uint8_t buffer[kMaxMessage];
  Reassembler r(buffer, sizeof(buffer));
  const auto a = Fragments(Message(1021, 4), kCommand, 7, kLong);
  for (size_t i : {0, 1, 3, 4})
  {
    CHECK(Add(r, a[i], kLong) == Result::INCOMPLETE);  // 第 2 片丢了 / fragment 2 lost
  }
  CHECK(Add(r, a[0], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, a[1], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, a[2], kLong) == Result::COMPLETE);
  CHECK(Add(r, a[3], kLong) == Result::DUPLICATE);
  CHECK(Add(r, a[4], kLong) == Result::DUPLICATE);
  for (size_t i = 0; i < 5; ++i)
  {
    CHECK(Add(r, a[i], kLong) == Result::DUPLICATE);
  }
  r.Reset();  // 会话结束 / the session ended
  for (size_t i = 0; i < 4; ++i)
  {
    CHECK(Add(r, a[i], kLong) == Result::INCOMPLETE);
  }
  CHECK(Add(r, a[4], kLong) == Result::COMPLETE);
  // 另一条消息的分片丢掉拼了一半的消息 / Another message drops the half-assembled one.
  const auto b = Fragments(Message(500, 5), kCommand, 8, kLong);
  const auto c = Fragments(Message(500, 6), kCommand, 9, kLong);
  CHECK(Add(r, b[0], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, c[1], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, b[1], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, b[2], kLong) == Result::INCOMPLETE);
  CHECK(Add(r, b[0], kLong) == Result::COMPLETE);
}

TEST(radio_ping)
{
  uint8_t p[16];
  const uint8_t n = BuildPing(kPing, 4, 0xBEEF, p);
  CHECK_EQ(n, 8);
  uint16_t session = 0;
  bool renew_only = true;
  CHECK(ParsePing(p, n, session) && session == 0xBEEF);
  CHECK(ParsePing(p, n, session, renew_only) && session == 0xBEEF && !renew_only);
  CHECK(!ParsePing(p, n - 1, session));

  const uint8_t n2 = BuildPing(kPing, 5, 0x1234, p, true);
  CHECK_EQ(n2, 9);
  CHECK(ParsePing(p, n2, session, renew_only) && session == 0x1234 && renew_only);
  CHECK(!ParsePing(p, n2, session));  // 2-arg remains strict 2-byte PING/PONG
  p[8] = 0x02U;                       // non-zero reserved flag bit must be rejected
  CHECK(!ParsePing(p, n2, session, renew_only));
}

// R1..R5，时间按 32 位回绕 / R1..R5, with time wrapping at 32 bits.
TEST(radio_remote_lease)
{
  using Event = RemoteLease::Event;
  RemoteLease lease;
  CHECK(!lease.OnCommand(0));                // R5
  CHECK(lease.OnPing(0, 0) == Event::NONE);  // 没有会话 / no session
  CHECK(lease.OnPing(7, 10) == Event::REPLACED);
  CHECK(lease.OnPing(7, 20) == Event::NONE);  // 心跳 / heartbeat
  CHECK(lease.OnCommand(30));
  CHECK(lease.OnPing(8, 40) == Event::REPLACED);  // R2
  CHECK(lease.OnPing(0, 50) == Event::ENDED);     // R1
  CHECK(!lease.OnCommand(60));                    // R5
  CHECK(lease.OnPing(9, 1'000) == Event::REPLACED);
  CHECK(lease.OnCommand(2'000'000));  // R3 续租 / renews
  CHECK(lease.Tick(2'000'000 + 3'000'000 - 1) == Event::NONE);
  CHECK(lease.Tick(2'000'000 + 3'000'000) == Event::ENDED);
  CHECK(lease.OnPing(10, 0xFFFFFF00U) == Event::REPLACED);
  CHECK(lease.Tick(0x100U) == Event::NONE);
}

// H1..H3；会话号跨 16 位回绕仍不为 0 / H1..H3; ids stay non-zero across the 16-bit wrap.
TEST(radio_host_session)
{
  using Action = HostSession::Action;
  HostSession host;
  CHECK(host.OnCommand(0));  // H1
  const uint16_t first = host.Session();
  CHECK(first != 0 && !host.OnCommand(10));
  host.OnSent(10);
  CHECK(host.Tick(10 + 1'000'000 - 1) == Action::NONE);
  CHECK(host.Tick(10 + 1'000'000) == Action::HEARTBEAT);  // H2
  CHECK(host.Tick(10 + 5'000'000) == Action::END);        // H3
  CHECK(host.OnCommand(20'000'000) && host.Session() != first);
  CHECK(host.OnDisconnect() && !host.OnDisconnect());
  bool nonzero = true;
  for (int i = 0; i < 70'000 && nonzero; ++i)
  {
    nonzero = host.OnCommand(30'000'000) && host.Session() != 0;
    (void)host.OnDisconnect();
  }
  CHECK(nonzero);
}

// 主机等多久取决于这个估计，文档没有给它的公式。这里只测它的性质：盖得住事务本身（一次
// SWD 事务 8 + 1 + 3 + 1 + 33 = 46 位），随事务数和时钟成比例，命令自己的等待照算；
// SWJ_Pins 的等待按 CMSIS-DAP 的上限 3 s 计。 / How long the host waits depends on this
// estimate, and the documents give no formula for it. So only its properties are tested:
// it covers the transactions themselves (one SWD transaction is 8 + 1 + 3 + 1 + 33 = 46
// bits), scales with their number and the clock, and counts the command's own wait; the
// wait of SWJ_Pins counts up to CMSIS-DAP's limit of 3 s.
TEST(radio_execution_us)
{
  const uint8_t transfer[] = {0x05, 0, 10};
  const uint32_t ten = ExecutionUs(transfer, sizeof(transfer), 1'000'000);
  CHECK(ten >= 46U * 10U);
  const uint8_t twice[] = {0x05, 0, 20};
  CHECK_EQ(ExecutionUs(twice, sizeof(twice), 1'000'000), 2U * ten);
  CHECK_EQ(ExecutionUs(transfer, sizeof(transfer), 2'000'000), ten / 2U);
  const uint8_t block[] = {0x06, 0, 0x00, 0x01, 0x0F};  // 256 次 / 256 transactions
  CHECK(ExecutionUs(block, sizeof(block), 4'000'000) >= 46U * 256U / 4U);
  const uint8_t delay[] = {0x09, 0xE8, 0x03};
  CHECK_EQ(ExecutionUs(delay, sizeof(delay), 1'000'000), 1000U);
  const uint8_t pins[] = {0x10, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF};
  CHECK_EQ(ExecutionUs(pins, sizeof(pins), 1'000'000), 3'000'000U);
  const uint8_t clock[] = {0x11, 0x40, 0x42, 0x0F, 0x00};
  CHECK_EQ(SwjClockHz(clock, sizeof(clock)), 1'000'000U);
}

// 估计封顶 3 s：转发时主循环阻塞，请求里的计数没有检查，时钟也可能很慢。常用时钟下合法的
// 最长命令（1024 字节的包，255 个字）不受影响 / The estimate stops at 3 s: the main loop
// blocks while forwarding, the count in a request is unchecked and the clock may be very
// slow. The longest legal commands (a packet of 1024 bytes, 255 words) at normal clocks
// are not affected.
TEST(radio_execution_us_is_bounded)
{
  const uint8_t words[] = {0x06, 0, 0xFF, 0x00, 0x0F};
  CHECK_EQ(ExecutionUs(words, sizeof(words), 500'000), 46'920U);
  CHECK_EQ(ExecutionUs(words, sizeof(words), 100'000), 234'600U);
  const uint8_t transfer[] = {0x05, 0, 0xFF};
  CHECK_EQ(ExecutionUs(transfer, sizeof(transfer), 1'000'000), 23'460U);
  const uint8_t reset[] = {0x0A};
  CHECK_EQ(ExecutionUs(reset, sizeof(reset), 500'000), 500'000U);
  const uint8_t pins[] = {0x10, 0, 0, 0xC0, 0xC6, 0x2D, 0x00};  // 3 s
  CHECK_EQ(ExecutionUs(pins, sizeof(pins), 500'000), 3'000'000U);

  // 坏的计数：默认时钟下不封顶时是 12 s / A malformed count: 12 s at the default clock
  // without the cap.
  const uint8_t block[] = {0x06, 0, 0xFF, 0xFF, 0x0F};
  CHECK_EQ(ExecutionUs(block, sizeof(block), 500'000), 3'000'000U);
  // 很慢的时钟，有的乘积放不进 32 位 / Very slow clocks; some products do not fit 32
  // bits.
  CHECK_EQ(ExecutionUs(transfer, sizeof(transfer), 1'000), 3'000'000U);
  CHECK_EQ(ExecutionUs(transfer, sizeof(transfer), 1), 3'000'000U);
  CHECK_EQ(ExecutionUs(block, sizeof(block), 1), 3'000'000U);
}

TEST(radio_settings_replay)
{
  SettingsReplay replay;
  const uint8_t clock1[] = {0x11, 1, 0, 0, 0};
  const uint8_t clock2[] = {0x11, 2, 0, 0, 0};
  const uint8_t config[] = {0x04, 0, 0x40, 0, 0, 0};
  const uint8_t transfer[] = {0x05, 0, 1, 0x02};
  replay.Note(clock1, sizeof(clock1));
  replay.Note(transfer, sizeof(transfer));
  replay.Note(clock2, sizeof(clock2));
  replay.Note(config, sizeof(config));
  CHECK(replay.Size(0) == sizeof(clock2) &&
        replay.Data(0)[1] == 2);  // 保留最后一条 / last kept
  CHECK_EQ(replay.Size(1), sizeof(config));
  CHECK_EQ(replay.Size(2), 0);
}

TEST(radio_channel_packet)
{
  uint8_t packet[16];
  CHECK_EQ(BuildChannel(kChannel, 7, 0x1234, 150, packet), 9);
  uint16_t session = 0;
  uint8_t channel = 0;
  CHECK(ParseChannel(packet, 9, session, channel));
  CHECK(session == 0x1234 && channel == 150);
  CHECK(!ParseChannel(packet, 8, session, channel));
  CHECK(!ParseChannel(nullptr, 9, session, channel));

  uint8_t ack[16];
  CHECK_EQ(BuildChannel(kChannelAck, 7, 0x1234, 150, ack), 9);
  CHECK(ParseChannel(ack, 9, session, channel));
  CHECK(session == 0x1234 && channel == 150);

  uint8_t bad_kind[16];
  std::memcpy(bad_kind, packet, 9);
  bad_kind[0] = kPing;
  CHECK(!ParseChannel(bad_kind, 9, session, channel));

  uint8_t bad_frag[16];
  std::memcpy(bad_frag, packet, 9);
  bad_frag[2] = 1U;
  CHECK(!ParseChannel(bad_frag, 9, session, channel));

  uint8_t bad_count[16];
  std::memcpy(bad_count, packet, 9);
  bad_count[3] = 2U;
  CHECK(!ParseChannel(bad_count, 9, session, channel));

  uint8_t bad_len[16];
  std::memcpy(bad_len, packet, 9);
  bad_len[4] = 4U;
  CHECK(!ParseChannel(bad_len, 9, session, channel));
}

// 频点：0.5 MHz 一格，2402.0–2481.5 MHz，越界落到 F；F 是 2448.5 MHz / Frequencies: 0.5
// MHz steps over 2402.0–2481.5 MHz, out of range maps to F; F is 2448.5 MHz.
TEST(radio_channel_plan)
{
  CHECK_EQ(ChannelHz(0), 2'402'000'000U);
  CHECK_EQ(ChannelHz(159), 2'481'500'000U);
  CHECK_EQ(kControlChannel, 93);
  CHECK_EQ(ChannelHz(93), 2'448'500'000U);
  CHECK_EQ(ChannelHz(160), 2'448'500'000U);
  CHECK_EQ(ChannelHz(0xFF), 2'448'500'000U);
}

// 测量与选点：忙碌低者胜，平均 RSSI 破平局；拉黑的点不选；没有测量时没有最好的点 /
// Measurement and choice: lower busy wins, lower mean breaks a tie; banned points are
// skipped; no measurement means no best point.
TEST(radio_channel_table)
{
  RssiMeter meter;
  CHECK_EQ(meter.Result().busy, 200);
  meter.Add(-200);  // -100 dBm
  meter.Add(-160);  // -80 dBm，忙 / busy
  CHECK(meter.Result().busy == 100 && meter.Result().mean_dbm == -90);

  ChannelTable table;
  CHECK(!table.Scanned() && table.Best(0) == 0xFF);
  table.Record(10, {20, -90});
  table.Record(30, {5, -80});
  table.Record(31, {5, -95});
  table.Record(160, {0, -100});  // 越界忽略 / out of range ignored
  CHECK(table.Scanned() && table.Measured(30) && !table.Measured(11));
  CHECK_EQ(table.Best(0), 31);
  table.Ban(31, 1000);
  CHECK(table.Banned(31, 1000) && table.Banned(28, 1000) && !table.Banned(27, 1000));
  CHECK_EQ(table.Best(1000), 10);  // 30 离得太近 / 30 is too close
  // 10 分钟后解禁 / The ban ends after 10 minutes.
  CHECK(table.Banned(31, 1000 + 600'000'000 - 1));
  CHECK(!table.Banned(31, 1000 + 600'000'000) && table.Best(1000 + 600'000'000) == 31);
  for (uint8_t i = 0; i < 9; ++i)
  {
    table.Ban(static_cast<uint8_t>(i * 10U), 0);  // 8 项，最早的被挤掉 / 8 entries, the
                                                  // oldest drops out
  }
  CHECK(!table.Banned(0, 1) && table.Banned(80, 1));
  table.Merge(30, {2, -70});  // 留较差的 / the worse stays
  CHECK(table.Sample(30).busy == 5 && table.Sample(30).mean_dbm == -70);
  table.Merge(40, {7, -90});
  CHECK(table.Measured(40) && table.Sample(40).busy == 7);
  table.ClearSamples();
  CHECK(!table.Scanned() && table.Banned(80, 1));
}

// 拉黑只算 10 分钟，过了 32 位微秒的回绕（约 71 分钟）也不回来，中间没人问过也一样 / A
// ban lasts 10 minutes, so it does not come back past the wrap of 32-bit microseconds
// (about 71 minutes), even when nobody asked in between.
TEST(radio_ban_stays_over_past_the_wrap)
{
  constexpr uint64_t kWrap = 1ULL << 32;
  ChannelTable table;
  table.Record(31, {5, -95});
  table.Ban(31, 1000);
  CHECK(!table.Banned(31, 1000 + kWrap));
  CHECK(!table.Banned(31, 1000 + kWrap + 600'000'000 - 1));
  CHECK_EQ(table.Best(1000 + kWrap), 31);
  // 问过不改变答案 / Asking does not change the answer.
  const ChannelTable& asked = table;
  table.Ban(31, kWrap);
  CHECK(asked.Banned(31, kWrap + 600'000'000 - 1));
  CHECK(asked.Banned(31, kWrap + 600'000'000 - 1));
  CHECK(!asked.Banned(31, kWrap + 600'000'000));
}

// 每 200 次往返看一次，重发多于 10 次算差 / Every 200 exchanges; more than 10 retried
// ones is bad.
TEST(radio_retry_window)
{
  RetryWindow window;
  for (int i = 0; i < 199; ++i)
  {
    CHECK(!window.Add(i < 11));
  }
  CHECK(window.Add(false));  // 11 次重发 / 11 retried
  for (int i = 0; i < 200; ++i)
  {
    CHECK(!window.Add(i < 10));  // 10 次不算差 / 10 is not bad
  }
}
