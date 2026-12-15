// SPDX-License-Identifier: Apache-2.0
// 采样器对着 ADIv5 的 posted 读模型跑（docs/protocol.md 3.5）：相邻的字合成一次突发；
// 失败的帧留下证据，后面的帧才恢复，一秒最多恢复一次；错过的节拍算跳过，不补。
//
// The sampler against an ADIv5 posted-read model (docs/protocol.md 3.5): adjacent words
// become one burst; a failed frame keeps the evidence and a later frame recovers, at most
// once per second; missed ticks count as skipped and are not made up.
#include "xrdap/vendor/sampler.hpp"

#include <cstdint>
#include <vector>

#include "fixture.hpp"
#include "test_clock.hpp"
#include "xrdap/vendor/mem_ap.hpp"

namespace
{
using XrDap::Vendor::FrameRing;
using XrDap::Vendor::Get16;
using XrDap::Vendor::Get32;
using XrDap::Vendor::Item;
using XrDap::Vendor::MemAp;
using XrDap::Vendor::Sampler;
using XrDapTest::ModelSwd;
using XrDapTest::NullTimer;
using XrDapTest::WordAt;

constexpr uint32_t kAddr = 0x08000000U;
constexpr uint32_t kPeriodUs = 10000U;

// 帧的格式（docs/protocol.md 3.5）：节拍号在 0，状态位图在 10，8 个条目以内值从 11 起 /
// The frame format (docs/protocol.md 3.5): tick at 0, status bitmap at 10, and with up
// to 8 items the values from 11.
constexpr unsigned kBitmap = 10U;
constexpr unsigned kValues = 11U;

struct Rig
{
  ModelSwd swd;
  MemAp mem{swd};
  Sampler sampler{mem, +[](void*, uint32_t) { return true; }, nullptr};
  NullTimer timer;
  uint8_t frame[64] = {};

  void Start(const std::vector<Item>& items)
  {
    // 跳过 SUB_START 的头，采样器只收条目 / Past the SUB_START head: the sampler takes
    // only the items.
    const auto request = XrDapTest::SubStart(kPeriodUs, 0U, items);
    const XrDap::Vendor::SubItemList list = {request.data() + 8,
                                             request.data() + request.size(),
                                             static_cast<uint16_t>(items.size())};
    CHECK_EQ(sampler.Start(list, kPeriodUs, false, 1U), 0x00U);
  }

  // 节拍 0 不用等 / Tick 0 needs no wait.
  FrameRing::Taken SampleNow()
  {
    sampler.Sample(timer);
    return sampler.TakeFrames(frame, sizeof(frame), false);
  }

  FrameRing::Taken Tick(uint32_t elapsed = 1U)
  {
    sampler.OnTickIsr(elapsed);
    return SampleNow();
  }
};

void CheckTwoWords(const Rig& r, const Item& a, const Item& b)
{
  CHECK_EQ(r.frame[kBitmap], 0U);
  CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(a.ap, a.base));
  CHECK_EQ(Get32(r.frame + kValues + 4U), ModelSwd::Value(b.ap, b.base));
}

// 目标不在了：第一帧失败，第二帧试了一次恢复也失败 / The target is gone: the first frame
// fails, and the second tries one recovery, which fails too.
void LoseTheTarget(Rig& r)
{
  r.Start({WordAt(kAddr)});
  (void)r.SampleNow();
  r.swd.missing = true;
  (void)r.Tick();
  (void)r.Tick();
  CHECK_EQ(r.swd.resets, 1U);
}
}  // namespace

TEST(AFailedFrameKeepsTheEvidence)
{
  Rig r;
  r.Start({WordAt(kAddr)});
  (void)r.SampleNow();
  r.swd.desynced = true;
  const auto got = r.Tick();
  CHECK_EQ(got.frames, 1U);
  CHECK_EQ(got.bytes, 15U);
  CHECK_EQ(Get32(r.frame), 1U);
  CHECK_EQ(r.frame[kBitmap], 1U);
  CHECK_EQ(Get32(r.frame + kValues), 0U);
  CHECK_EQ(r.swd.resets, 0U);
}

// 恢复只重新进 SWD，失败的那一帧不补读 / Recovery only re-enters SWD; the failed frame is
// not read again.
TEST(TheNextFrameRecoversOnce)
{
  Rig r;
  r.Start({WordAt(kAddr)});
  (void)r.SampleNow();
  r.swd.desynced = true;
  (void)r.Tick();
  const auto got = r.Tick();
  CHECK_EQ(got.frames, 1U);
  CHECK_EQ(Get32(r.frame), 2U);
  CHECK_EQ(r.frame[kBitmap], 0U);
  CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));
  CHECK_EQ(r.swd.resets, 1U);
  CHECK_EQ(r.swd.enters, 1U);
  CHECK_EQ(r.swd.memory_reads.load(), 2U);
}

// 反复读可能有外设副作用，所以目标不在时一秒最多恢复一次（sampler.cpp）/ Repeated reads
// can have peripheral side effects, so while the target is gone recovery runs at most
// once per second (sampler.cpp).
TEST(RecoveryRunsAtMostOncePerSecond)
{
  Rig r;
  LoseTheTarget(r);
  for (int i = 0; i < 5; ++i)
  {
    (void)r.Tick();
    CHECK_EQ(r.frame[kBitmap], 1U);
  }
  XrDapTest::AdvanceClockUs(999999U);
  (void)r.Tick();
  CHECK_EQ(r.swd.resets, 1U);
}

TEST(RecoveryRunsAgainAfterASecond)
{
  Rig r;
  LoseTheTarget(r);
  XrDapTest::AdvanceClockUs(1000000U);
  (void)r.Tick();
  CHECK_EQ(r.swd.resets, 2U);
}

TEST(AdjacentWordsShareOneTarWrite)
{
  Rig r;
  const Item a = WordAt(kAddr);
  const Item b = WordAt(kAddr + 4U);
  r.Start({a, b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 1U);
  CheckTwoWords(r, a, b);
}

TEST(WordsAcrossThe1KiBWindowTakeTwoTarWrites)
{
  Rig r;
  const Item a = WordAt(kAddr + 0x3FCU);
  const Item b = WordAt(kAddr + 0x400U);
  r.Start({a, b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 2U);
  CheckTwoWords(r, a, b);
}

TEST(WordsWithAGapTakeTwoTarWrites)
{
  Rig r;
  const Item a = WordAt(kAddr);
  const Item b = WordAt(kAddr + 8U);
  r.Start({a, b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 2U);
  CheckTwoWords(r, a, b);
}

TEST(WordsOnTwoApsTakeTwoTarWrites)
{
  Rig r;
  const Item a = WordAt(kAddr, 0U);
  const Item b = WordAt(kAddr + 4U, 1U);
  r.Start({a, b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 2U);
  CheckTwoWords(r, a, b);
}

TEST(AHalfwordIsNotPartOfABurst)
{
  Rig r;
  const Item a = WordAt(kAddr);
  Item b = WordAt(kAddr + 4U);
  b.size = 2U;
  r.Start({a, b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 2U);
  CHECK_EQ(r.frame[kBitmap], 0U);
  CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, a.base));
  CHECK_EQ(Get16(r.frame + kValues + 4U), ModelSwd::Value(0U, b.base) & 0xFFFFU);
}

// 指针条目多读一次指针，所以是三次 TAR 写 / A pointer item also reads the pointer, so
// there are three TAR writes.
TEST(APointerItemIsNotPartOfABurst)
{
  Rig r;
  Item b = WordAt(kAddr + 4U);
  b.n = 1U;
  r.Start({WordAt(kAddr), b});
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 3U);
  CHECK_EQ(r.frame[kBitmap], 0U);
}

// 第二次读就失败：第一个字还没确认，两个字都算失败，失败的地址不重读 / The second read
// fails: the first word is not confirmed yet, so both count as failed, and the failed
// address is not read again.
TEST(AFaultInABurstFailsEveryUnconfirmedWord)
{
  Rig r;
  r.Start({WordAt(kAddr), WordAt(kAddr + 4U)});
  r.swd.fail_drw = 2U;
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 1U);
  CHECK_EQ(r.frame[kBitmap], 3U);
  CHECK_EQ(r.swd.memory_reads.load(), 1U);
}

TEST(BadRdbuffParityFailsOnlyTheLastWord)
{
  Rig r;
  r.Start({WordAt(kAddr), WordAt(kAddr + 4U)});
  r.swd.parity_rdbuff = true;
  (void)r.SampleNow();
  CHECK_EQ(r.swd.tar_writes, 1U);
  CHECK_EQ(r.frame[kBitmap], 2U);
  CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));
}

TEST(MissedTicksCountAsSkippedAndAreNotMadeUp)
{
  Rig r;
  r.Start({WordAt(kAddr)});
  (void)r.SampleNow();
  const auto got = r.Tick(4U);
  CHECK_EQ(got.frames, 1U);
  CHECK_EQ(Get32(r.frame), 4U);
  CHECK_EQ(got.skipped, 3U);
  CHECK_EQ(got.dropped, 0U);
}

TEST(NoTickNoFrame)
{
  Rig r;
  r.Start({WordAt(kAddr)});
  (void)r.SampleNow();
  CHECK_EQ(r.Tick(0U).frames, 0U);
}

TEST(DiscreteReadsAndCswSelectCacheCutSwdTransactions)
{
  // 1x u32 steady-state tick: 2 SWD transfers (DRW, RDBUFF); SELECT, CSW & TAR cached
  {
    Rig r;
    r.Start({WordAt(kAddr)});
    const unsigned sel_start = r.swd.select_writes;
    const unsigned csw_start = r.swd.csw_writes;
    const unsigned tar_start = r.swd.tar_writes;
    const unsigned tx_start = r.swd.transfers;
    (void)r.SampleNow();  // Tick 0: primes SELECT, CSW & TAR (5 transfers total)
    CHECK_EQ(r.swd.select_writes - sel_start, 1U);
    CHECK_EQ(r.swd.csw_writes - csw_start, 1U);
    CHECK_EQ(r.swd.tar_writes - tar_start, 1U);
    CHECK_EQ(r.swd.transfers - tx_start, 5U);

    const unsigned tx0 = r.swd.transfers;
    const unsigned sel0 = r.swd.select_writes;
    const unsigned csw0 = r.swd.csw_writes;
    const unsigned tar0 = r.swd.tar_writes;
    (void)r.Tick();  // Tick 1: cached SELECT, CSW & TAR -> 2 transfers only
    CHECK_EQ(r.swd.select_writes - sel0, 0U);
    CHECK_EQ(r.swd.csw_writes - csw0, 0U);
    CHECK_EQ(r.swd.tar_writes - tar0, 0U);
    CHECK_EQ(r.swd.transfers - tx0, 2U);
    CHECK_EQ(r.frame[kBitmap], 0U);
    CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));

    // Non-sampling MemAp::Read invalidates TAR/CSW cache; next tick re-issues TAR & CSW
    uint8_t other[4] = {};
    {
      XrDap::Vendor::MemAp::Access access(r.mem);
      CHECK_EQ(r.mem.Read(WordAt(kAddr + 64U), other), XrDap::Vendor::kItemOk);
    }
    const unsigned tar1 = r.swd.tar_writes;
    const unsigned csw1 = r.swd.csw_writes;
    (void)r.Tick();
    CHECK_EQ(r.swd.csw_writes - csw1, 1U);
    CHECK_EQ(r.swd.tar_writes - tar1, 1U);
    CHECK_EQ(r.frame[kBitmap], 0U);
    CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));

    // SWD DRW fault invalidates TAR cache; once link recovers, TAR is written again
    r.swd.fail_drw = r.swd.drw_attempts + 1U;
    (void)r.Tick();
    CHECK_EQ(r.frame[kBitmap], 1U);
    const unsigned tar2 = r.swd.tar_writes;
    (void)r.Tick();
    CHECK_EQ(r.swd.tar_writes - tar2, 1U);
    CHECK_EQ(r.frame[kBitmap], 0U);
    CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));
  }

  // 8x and 16x discrete u32 steady-state ticks: 3N SWD transfers (24 and 48)
  auto check_discrete_n = [](uint16_t n, unsigned expected_tx)
  {
    Rig r;
    std::vector<Item> items;
    items.reserve(n);
    for (uint16_t i = 0; i < n; ++i)
    {
      items.push_back(WordAt(kAddr + i * 64U));
    }
    r.Start(items);
    uint8_t big_frame[128] = {};
    r.sampler.Sample(r.timer);
    auto t0 = r.sampler.TakeFrames(big_frame, sizeof(big_frame), false);
    CHECK_EQ(t0.frames, 1U);

    const unsigned tx0 = r.swd.transfers;
    const unsigned sel0 = r.swd.select_writes;
    const unsigned csw0 = r.swd.csw_writes;
    r.sampler.OnTickIsr(1U);
    r.sampler.Sample(r.timer);
    auto t1 = r.sampler.TakeFrames(big_frame, sizeof(big_frame), false);
    CHECK_EQ(t1.frames, 1U);
    CHECK_EQ(r.swd.select_writes - sel0, 0U);
    CHECK_EQ(r.swd.csw_writes - csw0, 0U);
    CHECK_EQ(r.swd.transfers - tx0, expected_tx);
    const unsigned bm = (n + 7U) / 8U;
    for (unsigned b = 0U; b < bm; ++b)
    {
      CHECK_EQ(big_frame[kBitmap + b], 0U);
    }
    for (uint16_t i = 0; i < n; ++i)
    {
      CHECK_EQ(Get32(big_frame + kBitmap + bm + i * 4U),
               ModelSwd::Value(0U, kAddr + i * 64U));
    }
  };
  check_discrete_n(8U, 24U);
  check_discrete_n(16U, 48U);

  // DRW fault inside 4-item discrete ReadDiscrete leaves earlier items valid and never
  // re-reads the faulting item (ADIv5 strict TAR -> DRW -> RDBUFF per item).
  {
    Rig r;
    std::vector<Item> items;
    for (uint16_t i = 0; i < 4U; ++i)
    {
      items.push_back(WordAt(kAddr + i * 64U));
    }
    r.Start(items);
    (void)r.SampleNow();
    const unsigned reads_before = r.swd.memory_reads.load();
    r.swd.addresses.clear();
    r.swd.fail_drw = r.swd.drw_attempts +
                     3U;  // items 0 & 1 complete, DRW[2] faults before memory read
    (void)r.Tick();
    CHECK_EQ(r.frame[kBitmap], 0x04U);
    CHECK_EQ(r.swd.memory_reads.load() - reads_before, 3U);
    CHECK_EQ(Get32(r.frame + kValues), ModelSwd::Value(0U, kAddr));
    CHECK_EQ(Get32(r.frame + kValues + 4U), ModelSwd::Value(0U, kAddr + 64U));
    CHECK_EQ(Get32(r.frame + kValues + 8U), 0U);
    CHECK_EQ(Get32(r.frame + kValues + 12U), ModelSwd::Value(0U, kAddr + 192U));
  }

  // Stop() + intervening MemAp command invalidates cached SELECT and CSW
  {
    Rig r;
    r.Start({WordAt(kAddr)});
    (void)r.SampleNow();
    const unsigned sel_before = r.swd.select_writes;
    r.sampler.Stop();
    uint8_t buf[4] = {};
    {
      MemAp::Access access(r.mem);
      CHECK_EQ(r.mem.Read(WordAt(kAddr + 64U), buf), 0U);
    }
    CHECK(r.swd.select_writes > sel_before);
  }

  // UINT32_MAX tick must not wrap 32-bit (step.tick + phase) and collide disjoint phases
  {
    Rig r;
    std::vector<uint8_t> body;
    XrDapTest::AppendItem(body, WordAt(kAddr), 1U);
    XrDapTest::AppendLe(body, 3U, 2U);
    XrDapTest::AppendLe(body, 0U, 2U);
    XrDapTest::AppendItem(body, WordAt(kAddr + 64U), 2U);
    XrDapTest::AppendLe(body, 3U, 2U);
    XrDapTest::AppendLe(body, 1U, 2U);
    const XrDap::Vendor::SubItemList list = {body.data(), body.data() + body.size(), 2U};
    CHECK_EQ(r.sampler.Start(list, kPeriodUs, false, 1U), 0x00U);
    (void)r.SampleNow();  // tick 0: item 0 only (15 B)
    (void)r.Tick(0x7FFFFFFFU);
    (void)r.Tick(0x7FFFFFFFU);
    const auto got_max = r.Tick(1U);  // tick 0xFFFFFFFFU
    CHECK_EQ(got_max.frames, 1U);
    CHECK_EQ(Get32(r.frame), 0xFFFFFFFFU);
    CHECK_EQ(got_max.bytes,
             15U);  // item 0 due (UINT32_MAX % 3 == 0), item 1 (phase=1) NOT due
  }

  // Failed items leave strictly zero payload (no stale bytes from wrapped non-zero
  // FrameRing slots)
  auto fill_ring = [](Rig& r)
  {
    for (unsigned i = 0U; i < 1200U; ++i)
    {
      (void)r.Tick();
    }
  };
  {
    // Contiguous ReadWords partial failure after wrapping FrameRing with non-zero reads
    Rig r;
    r.Start({WordAt(kAddr), WordAt(kAddr + 4U), WordAt(kAddr + 8U)});
    (void)r.SampleNow();
    fill_ring(r);
    CHECK_EQ(r.frame[kBitmap], 0x00U);
    CHECK(Get32(r.frame + kValues + 4U) != 0U);
    r.swd.fail_drw = r.swd.drw_attempts + 2U;  // fail after first word
    (void)r.Tick();
    CHECK((r.frame[kBitmap] & 0x06U) == 0x06U);
    CHECK_EQ(Get32(r.frame + kValues + 4U), 0U);
    CHECK_EQ(Get32(r.frame + kValues + 8U), 0U);
  }
  {
    // Discrete ReadDiscrete failure after wrapping FrameRing with non-zero reads
    Rig r;
    r.Start({WordAt(kAddr), WordAt(kAddr + 64U), WordAt(kAddr + 128U)});
    (void)r.SampleNow();
    fill_ring(r);
    CHECK(Get32(r.frame + kValues + 4U) != 0U);
    r.swd.fail_drw = r.swd.drw_attempts + 2U;  // item 1 fails
    (void)r.Tick();
    CHECK((r.frame[kBitmap] & 0x02U) != 0U);
    CHECK_EQ(Get32(r.frame + kValues + 4U), 0U);
  }
  {
    // ReadItem single failure (null pointer chain) leaves zero payload after wrapped
    // non-zero reads
    Rig r;
    Item ptr = WordAt(0x20000008U);
    ptr.n = 1U;
    ptr.deref[0] = 0;
    r.Start({WordAt(kAddr), ptr});
    (void)r.SampleNow();
    fill_ring(r);
    CHECK(Get32(r.frame + kValues + 4U) != 0U);
    // Make deref read at 0x20000008U return 0 -> kItemNull while kAddr stays valid
    r.swd.value_bias = 0U - ModelSwd::Value(0U, 0x20000008U);
    (void)r.Tick();
    CHECK_EQ(r.frame[kBitmap], 0x02U);
    CHECK_EQ(Get32(r.frame + kValues + 4U), 0U);
  }
  {
    // Sampling AP 0xFF must not collide with cached_ap_ uninitialized sentinel (both
    // SampleFast and generic SampleTick paths).
    struct SwdAp255Proxy final : public LibXR::Debug::Swd
    {
      ModelSwd inner;
      uint32_t last_seen_apsel = 0U;

      LibXR::ErrorCode SetClockHz(uint32_t hz) override { return inner.SetClockHz(hz); }
      void Close() override { inner.Close(); }
      LibXR::ErrorCode EnterSwd() override { return inner.EnterSwd(); }
      LibXR::ErrorCode LineReset() override { return inner.LineReset(); }
      void IdleClocks(uint32_t cycles) override { inner.IdleClocks(cycles); }
      LibXR::ErrorCode SeqWriteBits(uint32_t bits, const uint8_t* data) override
      {
        return inner.SeqWriteBits(bits, data);
      }
      LibXR::ErrorCode SeqReadBits(uint32_t bits, uint8_t* data) override
      {
        return inner.SeqReadBits(bits, data);
      }
      LibXR::ErrorCode Transfer(const LibXR::Debug::SwdProtocol::Request& req,
                                LibXR::Debug::SwdProtocol::Response& resp) override
      {
        if (req.port == LibXR::Debug::SwdProtocol::Port::DP && req.addr2b == 2U &&
            !req.rnw)
        {
          last_seen_apsel = req.wdata >> 24U;
          LibXR::Debug::SwdProtocol::Request mapped = req;
          if (last_seen_apsel == 0xFFU)
          {
            mapped.wdata = (mapped.wdata & 0x00FFFFFFU) | (1U << 24U);
          }
          return inner.Transfer(mapped, resp);
        }
        return inner.Transfer(req, resp);
      }
    };

    SwdAp255Proxy proxy;
    MemAp mem(proxy);
    Sampler sampler(mem, +[](void*, uint32_t) { return true; }, nullptr);
    NullTimer timer;
    uint8_t frame[64] = {};

    // 1. SampleFast kSingleWord path on AP 0xFF
    const Item ap255_word = WordAt(kAddr, 0xFFU);
    const auto req1 = XrDapTest::SubStart(kPeriodUs, 0U, {ap255_word});
    const XrDap::Vendor::SubItemList l1 = {req1.data() + 8U, req1.data() + req1.size(),
                                           1U};
    CHECK_EQ(sampler.Start(l1, kPeriodUs, false, 1U), 0x00U);
    sampler.Sample(timer);
    const auto g1 = sampler.TakeFrames(frame, sizeof(frame), false);
    CHECK_EQ(g1.frames, 1U);
    CHECK_EQ(proxy.last_seen_apsel, 0xFFU);
    CHECK_EQ(frame[kBitmap], 0x00U);
    CHECK_EQ(Get32(frame + kValues), ModelSwd::Value(1U, kAddr));

    // 2. Generic SampleTick path (div = 2 disables SampleFast) on AP 0xFF
    const auto req2 = XrDapTest::SubStart(kPeriodUs, 0U, {ap255_word}, {2U});
    const XrDap::Vendor::SubItemList l2 = {req2.data() + 8U, req2.data() + req2.size(),
                                           1U};
    CHECK_EQ(sampler.Start(l2, kPeriodUs, false, 2U), 0x00U);
    sampler.Sample(timer);
    const auto g2 = sampler.TakeFrames(frame, sizeof(frame), false);
    CHECK_EQ(g2.frames, 1U);
    CHECK_EQ(proxy.last_seen_apsel, 0xFFU);
    CHECK_EQ(frame[kBitmap], 0x00U);
    CHECK_EQ(Get32(frame + kValues), ModelSwd::Value(1U, kAddr));
  }
}
