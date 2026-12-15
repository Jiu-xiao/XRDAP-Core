// SPDX-License-Identifier: Apache-2.0
#include "xrdap/vendor/sampler.hpp"

#include <cstring>

#include "timebase.hpp"

namespace XrDap::Vendor
{
uint64_t SamplerNowUs()
{
  return static_cast<uint64_t>(LibXR::Timebase::GetMicroseconds());
}

namespace
{
void MarkFailed(uint8_t* marks, uint16_t i)
{
  marks[i >> 3] |= static_cast<uint8_t>(1U << (i & 7U));
}

uint32_t GcdU32(uint32_t a, uint32_t b)
{
  while (b != 0U)
  {
    const uint32_t t = a % b;
    a = b;
    b = t;
  }
  return a;
}

uint32_t WorstScheduledFrameBytes(const SubItem* items, uint16_t count)
{
  if (count == 0U)
  {
    return 0U;
  }
  constexpr uint32_t kMaxExactLcm = 2048U;
  uint32_t lcm = 1U;
  bool exact = true;
  for (uint16_t i = 0; i < count; ++i)
  {
    const uint32_t d = items[i].div;
    const uint32_t g = GcdU32(lcm, d);
    const uint64_t next = static_cast<uint64_t>(lcm / g) * d;
    if (next > kMaxExactLcm)
    {
      exact = false;
      break;
    }
    lcm = static_cast<uint32_t>(next);
  }
  if (exact)
  {
    uint32_t worst = 0U;
    for (uint32_t t = 0U; t < lcm; ++t)
    {
      uint16_t due = 0U;
      uint32_t val_bytes = 0U;
      for (uint16_t i = 0; i < count; ++i)
      {
        if ((t + items[i].phase) % items[i].div == 0U)
        {
          ++due;
          val_bytes += items[i].item.size;
        }
      }
      if (due != 0U)
      {
        const uint32_t f = 10U + ((due + 7U) / 8U) + val_bytes;
        if (f > worst)
        {
          worst = f;
        }
      }
    }
    return worst;
  }
  // LCM 过大时的保守无堆栈上界：每个不同的 div 只取最重的一个 phase，然后跨 div 相加。
  uint16_t worst_due = 0U;
  uint32_t worst_vals = 0U;
  for (uint16_t i = 0; i < count; ++i)
  {
    const uint16_t d = items[i].div;
    bool seen_div = false;
    for (uint16_t p = 0; p < i; ++p)
    {
      if (items[p].div == d)
      {
        seen_div = true;
        break;
      }
    }
    if (seen_div)
    {
      continue;
    }
    uint16_t max_div_due = 0U;
    uint32_t max_div_vals = 0U;
    for (uint16_t j = i; j < count; ++j)
    {
      if (items[j].div != d)
      {
        continue;
      }
      const uint16_t ph = items[j].phase;
      uint16_t ph_due = 0U;
      uint32_t ph_vals = 0U;
      for (uint16_t k = i; k < count; ++k)
      {
        if (items[k].div == d && items[k].phase == ph)
        {
          ++ph_due;
          ph_vals += items[k].item.size;
        }
      }
      if (ph_due > max_div_due)
      {
        max_div_due = ph_due;
      }
      if (ph_vals > max_div_vals)
      {
        max_div_vals = ph_vals;
      }
    }
    worst_due = static_cast<uint16_t>(worst_due + max_div_due);
    worst_vals += max_div_vals;
  }
  return (worst_due == 0U) ? 0U : (10U + ((worst_due + 7U) / 8U) + worst_vals);
}
}  // namespace

uint8_t SamplerCore::ApplyItems(uint16_t count, uint32_t period_us, bool stop_on_full,
                                uint32_t session)
{
  const uint32_t worst = WorstScheduledFrameBytes(items_, count);
  if (worst == 0U || worst > kMaxSubReadFrameBytes ||
      worst + FrameRing::kHdrBytes > kRingBytes)
  {
    return kStatusResource;
  }
  MemAp::Access access(mem_);
  mem_.ResetCache();
  cached_ap_ = MemAp::ApState{};
  cached_ap_set_ = false;
  cached_csw_epoch_ = mem_.CswEpoch();
  count_ = count;
  period_us_ = period_us;
  stop_on_full_ = stop_on_full;
  session_ = session;
  bool all_div1 = (count > 0U);
  uint16_t all_div1_bytes = 0U;
  for (uint16_t i = 0; i < count; ++i)
  {
    all_div1_bytes = static_cast<uint16_t>(all_div1_bytes + items_[i].item.size);
    if (items_[i].div != 1U)
    {
      all_div1 = false;
    }
  }
  all_div1_ = all_div1;
  all_div1_values_size_ = all_div1_bytes;

  // 开始时读一次各 AP 的 CSW，采样期间不再重读 / Every AP's CSW is read once at the
  // start and not again while sampling.
  bool ok = true;
  csw_count_ = 0U;
  for (uint16_t i = 0; i < count_; ++i)
  {
    const uint8_t ap = items_[i].item.ap;
    if (FindCsw(ap) != nullptr)
    {
      continue;
    }
    if (csw_count_ >= kMaxAps)
    {
      return kStatusResource;
    }
    ApCsw& dst = csw_[csw_count_++];
    dst.ap = ap;
    const auto* state = mem_.EnsureAp(ap);
    dst.valid = state != nullptr;
    dst.base_csw = dst.valid ? state->base_csw : 0U;
    ok = ok && dst.valid;
  }

  fast_mode_ = FastMode::kGeneric;
  fast_ap_ = 0U;
  fast_size_ = 4U;
  fast_bitmap_ = 1U;
  fast_addr_ = 0U;
  if (all_div1 && count > 0U)
  {
    for (uint16_t i = 0; i < count; ++i)
    {
      order_buf_[i] = i;
    }
    const Item& first = items_[0].item;
    const uint8_t ap = first.ap;
    const uint8_t size = first.size;
    const uint32_t addr0 =
        first.base + static_cast<uint32_t>(static_cast<int32_t>(first.final_off));
    bool same_ap_flat = (first.n == 0U);
    for (uint16_t i = 1; i < count && same_ap_flat; ++i)
    {
      const Item& cur = items_[i].item;
      if (cur.ap != ap || cur.n != 0U)
      {
        same_ap_flat = false;
      }
    }
    if (same_ap_flat)
    {
      fast_ap_ = ap;
      fast_addr_ = addr0;
      fast_size_ = size;
      fast_bitmap_ = static_cast<uint16_t>((count + 7U) / 8U);
      if (count == 1U)
      {
        if (size == 4U && (addr0 & 3U) == 0U)
        {
          fast_mode_ = FastMode::kSingleWord;
        }
      }
      else
      {
        const uint16_t window = static_cast<uint16_t>((1024U - (addr0 & 1023U)) / 4U);
        bool contig = (size == 4U && (addr0 & 3U) == 0U && count <= window);
        for (uint16_t i = 1; i < count && contig; ++i)
        {
          const Item& cur = items_[i].item;
          const uint32_t a =
              cur.base + static_cast<uint32_t>(static_cast<int32_t>(cur.final_off));
          if (cur.size != 4U || a != addr0 + static_cast<uint32_t>(i) * 4U)
          {
            contig = false;
          }
        }
        if (contig)
        {
          fast_mode_ = FastMode::kContigWords;
        }
        else if (size == 1U || size == 2U || size == 4U)
        {
          bool discrete_same = ((addr0 & (size - 1U)) == 0U);
          for (uint16_t i = 1; i < count && discrete_same; ++i)
          {
            const Item& cur = items_[i].item;
            const uint32_t a =
                cur.base + static_cast<uint32_t>(static_cast<int32_t>(cur.final_off));
            if (cur.size != size || (a & (size - 1U)) != 0U)
            {
              discrete_same = false;
            }
          }
          if (discrete_same)
          {
            fast_mode_ = FastMode::kDiscreteSame;
          }
        }
      }
    }
  }
  return ok ? kStatusOk : kStatusNoTarget;
}

uint8_t SamplerCore::Configure(const SubItemList& items, uint32_t period_us,
                               bool stop_on_full, uint32_t session)
{
  uint16_t count = 0U;
  items.ForEach([&](const SubItem& sub) { items_[count++] = sub; });
  return ApplyItems(count, period_us, stop_on_full, session);
}

uint8_t SamplerCore::StageItems(const SubItemList& items, bool append)
{
  if (!append)
  {
    staged_count_ = 0U;
  }
  else if (staged_count_ == 0U)
  {
    return kStatusState;
  }
  if (items.count > kMaxItems - staged_count_)
  {
    staged_count_ = 0U;
    return kStatusResource;
  }
  items.ForEach([&](const SubItem& sub) { items_[staged_count_++] = sub; });
  return kStatusOk;
}

uint8_t SamplerCore::ConfigureStaged(uint32_t period_us, bool stop_on_full,
                                     uint32_t session)
{
  const uint16_t total = staged_count_;
  staged_count_ = 0U;
  if (total == 0U)
  {
    return kStatusState;
  }
  uint8_t aps_seen[kMaxAps];
  uint8_t ap_count = 0U;
  for (uint16_t i = 0; i < total; ++i)
  {
    const uint8_t ap = items_[i].item.ap;
    bool found = false;
    for (uint8_t j = 0; j < ap_count; ++j)
    {
      found = found || (aps_seen[j] == ap);
    }
    if (!found)
    {
      if (ap_count >= kMaxAps)
      {
        return kStatusResource;
      }
      aps_seen[ap_count++] = ap;
    }
  }
  return ApplyItems(total, period_us, stop_on_full, session);
}

void SamplerCore::StopTimer(TickTimer& timer)
{
  if (timer_on_)
  {
    timer.Stop();
    timer_on_ = false;
  }
}

void SamplerCore::StartTimer(TickTimer& timer)
{
  timer.Start(period_us_);
  timer_on_ = true;
}

const SamplerCore::ApCsw* SamplerCore::FindCsw(uint8_t ap) const
{
  for (uint8_t i = 0; i < csw_count_; ++i)
  {
    if (csw_[i].ap == ap)
    {
      return &csw_[i];
    }
  }
  return nullptr;
}

template <SamplerCore::FastMode Mode>
#if defined(__GNUC__) || defined(__clang__)
[[gnu::aligned(16)]]
#endif
void SamplerCore::SampleFast(const TickAccount::Step& step, uint64_t now)
{
  uint8_t* const frame = frame_buf_;
  Put32(frame, step.tick);
  Put48(frame + 4, now);
  if (cached_csw_epoch_ != mem_.CswEpoch())
  {
    cached_ap_ = MemAp::ApState{};
    cached_ap_set_ = false;
    cached_csw_epoch_ = mem_.CswEpoch();
  }
  MemAp::ApState& ap = cached_ap_;
  if (!cached_ap_set_ || ap.ap != fast_ap_)
  {
    const ApCsw* csw = FindCsw(fast_ap_);
    ap.ap = fast_ap_;
    ap.base_csw = (csw != nullptr) ? csw->base_csw : 0U;
    ap.valid = (csw != nullptr) && csw->valid;
    ap.written = false;
    ap.tar_valid = false;
    cached_ap_set_ = true;
  }

  if constexpr (Mode == FastMode::kSingleWord)
  {
    uint32_t word = 0U;
    if (ap.valid && mem_.ReadSingleWordFast(ap, fast_addr_, word))
    {
      frame[10] = 0U;
      std::memcpy(frame + 11, &word, 4U);
      ring_.Push(frame, 15U, stop_on_full_, 1U, false);
    }
    else
    {
      frame[10] = 1U;
      std::memset(frame + 11, 0, 4U);
      resync_pending_ = true;
      ap.written = false;
      ap.tar_valid = false;
      ring_.Push(frame, 15U, stop_on_full_, 1U, true);
    }
  }
  else if constexpr (Mode == FastMode::kContigWords)
  {
    uint8_t* const marks = frame + 10;
    std::memset(marks, 0, fast_bitmap_);
    uint8_t* const values = marks + fast_bitmap_;
    const uint16_t confirmed =
        ap.valid ? mem_.ReadWords(ap, fast_addr_, count_, values) : 0U;
    const bool failed = (confirmed != count_);
    if (failed)
    {
      std::memset(values + confirmed * 4U, 0, (count_ - confirmed) * 4U);
      for (uint16_t j = confirmed; j < count_; ++j)
      {
        MarkFailed(marks, j);
      }
      resync_pending_ = true;
      ap.written = false;
      ap.tar_valid = false;
    }
    ring_.Push(frame, static_cast<uint16_t>(10U + fast_bitmap_ + all_div1_values_size_),
               stop_on_full_, static_cast<uint8_t>(fast_bitmap_), failed);
  }
  else if constexpr (Mode == FastMode::kDiscreteSame)
  {
    uint8_t* const marks = frame + 10;
    std::memset(marks, 0, fast_bitmap_);
    uint8_t* values = marks + fast_bitmap_;
    bool failed = false;
    if (!ap.valid)
    {
      std::memset(values, 0, all_div1_values_size_);
      for (uint16_t j = 0U; j < count_; ++j)
      {
        MarkFailed(marks, j);
      }
      resync_pending_ = true;
      ap.written = false;
      ap.tar_valid = false;
      failed = true;
    }
    else
    {
      const MemAp::DiscreteResult res =
          mem_.ReadDiscrete(ap, fast_size_, items_, order_buf_, count_, values);
      if (res.confirmed < res.done)
      {
        std::memset(values + res.confirmed * fast_size_, 0,
                    (res.done - res.confirmed) * fast_size_);
        for (uint16_t j = res.confirmed; j < res.done; ++j)
        {
          MarkFailed(marks, j);
        }
        failed = true;
      }
      if (res.confirmed < count_)
      {
        resync_pending_ = true;
        ap.written = false;
        ap.tar_valid = false;
      }
      if (res.done < count_)
      {
        values += res.done * fast_size_;
        for (uint16_t i = res.done; i < count_; ++i)
        {
          const Item& it = items_[i].item;
          const uint8_t status = mem_.ReadItem(ap, it, values);
          if (status != kItemOk)
          {
            std::memset(values, 0, it.size);
            MarkFailed(marks, i);
            failed = true;
            if (status >= kItemSwdChain && status <= kItemSwdLast)
            {
              resync_pending_ = true;
              ap.written = false;
              ap.tar_valid = false;
            }
          }
          values += it.size;
        }
      }
    }
    ring_.Push(frame, static_cast<uint16_t>(10U + fast_bitmap_ + all_div1_values_size_),
               stop_on_full_, static_cast<uint8_t>(fast_bitmap_), failed);
  }
}

template void SamplerCore::SampleFast<SamplerCore::FastMode::kSingleWord>(
    const TickAccount::Step&, uint64_t);
template void SamplerCore::SampleFast<SamplerCore::FastMode::kContigWords>(
    const TickAccount::Step&, uint64_t);
template void SamplerCore::SampleFast<SamplerCore::FastMode::kDiscreteSame>(
    const TickAccount::Step&, uint64_t);

// 每帧都跑：入口对齐到 16 字节，免得别处代码长度一变，它在取指要等待的 Flash 上（例如
// STM32F1 的 64 位预取行）落到行的后半、每帧慢几微秒。-Os 下 GCC 不管 -falign-functions。
// Runs every frame: the entry is aligned to 16 bytes so that a change in code size
// elsewhere cannot move it to the second half of a fetch line on flash with wait states
// (the 64-bit prefetch lines of the STM32F1) and cost every frame a few microseconds.
// GCC ignores -falign-functions under -Os.
#if defined(__GNUC__) || defined(__clang__)
[[gnu::aligned(16)]]
#endif
void SamplerCore::SampleTick(const TickAccount::Step& step)
{
  if (fast_mode_ != FastMode::kGeneric && !resync_pending_)
  {
    if (step.skipped != 0U)
    {
      ring_.AddSkipped(step.skipped);
    }
    const uint64_t now = SamplerNowUs();
    switch (fast_mode_)
    {
      case FastMode::kSingleWord:
        SampleFast<FastMode::kSingleWord>(step, now);
        return;
      case FastMode::kContigWords:
        SampleFast<FastMode::kContigWords>(step, now);
        return;
      case FastMode::kDiscreteSame:
        SampleFast<FastMode::kDiscreteSame>(step, now);
        return;
      default:
        break;
    }
  }
  uint8_t* const frame = frame_buf_;
  uint16_t* const order = order_buf_;
  uint16_t due = 0U;
  uint16_t values_size = 0U;
  if (all_div1_)
  {
    due = count_;
    values_size = all_div1_values_size_;
    for (uint16_t i = 0; i < due; ++i)
    {
      order[i] = i;
    }
  }
  else
  {
    const uint64_t tick64 = static_cast<uint64_t>(step.tick);
    for (uint16_t i = 0; i < count_; ++i)
    {
      const uint16_t div = items_[i].div;
      bool match = false;
      if (div == 1U)
      {
        match = true;
      }
      else if ((div & (div - 1U)) == 0U)
      {
        match = ((tick64 + items_[i].phase) & static_cast<uint64_t>(div - 1U)) == 0U;
      }
      else
      {
        match = ((tick64 + items_[i].phase) % div) == 0U;
      }
      if (match)
      {
        order[due++] = i;
        values_size += items_[i].item.size;
      }
    }
  }
  if (step.skipped != 0U)
  {
    ring_.AddSkipped(step.skipped);
  }
  if (due == 0U)
  {
    return;
  }

  const uint16_t bitmap = static_cast<uint16_t>((due + 7U) / 8U);
  const uint64_t now = SamplerNowUs();
  Put32(frame, step.tick);
  Put48(frame + 4, now);
  uint8_t* const marks = frame + 10;
  std::memset(marks, 0, bitmap);
  uint8_t* values = marks + bitmap;
  // Preserve the failed frame. Recover before a later frame, at most once per second
  // while the target is unavailable; repeated reads can have peripheral side effects.
  if (resync_pending_ && now >= resync_after_us_)
  {
    resync_after_us_ = now + 1000000U;
    if (mem_.Resync())
    {
      resync_pending_ = false;
      for (uint8_t i = 0; i < csw_count_; ++i)
      {
        const auto* state = mem_.EnsureAp(csw_[i].ap);
        csw_[i].valid = state != nullptr;
        csw_[i].base_csw = csw_[i].valid ? state->base_csw : 0U;
        resync_pending_ = resync_pending_ || !csw_[i].valid;
      }
    }
  }
  if (cached_csw_epoch_ != mem_.CswEpoch())
  {
    cached_ap_ = MemAp::ApState{};
    cached_ap_set_ = false;
    cached_csw_epoch_ = mem_.CswEpoch();
  }
  MemAp::ApState& ap = cached_ap_;
  for (uint16_t i = 0; i < due;)
  {
    const Item& it = items_[order[i]].item;
    if (!cached_ap_set_ || ap.ap != it.ap)
    {
      const ApCsw* csw = FindCsw(it.ap);
      ap.ap = it.ap;
      ap.base_csw = (csw != nullptr) ? csw->base_csw : 0U;
      ap.valid = (csw != nullptr) && csw->valid;
      ap.written = false;
      ap.tar_valid = false;
      cached_ap_set_ = true;
    }
    uint16_t run = 1U;
    const uint32_t addr = it.base + static_cast<uint32_t>(it.final_off);
    if (it.n == 0U && it.size == 4U && (addr & 3U) == 0U && !resync_pending_)
    {
      const uint16_t window = static_cast<uint16_t>((1024U - (addr & 1023U)) / 4U);
      while (i + run < due && run < window)
      {
        const Item& next = items_[order[i + run]].item;
        if (next.ap != it.ap || next.n != 0U || next.size != 4U ||
            next.base + static_cast<uint32_t>(next.final_off) != addr + run * 4U)
        {
          break;
        }
        ++run;
      }
    }
    if (run > 1U)
    {
      const uint16_t confirmed = mem_.ReadWords(ap, addr, run, values);
      if (confirmed != run)
      {
        std::memset(values + confirmed * 4U, 0, (run - confirmed) * 4U);
        for (uint16_t j = confirmed; j < run; ++j)
        {
          MarkFailed(marks, static_cast<uint16_t>(i + j));
        }
        resync_pending_ = true;
        ap.written = false;
        ap.tar_valid = false;
      }
      values += run * 4U;
      i += run;
      continue;
    }
    uint16_t discrete_run = 1U;
    if (!resync_pending_ && it.n == 0U &&
        (it.size == 1U || it.size == 2U || it.size == 4U) &&
        (addr & (it.size - 1U)) == 0U)
    {
      while (i + discrete_run < due)
      {
        const Item& next = items_[order[i + discrete_run]].item;
        const uint32_t next_addr =
            next.base + static_cast<uint32_t>(static_cast<int32_t>(next.final_off));
        if (next.ap != it.ap || next.n != 0U || next.size != it.size ||
            (next_addr & (it.size - 1U)) != 0U)
        {
          break;
        }
        ++discrete_run;
      }
    }
    if (discrete_run > 1U)
    {
      const MemAp::DiscreteResult res =
          mem_.ReadDiscrete(ap, it.size, items_, order + i, discrete_run, values);
      if (res.confirmed < res.done)
      {
        std::memset(values + res.confirmed * it.size, 0,
                    (res.done - res.confirmed) * it.size);
        for (uint16_t j = res.confirmed; j < res.done; ++j)
        {
          MarkFailed(marks, static_cast<uint16_t>(i + j));
        }
      }
      if (res.confirmed < discrete_run)
      {
        resync_pending_ = true;
        ap.written = false;
        ap.tar_valid = false;
      }
      values += res.done * it.size;
      i = static_cast<uint16_t>(i + res.done);
      continue;
    }
    const uint8_t status = mem_.ReadItem(ap, it, values);
    if (status != kItemOk)
    {
      std::memset(values, 0, it.size);
      MarkFailed(marks, i);
      if (status >= kItemSwdChain && status <= kItemSwdLast)
      {
        resync_pending_ = true;
        ap.written = false;
        ap.tar_valid = false;
      }
    }
    values += it.size;
    ++i;
  }
  bool failed = false;
  for (uint16_t i = 0; i < bitmap; ++i)
  {
    failed = failed || marks[i] != 0U;
  }
  ring_.Push(frame, static_cast<uint16_t>(10U + bitmap + values_size), stop_on_full_,
             static_cast<uint8_t>(bitmap), failed);
}

}  // namespace XrDap::Vendor
