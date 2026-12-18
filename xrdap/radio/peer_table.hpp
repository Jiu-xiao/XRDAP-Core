// SPDX-License-Identifier: Apache-2.0
#pragma once

// 1 对多无线配对槽位表与控制口应答布局。仅当 RadioLink 的 PeerSlots > 1（例如
// XRLINK-S3）时启用；传统 1 对 1 探针零开销。
//
// 1-to-N wireless peer slot table and control port answer layouts. Enabled only when
// RadioLink's PeerSlots > 1 (such as XRLINK-S3); 1:1 probes pay zero overhead.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "xrdap/radio/identity.hpp"
#include "xrdap/radio/settings.hpp"

namespace XrDap::Radio
{

/// 1 对多最多保存的对端槽位数 / Maximum number of stored peer slots for 1-to-N.
inline constexpr uint8_t kMaxPeerSlots = 8U;
/// 对端别名上限（字节，UTF-8/ASCII，不含结尾必须 NUL）/ Maximum peer alias length
/// (bytes, UTF-8/ASCII; trailing NUL optional when full).
inline constexpr uint8_t kPeerAliasMax = 16U;
/// 未知或未测得对端 RSSI 哨兵值 / Sentinel when peer RSSI is unknown or unmeasured.
inline constexpr int8_t kRssiUnknown = static_cast<int8_t>(-128);

/// 单个配对槽位（NVS 持久化布局，36 字节）/ One paired peer slot (36-byte persisted
/// record).
struct PeerSlot
{
  uint8_t valid = 0U;
  uint8_t reserved[3] = {};
  uint32_t link_id = 0U;
  uint8_t peer_uid[kUidSize] = {};
  char alias[kPeerAliasMax] = {};
};
static_assert(sizeof(PeerSlot) == 36, "PeerSlot layout size");

/// 全部 8 槽配对表（NVS 持久化布局，292 字节）/ Full 8-slot peer table (292-byte
/// persisted record).
struct PeerTableData
{
  uint8_t active_slot = 0U;
  uint8_t reserved[3] = {};
  PeerSlot slots[kMaxPeerSlots]{};
};
static_assert(sizeof(PeerTableData) == 292, "PeerTableData layout size");

/// 1 对多配对表的持久化存储接口 / Persistent store interface for the 1-to-N peer table.
class PeerStore
{
 public:
  /// 保存 8 槽配对表与当前活动槽位 / Persist the 8-slot table and active slot index.
  virtual bool SavePeers(const PeerTableData& table) = 0;

  /// @brief 同一次事务原子保存 8 槽配对表与通用 Settings（多键 NVS 后端应重写为单次
  ///        commit，默认退化为顺序保存）/ Atomically persist both `table` and `settings`
  ///        (NVS backends should override with a single commit).
  virtual bool SavePeersAndSettings(const PeerTableData& table, const Settings& settings,
                                    Store& settings_store)
  {
    return SavePeers(table) && settings_store.Save(settings);
  }

 protected:
  ~PeerStore() = default;
};

/// 读槽位摘要（0x21 无参数）或全槽扫描（0x25）的应答（小端，14 字节）/ Summary answer
/// for 0x21 (without slot) and 0x25 peer scan (little-endian, 14 bytes).
struct __attribute__((packed)) PeerSummaryAnswer
{
  uint8_t op;
  uint8_t status;
  uint8_t slot_count;
  uint8_t active_slot;
  uint8_t valid_mask;
  uint8_t online_mask;
  int8_t rssi[kMaxPeerSlots];
};
static_assert(sizeof(PeerSummaryAnswer) == 14, "PeerSummaryAnswer layout size");

/// 读单个槽位详情（0x21 slot）的应答（小端，39 字节）/ Single-slot detail answer for
/// `0x21 <slot>` (little-endian, 39 bytes).
struct __attribute__((packed)) PeerSlotAnswer
{
  uint8_t op;
  uint8_t status;
  uint8_t slot;
  uint8_t valid;
  uint8_t active;
  uint8_t online;
  int8_t rssi;
  uint8_t link_id[4];
  uint8_t peer_uid[kUidSize];
  char alias[kPeerAliasMax];
};
static_assert(sizeof(PeerSlotAnswer) == 39, "PeerSlotAnswer layout size");

/// 返回 8 个槽位的有效位图（bit i = slot i 已配对）/ Return bitmask of occupied slots.
inline uint8_t PeerTableValidMask(const PeerTableData& table)
{
  uint8_t mask = 0U;
  for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
  {
    if (table.slots[i].valid != 0U)
    {
      mask = static_cast<uint8_t>(mask | (1U << i));
    }
  }
  return mask;
}

/// 按 peer_uid 在表中查找已配对槽位索引，找不到返回 -1 / Find slot index matching
/// `peer_uid`, or -1 when absent.
inline int PeerTableFindByUid(const PeerTableData& table, const uint8_t* peer_uid)
{
  if (peer_uid == nullptr)
  {
    return -1;
  }
  for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
  {
    if (table.slots[i].valid != 0U &&
        std::memcmp(table.slots[i].peer_uid, peer_uid, kUidSize) == 0)
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}

/// 从旧版单槽 Settings 自动迁移到槽位 0 / Migrate legacy single-peer Settings into slot
/// 0.
inline PeerTableData MigrateLegacyPeer(const Settings& legacy)
{
  PeerTableData table{};
  table.active_slot = 0U;
  if (legacy.paired != 0U && legacy.link_id != 0U)
  {
    PeerSlot& slot0 = table.slots[0];
    slot0.valid = 1U;
    slot0.link_id = legacy.link_id;
    std::memcpy(slot0.peer_uid, legacy.peer_uid, kUidSize);
  }
  return table;
}

/// 返回编号最小的有效槽位索引，全表为空时返回 -1 / Return the lowest-indexed occupied
/// slot, or -1 if all slots are empty.
inline int PeerTableFirstValidSlot(const PeerTableData& table)
{
  for (uint8_t i = 0U; i < kMaxPeerSlots; ++i)
  {
    if (table.slots[i].valid != 0U)
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}

}  // namespace XrDap::Radio
