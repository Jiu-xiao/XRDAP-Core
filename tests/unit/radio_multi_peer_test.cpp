// SPDX-License-Identifier: Apache-2.0
#include <cstring>
#include <string>
#include <vector>

#include "check.hpp"
#include "radio_fakes.hpp"
#include "xrdap/radio/peer_table.hpp"

using namespace XrDap;
using namespace XrDap::Radio;
using namespace RadioTest;

namespace
{

class RssiFakeRadio : public FakeRadio
{
 public:
  using FakeRadio::FakeRadio;

  int8_t LastPeerRssi() const { return mock_peer_rssi; }
  int8_t mock_peer_rssi = kRssiUnknown;
};

class MemPeerStore final : public Store, public PeerStore
{
 public:
  bool Save(const Settings& s) override
  {
    settings = s;
    ++settings_saves;
    return true;
  }

  bool SavePeers(const PeerTableData& p) override
  {
    peers = p;
    ++peer_saves;
    return true;
  }

  Settings settings{};
  PeerTableData peers{};
  uint32_t settings_saves = 0;
  uint32_t peer_saves = 0;
};

using MultiLink = RadioLink<RssiFakeRadio, FakeExec, 4, kUartMaxChunk, kMaxPeerSlots>;
using LegacyLink = RadioLink<FakeRadio, FakeExec>;

uint8_t MultiControl(MultiLink& link, std::vector<uint8_t> req,
                     std::vector<uint8_t>* answer)
{
  uint8_t resp[128]{};
  uint16_t out = 0;
  CHECK(link.HandleControl(req.data(), static_cast<uint16_t>(req.size()), resp,
                           sizeof(resp), out));
  if (answer != nullptr)
  {
    answer->assign(resp, resp + out);
  }
  return out >= 2U ? resp[1] : 0xFFU;
}

uint8_t SingleControl(LegacyLink& link, std::vector<uint8_t> req,
                      std::vector<uint8_t>* answer)
{
  uint8_t resp[128]{};
  uint16_t out = 0;
  CHECK(link.HandleControl(req.data(), static_cast<uint16_t>(req.size()), resp,
                           sizeof(resp), out));
  if (answer != nullptr)
  {
    answer->assign(resp, resp + out);
  }
  return out >= 2U ? resp[1] : 0xFFU;
}

struct MacHookLog
{
  uint32_t calls = 0;
  bool last_has_peer = false;
  uint8_t last_uid[kUidSize]{};
};

void RecordMacHook(void* ctx, bool has_peer, const uint8_t* peer_uid)
{
  auto* log = static_cast<MacHookLog*>(ctx);
  ++log->calls;
  log->last_has_peer = has_peer;
  if (has_peer && peer_uid != nullptr)
  {
    std::memcpy(log->last_uid, peer_uid, kUidSize);
  }
  else
  {
    std::memset(log->last_uid, 0, kUidSize);
  }
}

void RunMultiPair(MultiLink& host, LegacyLink& remote)
{
  const uint32_t start = NowUs();
  while ((host.PairingActive() || remote.PairingActive()) &&
         NowUs() - start < 15'000'000U)
  {
    (void)host.Service();
    (void)remote.Service();
  }
}

static_assert(sizeof(RadioLink<FakeRadio, FakeExec, 1, kUartMaxChunk, 1>) <
                  sizeof(RadioLink<FakeRadio, FakeExec, 1, kUartMaxChunk, kMaxPeerSlots>),
              "PeerSlots=1 must omit MultiPeerState storage");

}  // namespace

// 传统 PeerSlots=1 探针不处理 0x21..0x25（返回 false 交给平台回 UNSUPPORTED）。
TEST(radio_multi_peer_legacy_rejects_multi_ops)
{
  Pair p(true);
  uint8_t resp[64]{};
  uint16_t out = 0;
  for (uint8_t op :
       {Op::kPeers, Op::kSelectSlot, Op::kSetAlias, Op::kClearSlot, Op::kScanPeers})
  {
    const uint8_t req[2] = {op, 0U};
    CHECK(!p.a.HandleControl(req, sizeof(req), resp, sizeof(resp), out));
  }
}

// 8 槽 CRUD、切槽、别名、迁移、物理短按防抖保存、定向配对与 UID 去重。
TEST(radio_multi_peer_slots_crud_dedup_and_cycle)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Air air;
  RssiFakeRadio r_host(air);
  FakeRadio r_rem1(air), r_rem2(air);
  FakeExec e_host, e_rem1, e_rem2;
  MemPeerStore store_host;
  FakeStore store_rem1, store_rem2;

  const uint8_t uid_host[kUidSize] = {0x10, 0x11, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  const uint8_t uid_rem1[kUidSize] = {0x20, 0x21, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
  const uint8_t uid_rem2[kUidSize] = {0x30, 0x31, 1, 2, 3, 4, 5, 6, 7, 8, 9, 2};

  MultiLink host(r_host, e_host, store_host, uid_host);
  LegacyLink rem1(r_rem1, e_rem1, store_rem1, uid_rem1);
  LegacyLink rem2(r_rem2, e_rem2, store_rem2, uid_rem2);
  r_host.on_poll = [&]()
  {
    (void)rem1.Service();
    (void)rem2.Service();
  };

  MacHookLog mac_log{};
  host.SetPeerMacHook(&RecordMacHook, &mac_log);

  // 先用 MigrateLegacyPeer 把 rem1 迁入槽位 0，rem2 直接放进无配对初始或通过配对存入槽位
  // 3。
  Settings legacy{};
  legacy.paired = 1U;
  legacy.link_id = LinkId(uid_host, uid_rem1);
  std::memcpy(legacy.peer_uid, uid_rem1, kUidSize);
  PeerTableData initial = MigrateLegacyPeer(legacy);
  host.BeginWithPeers(legacy, initial, store_host, false);

  Settings s_rem1{};
  s_rem1.paired = 1U;
  s_rem1.link_id = legacy.link_id;
  std::memcpy(s_rem1.peer_uid, uid_rem1, kUidSize);
  rem1.Begin(s_rem1, false);

  Settings s_unpaired{};
  rem2.Begin(s_unpaired, false);

  CHECK(mac_log.last_has_peer);
  CHECK(std::memcmp(mac_log.last_uid, uid_rem1, kUidSize) == 0);

  // 设槽 0 别名 "g4-target"。
  std::vector<uint8_t> ans;
  std::vector<uint8_t> set_alias = {Op::kSetAlias, 0U};
  const std::string name0 = "g4-target";
  set_alias.insert(set_alias.end(), name0.begin(), name0.end());
  CHECK_EQ(MultiControl(host, set_alias, &ans), Status::kOk);
  CHECK_EQ(ans.size(), 3U);
  CHECK_EQ(ans[2], 0U);

  // 查槽 0 详情。
  CHECK_EQ(MultiControl(host, {Op::kPeers, 0U}, &ans), Status::kOk);
  CHECK_EQ(ans.size(), sizeof(PeerSlotAnswer));
  PeerSlotAnswer slot0{};
  std::memcpy(&slot0, ans.data(), sizeof(slot0));
  CHECK_EQ(slot0.slot, 0U);
  CHECK_EQ(slot0.valid, 1U);
  CHECK_EQ(slot0.active, 1U);
  CHECK(std::strncmp(slot0.alias, "g4-target", kPeerAliasMax) == 0);

  // 带 NUL 或过长别名应被拒绝。
  CHECK_EQ(MultiControl(host, {Op::kSetAlias, 0U, 'a', 0U, 'b'}, &ans),
           Status::kBadRequest);
  std::vector<uint8_t> too_long(2U + kPeerAliasMax + 1U, 'x');
  too_long[0] = Op::kSetAlias;
  too_long[1] = 0U;
  CHECK_EQ(MultiControl(host, too_long, &ans), Status::kBadRequest);

  // 切到槽位 3 并与 rem2 配对。
  CHECK_EQ(MultiControl(host, {Op::kPair, 3U}, &ans), Status::kOk);
  CHECK_EQ(SingleControl(rem2, {Op::kPair}, nullptr), Status::kOk);
  RunMultiPair(host, rem2);
  CHECK(host.Pairing() == PairState::DONE);
  CHECK(rem2.Pairing() == PairState::DONE);
  CHECK_EQ(host.ReadStatusSnapshot().active_slot, 3U);
  CHECK_EQ(host.ReadStatusSnapshot().valid_mask, uint8_t((1U << 0) | (1U << 3)));

  // 无线访问 rem2 验证槽 3 可用。
  r_host.noise = QuietAt(140);
  const auto cmd = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(e_host.Usb(cmd) == Expected(cmd));
  CHECK_EQ(e_rem2.executed, 1U);
  CHECK_EQ(e_rem1.executed, 0U);
  (void)e_host.Usb(Command(Byte(DapCmd::DISCONNECT), 1));

  // 把 rem1 重新配对进槽位 5：应自动去重清理槽位 0，且把 "g4-target" 继承到槽位 5！
  CHECK_EQ(MultiControl(host, {Op::kPair, 5U}, &ans), Status::kOk);
  CHECK_EQ(SingleControl(rem1, {Op::kPair}, nullptr), Status::kOk);
  RunMultiPair(host, rem1);
  CHECK(host.Pairing() == PairState::DONE);
  CHECK_EQ(host.ReadStatusSnapshot().active_slot, 5U);
  CHECK_EQ(host.ReadStatusSnapshot().valid_mask, uint8_t((1U << 3) | (1U << 5)));

  CHECK_EQ(MultiControl(host, {Op::kPeers, 5U}, &ans), Status::kOk);
  PeerSlotAnswer slot5{};
  std::memcpy(&slot5, ans.data(), sizeof(slot5));
  CHECK_EQ(slot5.valid, 1U);
  CHECK(std::strncmp(slot5.alias, "g4-target", kPeerAliasMax) == 0);

  // 短按 CycleSlot 遍历 8 槽：连续按 6 次（5 -> 6 -> 7 -> 0 -> 1 -> 2 ->
  // 3），期间不立即写 NVS， 过 600 ms 防抖窗口后在 Service() 刷入 NVS。
  const uint32_t saves_before = store_host.peer_saves;
  for (int i = 0; i < 6; ++i)
  {
    host.CycleSlot();
  }
  CHECK_EQ(host.ReadStatusSnapshot().active_slot, 3U);
  CHECK(host.PendingPeerSave());
  CHECK_EQ(store_host.peer_saves, saves_before);
  VirtualClock::Advance(700'000U);
  (void)host.Service();
  CHECK(!host.PendingPeerSave());
  CHECK_EQ(store_host.peer_saves, saves_before + 1U);
  CHECK_EQ(store_host.peers.active_slot, 3U);

  // 切到槽位 5 并清除槽位 3，再 `0x24 0xFF` 全清。
  CHECK_EQ(MultiControl(host, {Op::kSelectSlot, 5U}, &ans), Status::kOk);
  CHECK_EQ(MultiControl(host, {Op::kClearSlot, 3U}, &ans), Status::kOk);
  CHECK_EQ(host.ReadStatusSnapshot().valid_mask, uint8_t(1U << 5));
  CHECK_EQ(MultiControl(host, {Op::kClearSlot, 0xFFU}, &ans), Status::kOk);
  CHECK_EQ(host.ReadStatusSnapshot().valid_mask, 0U);
  CHECK(host.CurrentRole() == Role::LOCAL);
}

// 0x25 在线扫描：同时有 1 个在线远端（含活跃/刚建立状态）和 1 个离线远端，仅在线者置位且
// 会话不被破坏性重置；另验证经 0x30 远端转发来的 0x25 返回 kBusy。
TEST(radio_multi_peer_scan_is_non_destructive_and_reports_rssi)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Air air;
  RssiFakeRadio r_host(air);
  FakeRadio r_rem1(air), r_rem2(air);
  FakeExec e_host, e_rem1, e_rem2;
  MemPeerStore store_host;
  FakeStore store_rem1, store_rem2;

  const uint8_t uid_host[kUidSize] = {0x10, 0x12, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  const uint8_t uid_rem1[kUidSize] = {0x20, 0x22, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
  const uint8_t uid_rem2[kUidSize] = {0x30, 0x32, 1, 2, 3, 4, 5, 6, 7, 8, 9, 2};

  MultiLink host(r_host, e_host, store_host, uid_host);
  LegacyLink rem1(r_rem1, e_rem1, store_rem1, uid_rem1);
  LegacyLink rem2(r_rem2, e_rem2, store_rem2, uid_rem2);
  bool rem2_powered = false;
  r_host.on_poll = [&]()
  {
    (void)rem1.Service();
    if (rem2_powered)
    {
      (void)rem2.Service();
    }
  };
  r_host.mock_peer_rssi = -47;

  const uint32_t lid1 = LinkId(uid_host, uid_rem1);
  const uint32_t lid2 = LinkId(uid_host, uid_rem2);
  PeerTableData table{};
  table.active_slot = 4U;  // 当前正停在离线槽位 4 (rem2)
  table.slots[1].valid = 1U;
  table.slots[1].link_id = lid1;
  std::memcpy(table.slots[1].peer_uid, uid_rem1, kUidSize);
  table.slots[4].valid = 1U;
  table.slots[4].link_id = lid2;
  std::memcpy(table.slots[4].peer_uid, uid_rem2, kUidSize);

  Settings s_host{};
  host.BeginWithPeers(s_host, table, store_host, false);

  Settings s_rem1{};
  s_rem1.paired = 1U;
  s_rem1.link_id = lid1;
  std::memcpy(s_rem1.peer_uid, uid_rem1, kUidSize);
  rem1.Begin(s_rem1, false);

  Settings s_rem2{};
  s_rem2.paired = 1U;
  s_rem2.link_id = lid2;
  std::memcpy(s_rem2.peer_uid, uid_rem2, kUidSize);
  rem2.Begin(s_rem2, false);

  // 执行 0x25 全槽扫描：槽 1 在线 (-47 dBm)，槽 4 离线 (-128)。
  std::vector<uint8_t> ans;
  CHECK_EQ(MultiControl(host, {Op::kScanPeers}, &ans), Status::kOk);
  CHECK_EQ(ans.size(), sizeof(PeerSummaryAnswer));
  PeerSummaryAnswer summary{};
  std::memcpy(&summary, ans.data(), sizeof(summary));
  CHECK_EQ(summary.slot_count, kMaxPeerSlots);
  CHECK_EQ(summary.active_slot, 4U);
  CHECK_EQ(summary.valid_mask, uint8_t((1U << 1) | (1U << 4)));
  CHECK_EQ(summary.online_mask, uint8_t(1U << 1));
  CHECK_EQ(summary.rssi[1], static_cast<int8_t>(-47));
  CHECK_EQ(summary.rssi[4], kRssiUnknown);

  // 切到在线槽位 1 并建立 DAP 会话。
  CHECK_EQ(MultiControl(host, {Op::kSelectSlot, 1U}, &ans), Status::kOk);
  r_host.noise = QuietAt(140);
  const auto cmd = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(e_host.Usb(cmd) == Expected(cmd));
  CHECK(rem1.RemoteActive());

  // 经 0x30 转发 0x25 给远端的多槽探针：应拒收并返回 kBusy，而不破坏正在运行的远端链路。
  (void)e_host.Usb(Command(Byte(DapCmd::DISCONNECT), 1));
  Air air_fwd;
  RssiFakeRadio r_fwd_a(air_fwd), r_fwd_b(air_fwd);
  FakeExec e_fwd_a, e_fwd_b;
  MemPeerStore st_fwd_a, st_fwd_b;
  MultiLink fwd_a(r_fwd_a, e_fwd_a, st_fwd_a, uid_host);
  MultiLink fwd_b(r_fwd_b, e_fwd_b, st_fwd_b, uid_rem1);
  e_fwd_b.control = [&](const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t cap,
                        uint16_t& out) -> bool
  { return fwd_b.HandleControl(req, len, resp, cap, out); };
  r_fwd_a.on_poll = [&]() { (void)fwd_b.Service(); };
  PeerTableData t_fwd = MigrateLegacyPeer(s_rem1);
  fwd_a.BeginWithPeers(s_rem1, t_fwd, st_fwd_a, false);
  Settings s_fwd_b = s_rem1;
  std::memcpy(s_fwd_b.peer_uid, uid_host, kUidSize);
  PeerTableData t_fwd_b = MigrateLegacyPeer(s_fwd_b);
  fwd_b.BeginWithPeers(s_fwd_b, t_fwd_b, st_fwd_b, false);
  CHECK_EQ(MultiControl(fwd_a, {Op::kForward, Op::kScanPeers}, &ans), Status::kBusy);

  rem2_powered = true;
  r_host.mock_peer_rssi = -52;
  CHECK_EQ(MultiControl(host, {Op::kScanPeers}, &ans), Status::kOk);
  std::memcpy(&summary, ans.data(), sizeof(summary));
  CHECK_EQ(summary.online_mask, uint8_t((1U << 1) | (1U << 4)));
  CHECK_EQ(summary.rssi[4], static_cast<int8_t>(-52));
}
