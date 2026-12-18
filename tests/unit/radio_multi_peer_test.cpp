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
    if (fail_save)
    {
      return false;
    }
    peers = p;
    ++peer_saves;
    return true;
  }

  bool SavePeersAndSettings(const PeerTableData& p, const Settings& s,
                            Store& settings_store) override
  {
    if (fail_save)
    {
      return false;
    }
    (void)settings_store;
    peers = p;
    settings = s;
    ++peer_saves;
    ++settings_saves;
    return true;
  }

  Settings settings{};
  PeerTableData peers{};
  uint32_t settings_saves = 0;
  uint32_t peer_saves = 0;
  bool fail_save = false;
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

// Court P1/P2/P3 修复验证：0x25 活动会话忙拒绝、原子保存失败回滚、配对中不排队、
// 小缓冲区应答校验、以及 RadioPort::Transmit BUSY 超时不卡死。
TEST(radio_multi_peer_court_guards_and_atomic_save)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Air air;
  RssiFakeRadio r_host(air);
  FakeRadio r_rem1(air);
  FakeExec e_host, e_rem1;
  MemPeerStore store_host;
  FakeStore store_rem1;

  const uint8_t uid_host[kUidSize] = {0x10, 0x13, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  const uint8_t uid_rem1[kUidSize] = {0x20, 0x23, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
  const uint32_t lid1 = LinkId(uid_host, uid_rem1);

  MultiLink host(r_host, e_host, store_host, uid_host);
  LegacyLink rem1(r_rem1, e_rem1, store_rem1, uid_rem1);
  r_host.on_poll = [&]() { (void)rem1.Service(); };

  PeerTableData table{};
  table.active_slot = 0U;
  table.slots[0].valid = 1U;
  table.slots[0].link_id = lid1;
  std::memcpy(table.slots[0].peer_uid, uid_rem1, kUidSize);
  Settings s_host{};
  host.BeginWithPeers(s_host, table, store_host, false);

  Settings s_rem1{};
  s_rem1.paired = 1U;
  s_rem1.link_id = lid1;
  std::memcpy(s_rem1.peer_uid, uid_rem1, kUidSize);
  rem1.Begin(s_rem1, false);

  // P3：cap = 14 B 足够 0x21 摘要，但不足 0x11 StatsAnswer。
  uint8_t small_resp[sizeof(PeerSummaryAnswer)]{};
  uint16_t small_out = 0U;
  const uint8_t req_peers[1] = {Op::kPeers};
  CHECK(host.HandleControl(req_peers, 1U, small_resp, sizeof(small_resp), small_out));
  CHECK_EQ(small_out, sizeof(PeerSummaryAnswer));
  CHECK_EQ(small_resp[1], Status::kOk);
  const uint8_t req_stats[1] = {Op::kStats};
  CHECK(host.HandleControl(req_stats, 1U, small_resp, sizeof(small_resp), small_out));
  CHECK_EQ(small_out, 2U);
  CHECK_EQ(small_resp[1], Status::kBadRequest);

  // P1-1：本机 Host 会话或 UART 活跃时，0x25 返回 kBusy 且不断开现有连接。
  r_host.noise = QuietAt(140);
  const auto cmd_conn = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(e_host.Usb(cmd_conn) == Expected(cmd_conn));
  std::vector<uint8_t> ans;
  CHECK_EQ(MultiControl(host, {Op::kScanPeers}, &ans), Status::kBusy);
  CHECK(rem1.RemoteActive());
  (void)e_host.Usb(Command(Byte(DapCmd::DISCONNECT), 1));

  struct NullUartPort final : public UartPort
  {
    uint16_t ReadTx(uint8_t*, uint16_t) override { return 0U; }
    uint16_t WriteRx(const uint8_t*, uint16_t len) override { return len; }
    uint16_t AvailableRxSpace() const override { return 1024U; }
    uint8_t ApplyConfig(const UartLineConfig& cfg, uint32_t& applied_baud) override
    {
      applied_baud = cfg.baud;
      return Control::kStatusOk;
    }
    bool HasTxData() const override { return false; }
  } null_uart;
  host.SetUartPort(&null_uart);
  host.SetUartActive(true);
  CHECK_EQ(MultiControl(host, {Op::kScanPeers}, &ans), Status::kBusy);
  host.SetUartActive(false);
  host.SetUartPort(nullptr);

  // P1-2：持久化失败时不修改 RAM 中 active_slot 与 valid_mask。
  store_host.fail_save = true;
  CHECK_EQ(MultiControl(host, {Op::kSelectSlot, 2U}, &ans), Status::kError);
  CHECK_EQ(host.ReadStatusSnapshot().active_slot, 0U);
  CHECK_EQ(MultiControl(host, {Op::kClearSlot, 0U}, &ans), Status::kError);
  CHECK_EQ(host.ReadStatusSnapshot().valid_mask, 1U);
  store_host.fail_save = false;

  // P1-3：配对进行中再次调用 RequestPairing / OnButtonEvent 被忽略，不排队二轮。
  host.RequestPairing();
  (void)host.Service();
  CHECK(host.PairingActive());
  host.RequestPairing();
  host.OnButtonEvent(ButtonEventKind::kPress);
  host.OnButtonEvent(ButtonEventKind::kHold3s);
  host.OnButtonEvent(ButtonEventKind::kRelease, 3500U);
  VirtualClock::Advance(11'000'000U);
  (void)host.Service();
  CHECK(!host.PairingActive());

  // P2：RadioPort::Transmit 在永远 BUSY 时按 100 ms 上限退出而不死锁。
  struct AlwaysBusyRadio
  {
    LibXR::ErrorCode Start(const LinkParams&) { return LibXR::ErrorCode::OK; }
    LibXR::ErrorCode Tune(uint32_t) { return LibXR::ErrorCode::OK; }
    uint16_t MaxPayload() const { return 255U; }
    LibXR::ErrorCode Send(const uint8_t*, uint16_t)
    {
      ++sends;
      VirtualClock::Advance(1000U);
      return LibXR::ErrorCode::BUSY;
    }
    bool Sending() const { return false; }
    void Poll() {}
    int Receive(uint8_t*) { return 0; }
    uint32_t sends = 0U;
  } busy_radio;
  RadioPort<AlwaysBusyRadio> busy_port(busy_radio);
  const uint8_t pkt[4] = {1, 2, 3, 4};
  busy_port.Transmit(pkt, sizeof(pkt));
  CHECK(busy_radio.sends > 1U && busy_radio.sends <= 200U);
}

// 简化交互验证：纯远端无损空槽回退 + 重连 USB 还原 + 对称 3s/6s 按键状态机与跨代次失效。
TEST(radio_multi_peer_pure_remote_fallback_and_symmetric_button)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);
  Air air;
  RssiFakeRadio r_dut(air);
  FakeRadio r_pc(air);
  FakeExec e_dut, e_pc;
  MemPeerStore store_dut;
  FakeStore store_pc;

  const uint8_t uid_dut[kUidSize] = {0x10, 0x14, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
  const uint8_t uid_pc[kUidSize] = {0x20, 0x24, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
  const uint32_t lid = LinkId(uid_dut, uid_pc);

  MultiLink dut(r_dut, e_dut, store_dut, uid_dut);
  LegacyLink pc(r_pc, e_pc, store_pc, uid_pc);
  r_pc.on_poll = [&]() { (void)dut.Service(); };

  // 持久 active_slot 为空槽 2，但槽 1 有效（配对给 pc）。
  PeerTableData table{};
  table.active_slot = 2U;
  table.slots[1].valid = 1U;
  table.slots[1].link_id = lid;
  std::memcpy(table.slots[1].peer_uid, uid_pc, kUidSize);
  Settings s_dut{};
  dut.BeginWithPeers(s_dut, table, store_dut, false);

  Settings s_pc{};
  s_pc.paired = 1U;
  s_pc.link_id = lid;
  std::memcpy(s_pc.peer_uid, uid_dut, kUidSize);
  pc.Begin(s_pc, false);

  // 插着电脑 USB 且停在空槽 2：不开启无线，pc 连不上 dut。
  CHECK(!dut.ReadStatusSnapshot().pure_remote_mode);
  CHECK(!dut.ReadStatusSnapshot().effective_valid);
  CHECK(!dut.Running());

  // 拔掉 USB 进入纯远端模式：临时使用 Slot 1 收包，但不改变持久 active_slot (仍为 2)、
  // 不写 NVS；pc 可成功无线访问！
  const uint32_t saves_before = store_dut.peer_saves;
  dut.SetUsbHostAttached(false);
  CHECK(dut.ReadStatusSnapshot().pure_remote_mode);
  CHECK(dut.ReadStatusSnapshot().effective_valid);
  CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 2U);
  CHECK_EQ(store_dut.peer_saves, saves_before);
  CHECK(dut.Running());

  r_pc.noise = QuietAt(140);
  const auto cmd_conn = Command(Byte(DapCmd::CONNECT), 2);
  CHECK(e_pc.Usb(cmd_conn) == Expected(cmd_conn));
  CHECK(dut.RemoteActive());
  (void)e_pc.Usb(Command(Byte(DapCmd::DISCONNECT), 1));
  (void)dut.Service();

  // 纯远端短按应被忽略（不会切走）。
  dut.OnButtonEvent(ButtonEventKind::kPress);
  dut.OnButtonEvent(ButtonEventKind::kRelease, 200U);
  CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 2U);

  // 重插电脑 USB：恢复持久空槽 2，关闭无线；且持久状态依旧不变。
  dut.SetUsbHostAttached(true);
  CHECK(!dut.ReadStatusSnapshot().pure_remote_mode);
  CHECK(!dut.ReadStatusSnapshot().effective_valid);
  CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 2U);
  CHECK(!dut.Running());

  // 对称 3s/6s 手势：在空槽 2 按到 3s 仅进 kReadyToPair（不开跑），6s 取消并给空槽反馈。
  dut.OnButtonEvent(ButtonEventKind::kPress);
  dut.OnButtonEvent(ButtonEventKind::kHold3s);
  CHECK(dut.ReadStatusSnapshot().gesture_stage == ButtonGestureStage::kReadyToPair);
  CHECK(!dut.PairingActive());
  const uint32_t seq0 = dut.ReadStatusSnapshot().clear_feedback_seq;
  dut.OnButtonEvent(ButtonEventKind::kHold6s);
  CHECK(dut.ReadStatusSnapshot().gesture_stage == ButtonGestureStage::kConsumed6s);
  CHECK_EQ(dut.ReadStatusSnapshot().clear_feedback_seq, seq0 + 1U);
  CHECK(!dut.ReadStatusSnapshot().clear_feedback_cleared);
  dut.OnButtonEvent(ButtonEventKind::kRelease, 6200U);
  CHECK(!dut.PairingActive());

  // 切到有效 Slot 1：若按住途中外部 CLI 切槽，旧手势作废不会误清。
  std::vector<uint8_t> ans;
  CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 1U}, &ans), Status::kOk);
  dut.OnButtonEvent(ButtonEventKind::kPress);
  CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 0U}, &ans), Status::kOk);
  dut.OnButtonEvent(ButtonEventKind::kHold6s);
  dut.OnButtonEvent(ButtonEventKind::kRelease, 6200U);
  CHECK_EQ(dut.ReadStatusSnapshot().valid_mask, uint8_t(1U << 1));

  // 在有效 Slot 1 按满 6s：清除 Slot 1 绑定且给出 cleared=true 反馈。
  CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 1U}, &ans), Status::kOk);
  const uint32_t seq1 = dut.ReadStatusSnapshot().clear_feedback_seq;
  dut.OnButtonEvent(ButtonEventKind::kPress);
  dut.OnButtonEvent(ButtonEventKind::kHold3s);
  CHECK(dut.ReadStatusSnapshot().gesture_stage == ButtonGestureStage::kReadyToPair);
  dut.OnButtonEvent(ButtonEventKind::kHold6s);
  CHECK_EQ(dut.ReadStatusSnapshot().clear_feedback_seq, seq1 + 1U);
  CHECK(dut.ReadStatusSnapshot().clear_feedback_cleared);
  CHECK_EQ(dut.ReadStatusSnapshot().valid_mask, 0U);
  dut.OnButtonEvent(ButtonEventKind::kRelease, 6200U);
  CHECK(!dut.PairingActive());

  // 在有效槽或空槽 3s..6s 松手均对称进入配对（这里用空槽 0 与另一个未配对板配对）。
  CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 0U}, &ans), Status::kOk);
  dut.OnButtonEvent(ButtonEventKind::kPress);
  dut.OnButtonEvent(ButtonEventKind::kHold3s);
  dut.OnButtonEvent(ButtonEventKind::kRelease, 3500U);
  (void)dut.Service();
  CHECK(dut.PairingActive());
}

// Court R2->R3 回归验证：纯远端回退期间 0x19/0x23/非活动槽 Clear 不污染持久化与 0x13；
// 失败的防抖保存保持 dirty 并重试；强制 HOST 射频启动失败不落入本地目标并可自恢复；
// StartPairing 失败不进入 RUNNING 并恢复偶代次；0x25 检查 PipelineActive；cap 检查前置；
// FinishSending 100 ms 超时不卡死。
TEST(radio_multi_peer_court_r2_boundary_fixes)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);

  // 1. 纯远端回退隔离 + 失败防抖重试 + 0x19/0x22/0x23/0x24 cap 前置校验 + 0x25
  // PipelineActive
  {
    Air air;
    RssiFakeRadio r_dut(air);
    FakeExec e_dut;
    MemPeerStore store;
    const uint8_t uid_dut[kUidSize] = {0x10, 0x15, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
    const uint8_t uid_p1[kUidSize] = {0x20, 0x25, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
    const uint8_t uid_p4[kUidSize] = {0x30, 0x25, 1, 2, 3, 4, 5, 6, 7, 8, 9, 4};

    PeerTableData table{};
    table.active_slot = 2U;  // 空槽
    table.slots[1].valid = 1U;
    table.slots[1].link_id = LinkId(uid_dut, uid_p1);
    std::memcpy(table.slots[1].peer_uid, uid_p1, kUidSize);
    table.slots[4].valid = 1U;
    table.slots[4].link_id = LinkId(uid_dut, uid_p4);
    std::memcpy(table.slots[4].peer_uid, uid_p4, kUidSize);

    MultiLink dut(r_dut, e_dut, store, uid_dut);
    Settings s{};
    dut.BeginWithPeers(s, table, store, false);
    dut.SetUsbHostAttached(false);
    CHECK(dut.Running());

    std::vector<uint8_t> ans;
    // cap 不足时 0x19 / 0x22 / 0x23 / 0x24 均应先拒收且不改状态或触发保存。
    const uint32_t saves0 = store.peer_saves;
    uint8_t tiny[3]{};
    uint16_t tiny_out = 0U;
    const uint8_t ch_req[3] = {Op::kChannel, 1U, 20U};
    CHECK(dut.HandleControl(ch_req, sizeof(ch_req), tiny, 3U, tiny_out));
    CHECK_EQ(tiny[1], Status::kBadRequest);
    const uint8_t sel_req[2] = {Op::kSelectSlot, 1U};
    CHECK(dut.HandleControl(sel_req, sizeof(sel_req), tiny, 3U, tiny_out));
    CHECK_EQ(tiny[1], Status::kBadRequest);
    const uint8_t alias_req[3] = {Op::kSetAlias, 1U, 'a'};
    CHECK(dut.HandleControl(alias_req, sizeof(alias_req), tiny, 2U, tiny_out));
    CHECK_EQ(tiny[1], Status::kBadRequest);
    const uint8_t clr_req[2] = {Op::kClearSlot, 4U};
    CHECK(dut.HandleControl(clr_req, sizeof(clr_req), tiny, 2U, tiny_out));
    CHECK_EQ(tiny[1], Status::kBadRequest);
    CHECK_EQ(store.peer_saves, saves0);

    // 0x19 锁信道、0x23 改别名、0x24 清除非活动槽 4：持久化 cfg 应保持槽 2 未配对，
    // 而运行中 0x13 仍报告回退槽 1 的已配对状态。
    CHECK_EQ(MultiControl(dut, {Op::kChannel, 1U, 20U}, &ans), Status::kOk);
    CHECK_EQ(store.settings.paired, 0U);
    CHECK_EQ(store.settings.link_id, 0U);
    CHECK_EQ(store.settings.channel_lock, static_cast<uint16_t>(21U));

    CHECK_EQ(MultiControl(dut, {Op::kSetAlias, 1U, 'p', '1'}, &ans), Status::kOk);
    CHECK_EQ(store.settings.paired, 0U);

    CHECK_EQ(MultiControl(dut, {Op::kClearSlot, 4U}, &ans), Status::kOk);
    CHECK_EQ(store.settings.paired, 0U);
    CHECK_EQ(store.peers.active_slot, 2U);
    CHECK_EQ(MultiControl(dut, {Op::kSettings}, &ans), Status::kOk);
    CHECK_EQ(ans.size(), sizeof(SettingsAnswer));
    SettingsAnswer sa{};
    std::memcpy(&sa, ans.data(), sizeof(sa));
    CHECK_EQ(sa.paired, 1U);
    uint32_t rep_lid = 0U;
    for (int i = 0; i < 4; ++i)
    {
      rep_lid |= static_cast<uint32_t>(sa.link_id[i]) << (8 * i);
    }
    CHECK_EQ(rep_lid, table.slots[1].link_id);

    // 重连 USB 後切槽短按 + 失败防抖保留 dirty 并最终重试成功。
    dut.SetUsbHostAttached(true);
    dut.CycleSlot();  // 2 -> 3
    CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 3U);
    CHECK(dut.PendingPeerSave());
    store.fail_save = true;
    VirtualClock::Advance(700'000U);
    (void)dut.Service();
    CHECK(dut.PendingPeerSave());
    store.fail_save = false;
    VirtualClock::Advance(700'000U);
    (void)dut.Service();
    CHECK(!dut.PendingPeerSave());
    CHECK_EQ(store.peers.active_slot, 3U);

    // 强制 HOST 启用流水线时 0x25 返回 kBusy（即便 InFlight==0）。
    CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 1U}, &ans), Status::kOk);
    CHECK_EQ(
        MultiControl(dut, {Op::kSetRole, static_cast<uint8_t>(RoleSetting::HOST)}, &ans),
        Status::kOk);
    auto take_none = [](void*, uint8_t*, uint16_t, uint16_t&, uint32_t&) -> bool
    { return false; };
    auto sub_ok = [](void*, uint32_t, const uint8_t*, uint16_t) -> bool { return true; };
    dut.SetUsbPipe(take_none, sub_ok, nullptr);
    CHECK(dut.PipelineActive());
    CHECK_EQ(MultiControl(dut, {Op::kScanPeers}, &ans), Status::kBusy);
    dut.SetUsbPipe(nullptr, nullptr, nullptr);

    // RequestPairing() 公开入口应重新绑定到当前 active_slot。
    CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 6U}, &ans), Status::kOk);
    dut.RequestPairing();
    CHECK_EQ(dut.PairingEpoch() & 1U, 1U);
  }

  // 2. StartRadio 失败（强制 HOST 不落入本地执行，且 Service Poll+恢复；StartPairing
  // 失败不进 RUNNING 并恢复偶代次）+ FinishSending 超时上限。
  struct FlakyRadio
  {
    LibXR::ErrorCode Start(const LinkParams&)
    {
      ++starts;
      return fail_start ? LibXR::ErrorCode::FAILED : LibXR::ErrorCode::OK;
    }
    LibXR::ErrorCode Tune(uint32_t) { return LibXR::ErrorCode::OK; }
    uint16_t MaxPayload() const { return 255U; }
    LibXR::ErrorCode Send(const uint8_t*, uint16_t) { return LibXR::ErrorCode::OK; }
    bool Sending() const { return always_sending; }
    void Poll()
    {
      ++polls;
      if (advance_on_poll)
      {
        VirtualClock::Advance(25'000U);
      }
    }
    int Receive(uint8_t*) { return 0; }
    int16_t RssiInstant() { return -200; }
    void PrepareSend() {}
    uint32_t TxPackets() const { return 0U; }
    uint32_t TxErrors() const { return 0U; }
    uint32_t RxPackets() const { return 0U; }
    uint32_t RxErrors() const { return 0U; }
    uint32_t Rearms() const { return 0U; }
    uint32_t Restarts() const { return starts; }
    bool fail_start = true;
    bool always_sending = false;
    bool advance_on_poll = false;
    uint32_t starts = 0U;
    uint32_t polls = 0U;
  };

  {
    FlakyRadio flaky;
    FakeExec exec;
    FakeStore fstore;
    const uint8_t uid_a[kUidSize] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    RadioLink<FlakyRadio, FakeExec> link(flaky, exec, fstore, uid_a);
    Settings s{};
    s.role = RoleSetting::HOST;
    s.paired = 1U;
    s.link_id = 0x12345678U;
    std::memset(s.peer_uid, 0xAB, kUidSize);
    link.Begin(s, false);

    CHECK(!link.Running());
    const auto cmd = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t resp[16]{};
    uint16_t out = 0U;
    CHECK(exec.UsbInto(cmd, resp, sizeof(resp), out));
    CHECK_EQ(out, 2U);
    CHECK_EQ(resp[0], Byte(DapCmd::CONNECT));
    CHECK_EQ(resp[1], Byte(DapStatus::ERROR));
    CHECK_EQ(exec.executed, 0U);

    // 启动失败期 Service() 持续驱动 Poll() 并按 500 ms 重试恢复。
    CHECK(link.NeedsServiceNow());
    CHECK(link.Service());
    CHECK(flaky.polls >= 1U);
    flaky.fail_start = false;
    VirtualClock::Advance(600'000U);
    CHECK(link.Service());
    CHECK(link.Running());

    // 配对启动失败不进入 RUNNING，且 PairingEpoch 恢复为偶数。
    flaky.fail_start = true;
    link.RequestPairing();
    CHECK_EQ(link.PairingEpoch() & 1U, 1U);
    (void)link.Service();
    CHECK(!link.PairingActive());
    CHECK(link.Pairing() == PairState::FAILED);
    CHECK_EQ(link.PairingEpoch() & 1U, 0U);

    // FinishSending 在 always_sending 下按 100 ms 上限退出。
    flaky.always_sending = true;
    flaky.advance_on_poll = true;
    RadioPort<FlakyRadio> fport(flaky);
    CHECK(!fport.FinishSending());

    // RemoteLink::FinishAnswer 与 HostLink::DrainPipeline 在 always_sending/submit_false
    // 下有界退出（不死循环）。
    fport.SetRunning(true);
    RemoteLink<FlakyRadio, FakeExec> rem_stuck(fport, exec, nullptr, nullptr);
    rem_stuck.FinishAnswer();
    Settings hs{};
    HostLink<FlakyRadio, 4> host_stuck(fport, hs);
    const auto req = Command(Byte(DapCmd::INFO), 1);
    auto sub_false = [](void*, uint32_t, const uint8_t*, uint16_t) -> bool
    {
      VirtualClock::Advance(25'000U);
      return false;
    };
    CHECK(host_stuck.EnqueueAsync(req.data(), static_cast<uint16_t>(req.size()), 1U,
                                  sub_false, nullptr));
    CHECK_EQ(host_stuck.InFlight(), 1U);
    CHECK(!host_stuck.DrainPipeline(sub_false, nullptr, true));
    CHECK_EQ(host_stuck.InFlight(), 0U);
  }

  // 3. R3->R4：0x22 同槽 dirty 保持纯远端回退身份、pair_requested_ 拦第二条 0x20、cap<2、
  //    TryReadStatusSnapshot、以及临界松手阈值防护。
  {
    Air air;
    RssiFakeRadio r_dut(air);
    FakeExec e_dut;
    MemPeerStore store;
    const uint8_t uid_dut[kUidSize] = {0x10, 0x16, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
    const uint8_t uid_p1[kUidSize] = {0x20, 0x26, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};

    PeerTableData table{};
    table.active_slot = 1U;
    table.slots[1].valid = 1U;
    table.slots[1].link_id = LinkId(uid_dut, uid_p1);
    std::memcpy(table.slots[1].peer_uid, uid_p1, kUidSize);

    MultiLink dut(r_dut, e_dut, store, uid_dut);
    Settings s{};
    dut.BeginWithPeers(s, table, store, false);

    // CycleSlot 使 peers_save_dirty=true 且停在空槽 2，然后进纯远端回退到槽 1。
    dut.CycleSlot();  // 1 -> 2
    CHECK(dut.PendingPeerSave());
    dut.SetUsbHostAttached(false);
    std::vector<uint8_t> ans;
    // 0x22 0x02 同槽保存：0x13 必须继续报告回退槽 1 已配对，持久 store 保持槽 2 未配对。
    CHECK_EQ(MultiControl(dut, {Op::kSelectSlot, 2U}, &ans), Status::kOk);
    CHECK(!dut.PendingPeerSave());
    CHECK_EQ(store.settings.paired, 0U);
    CHECK_EQ(MultiControl(dut, {Op::kSettings}, &ans), Status::kOk);
    SettingsAnswer sa{};
    std::memcpy(&sa, ans.data(), sizeof(sa));
    CHECK_EQ(sa.paired, 1U);

    MultiLink::StatusSnapshot snap{};
    CHECK(dut.TryReadStatusSnapshot(snap));
    CHECK_EQ(snap.active_slot, 2U);
    CHECK(snap.effective_valid);

    // 临界松手时间防护：3000 ms (kPressed stage) 不切槽；6000 ms (kReadyToPair stage)
    // 不配对。
    dut.SetUsbHostAttached(true);
    dut.OnButtonEvent(ButtonEventKind::kPress);
    dut.OnButtonEvent(ButtonEventKind::kRelease, 3000U);
    CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 2U);
    dut.OnButtonEvent(ButtonEventKind::kPress);
    dut.OnButtonEvent(ButtonEventKind::kHold3s);
    dut.OnButtonEvent(ButtonEventKind::kRelease, 6000U);
    CHECK(!dut.PairingActive());

    // cap < 2 对 0x14/0x20 零副作用（out=0 且不写 NVS）；pair_requested_ 时第二条 0x20 返
    // kBusy。
    uint8_t one_byte[1]{};
    uint16_t one_out = 99U;
    const uint32_t saves0 = store.peer_saves;
    const uint8_t role_req[2] = {Op::kSetRole, static_cast<uint8_t>(RoleSetting::HOST)};
    CHECK(dut.HandleControl(role_req, sizeof(role_req), one_byte, 1U, one_out));
    CHECK_EQ(one_out, 0U);
    const uint8_t pair_req[2] = {Op::kPair, 5U};
    CHECK(dut.HandleControl(pair_req, sizeof(pair_req), one_byte, 1U, one_out));
    CHECK_EQ(one_out, 0U);
    CHECK_EQ(store.peer_saves, saves0);
    CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 2U);

    CHECK_EQ(MultiControl(dut, {Op::kPair, 3U}, &ans), Status::kOk);
    CHECK_EQ(MultiControl(dut, {Op::kPair, 5U}, &ans), Status::kBusy);
    CHECK_EQ(dut.ReadStatusSnapshot().active_slot, 3U);
  }
}

// Court R4->R5 确定性故障注入测试：
// 1) 握手后 PENDING_TX 卡死 + 持续杂散 RX 无法绕过 DrainPipeline 总体上限；
// 2) DrainPipeline 超时严守 USB FIFO（队头提交 false 时禁止跳过提交后续槽）；
// 3) PollPipeline Send FAILED 后 force_rebuild_ 重建会话消除 Remote expected_seq 失步；
// 4) RemoteLink Send FAILED 不误调用 DeferUntilAnswered 回调，FinishAnswer
// 真队列有界退出； 5) TuneTo 失败不更新逻辑信道；远端活跃期间 SetUsbHostAttached
// 延迟重应用前快照一致。
TEST(radio_multi_peer_court_r4_fault_injection)
{
  VirtualClock::StartBeforeWrap(VirtualClock::kLeadUs);

  struct FaultRadio : public FakeRadio
  {
    using FakeRadio::FakeRadio;

    LibXR::ErrorCode Send(const uint8_t* data, uint8_t size)
    {
      if (force_send_fail)
      {
        return LibXR::ErrorCode::FAILED;
      }
      if (force_send_busy)
      {
        VirtualClock::Advance(10'000U);
        return LibXR::ErrorCode::BUSY;
      }
      return FakeRadio::Send(data, size);
    }

    bool Sending() const { return force_sending || FakeRadio::Sending(); }

    void Poll()
    {
      if (force_sending || inject_stray_rx)
      {
        VirtualClock::Advance(20'000U);
      }
      FakeRadio::Poll();
    }

    int Receive(uint8_t* out)
    {
      const int n = FakeRadio::Receive(out);
      if (n != 0)
      {
        return n;
      }
      if (inject_stray_rx && out != nullptr)
      {
        out[0] = 0x7EU;  // 杂散无关包
        out[1] = 0U;
        out[2] = 0U;
        out[3] = 0U;
        return 4;
      }
      return 0;
    }

    LibXR::ErrorCode Tune(uint32_t frequency_hz)
    {
      if (force_tune_fail || (fail_tune_hz != 0U && frequency_hz == fail_tune_hz))
      {
        return LibXR::ErrorCode::FAILED;
      }
      return FakeRadio::Tune(frequency_hz);
    }

    bool force_send_fail = false;
    bool force_send_busy = false;
    bool force_sending = false;
    bool inject_stray_rx = false;
    bool force_tune_fail = false;
    uint32_t fail_tune_hz = 0U;
  };

  // Case 1 & 2 & 3: Host/Remote 真配对建链下的硬发送失败恢复 + PENDING_TX 卡死杂包不绕过
  // + FIFO 提交顺序保护 + TuneTo 失败保真。
  {
    Air air;
    FaultRadio r_host(air);
    FaultRadio r_rem(air);
    FakeExec e_host, e_rem;
    auto no_fwd = [](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                     uint16_t&) -> bool { return false; };
    e_rem.SetForwarder(no_fwd, nullptr);
    Settings hs{}, rs{};
    const uint8_t uid_h[kUidSize] = {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    const uint8_t uid_r[kUidSize] = {2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2};
    hs.paired = 1U;
    hs.link_id = LinkId(uid_h, uid_r);
    std::memcpy(hs.peer_uid, uid_r, kUidSize);
    rs.paired = 1U;
    rs.link_id = hs.link_id;
    std::memcpy(rs.peer_uid, uid_h, kUidSize);

    RadioPort<FaultRadio> port_h(r_host);
    RadioPort<FaultRadio> port_r(r_rem);
    HostLink<FaultRadio, 4> host(port_h, hs);
    RemoteLink<FaultRadio, FakeExec, 4> rem(port_r, e_rem, nullptr, nullptr);
    port_h.Start(Rate::kHigh, PairIdentity(hs.link_id));
    port_h.SetRunning(true);
    port_r.Start(Rate::kHigh, PairIdentity(rs.link_id));
    port_r.SetRunning(true);
    r_host.noise = QuietAt(140);
    r_host.on_poll = [&]() { rem.Serve(); };

    // TuneTo 失败与 Sending() 卡死均不得改写 port_h.Channel()。
    const uint8_t ch_before = port_h.Channel();
    r_host.force_tune_fail = true;
    CHECK(!port_h.TuneTo(40U));
    CHECK_EQ(port_h.Channel(), ch_before);
    r_host.force_tune_fail = false;
    r_host.force_sending = true;
    CHECK(!port_h.TuneTo(40U));
    CHECK_EQ(port_h.Channel(), ch_before);
    r_host.force_sending = false;

    // 正常握手并执行第一条命令。
    const auto conn = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t resp[64]{};
    uint16_t out = 0U;
    CHECK(host.Forward(conn.data(), static_cast<uint16_t>(conn.size()), resp,
                       sizeof(resp), out, false));
    CHECK_EQ(e_rem.executed, 1U);

    // Case 3: 会话中异步 PollPipeline 发送硬失败 -> 不产生 expected_seq 断裂，下一条自动
    // 重建会话并成功执行！
    struct PipeCap
    {
      uint32_t epochs[8]{};
      uint8_t count = 0U;
      bool allow = true;
    } cap{};
    auto cap_sub = [](void* c, uint32_t ep, const uint8_t*, uint16_t) -> bool
    {
      auto* p = static_cast<PipeCap*>(c);
      if (!p->allow)
      {
        return false;
      }
      if (p->count < 8U)
      {
        p->epochs[p->count++] = ep;
      }
      return true;
    };
    const auto cmd1 = Command(Byte(DapCmd::INFO), 1);
    const auto cmd2 = Command(Byte(DapCmd::TRANSFER), 3);
    CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 1U, cap_sub,
                            &cap));
    CHECK(host.EnqueueAsync(cmd2.data(), static_cast<uint16_t>(cmd2.size()), 2U, cap_sub,
                            &cap));
    r_host.force_send_fail = true;
    CHECK(host.PollPipeline(NowUs(), cap_sub, &cap));
    r_host.force_send_fail = false;
    (void)host.PollPipeline(NowUs(), cap_sub, &cap);
    CHECK_EQ(host.InFlight(), 0U);
    CHECK_EQ(cap.count, 2U);
    CHECK(host.Forward(cmd1.data(), static_cast<uint16_t>(cmd1.size()), resp,
                       sizeof(resp), out, false));
    CHECK(resp[0] == cmd1[0] && out == cmd1.size());
    CHECK_EQ(e_rem.executed, 2U);

    // Case 1 & 2: 握手完成后队列里两条 PENDING_TX，注入发送 BUSY 卡死 + 持续杂包 RX +
    // submit 拒绝（模拟 USB 满）：DrainPipeline 有界返回 false
    // 并保留全部已就绪/降级响应， 绝不跳过队头提交第二条；等 USB 恢复后按严格 FIFO 送达。
    cap.count = 0U;
    cap.allow = true;
    CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 10U, cap_sub,
                            &cap));
    CHECK(host.EnqueueAsync(cmd2.data(), static_cast<uint16_t>(cmd2.size()), 11U, cap_sub,
                            &cap));
    r_host.force_send_busy = true;
    r_host.inject_stray_rx = true;
    struct FifoCheck
    {
      bool called_11 = false;
      bool allow_10 = false;
      std::vector<uint32_t> epochs;
    } fc{};
    auto fifo_sub = [](void* c, uint32_t ep, const uint8_t*, uint16_t) -> bool
    {
      auto* f = static_cast<FifoCheck*>(c);
      if (ep == 10U && !f->allow_10)
      {
        return false;
      }
      if (ep == 11U)
      {
        f->called_11 = true;
      }
      f->epochs.push_back(ep);
      return true;
    };
    const uint32_t t_drain0 = NowUs();
    CHECK(!host.DrainPipeline(fifo_sub, &fc));
    CHECK_EQ(host.InFlight(), 2U);
    CHECK(!fc.called_11);
    CHECK(fc.epochs.empty());
    CHECK(NowUs() - t_drain0 <= 2'000'000U);

    fc.allow_10 = true;
    CHECK(host.DrainPipeline(fifo_sub, &fc));
    CHECK_EQ(host.InFlight(), 0U);
    CHECK(fc.called_11);
    CHECK_EQ(fc.epochs.size(), 2U);
    CHECK_EQ(fc.epochs[0], 10U);
    CHECK_EQ(fc.epochs[1], 11U);

    // 恢复故障后下一条仍能经 force_rebuild_ 重建成功。
    r_host.force_send_busy = false;
    r_host.inject_stray_rx = false;
    CHECK(host.Forward(cmd2.data(), static_cast<uint16_t>(cmd2.size()), resp,
                       sizeof(resp), out, false));
    CHECK_EQ(e_rem.executed, 3U);
  }

  // Case 4: RemoteLink 真多分片应答队列在 Send FAILED 时不调用 DeferUntilAnswered 回调，
  // 缓存重发成功后仅触发一次，租约超时结束也会补触发一次；FinishAnswer 在 force_sending
  // 卡死下有界退出。
  {
    Air air;
    FaultRadio r_a(air), r_b(air);
    FakeExec e_rem;
    auto no_fwd = [](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                     uint16_t&) -> bool { return false; };
    e_rem.SetForwarder(no_fwd, nullptr);
    uint32_t answer_done_count = 0U;
    RadioPort<FaultRadio> port_r(r_a);
    port_r.Start(Rate::kHigh, DefaultIdentity());
    port_r.SetRunning(true);
    auto on_done = [](void* ctx) { ++(*static_cast<uint32_t*>(ctx)); };
    RemoteLink<FaultRadio, FakeExec, 4> rem(port_r, e_rem, on_done, &answer_done_count);

    // 先开启租约会话，再让 Send FAILED：DeferUntilAnswered 不应触发。
    uint8_t ping[16]{};
    const uint16_t ping_n = BuildPing(kPing, 1U, 7U, ping, false);
    std::vector<uint8_t> long_cmd(300U, 0xA5U);
    long_cmd[0] = Byte(DapCmd::INFO);
    const Radio::Identity def_id = DefaultIdentity();
    LinkParams lp{};
    lp.rate = Rate::kHigh;
    lp.frequency_hz = ChannelHz(kControlChannel);
    lp.crc_seed = def_id.crc_seed;
    std::memcpy(lp.address, def_id.address, sizeof(lp.address));
    r_b.Start(lp);
    r_b.Send(ping, static_cast<uint8_t>(ping_n));
    VirtualClock::Advance(10'000U);
    rem.Serve();

    // Send FAILED 后不触发，且重发命中缓存成功后仅触发一次，再重发不再重复触发。
    rem.DeferUntilAnswered();
    r_a.force_send_fail = true;
    uint8_t tmp[255]{};
    const uint8_t frag0 =
        BuildFragment(kCommand, 1U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 0U, tmp);
    r_b.Send(tmp, frag0);
    VirtualClock::Advance(10'000U);
    const uint8_t frag1 =
        BuildFragment(kCommand, 1U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 1U, tmp);
    r_b.Send(tmp, frag1);
    VirtualClock::Advance(10'000U);
    rem.Serve();
    rem.Serve();
    CHECK_EQ(answer_done_count, 0U);
    CHECK_EQ(rem.Duplicates(), 0U);

    r_a.force_send_fail = false;
    r_b.Send(tmp, frag0);
    VirtualClock::Advance(10'000U);
    r_b.Send(tmp, frag1);
    VirtualClock::Advance(10'000U);
    for (int i = 0; i < 6; ++i)
    {
      rem.Serve();
      VirtualClock::Advance(2'000U);
    }
    CHECK_EQ(rem.Duplicates(), 1U);
    CHECK_EQ(answer_done_count, 1U);

    // 同一序号再次重发：不得二次触发 answer_done_。
    r_b.Send(tmp, frag0);
    VirtualClock::Advance(10'000U);
    r_b.Send(tmp, frag1);
    VirtualClock::Advance(10'000U);
    for (int i = 0; i < 6; ++i)
    {
      rem.Serve();
      VirtualClock::Advance(2'000U);
    }
    CHECK_EQ(rem.Duplicates(), 2U);
    CHECK_EQ(answer_done_count, 1U);

    // 若硬发送失败后宿主不再重发直至租约 3 s 到期：Serve 结束会话时也应补触发一次。
    rem.DeferUntilAnswered();
    r_a.force_send_fail = true;
    const uint8_t seq3_f0 =
        BuildFragment(kCommand, 2U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 0U, tmp);
    r_b.Send(tmp, seq3_f0);
    VirtualClock::Advance(10'000U);
    const uint8_t seq3_f1 =
        BuildFragment(kCommand, 2U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 1U, tmp);
    r_b.Send(tmp, seq3_f1);
    VirtualClock::Advance(10'000U);
    rem.Serve();
    rem.Serve();
    CHECK_EQ(answer_done_count, 1U);
    r_a.force_send_fail = false;
    VirtualClock::Advance(3'500'000U);
    rem.Serve();
    CHECK_EQ(answer_done_count, 2U);

    // 再排队真实分片应答 + force_sending 卡死，FinishAnswer 有界退出并复位 Answering()。
    r_b.Send(ping, static_cast<uint8_t>(ping_n));
    VirtualClock::Advance(10'000U);
    rem.Serve();
    r_a.force_sending = true;
    const uint8_t seq4_f0 =
        BuildFragment(kCommand, 1U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 0U, tmp);
    r_b.Send(tmp, seq4_f0);
    VirtualClock::Advance(10'000U);
    const uint8_t seq4_f1 =
        BuildFragment(kCommand, 1U, long_cmd.data(),
                      static_cast<uint16_t>(long_cmd.size()), port_r.Fragment(), 1U, tmp);
    r_b.Send(tmp, seq4_f1);
    VirtualClock::Advance(10'000U);
    rem.Serve();
    CHECK(rem.Answering());
    rem.FinishAnswer();
    CHECK(!rem.Answering());
  }

  // Case 5: 远端会话活跃时 SetUsbHostAttached(true) 触发延迟重应用：期间读 0x13/0x21 并
  // 清除非活动槽（槽 3）后，0x13、运行槽、快照与活跃远端命令仍一致；断开后切回槽 2。
  {
    Air air;
    RssiFakeRadio r_dut(air);
    FakeRadio r_pc(air);
    FakeExec e_dut, e_pc;
    MemPeerStore store_dut;
    FakeStore store_pc;

    const uint8_t uid_dut[kUidSize] = {0x10, 0x17, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0};
    const uint8_t uid_pc[kUidSize] = {0x20, 0x27, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1};
    const uint8_t uid_other[kUidSize] = {0x30, 0x37, 1, 2, 3, 4, 5, 6, 7, 8, 9, 2};
    const uint32_t lid = LinkId(uid_dut, uid_pc);
    const uint32_t lid_other = LinkId(uid_dut, uid_other);

    MultiLink dut(r_dut, e_dut, store_dut, uid_dut);
    LegacyLink pc(r_pc, e_pc, store_pc, uid_pc);
    r_pc.on_poll = [&]() { (void)dut.Service(); };

    PeerTableData table{};
    table.active_slot = 2U;
    table.slots[1].valid = 1U;
    table.slots[1].link_id = lid;
    std::memcpy(table.slots[1].peer_uid, uid_pc, kUidSize);
    table.slots[3].valid = 1U;
    table.slots[3].link_id = lid_other;
    std::memcpy(table.slots[3].peer_uid, uid_other, kUidSize);
    Settings s{};
    dut.BeginWithPeers(s, table, store_dut, false);
    dut.SetUsbHostAttached(false);

    Settings spc{};
    spc.paired = 1U;
    spc.link_id = lid;
    std::memcpy(spc.peer_uid, uid_dut, kUidSize);
    pc.Begin(spc, false);

    r_pc.noise = QuietAt(140);
    CHECK(e_pc.Usb(Command(Byte(DapCmd::CONNECT), 2)) ==
          Expected(Command(Byte(DapCmd::CONNECT), 2)));
    CHECK(dut.RemoteActive());

    dut.SetUsbHostAttached(true);
    std::vector<uint8_t> ans;
    CHECK_EQ(MultiControl(dut, {Op::kClearSlot, 3U}, &ans), Status::kOk);
    CHECK_EQ(MultiControl(dut, {Op::kSettings}, &ans), Status::kOk);
    CHECK_EQ(ans.size(), sizeof(SettingsAnswer));
    SettingsAnswer sa{};
    std::memcpy(&sa, ans.data(), sizeof(sa));
    CHECK_EQ(sa.paired, 1U);
    CHECK(std::memcmp(sa.peer_uid, uid_pc, kUidSize) == 0);

    CHECK_EQ(MultiControl(dut, {Op::kPeers}, &ans), Status::kOk);
    CHECK_EQ(ans.size(), sizeof(PeerSummaryAnswer));
    PeerSummaryAnswer psa{};
    std::memcpy(&psa, ans.data(), sizeof(psa));
    CHECK_EQ(psa.active_slot, 2U);
    CHECK_EQ(psa.valid_mask, static_cast<uint8_t>(1U << 1U));

    const auto deferred_snap = dut.ReadStatusSnapshot();
    CHECK(deferred_snap.pure_remote_mode);
    CHECK(deferred_snap.effective_valid);
    CHECK_EQ(deferred_snap.valid_mask, static_cast<uint8_t>(1U << 1U));
    CHECK(e_pc.Usb(Command(Byte(DapCmd::TRANSFER), 3)) ==
          Expected(Command(Byte(DapCmd::TRANSFER), 3)));

    (void)e_pc.Usb(Command(Byte(DapCmd::DISCONNECT), 1));
    (void)dut.Service();
    const auto flushed_snap = dut.ReadStatusSnapshot();
    CHECK(!flushed_snap.pure_remote_mode);
    CHECK(!flushed_snap.effective_valid);
    CHECK(!dut.Running());
  }

  // Case 6 (R5-P1-01): 锁定数据信道 140 后发生 PollPipeline Send FAILED -> RebuildSession
  // 建立新会话并使 Host 与 Remote 重建后立即同频（140），下一条命令无异常重试一次成功。
  {
    Air air;
    FaultRadio r_host(air);
    FaultRadio r_rem(air);
    FakeExec e_host, e_rem;
    auto no_fwd = [](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                     uint16_t&) -> bool { return false; };
    e_rem.SetForwarder(no_fwd, nullptr);
    Settings hs{}, rs{};
    const uint8_t uid_h[kUidSize] = {3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    const uint8_t uid_r[kUidSize] = {4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2};
    hs.paired = 1U;
    hs.link_id = LinkId(uid_h, uid_r);
    hs.channel_lock = 140U + 1U;
    std::memcpy(hs.peer_uid, uid_r, kUidSize);
    rs.paired = 1U;
    rs.link_id = hs.link_id;
    std::memcpy(rs.peer_uid, uid_h, kUidSize);

    RadioPort<FaultRadio> port_h(r_host);
    RadioPort<FaultRadio> port_r(r_rem);
    HostLink<FaultRadio, 4> host(port_h, hs);
    RemoteLink<FaultRadio, FakeExec, 4> rem(port_r, e_rem, nullptr, nullptr);
    port_h.Start(Rate::kHigh, PairIdentity(hs.link_id));
    port_h.SetRunning(true);
    port_r.Start(Rate::kHigh, PairIdentity(rs.link_id));
    port_r.SetRunning(true);
    r_host.on_poll = [&]() { rem.Serve(); };

    const auto conn = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t resp[64]{};
    uint16_t out = 0U;
    CHECK(host.Forward(conn.data(), static_cast<uint16_t>(conn.size()), resp,
                       sizeof(resp), out, false));
    CHECK_EQ(port_h.Channel(), 140U);
    CHECK_EQ(port_r.Channel(), 140U);
    CHECK_EQ(r_host.Frequency(), ChannelHz(140U));
    CHECK_EQ(r_rem.Frequency(), ChannelHz(140U));

    struct DropCap
    {
      uint8_t count = 0U;
    } dcap{};
    auto drop_sub = [](void* c, uint32_t, const uint8_t*, uint16_t) -> bool
    {
      ++static_cast<DropCap*>(c)->count;
      return true;
    };
    const auto cmd1 = Command(Byte(DapCmd::INFO), 1);
    CHECK(host.EnqueueAsync(cmd1.data(), static_cast<uint16_t>(cmd1.size()), 1U, drop_sub,
                            &dcap));
    r_host.force_send_fail = true;
    CHECK(host.PollPipeline(NowUs(), drop_sub, &dcap));
    r_host.force_send_fail = false;
    (void)host.PollPipeline(NowUs(), drop_sub, &dcap);
    CHECK_EQ(dcap.count, 1U);

    // ReachPeer() 重建新会话时，完成即确保 Host 与 Remote 同在 140
    // 且下一条零额外重试通过。
    CHECK(host.ReachPeer());
    CHECK_EQ(port_h.Channel(), 140U);
    CHECK_EQ(port_r.Channel(), 140U);
    CHECK_EQ(r_host.Frequency(), ChannelHz(140U));
    CHECK_EQ(r_rem.Frequency(), ChannelHz(140U));
    const uint32_t retries_before = host.Counters().retries;
    const uint32_t exec_before = e_rem.executed;
    const auto xfer = Command(Byte(DapCmd::TRANSFER), 3);
    CHECK(host.Forward(xfer.data(), static_cast<uint16_t>(xfer.size()), resp,
                       sizeof(resp), out, false));
    CHECK(resp[0] == xfer[0] && out == xfer.size());
    CHECK_EQ(host.Counters().retries, retries_before);
    CHECK_EQ(e_rem.executed, exec_before + 1U);
  }

  // Case 7 (R5-P1-02): 完整 RadioLink A/B/C 调用链：USB 响应池满触发 Drain 保留 A/B 并挂
  // 起屏障 C，恢复后同 epoch 42 按严格 FIFO 提交 [A, B, C]；若期间发生 teardown 则毒化
  // 该 epoch 防止跨缺口提交，新 epoch 43 正常。
  {
    struct UsbQueueCtx
    {
      struct Item
      {
        std::vector<uint8_t> req;
        uint32_t epoch = 0U;
      };
      struct Out
      {
        std::vector<uint8_t> resp;
        uint32_t epoch = 0U;
      };
      std::deque<Item> rx;
      std::vector<Out> tx;
      bool pool_full = false;
    } usb{};
    auto usb_take = [](void* c, uint8_t* out, uint16_t cap, uint16_t& len,
                       uint32_t& epoch) -> bool
    {
      auto* q = static_cast<UsbQueueCtx*>(c);
      if (q->rx.empty() || q->rx.front().req.size() > cap)
      {
        return false;
      }
      len = static_cast<uint16_t>(q->rx.front().req.size());
      epoch = q->rx.front().epoch;
      std::memcpy(out, q->rx.front().req.data(), len);
      q->rx.pop_front();
      return true;
    };
    auto usb_sub = [](void* c, uint32_t ep, const uint8_t* resp, uint16_t len) -> bool
    {
      auto* q = static_cast<UsbQueueCtx*>(c);
      if (q->pool_full)
      {
        return false;
      }
      q->tx.push_back({std::vector<uint8_t>(resp, resp + len), ep});
      return true;
    };

    Air air;
    RssiFakeRadio r_host(air);
    FakeRadio r_rem(air);
    FakeExec e_host, e_rem;
    MemPeerStore store_host;
    FakeStore store_rem;
    const uint8_t uid_h[kUidSize] = {5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    const uint8_t uid_r[kUidSize] = {6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2};
    const uint32_t lid = LinkId(uid_h, uid_r);

    MultiLink host_link(r_host, e_host, store_host, uid_h);
    LegacyLink rem_link(r_rem, e_rem, store_rem, uid_r);
    r_host.on_poll = [&]() { (void)rem_link.Service(); };
    r_host.noise = QuietAt(140);

    PeerTableData table{};
    table.active_slot = 0U;
    table.slots[0].valid = 1U;
    table.slots[0].link_id = lid;
    std::memcpy(table.slots[0].peer_uid, uid_r, kUidSize);
    Settings sh{};
    sh.role = RoleSetting::HOST;
    host_link.BeginWithPeers(sh, table, store_host, false);
    host_link.SetUsbPipe(usb_take, usb_sub, &usb);

    Settings sr{};
    sr.paired = 1U;
    sr.link_id = lid;
    sr.role = RoleSetting::REMOTE;
    std::memcpy(sr.peer_uid, uid_h, kUidSize);
    rem_link.Begin(sr, false);

    // 先建立无线会话。
    usb.rx.push_back({Command(Byte(DapCmd::CONNECT), 2), 42U});
    (void)host_link.Service();
    CHECK_EQ(usb.tx.size(), 1U);
    usb.tx.clear();

    // 注入 A(TRANSFER), B(SWJ_CLOCK), C(DISCONNECT 屏障)，模拟 USB 响应池持续满。
    const auto req_a = Command(Byte(DapCmd::TRANSFER), 4);
    const auto req_b = Command(Byte(DapCmd::SWJ_CLOCK), 5);
    const auto req_c = Command(Byte(DapCmd::DISCONNECT), 1);
    usb.rx.push_back({req_a, 42U});
    usb.rx.push_back({req_b, 42U});
    usb.rx.push_back({req_c, 42U});
    usb.pool_full = true;
    for (int i = 0; i < 80; ++i)
    {
      VirtualClock::Advance(10'000U);
      (void)host_link.Service();
    }
    CHECK(usb.tx.empty());
    CHECK(host_link.InFlight() > 0U);

    // USB 响应池恢复后，同 epoch 42 按 [A, B, C] 严格 FIFO 顺序送达，绝不越过缺口。
    usb.pool_full = false;
    for (int i = 0; i < 10 && host_link.InFlight() > 0U; ++i)
    {
      VirtualClock::Advance(2'000U);
      (void)host_link.Service();
    }
    CHECK_EQ(host_link.InFlight(), 0U);
    CHECK_EQ(usb.tx.size(), 3U);
    CHECK_EQ(usb.tx[0].epoch, 42U);
    CHECK_EQ(usb.tx[0].resp[0], req_a[0]);
    CHECK_EQ(usb.tx[1].epoch, 42U);
    CHECK_EQ(usb.tx[1].resp[0], req_b[0]);
    CHECK_EQ(usb.tx[2].epoch, 42U);
    CHECK_EQ(usb.tx[2].resp[0], req_c[0]);

    // 验证 teardown 毒化同一 epoch：再次满池入队 A，执行 Op::kSelectSlot 触发
    // DrainUsbPipeline(true) 后释放池子，再提交同 epoch 42 的应答被抑制，新 epoch 43
    // 正常。
    usb.tx.clear();
    usb.pool_full = true;
    usb.rx.push_back({req_a, 42U});
    for (int i = 0; i < 5; ++i)
    {
      VirtualClock::Advance(2'000U);
      (void)host_link.Service();
    }
    std::vector<uint8_t> ans;
    CHECK_EQ(MultiControl(host_link, {Op::kSelectSlot, 1U}, &ans), Status::kOk);
    usb.pool_full = false;
    CHECK_EQ(MultiControl(host_link, {Op::kSelectSlot, 0U}, &ans), Status::kOk);
    usb.rx.push_back({req_a, 42U});
    for (int i = 0; i < 10 && host_link.InFlight() > 0U; ++i)
    {
      VirtualClock::Advance(2'000U);
      (void)host_link.Service();
    }
    if (host_link.InFlight() == 0U)
    {
      (void)host_link.Service();
    }
    for (int i = 0; i < 10 && host_link.InFlight() > 0U; ++i)
    {
      VirtualClock::Advance(2'000U);
      (void)host_link.Service();
    }
    CHECK_EQ(host_link.InFlight(), 0U);
    CHECK(usb.tx.empty());
    usb.rx.push_back({req_b, 43U});
    for (int i = 0; i < 10 && usb.tx.empty(); ++i)
    {
      VirtualClock::Advance(2'000U);
      (void)host_link.Service();
    }
    CHECK_EQ(usb.tx.size(), 1U);
    CHECK_EQ(usb.tx[0].epoch, 43U);
  }

  // Case 8 (R5-P2-01): 重复未完成分片注入不刷新 PollPipeline 真实进展计时。
  {
    Air air;
    FaultRadio r_h(air);
    FakeRadio r_p(air);
    FakeExec e_rem;
    auto no_fwd = [](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                     uint16_t&) -> bool { return false; };
    e_rem.SetForwarder(no_fwd, nullptr);
    Settings hs{};
    hs.paired = 1U;
    hs.channel_lock = 140U + 1U;
    RadioPort<FaultRadio> port_h(r_h);
    RadioPort<FakeRadio> port_r(r_p);
    HostLink<FaultRadio, 4> host(port_h, hs);
    RemoteLink<FakeRadio, FakeExec, 4> rem(port_r, e_rem, nullptr, nullptr);
    port_h.Start(Rate::kHigh, DefaultIdentity());
    port_h.SetRunning(true);
    port_r.Start(Rate::kHigh, DefaultIdentity());
    port_r.SetRunning(true);
    r_h.on_poll = [&]() { rem.Serve(); };

    const auto conn = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t cresp[64]{};
    uint16_t cout = 0U;
    CHECK(host.Forward(conn.data(), static_cast<uint16_t>(conn.size()), cresp,
                       sizeof(cresp), cout, false));
    r_h.on_poll = nullptr;

    const auto req = Command(Byte(DapCmd::INFO), 1);
    auto sub_noop = [](void*, uint32_t, const uint8_t*, uint16_t) -> bool
    { return true; };
    CHECK(host.EnqueueAsync(req.data(), static_cast<uint16_t>(req.size()), 77U, sub_noop,
                            nullptr));
    // 用 PollPipeline 发出命令，并从对端收包读出实际序号。
    CHECK(host.PollPipeline(NowUs(), sub_noop, nullptr));
    VirtualClock::Advance(10'000U);
    uint8_t cmd_pkt[255]{};
    const int cmd_n = r_p.Receive(cmd_pkt);
    CHECK(cmd_n >= kHeader && cmd_pkt[0] == kCommand);
    const uint8_t ans_seq = cmd_pkt[1];

    std::vector<uint8_t> long_resp(300U, 0x5AU);
    long_resp[0] = req[0];
    uint8_t pkt0[255]{};
    uint8_t pkt1[255]{};
    const uint16_t f0 = BuildFragment(kAnswer, ans_seq, long_resp.data(),
                                      static_cast<uint16_t>(long_resp.size()),
                                      port_h.Fragment(), 0U, pkt0);
    const uint16_t f1 = BuildFragment(kAnswer, ans_seq, long_resp.data(),
                                      static_cast<uint16_t>(long_resp.size()),
                                      port_h.Fragment(), 1U, pkt1);
    {
      uint8_t rbuf[kMaxMessage]{};
      Reassembler reasm(rbuf, sizeof(rbuf));
      CHECK(reasm.Add(pkt0, static_cast<int>(f0), port_h.Fragment()) ==
            Reassembler::Result::INCOMPLETE);
      CHECK(reasm.LastFragmentNew());
      CHECK(reasm.Add(pkt0, static_cast<int>(f0), port_h.Fragment()) ==
            Reassembler::Result::INCOMPLETE);
      CHECK(!reasm.LastFragmentNew());
    }

    r_p.Send(pkt0, static_cast<uint8_t>(f0));
    VirtualClock::Advance(1'500U);
    CHECK(host.PollPipeline(NowUs(), sub_noop, nullptr));  // 首次分片 0：真实进展

    // 在 3 ms kPacketWaitUs 窗口内持续注入重复分片 0（每 1.2 ms 一次）：前两次既无
    // 真实进展也不触发超时；由于重复分片未刷新 sent_us，第三次在距首次分片超过 3 ms
    // 时按期触发重传（证明未制造虚假进展）。
    for (int i = 0; i < 2; ++i)
    {
      r_p.Send(pkt0, static_cast<uint8_t>(f0));
      VirtualClock::Advance(1'200U);
      CHECK(!host.PollPipeline(NowUs(), sub_noop, nullptr));
    }
    r_p.Send(pkt0, static_cast<uint8_t>(f0));
    VirtualClock::Advance(1'200U);
    CHECK(host.PollPipeline(NowUs(), sub_noop, nullptr));
    VirtualClock::Advance(1'200U);
    CHECK(r_p.Receive(cmd_pkt) >= kHeader && cmd_pkt[0] == kCommand);

    // 真正的新分片 1 到来后完成拼包。
    r_p.Send(pkt1, static_cast<uint8_t>(f1));
    VirtualClock::Advance(1'500U);
    CHECK(host.PollPipeline(NowUs(), sub_noop, nullptr));
    CHECK_EQ(host.InFlight(), 0U);
  }

  // Case 9 (R6): ScanAll 末尾 TuneTo(back) 失败时明确失败并返回 TIMEOUT，不误在错误
  // 信道继续切频或假装恢复；故障解除后下次建链重新扫频并同频至 140 成功。
  {
    Air air;
    FaultRadio r_host(air);
    FaultRadio r_rem(air);
    FakeExec e_rem;
    auto no_fwd = [](void*, Transport, const uint8_t*, uint16_t, uint8_t*, uint16_t,
                     uint16_t&) -> bool { return false; };
    e_rem.SetForwarder(no_fwd, nullptr);
    Settings hs{}, rs{};
    const uint8_t uid_h[kUidSize] = {7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1};
    const uint8_t uid_r[kUidSize] = {8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2};
    hs.paired = 1U;
    hs.link_id = LinkId(uid_h, uid_r);
    std::memcpy(hs.peer_uid, uid_r, kUidSize);
    rs.paired = 1U;
    rs.link_id = hs.link_id;
    std::memcpy(rs.peer_uid, uid_h, kUidSize);

    RadioPort<FaultRadio> port_h(r_host);
    RadioPort<FaultRadio> port_r(r_rem);
    HostLink<FaultRadio, 4> host(port_h, hs);
    RemoteLink<FaultRadio, FakeExec, 4> rem(port_r, e_rem, nullptr, nullptr);
    port_h.Start(Rate::kHigh, PairIdentity(hs.link_id));
    port_h.SetRunning(true);
    port_r.Start(Rate::kHigh, PairIdentity(rs.link_id));
    port_r.SetRunning(true);
    r_host.noise = QuietAt(140);
    r_host.on_poll = [&]() { rem.Serve(); };

    const auto conn = Command(Byte(DapCmd::CONNECT), 2);
    uint8_t resp[64]{};
    uint16_t out = 0U;
    r_host.fail_tune_hz = ChannelHz(kControlChannel);
    CHECK(!host.Forward(conn.data(), static_cast<uint16_t>(conn.size()), resp,
                        sizeof(resp), out, false));
    CHECK(port_h.Channel() != kControlChannel);
    CHECK_EQ(ChannelHz(port_h.Channel()), r_host.Frequency());
    CHECK_EQ(port_r.Channel(), kControlChannel);
    CHECK_EQ(e_rem.executed, 0U);

    r_host.fail_tune_hz = 0U;
    CHECK(host.Forward(conn.data(), static_cast<uint16_t>(conn.size()), resp,
                       sizeof(resp), out, false));
    CHECK_EQ(port_h.Channel(), 140U);
    CHECK_EQ(port_r.Channel(), 140U);
    CHECK_EQ(r_host.Frequency(), ChannelHz(140U));
    CHECK_EQ(r_rem.Frequency(), ChannelHz(140U));
    CHECK_EQ(e_rem.executed, 1U);
  }
}
