// SPDX-License-Identifier: Apache-2.0
// 控制口（docs/protocol.md 3.7.1）：请求和 DAP 命令一样在执行上下文里一次一条，所以处理
// 函数不需要锁；没有这个操作时回 0xF2。USB 上经 DeviceClass EP0 控制传输：SEND 收进请求，
// wLength == 0 回复 [0x00, 0xF1] 而不是静默丢弃；RECV 取应答，没好时取到 0
// 字节，应答取走前 新的 SEND 被拒绝；GetControlReceiveCapacity() 返回 >= Cap（默认 96 >
// 64）。
//
// The control port (docs/protocol.md 3.7.1): like a DAP command, a request runs in the
// execution context one at a time, so a handler needs no lock; an operation the probe
// does not have answers 0xF2. Over USB via DeviceClass EP0 control transfers: SEND takes
// the request (wLength == 0 answers [0x00, 0xF1] rather than dropping silently), RECV
// takes the answer and gets 0 bytes until ready, a new SEND is refused until taken, and
// GetControlReceiveCapacity() returns >= Cap (default 96 > 64).
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>

#include "fake_dap.hpp"
#include "xrdap/control/control.hpp"
#include "xrdap/control/usb_control.hpp"
#include "xrdap/vendor/reset_counting_usb.hpp"

namespace LibXR::USB
{
class EndpointPool
{
};
}  // namespace LibXR::USB

namespace
{
using LibXR::ErrorCode;
using LibXR::USB::SetupPacket;
using XrDap::Transport;
using namespace XrDapTest;

constexpr uint8_t kStatusOk = 0x00U;
constexpr uint8_t kStatusBadRequest = 0xF1U;
constexpr uint8_t kStatusUnsupported = 0xF2U;
constexpr uint8_t kUsbSendType = 0x41U;
constexpr uint8_t kUsbRecvType = 0xC1U;
constexpr uint8_t kUsbSend = 0x01U;
constexpr uint8_t kUsbRecv = 0x02U;
constexpr uint8_t kRequest[3] = {0x41U, 0xAAU, 0xBBU};

// 回 op、成功和请求的长度 / Answers the op, success and the request's length.
uint16_t AnswerLength(void*, const uint8_t* req, uint16_t len, uint8_t* resp, uint16_t)
{
  resp[0] = req[0];
  resp[1] = kStatusOk;
  resp[2] = static_cast<uint8_t>(len);
  return 3U;
}

// 取走的应答，拷了出来；没有应答时内容全 0 / The answer taken, copied out; all zeros when
// there is none.
struct UsbAnswer
{
  ErrorCode err = ErrorCode::OK;
  size_t size = 0U;
  uint8_t bytes[128] = {};
};

using ControlDap = XrDap::Control::UsbControlClass<XrDap::ResetCountingUsb<FakeDap>, 96>;

struct UsbRig
{
  ModelSwd swd;
  XrDap::DapVendor vendor{swd};
  XrDap::DapActivity activity;
  ControlDap dap;
  XrDap::Executor<ControlDap> exec{dap, vendor, activity};
  NullTimer timer;

  UsbRig() { dap.BindExecutor(exec); }

  // 模拟 DeviceCore 处理 OUT 控制传输：先 OnControlRequest，wLength > 0 时再
  // OnControlData。 Simulate DeviceCore handling an OUT control transfer:
  // OnControlRequest first, then OnControlData when wLength > 0.
  ErrorCode SendPayload(const uint8_t* data, uint16_t len, uint8_t request = kUsbSend,
                        uint8_t req_type = kUsbSendType)
  {
    const SetupPacket setup{req_type, request, 0U, 0U, len};
    LibXR::ConstRawData in_data{nullptr, 0U};
    FakeDap& as_base = dap;
    const ErrorCode req_err = as_base.OnControlRequest(false, setup, in_data);
    if (req_err != ErrorCode::OK || len == 0U)
    {
      return req_err;
    }
    return as_base.OnControlData(false, setup, {data, len});
  }

  ErrorCode Send(uint8_t request = kUsbSend)
  {
    return SendPayload(kRequest, sizeof(kRequest), request);
  }

  UsbAnswer Recv(uint8_t request = kUsbRecv, uint16_t w_length = 96U,
                 uint8_t req_type = kUsbRecvType)
  {
    const SetupPacket setup{req_type, request, 0U, 0U, w_length};
    LibXR::ConstRawData in_data{nullptr, 0U};
    FakeDap& as_base = dap;
    UsbAnswer answer;
    answer.err = as_base.OnControlRequest(false, setup, in_data);
    if (answer.err == ErrorCode::OK)
    {
      const size_t copy_len =
          in_data.size_ < w_length ? in_data.size_ : static_cast<size_t>(w_length);
      answer.size = copy_len;
      if (copy_len != 0U)
      {
        std::memcpy(answer.bytes, in_data.addr_, copy_len);
      }
    }
    return answer;
  }

  // SEND 的唤醒由 Step 吸收，下一轮才轮到控制请求 / Step absorbs SEND's wake-up; the
  // control request comes on the next round.
  void Handle()
  {
    exec.Run(timer, 0U);
    exec.Run(timer, 0U);
  }
};
}  // namespace

TEST(ControlWithoutAHandlerIsUnsupported)
{
  Probe p;
  const uint8_t req[3] = {0x42U, 0x01U, 0x02U};
  uint8_t resp[16] = {};
  uint16_t out = 0U;
  p.exec.ControlHere(req, sizeof(req), resp, sizeof(resp), out);
  CHECK_EQ(out, 2U);
  CHECK_EQ(resp[0], 0x42U);
  CHECK_EQ(resp[1], kStatusUnsupported);
}

// 有控制口的探针在 INFO 里报功能位 5（docs/protocol.md 3.4）/ A probe with a control port
// reports feature bit 5 in INFO (docs/protocol.md 3.4).
TEST(AControlHandlerSetsFeatureBit5)
{
  Probe p;
  p.exec.SetControl(&AnswerLength, nullptr);
  const uint8_t info[1] = {0x80U};
  uint8_t resp[64] = {};
  uint16_t out = 0U;
  p.exec.ExecuteHere(Transport::TCP, info, sizeof(info), resp, sizeof(resp), out);
  CHECK_EQ(resp[1], 0x00U);
  CHECK((XrDap::Vendor::Get32(resp + 3) & (1U << 5)) != 0U);
}

// 四条链路同时发请求：处理函数都在执行线程上跑，每条链路拿到自己的应答 / Four links send
// requests at once: the handler always runs on the execution thread, and each link gets
// its own answer.
TEST(ControlRequestsRunOnTheExecutionThread)
{
  struct Notes
  {
    std::thread::id execution_thread;
    std::atomic<uint32_t> off_thread{0U};
    std::atomic<uint32_t> calls{0U};
  } notes;
  Probe p;
  p.exec.SetControl(
      +[](void* ctx, const uint8_t* r, uint16_t, uint8_t* o, uint16_t) -> uint16_t
      {
        auto* n = static_cast<Notes*>(ctx);
        if (std::this_thread::get_id() != n->execution_thread)
        {
          n->off_thread.fetch_add(1U);
        }
        n->calls.fetch_add(1U);
        o[0] = r[0];
        o[1] = kStatusOk;
        o[2] = r[1];
        return 3U;
      },
      &notes);
  ExecThread exec(p);
  notes.execution_thread = exec.Id();
  std::thread links[4];
  const Transport kinds[4] = {Transport::TCP, Transport::SERIAL, Transport::RADIO,
                              Transport::CONSOLE};
  for (uint8_t i = 0U; i < 4U; ++i)
  {
    links[i] = std::thread(
        [&, i]()
        {
          for (int n = 0; n < 100; ++n)
          {
            uint8_t r[16] = {};
            uint16_t o = 0U;
            const uint8_t q[2] = {0x10U, i};
            p.exec.Control(kinds[i], q, sizeof(q), r, sizeof(r), o);
            CHECK_EQ(o, 3U);
            CHECK_EQ(r[0], 0x10U);
            CHECK_EQ(r[1], kStatusOk);
            CHECK_EQ(r[2], i);
          }
        });
  }
  for (auto& link : links)
  {
    link.join();
  }
  CHECK_EQ(notes.calls.load(), 400U);
  CHECK_EQ(notes.off_thread.load(), 0U);
}

TEST(UsbControlDeclaresReceiveCapacityAbove64)
{
  UsbRig rig;
  FakeDap& as_base = rig.dap;
  CHECK_EQ(as_base.GetControlReceiveCapacity(), 96U);
  // 80 字节（> 64 B 默认上限）请求正常通过 / 80-byte (> 64 B default) request succeeds.
  rig.exec.SetControl(&AnswerLength, nullptr);
  uint8_t big[80] = {};
  big[0] = XrDap::Control::kOpUartConfig;
  CHECK_EQ(rig.SendPayload(big, sizeof(big)), ErrorCode::OK);
  rig.Handle();
  const UsbAnswer ans = rig.Recv();
  CHECK_EQ(ans.err, ErrorCode::OK);
  CHECK_EQ(ans.size, 3U);
  CHECK_EQ(ans.bytes[0], XrDap::Control::kOpUartConfig);
  CHECK_EQ(ans.bytes[1], kStatusOk);
  CHECK_EQ(ans.bytes[2], 80U);
  // 超过 Cap (97 B) 必须 STALL / Oversized (> Cap) request must fail (STALL).
  uint8_t too_big[97] = {};
  too_big[0] = 0x40U;
  CHECK(rig.SendPayload(too_big, sizeof(too_big)) != ErrorCode::OK);
}

TEST(UsbControlZeroLengthSendAnswersBadRequest)
{
  UsbRig rig;
  rig.exec.SetControl(&AnswerLength, nullptr);
  // DeviceCore 在 wLength == 0 时不调 OnControlData；必须经执行上下文返回 [0x00, 0xF1]。
  // DeviceCore skips OnControlData when wLength == 0; must reply [0x00, 0xF1].
  CHECK_EQ(rig.SendPayload(nullptr, 0U), ErrorCode::OK);
  // 应答未取走前拒绝第二个 SEND / Refuses a second SEND until taken.
  CHECK(rig.Send() != ErrorCode::OK);
  rig.Handle();
  const UsbAnswer ans = rig.Recv();
  CHECK_EQ(ans.err, ErrorCode::OK);
  CHECK_EQ(ans.size, 2U);
  CHECK_EQ(ans.bytes[0], 0x00U);
  CHECK_EQ(ans.bytes[1], kStatusBadRequest);
  // 取走后恢复空闲 / Back to idle once taken.
  CHECK_EQ(rig.Send(), ErrorCode::OK);
}

TEST(UsbControlAnswerIsEmptyUntilHandled)
{
  UsbRig rig;
  rig.exec.SetControl(&AnswerLength, nullptr);
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  const UsbAnswer early = rig.Recv();
  CHECK_EQ(early.err, ErrorCode::OK);
  CHECK_EQ(early.size, 0U);
  rig.Handle();
  // wLength == 0 的 RECV 不消耗应答 / Zero-length RECV does not consume the ready answer.
  CHECK_EQ(rig.Recv(kUsbRecv, 0U).size, 0U);
  const UsbAnswer answer = rig.Recv();
  CHECK_EQ(answer.err, ErrorCode::OK);
  CHECK_EQ(answer.size, 3U);
  CHECK_EQ(answer.bytes[0], kRequest[0]);
  CHECK_EQ(answer.bytes[1], kStatusOk);
  CHECK_EQ(answer.bytes[2], sizeof(kRequest));
}

TEST(UsbControlRefusesASecondSendUntilTheAnswerIsTaken)
{
  UsbRig rig;
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  CHECK(rig.Send() != ErrorCode::OK);
  rig.Handle();
  CHECK(rig.Send() != ErrorCode::OK);
  CHECK(rig.Recv().size != 0U);
  CHECK_EQ(rig.Send(), ErrorCode::OK);
}

TEST(UsbControlWithoutAHandlerAnswersUnsupported)
{
  UsbRig rig;
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  rig.Handle();
  const UsbAnswer answer = rig.Recv();
  CHECK_EQ(answer.err, ErrorCode::OK);
  CHECK_EQ(answer.size, 2U);
  CHECK_EQ(answer.bytes[0], kRequest[0]);
  CHECK_EQ(answer.bytes[1], kStatusUnsupported);
}

TEST(UsbControlAnswerIsTakenOnce)
{
  UsbRig rig;
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  rig.Handle();
  CHECK(rig.Recv().size != 0U);
  CHECK_EQ(rig.Recv().size, 0U);
}

TEST(UsbControlDelegatesOtherRequestsAndCountsUnbind)
{
  UsbRig rig;
  CHECK(rig.Send(9U) != ErrorCode::OK);
  CHECK_EQ(rig.dap.base_control_requests.load(), 1U);
  CHECK(rig.Recv(9U).err != ErrorCode::OK);
  CHECK_EQ(rig.dap.base_control_requests.load(), 2U);
  // 留一个未取走应答后触发 UnbindEndpoints：应答丢弃且 BusResets 递增 / An untaken
  // ready answer is discarded on UnbindEndpoints and BusResets increments.
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  rig.Handle();
  LibXR::USB::EndpointPool pool;
  FakeDap& as_base = rig.dap;
  as_base.UnbindEndpoints(pool, true);
  CHECK_EQ(rig.dap.BusResets().load(), 1U);
  CHECK_EQ(rig.dap.base_unbinds.load(), 1U);
  CHECK_EQ(rig.Recv().size, 0U);
  CHECK_EQ(rig.Send(), ErrorCode::OK);
}

TEST(UsbControlUnbindDuringPendingAllowsNextSendWithoutStall)
{
  // 1) UnbindEndpoints 发生在 kPending 且 Work() 尚未运行：Work() 丢弃请求回到 kIdle，
  //    重枚举后首包 SEND 直接成功且不调控制处理函数。
  {
    UsbRig rig;
    std::atomic<uint32_t> calls{0U};
    rig.exec.SetControl(
        +[](void* ctx, const uint8_t* req, uint16_t, uint8_t* resp, uint16_t) -> uint16_t
        {
          static_cast<std::atomic<uint32_t>*>(ctx)->fetch_add(1U);
          resp[0] = req[0];
          resp[1] = kStatusOk;
          return 2U;
        },
        &calls);
    CHECK_EQ(rig.Send(), ErrorCode::OK);
    LibXR::USB::EndpointPool pool;
    FakeDap& as_base = rig.dap;
    as_base.UnbindEndpoints(pool, true);
    rig.Handle();
    CHECK_EQ(calls.load(), 0U);
    CHECK_EQ(rig.Recv().size, 0U);
    CHECK_EQ(rig.Send(), ErrorCode::OK);
    rig.Handle();
    CHECK_EQ(calls.load(), 1U);
    CHECK_EQ(rig.Recv().size, 2U);
  }

  // 2) UnbindEndpoints 发生在 kPending 且 Work() 尚未运行，并在 Work() 运行前紧接着收到新
  //    SEND：新 SEND 必须直接成功而不 STALL，且 Work() 只执行新请求。
  {
    UsbRig rig;
    std::atomic<uint32_t> calls{0U};
    rig.exec.SetControl(
        +[](void* ctx, const uint8_t* req, uint16_t len, uint8_t* resp,
            uint16_t) -> uint16_t
        {
          static_cast<std::atomic<uint32_t>*>(ctx)->fetch_add(1U);
          resp[0] = req[0];
          resp[1] = kStatusOk;
          resp[2] = static_cast<uint8_t>(len);
          return 3U;
        },
        &calls);
    const uint8_t new_req[4] = {0x40U, 0x01U, 0x02U, 0x03U};
    CHECK_EQ(rig.Send(), ErrorCode::OK);
    LibXR::USB::EndpointPool pool;
    FakeDap& as_base = rig.dap;
    as_base.UnbindEndpoints(pool, true);
    CHECK_EQ(rig.SendPayload(new_req, sizeof(new_req)), ErrorCode::OK);
    rig.Handle();
    rig.Handle();
    CHECK_EQ(calls.load(), 1U);
    const UsbAnswer ans = rig.Recv();
    CHECK_EQ(ans.size, 3U);
    CHECK_EQ(ans.bytes[0], 0x40U);
    CHECK_EQ(ans.bytes[2], 4U);
  }

  // 3) UnbindEndpoints 发生在 Work() 正在执行控制处理函数期间，并在其返回前紧接着收到新
  //    SEND：新 SEND 不得 STALL，旧请求结果必须丢弃，随后执行新请求并返回新应答。
  {
    UsbRig rig;
    struct SlowUnbindCtx
    {
      std::atomic<bool> in_handler{false};
      std::atomic<bool> allow_finish{false};
      std::atomic<uint32_t> calls{0U};
    } ctx{};
    rig.exec.SetControl(
        +[](void* c, const uint8_t* req, uint16_t len, uint8_t* resp,
            uint16_t) -> uint16_t
        {
          auto* s = static_cast<SlowUnbindCtx*>(c);
          const uint32_t n = s->calls.fetch_add(1U);
          if (n == 0U)
          {
            s->in_handler.store(true, std::memory_order_release);
            while (!s->allow_finish.load(std::memory_order_acquire))
            {
              std::this_thread::yield();
            }
          }
          resp[0] = req[0];
          resp[1] = kStatusOk;
          resp[2] = static_cast<uint8_t>(len);
          return 3U;
        },
        &ctx);

    std::atomic<bool> stop{false};
    std::thread runner(
        [&]()
        {
          rig.dap.execution_thread.store(std::this_thread::get_id());
          NullTimer timer;
          while (!stop.load(std::memory_order_acquire))
          {
            rig.exec.Run(timer, UINT32_MAX);
          }
        });

    CHECK_EQ(rig.Send(), ErrorCode::OK);
    CHECK(WaitFor([&]() { return ctx.in_handler.load(std::memory_order_acquire); }));
    // Same-epoch second SEND while exec_control_ is busy must still be refused.
    CHECK_EQ(rig.Send(), ErrorCode::FAILED);

    LibXR::USB::EndpointPool pool;
    FakeDap& as_base = rig.dap;
    as_base.UnbindEndpoints(pool, true);

    const uint8_t new_req[5] = {0x42U, 0x10U, 0x20U, 0x30U, 0x40U};
    CHECK_EQ(rig.SendPayload(new_req, sizeof(new_req)), ErrorCode::OK);
    CHECK_EQ(rig.Recv().size, 0U);

    ctx.allow_finish.store(true, std::memory_order_release);
    UsbAnswer ans;
    CHECK(WaitFor(
        [&]()
        {
          ans = rig.Recv();
          return ans.size != 0U;
        }));
    CHECK_EQ(ctx.calls.load(), 2U);
    CHECK_EQ(ans.size, 3U);
    CHECK_EQ(ans.bytes[0], 0x42U);
    CHECK_EQ(ans.bytes[2], 5U);

    stop.store(true, std::memory_order_release);
    rig.dap.WakeStep(false);
    runner.join();
  }

  // 4) kReady 状态尚未被 RECV 取走时发生解绑，紧接着发新请求：旧应答必须作废，新请求正常
  //    切换 resp 槽位并精确取回新应答。
  {
    UsbRig rig;
    rig.exec.SetControl(&AnswerLength, nullptr);
    const uint8_t req_a[3] = {0x40U, 0x01U, 0x02U};
    const uint8_t req_b[6] = {0x41U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U};
    CHECK_EQ(rig.SendPayload(req_a, sizeof(req_a)), ErrorCode::OK);
    rig.Handle();

    LibXR::USB::EndpointPool pool;
    FakeDap& as_base = rig.dap;
    as_base.UnbindEndpoints(pool, true);
    CHECK_EQ(rig.Recv().size, 0U);

    CHECK_EQ(rig.SendPayload(req_b, sizeof(req_b)), ErrorCode::OK);
    rig.Handle();
    const UsbAnswer ans = rig.Recv();
    CHECK_EQ(ans.size, 3U);
    CHECK_EQ(ans.bytes[0], 0x41U);
    CHECK_EQ(ans.bytes[2], 6U);
    CHECK_EQ(rig.Recv().size, 0U);
  }
}

TEST(UsbControlSendWakesTheExecutionContext)
{
  UsbRig rig;
  rig.exec.SetControl(&AnswerLength, nullptr);
  std::atomic<bool> stop{false};
  std::thread runner(
      [&]()
      {
        rig.dap.execution_thread.store(std::this_thread::get_id());
        NullTimer timer;
        while (!stop.load())
        {
          rig.exec.Run(timer, UINT32_MAX);
        }
      });
  CHECK(WaitFor([&]() { return rig.dap.waits.load() != 0U; }));
  CHECK_EQ(rig.Send(), ErrorCode::OK);
  CHECK(WaitFor([&]() { return rig.Recv().size != 0U; }));
  stop.store(true);
  rig.dap.WakeStep(false);
  runner.join();
}

TEST(ControlDiagAndUartConfigCodecs)
{
  using namespace XrDap::Control;

  // kOpDiag (0x40) round-trip
  DiagInfo in{};
  in.flags = kDiagFlagRadioRunning | kDiagFlagUartRemote;
  in.free_heap = 123456U;
  in.min_free_heap = 98765U;
  in.uptime_ms = 0x12345678U;
  in.radio_tx = 11U;
  in.radio_rx = 22U;
  in.radio_err = 3U;
  in.uart_tx_bytes = 4096U;
  in.uart_rx_bytes = 8192U;
  in.uart_tx_drop = 5U;
  in.uart_rx_drop = 7U;
  in.uart_retries = 9U;
  uint8_t buf[64] = {};
  CHECK_EQ(EncodeDiagResponse(in, buf, 10U), 0U);
  const uint16_t dlen = EncodeDiagResponse(in, buf, sizeof(buf));
  CHECK_EQ(dlen, kDiagResponseSize);
  CHECK_EQ(buf[0], kOpDiag);
  DiagInfo out{};
  uint8_t status = 0xFFU;
  CHECK(DecodeDiagResponse(buf, dlen, out, status));
  CHECK_EQ(status, XrDap::Control::kStatusOk);
  CHECK_EQ(out.flags, in.flags);
  CHECK_EQ(out.free_heap, in.free_heap);
  CHECK_EQ(out.min_free_heap, in.min_free_heap);
  CHECK_EQ(out.uptime_ms, in.uptime_ms);
  CHECK_EQ(out.radio_tx, in.radio_tx);
  CHECK_EQ(out.radio_rx, in.radio_rx);
  CHECK_EQ(out.radio_err, in.radio_err);
  CHECK_EQ(out.uart_tx_bytes, in.uart_tx_bytes);
  CHECK_EQ(out.uart_rx_bytes, in.uart_rx_bytes);
  CHECK_EQ(out.uart_tx_drop, in.uart_tx_drop);
  CHECK_EQ(out.uart_rx_drop, in.uart_rx_drop);
  CHECK_EQ(out.uart_retries, in.uart_retries);
  CHECK(!DecodeDiagResponse(buf, static_cast<uint16_t>(dlen - 1U), out, status));
  buf[2] = 99U;  // bad version
  CHECK(!DecodeDiagResponse(buf, dlen, out, status));

  // kOpUartConfig (0x41) query + set round-trip
  UartConfig cfg{921600U, 8U, kUartParityEven, kUartStopBits2, kUartLineDtr};
  uint8_t req[16] = {};
  CHECK_EQ(EncodeUartConfigRequest(false, cfg, req, sizeof(req)), 1U);
  bool is_set = true;
  UartConfig parsed{};
  CHECK(ParseUartConfigRequest(req, 1U, is_set, parsed));
  CHECK(!is_set);

  const uint16_t set_len = EncodeUartConfigRequest(true, cfg, req, sizeof(req));
  CHECK_EQ(set_len, kUartConfigSetRequestSize);
  CHECK(ParseUartConfigRequest(req, set_len, is_set, parsed));
  CHECK(is_set);
  CHECK_EQ(parsed.baud, 921600U);
  CHECK_EQ(parsed.data_bits, 8U);
  CHECK_EQ(parsed.parity, kUartParityEven);
  CHECK_EQ(parsed.stop_bits, kUartStopBits2);
  CHECK_EQ(parsed.line_state, kUartLineDtr);

  // 非法参数拒绝 / Invalid params rejected.
  UartConfig bad = cfg;
  bad.baud = 0U;
  CHECK(!IsValidUartConfig(bad));
  UartConfig bad_line = cfg;
  bad_line.line_state = 0x04U;
  CHECK(!IsValidUartConfig(bad_line));
  CHECK_EQ(EncodeUartConfigRequest(true, bad, req, sizeof(req)), 0U);
  req[4] = req[5] = req[6] = req[7] = 0U;
  CHECK(!ParseUartConfigRequest(req, set_len, is_set, parsed));

  uint8_t resp[32] = {};
  const uint16_t rlen =
      EncodeUartConfigResponse(XrDap::Control::kStatusOk, cfg,
                               kUartFlagActive | kUartFlagRemote, resp, sizeof(resp));
  CHECK_EQ(rlen, kUartConfigResponseSize);
  UartConfig resp_cfg{};
  uint8_t flags = 0U;
  CHECK(DecodeUartConfigResponse(resp, rlen, status, resp_cfg, flags));
  CHECK_EQ(status, XrDap::Control::kStatusOk);
  CHECK_EQ(resp_cfg.baud, 921600U);
  CHECK_EQ(flags, static_cast<uint8_t>(kUartFlagActive | kUartFlagRemote));
}
