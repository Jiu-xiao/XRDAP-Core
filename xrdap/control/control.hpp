// SPDX-License-Identifier: Apache-2.0
#pragma once

// 探针的控制口：设置类请求（Wi-Fi、射频、诊断、串口）与 DAP 无关，不占 DAP 的命令号。
// 一个请求一个应答：
//   请求  op(1) + 载荷
//   应答  op(1) + 状态(1) + 载荷
// 操作码区间：
//   0x00..0x0F  Wi-Fi 配置（wifi_command.hpp）
//   0x10..0x3F  无线链路与板级操作（radio/settings.hpp；0x17 为 CH32 引导槽）
//   0x40..0x4F  通用探针诊断与串口控制（kOpDiag = 0x40、kOpUartConfig = 0x41）
// 请求和 DAP 命令一样由执行上下文一次执行一条（Executor::Control），所以处理函数不需要
// 锁，与采样、DAP 命令串行。各链路上的格式见 docs/protocol.md 3.7.1。
//
// The probe's control port: settings requests (Wi-Fi, radio, diagnostics, UART) are not
// DAP and take no DAP command number. One request, one answer:
//   request  op(1) + payload
//   answer   op(1) + status(1) + payload
// Op ranges:
//   0x00..0x0F  Wi-Fi settings (wifi_command.hpp)
//   0x10..0x3F  Radio link and board ops (radio/settings.hpp; 0x17 CH32 boot slot)
//   0x40..0x4F  Generic probe diagnostics and UART control (kOpDiag = 0x40,
//               kOpUartConfig = 0x41)
// Like a DAP command, a request is run by the execution context, one at a time
// (Executor::Control), so a handler needs no lock and is serialised with sampling and DAP
// commands. The format on each link is in docs/protocol.en.md 3.7.1.

#include <cstdint>

namespace XrDap::Control
{

/// 应答里的状态。0 表示成功；0xF0 到 0xFF 留给控制口自己，探针自己的操作用低位的状态码
/// （例如1 参数错、3 资源不足），两边不会撞 / Status in an answer. 0 is success; 0xF0 to
/// 0xFF belong to the control port itself, and a probe's own operations use the low codes
/// (for example 1 bad argument, 3 out of resources), so the two never collide.
inline constexpr uint8_t kStatusOk = 0U;
/// 请求格式不对 / Malformed request.
inline constexpr uint8_t kStatusBadRequest = 0xF1U;
/// 没有这个操作 / No such operation.
inline constexpr uint8_t kStatusUnsupported = 0xF2U;

/// 通用探针诊断统计查询（堆、射频、无线串口统计等）/ Generic probe diagnostics query
/// (heap, radio, wireless UART counters, etc.).
inline constexpr uint8_t kOpDiag = 0x40U;
/// UART 参数查询与设置（波特率/数据位/校验/停止位/流控状态，服务 Raw TCP 3242 等）/
/// UART line coding & state query/set (baud/data_bits/parity/stop_bits/line_state,
/// serving Raw TCP 3242 and wireless UART).
inline constexpr uint8_t kOpUartConfig = 0x41U;

/// @brief 处理一个控制请求，返回应答长度 / Handle one control request and return the
///        answer length.
/// @param req 请求，第一个字节是 op / The request; its first byte is the op.
/// @param resp 应答缓冲，应答以 op 开头、第二个字节是状态 / Answer buffer; the answer
///        starts with the op and its second byte is the status.
/// @note 在执行上下文里调用 / Called in the execution context.
using Handler = uint16_t (*)(void* ctx, const uint8_t* req, uint16_t len, uint8_t* resp,
                             uint16_t cap);

/// @brief 只有 op 和状态的应答 / An answer with only the op and the status.
/// @return 应答长度，缓冲放不下时 0 / The answer length, 0 when the buffer is too small.
inline uint16_t StatusOnly(uint8_t op, uint8_t status, uint8_t* resp, uint16_t cap)
{
  if (resp == nullptr || cap < 2U)
  {
    return 0U;
  }
  resp[0] = op;
  resp[1] = status;
  return 2U;
}

namespace Detail
{
inline void PutU32Le(uint8_t* dst, uint32_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xFFU);
  dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
  dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
  dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

inline uint32_t GetU32Le(const uint8_t* src)
{
  return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8U) |
         (static_cast<uint32_t>(src[2]) << 16U) | (static_cast<uint32_t>(src[3]) << 24U);
}
}  // namespace Detail

// ---- kOpDiag (0x40) ----

inline constexpr uint8_t kDiagVersion = 1U;
inline constexpr uint16_t kDiagResponseSize = 48U;

inline constexpr uint8_t kDiagFlagRadioRunning = 0x01U;
inline constexpr uint8_t kDiagFlagUartRemote = 0x02U;
inline constexpr uint8_t kDiagFlagWifiConnected = 0x04U;
inline constexpr uint8_t kDiagFlagSampling = 0x08U;

/// 通用探针诊断快照（小端编码为 48 字节应答）/ Generic probe diagnostic snapshot
/// (encoded as a 48-byte little-endian answer).
struct DiagInfo
{
  uint8_t flags = 0U;
  uint32_t free_heap = 0U;
  uint32_t min_free_heap = 0U;
  uint32_t uptime_ms = 0U;
  uint32_t radio_tx = 0U;
  uint32_t radio_rx = 0U;
  uint32_t radio_err = 0U;
  uint32_t uart_tx_bytes = 0U;
  uint32_t uart_rx_bytes = 0U;
  uint32_t uart_tx_drop = 0U;
  uint32_t uart_rx_drop = 0U;
  uint32_t uart_retries = 0U;
};

/// @brief 编码 kOpDiag 成功应答 / Encode a successful kOpDiag answer.
/// @return 写出的字节数（kDiagResponseSize），缓冲不足时 0 / Bytes written
///         (kDiagResponseSize), or 0 when the buffer is too small.
inline uint16_t EncodeDiagResponse(const DiagInfo& info, uint8_t* resp, uint16_t cap)
{
  if (resp == nullptr || cap < kDiagResponseSize)
  {
    return 0U;
  }
  resp[0] = kOpDiag;
  resp[1] = kStatusOk;
  resp[2] = kDiagVersion;
  resp[3] = info.flags;
  Detail::PutU32Le(resp + 4U, info.free_heap);
  Detail::PutU32Le(resp + 8U, info.min_free_heap);
  Detail::PutU32Le(resp + 12U, info.uptime_ms);
  Detail::PutU32Le(resp + 16U, info.radio_tx);
  Detail::PutU32Le(resp + 20U, info.radio_rx);
  Detail::PutU32Le(resp + 24U, info.radio_err);
  Detail::PutU32Le(resp + 28U, info.uart_tx_bytes);
  Detail::PutU32Le(resp + 32U, info.uart_rx_bytes);
  Detail::PutU32Le(resp + 36U, info.uart_tx_drop);
  Detail::PutU32Le(resp + 40U, info.uart_rx_drop);
  Detail::PutU32Le(resp + 44U, info.uart_retries);
  return kDiagResponseSize;
}

/// @brief 解码 kOpDiag 应答 / Decode a kOpDiag answer.
inline bool DecodeDiagResponse(const uint8_t* resp, uint16_t len, DiagInfo& out,
                               uint8_t& status)
{
  if (resp == nullptr || len < 2U || resp[0] != kOpDiag)
  {
    return false;
  }
  status = resp[1];
  if (status != kStatusOk)
  {
    return true;
  }
  if (len < kDiagResponseSize || resp[2] != kDiagVersion)
  {
    return false;
  }
  out.flags = resp[3];
  out.free_heap = Detail::GetU32Le(resp + 4U);
  out.min_free_heap = Detail::GetU32Le(resp + 8U);
  out.uptime_ms = Detail::GetU32Le(resp + 12U);
  out.radio_tx = Detail::GetU32Le(resp + 16U);
  out.radio_rx = Detail::GetU32Le(resp + 20U);
  out.radio_err = Detail::GetU32Le(resp + 24U);
  out.uart_tx_bytes = Detail::GetU32Le(resp + 28U);
  out.uart_rx_bytes = Detail::GetU32Le(resp + 32U);
  out.uart_tx_drop = Detail::GetU32Le(resp + 36U);
  out.uart_rx_drop = Detail::GetU32Le(resp + 40U);
  out.uart_retries = Detail::GetU32Le(resp + 44U);
  return true;
}

// ---- kOpUartConfig (0x41) ----

/// 校验位编码（与 USB CDC ACM bParityType 一致）/ Parity encoding (matches USB CDC ACM
/// bParityType).
inline constexpr uint8_t kUartParityNone = 0U;
inline constexpr uint8_t kUartParityOdd = 1U;
inline constexpr uint8_t kUartParityEven = 2U;
inline constexpr uint8_t kUartParityMark = 3U;
inline constexpr uint8_t kUartParitySpace = 4U;

/// 停止位编码（与 USB CDC ACM bCharFormat 一致）/ Stop bits encoding (matches USB CDC
/// ACM bCharFormat).
inline constexpr uint8_t kUartStopBits1 = 0U;
inline constexpr uint8_t kUartStopBits1_5 = 1U;
inline constexpr uint8_t kUartStopBits2 = 2U;

/// 控制线状态位（与 USB CDC ACM SET_CONTROL_LINE_STATE 一致）/ Line state bits
/// (matches USB CDC ACM SET_CONTROL_LINE_STATE).
inline constexpr uint8_t kUartLineDtr = 0x01U;
inline constexpr uint8_t kUartLineRts = 0x02U;
inline constexpr uint8_t kUartLineMask = kUartLineDtr | kUartLineRts;

/// kOpUartConfig 应答状态标志 / Status flags in a kOpUartConfig answer.
inline constexpr uint8_t kUartFlagActive = 0x01U;
inline constexpr uint8_t kUartFlagRemote = 0x02U;
inline constexpr uint8_t kUartFlagSyncPending = 0x04U;

inline constexpr uint16_t kUartConfigSetRequestSize = 9U;
inline constexpr uint16_t kUartConfigResponseSize = 11U;

/// UART 线缆参数（控制口与无线子信道共用）/ UART line parameters (shared by control
/// port and radio UART subchannel).
struct UartConfig
{
  uint32_t baud = 115200U;
  uint8_t data_bits = 8U;
  uint8_t parity = kUartParityNone;
  uint8_t stop_bits = kUartStopBits1;
  uint8_t line_state = 0U;
};

/// @brief 校验 UART 参数是否合法 / Validate UART line parameters.
inline bool IsValidUartConfig(const UartConfig& cfg)
{
  return cfg.baud >= 300U && cfg.baud <= 10'000'000U && cfg.data_bits >= 5U &&
         cfg.data_bits <= 8U && cfg.parity <= kUartParitySpace &&
         cfg.stop_bits <= kUartStopBits2 && (cfg.line_state & ~kUartLineMask) == 0U;
}

/// @brief 编码 kOpUartConfig 查询（1 字节）或设置（9 字节）请求 / Encode a
///        kOpUartConfig query (1 byte) or set (9 bytes) request.
inline uint16_t EncodeUartConfigRequest(bool is_set, const UartConfig& cfg, uint8_t* out,
                                        uint16_t cap)
{
  if (out == nullptr)
  {
    return 0U;
  }
  if (!is_set)
  {
    if (cap < 1U)
    {
      return 0U;
    }
    out[0] = kOpUartConfig;
    return 1U;
  }
  if (cap < kUartConfigSetRequestSize || !IsValidUartConfig(cfg))
  {
    return 0U;
  }
  out[0] = kOpUartConfig;
  out[1] = cfg.data_bits;
  out[2] = cfg.parity;
  out[3] = cfg.stop_bits;
  Detail::PutU32Le(out + 4U, cfg.baud);
  out[8] = cfg.line_state;
  return kUartConfigSetRequestSize;
}

/// @brief 解析 kOpUartConfig 请求 / Parse a kOpUartConfig request.
inline bool ParseUartConfigRequest(const uint8_t* req, uint16_t len, bool& is_set,
                                   UartConfig& cfg)
{
  if (req == nullptr || len < 1U || req[0] != kOpUartConfig)
  {
    return false;
  }
  if (len == 1U)
  {
    is_set = false;
    return true;
  }
  if (len != kUartConfigSetRequestSize)
  {
    return false;
  }
  UartConfig parsed{};
  parsed.data_bits = req[1];
  parsed.parity = req[2];
  parsed.stop_bits = req[3];
  parsed.baud = Detail::GetU32Le(req + 4U);
  parsed.line_state = req[8];
  if (!IsValidUartConfig(parsed))
  {
    return false;
  }
  is_set = true;
  cfg = parsed;
  return true;
}

/// @brief 编码 kOpUartConfig 应答 / Encode a kOpUartConfig answer.
inline uint16_t EncodeUartConfigResponse(uint8_t status, const UartConfig& cfg,
                                         uint8_t flags, uint8_t* resp, uint16_t cap)
{
  if (status != kStatusOk)
  {
    return StatusOnly(kOpUartConfig, status, resp, cap);
  }
  if (resp == nullptr || cap < kUartConfigResponseSize)
  {
    return 0U;
  }
  resp[0] = kOpUartConfig;
  resp[1] = kStatusOk;
  resp[2] = cfg.data_bits;
  resp[3] = cfg.parity;
  resp[4] = cfg.stop_bits;
  Detail::PutU32Le(resp + 5U, cfg.baud);
  resp[9] = cfg.line_state;
  resp[10] = flags;
  return kUartConfigResponseSize;
}

/// @brief 解码 kOpUartConfig 应答 / Decode a kOpUartConfig answer.
inline bool DecodeUartConfigResponse(const uint8_t* resp, uint16_t len, uint8_t& status,
                                     UartConfig& cfg, uint8_t& flags)
{
  if (resp == nullptr || len < 2U || resp[0] != kOpUartConfig)
  {
    return false;
  }
  status = resp[1];
  if (status != kStatusOk)
  {
    return true;
  }
  if (len < kUartConfigResponseSize)
  {
    return false;
  }
  cfg.data_bits = resp[2];
  cfg.parity = resp[3];
  cfg.stop_bits = resp[4];
  cfg.baud = Detail::GetU32Le(resp + 5U);
  cfg.line_state = resp[9];
  flags = resp[10];
  return true;
}

}  // namespace XrDap::Control
