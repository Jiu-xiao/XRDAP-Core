// SPDX-License-Identifier: Apache-2.0
#pragma once

// 两块探针之间无线链路的包格式（docs/protocol.md 第 8 节）。纯逻辑，不碰硬件。
//
// 包：6 字节包头，后接最多 fragment 字节载荷，fragment = 收发器的 MaxPayload() - 6。
//   [0] 类型  [1] 序号  [2] 分片序号  [3] 分片数  [4..5] 消息总长，小端
// 类型：
//   1 COMMAND  DAP 命令，主机 -> 远端
//   2 ANSWER   它的应答，远端 -> 主机，序号与命令相同
//   3 PING     主机 -> 远端；载荷：会话号，u16 小端
//   4 PONG     远端 -> 主机；序号相同，载荷：远端现在持有的会话号
//   5 HELLO    配对（identity.hpp；自有布局，没有包头）
//   6 CONTROL  控制请求（op + 载荷），主机 -> 远端；像 COMMAND 一样以同序号的 ANSWER
//              应答，经过同样的会话规则
//   7 CHANNEL  主机 -> 远端，换数据信道；载荷：会话号 u16 小端，信道索引 u8
//              （channel.hpp）
//   8 CHANNEL_ACK  远端 -> 主机；序号相同，载荷同 CHANNEL；发完它远端就换信道
//   9 UART_DATA        无线串口数据（单包不分片）；载荷：
//                      [seq:u16][ack:u16][rx_credit:u16][flags:u8][rsv:u8][bytes...]
//  10 UART_ACK         无线串口确认/流控（单包不分片）；载荷：
//                      [ack:u16][rx_credit:u16][flags:u8][rsv:u8]
//  11 UART_CONFIG      无线串口参数同步；载荷：
//                      [cfg_seq:u8][data_bits:u8][parity:u8][stop_bits:u8][baud:u32][line_state:u8]
//  12 UART_CONFIG_ACK  无线串口参数应答；载荷：
//                      [cfg_seq:u8][status:u8][applied_baud:u32]
// 总长 total（至多 kMaxMessage）的消息分成 count = max(1, ceil(total / fragment)) 片；
// 第 i 片载有 [i * fragment, min(total, (i + 1) * fragment)) 字节。接收方只接受同一
// (序号, 片数, 总长) 的所有分片都到齐、且每片恰好是应有长度的消息，其余丢弃。
//
// Packet format of the radio link between two probes (docs/protocol.md section 8). Pure
// logic, no hardware.
//
// Packet: a 6-byte header, then up to `fragment` payload bytes, where fragment = the
// transceiver's MaxPayload() - 6.
//   [0] kind  [1] sequence  [2] fragment index  [3] fragment count
//   [4..5] message size (total), little endian
// Kinds:
//   1 COMMAND  a DAP command, host -> remote
//   2 ANSWER   its answer, remote -> host, same sequence as the command
//   3 PING     host -> remote; payload: session id, u16 little endian
//   4 PONG     remote -> host; same sequence, payload: the session id it now holds
//   5 HELLO    pairing (identity.hpp; its own layout, no header)
//   6 CONTROL  a control request (op + payload), host -> remote; answered by an ANSWER
//              with the same sequence like a COMMAND, under the same session rules
//   7 CHANNEL  host -> remote, change the data channel; payload: session id u16 little
//              endian, channel index u8 (channel.hpp)
//   8 CHANNEL_ACK  remote -> host; same sequence and payload as the CHANNEL; the remote
//              changes channel once it is sent
//   9 UART_DATA        wireless UART data (single unfragmented packet); payload:
//                      [seq:u16][ack:u16][rx_credit:u16][flags:u8][rsv:u8][bytes...]
//  10 UART_ACK         wireless UART ack / flow control; payload:
//                      [ack:u16][rx_credit:u16][flags:u8][rsv:u8]
//  11 UART_CONFIG      wireless UART line config sync; payload:
//                      [cfg_seq:u8][data_bits:u8][parity:u8][stop_bits:u8][baud:u32][line_state:u8]
//  12 UART_CONFIG_ACK  wireless UART line config ack; payload:
//                      [cfg_seq:u8][status:u8][applied_baud:u32]
// A message of `total` bytes (at most kMaxMessage) travels as count = max(1,
// ceil(total / fragment)) fragments; fragment i carries bytes [i * fragment,
// min(total, (i + 1) * fragment)). A receiver accepts a message only when every fragment
// of one (sequence, count, total) arrived and each fragment has exactly its length;
// anything else is dropped.

#include <cstdint>

#include "xrdap/radio/transceiver.hpp"

namespace XrDap::Radio
{

/// 包类型 / Packet kind.
enum Kind : uint8_t
{
  kCommand = 1,
  kAnswer = 2,
  kPing = 3,
  kPong = 4,
  kHello = 5,
  kControl = 6,
  kChannel = 7,
  kChannelAck = 8,
  kUartData = 9,
  kUartAck = 10,
  kUartConfig = 11,
  kUartConfigAck = 12,
};

/// 包头字节数 / Header size.
inline constexpr uint8_t kHeader = 6;
/// 一条消息（请求或应答）的最大长度 / Largest message (request or answer).
inline constexpr uint16_t kMaxMessage = 1024;
/// 一条消息最多的分片数（最短的包）/ Most fragments of one message (the shortest
/// packets).
inline constexpr uint8_t kMaxFragments =
    (kMaxMessage + (kMinPayload - kHeader) - 1) / (kMinPayload - kHeader);
static_assert(kMaxFragments <= 16, "the fragment mask has 16 bits");
/// PING、PONG 的载荷字节数 / Payload size of PING and PONG.
inline constexpr uint8_t kPingPayload = 2;
/// 带标志位的 PING 载荷字节数 / Payload size of PING with option flags.
inline constexpr uint8_t kPingWithFlagsPayload = 3;
/// PING 标志位：仅在远端已持有相同活跃会话时续租，绝不重建新租约 / PING flag: renew only
/// when the remote still holds the same active lease; never recreate a missing lease.
inline constexpr uint8_t kPingFlagRenewOnly = 0x01U;
/// CHANNEL、CHANNEL_ACK 的载荷字节数 / Payload size of CHANNEL and CHANNEL_ACK.
inline constexpr uint8_t kChannelPayload = 3;
/// UART_DATA 子头字节数 / Sub-header size of UART_DATA.
inline constexpr uint8_t kUartDataHeader = 8;
/// UART_ACK 载荷字节数 / Payload size of UART_ACK.
inline constexpr uint8_t kUartAckPayload = 6;
/// UART_CONFIG 载荷字节数 / Payload size of UART_CONFIG.
inline constexpr uint8_t kUartConfigPayload = 9;
/// UART_CONFIG_ACK 载荷字节数 / Payload size of UART_CONFIG_ACK.
inline constexpr uint8_t kUartConfigAckPayload = 6;
/// 单包 UART_DATA 最大用户字节数（零分片）/ Largest data chunk in one UART_DATA packet
/// (no fragmentation).
inline constexpr uint16_t kUartMaxChunk = 512;

/// UART_DATA / UART_ACK 标志位 / Flag bits for UART_DATA and UART_ACK.
inline constexpr uint8_t kUartFlagAckValid = 0x01U;
inline constexpr uint8_t kUartFlagReset = 0x02U;
inline constexpr uint8_t kUartFlagAckReq = 0x04U;
inline constexpr uint8_t kUartFlagMask =
    kUartFlagAckValid | kUartFlagReset | kUartFlagAckReq;

/// 是否为无线串口子信道包（Kind 9..12）/ Whether `kind` belongs to the UART subchannel.
inline constexpr bool IsUartPacket(uint8_t kind)
{
  return kind >= kUartData && kind <= kUartConfigAck;
}

/// 解析后的 UART_DATA 包（data 指向原包缓冲）/ Parsed UART_DATA packet (data points into
/// the source packet buffer).
struct UartDataPacket
{
  uint16_t seq = 0;
  uint16_t ack = 0;
  uint16_t rx_credit = 0;
  uint8_t flags = 0;
  uint8_t rsv = 0;
  const uint8_t* data = nullptr;
  uint16_t data_len = 0;
};

/// 解析后的 UART_ACK 包 / Parsed UART_ACK packet.
struct UartAckPacket
{
  uint16_t ack = 0;
  uint16_t rx_credit = 0;
  uint8_t flags = 0;
  uint8_t rsv = 0;
};

/// UART_CONFIG 载荷 / UART_CONFIG packet payload.
struct UartConfigPacket
{
  uint8_t cfg_seq = 0;
  uint8_t data_bits = 8;
  uint8_t parity = 0;
  uint8_t stop_bits = 0;
  uint32_t baud = 115200;
  uint8_t line_state = 0;
};

/// UART_CONFIG_ACK 载荷 / UART_CONFIG_ACK packet payload.
struct UartConfigAckPacket
{
  uint8_t cfg_seq = 0;
  uint8_t status = 0;
  uint32_t applied_baud = 0;
};

/// @brief total 字节的消息分成几片 / Number of fragments of a `total`-byte message.
uint8_t FragmentCount(uint16_t total, uint16_t fragment);

/// @brief 写出消息的第 index 片，返回包长 / Write fragment `index` of a message and
///        return the packet size.
/// @param out 至少 kHeader + fragment 字节 / At least kHeader + fragment bytes.
uint16_t BuildFragment(uint8_t kind, uint8_t sequence, const uint8_t* message,
                       uint16_t total, uint16_t fragment, uint8_t index, uint8_t* out);

/// @brief 这是消息的最后一片（包长已检查）/ This is the last fragment of its message
///        (packet size checked).
inline bool IsLastFragment(const uint8_t* packet)
{
  return static_cast<uint16_t>(packet[2]) + 1U >= packet[3];
}

/// @brief 写出 PING 或 PONG，返回包长 / Write a PING or PONG and return its size.
uint8_t BuildPing(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t* out);

/// @brief 写出 PING 或 PONG（可选携带 RENEW_ONLY 标志），返回包长 / Write a PING or
///        PONG (optionally setting RENEW_ONLY) and return its size.
uint8_t BuildPing(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t* out,
                  bool renew_only);

/// @brief 解析 PING 或 PONG 的会话号 / Parse the session id of a PING or PONG.
bool ParsePing(const uint8_t* packet, int size, uint16_t& session);

/// @brief 解析 PING 或 PONG 的会话号和 RENEW_ONLY 标志 / Parse the session id and
///        RENEW_ONLY flag of a PING or PONG.
bool ParsePing(const uint8_t* packet, int size, uint16_t& session, bool& renew_only);

/// @brief 写出 CHANNEL 或 CHANNEL_ACK，返回包长 / Write a CHANNEL or CHANNEL_ACK and
///        return its size.
uint8_t BuildChannel(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t channel,
                     uint8_t* out);

/// @brief 解析 CHANNEL 或 CHANNEL_ACK / Parse a CHANNEL or CHANNEL_ACK.
bool ParseChannel(const uint8_t* packet, int size, uint16_t& session, uint8_t& channel);

/// @brief 写出 UART_DATA，返回包长；参数非法或缓冲不足返回 0 / Write UART_DATA and
///        return its packet size, or 0 on invalid arguments / insufficient buffer.
uint16_t BuildUartData(uint16_t seq, uint16_t ack, uint16_t rx_credit, uint8_t flags,
                       const uint8_t* data, uint16_t data_len, uint8_t* out,
                       uint16_t out_cap);

/// @brief 解析并校验 UART_DATA / Parse and validate UART_DATA.
bool ParseUartData(const uint8_t* packet, int size, UartDataPacket& out);

/// @brief 写出 UART_ACK，返回包长；缓冲不足返回 0 / Write UART_ACK and return its packet
///        size, or 0 on insufficient buffer.
uint8_t BuildUartAck(uint16_t ack, uint16_t rx_credit, uint8_t flags, uint8_t* out,
                     uint16_t out_cap);

/// @brief 解析并校验 UART_ACK / Parse and validate UART_ACK.
bool ParseUartAck(const uint8_t* packet, int size, UartAckPacket& out);

/// @brief 写出 UART_CONFIG，返回包长；缓冲不足返回 0 / Write UART_CONFIG and return its
///        packet size, or 0 on insufficient buffer.
uint8_t BuildUartConfig(const UartConfigPacket& cfg, uint8_t* out, uint16_t out_cap);

/// @brief 解析并校验 UART_CONFIG / Parse and validate UART_CONFIG.
bool ParseUartConfig(const uint8_t* packet, int size, UartConfigPacket& out);

/// @brief 写出 UART_CONFIG_ACK，返回包长；缓冲不足返回 0 / Write UART_CONFIG_ACK and
///        return its packet size, or 0 on insufficient buffer.
uint8_t BuildUartConfigAck(const UartConfigAckPacket& ack, uint8_t* out,
                           uint16_t out_cap);

/// @brief 解析并校验 UART_CONFIG_ACK / Parse and validate UART_CONFIG_ACK.
bool ParseUartConfigAck(const uint8_t* packet, int size, UartConfigAckPacket& out);

/// @brief 把分片拼回消息 / Reassembles fragments into a message.
class Reassembler
{
 public:
  /// 一片的处理结果 / Outcome of one fragment.
  enum class Result : uint8_t
  {
    INCOMPLETE,  ///< 还缺分片 / fragments still missing
    COMPLETE,    ///< 消息齐了，Size() 为长度 / the message is complete, see Size()
    REJECTED,   ///< 分片与规范不符，已丢弃 / the fragment breaks the spec and was dropped
    DUPLICATE,  ///< 刚拼齐的消息的分片，已丢弃 / a fragment of the message just
                ///< completed, dropped
  };

  /// @param buffer 消息缓冲，capacity 字节 / Message buffer of `capacity` bytes.
  constexpr Reassembler(uint8_t* buffer, uint16_t capacity)
      : buffer_(buffer), capacity_(capacity)
  {
  }

  /// 丢掉拼了一半的消息 / Drop a partly assembled message.
  void Reset()
  {
    mask_ = 0;
    done_ = false;
    last_fragment_new_ = false;
  }

  /// @brief 收下一片 / Take one fragment.
  /// @param packet 完整的包（含包头）/ The whole packet including the header.
  /// @param fragment 当前速率下的分片长度 / Fragment size at the current rate.
  /// @note 序号、片数或总长与在拼的消息不同时，先丢掉在拼的消息。消息拼齐后，同一消息
  ///       的分片都作为 DUPLICATE 丢弃 / A different sequence, count or total first drops
  ///       the message being assembled. After a message completes, its fragments are
  ///       dropped as DUPLICATE.
  Result Add(const uint8_t* packet, int size, uint16_t fragment);

  /// 这个包头与当前消息的序号、片数和总长都相同（包长已检查）/ This header has the
  /// sequence, count and total of the current message (packet size checked).
  bool IsSameMessage(const uint8_t* packet) const
  {
    return packet[1] == sequence_ && packet[3] == count_ &&
           static_cast<uint16_t>(packet[4] | packet[5] << 8) == total_;
  }

  /// 拼齐的消息长度 / Size of the completed message.
  uint16_t Size() const { return total_; }
  /// 拼齐的消息序号 / Sequence of the completed message.
  uint8_t Sequence() const { return sequence_; }
  /// 最近一次 Add(INCOMPLETE/COMPLETE) 是否首次写入了该分片 / Whether the last Add()
  /// populated a previously unseen fragment.
  bool LastFragmentNew() const { return last_fragment_new_; }

 private:
  uint8_t* buffer_;
  uint16_t capacity_;
  uint16_t mask_ = 0;
  uint16_t total_ = 0;
  uint8_t sequence_ = 0;
  uint8_t count_ = 0;
  bool done_ = false;  // 上一个消息刚拼齐 / the last message just completed
  bool last_fragment_new_ = false;
};

}  // namespace XrDap::Radio
