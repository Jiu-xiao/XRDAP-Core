// SPDX-License-Identifier: Apache-2.0
#include "xrdap/radio/packet.hpp"

#include <cstring>

namespace XrDap::Radio
{

namespace
{

void PutHeader(uint8_t* out, uint8_t kind, uint8_t sequence, uint8_t index, uint8_t count,
               uint16_t total)
{
  out[0] = kind;
  out[1] = sequence;
  out[2] = index;
  out[3] = count;
  out[4] = static_cast<uint8_t>(total);
  out[5] = static_cast<uint8_t>(total >> 8);
}

void PutU16(uint8_t* dst, uint16_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xFFU);
  dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

void PutU32(uint8_t* dst, uint32_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xFFU);
  dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
  dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
  dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

uint16_t GetU16(const uint8_t* src)
{
  return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                               (static_cast<uint16_t>(src[1]) << 8U));
}

uint32_t GetU32(const uint8_t* src)
{
  return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8U) |
         (static_cast<uint32_t>(src[2]) << 16U) | (static_cast<uint32_t>(src[3]) << 24U);
}

bool ValidateSinglePacketHeader(const uint8_t* packet, int size, uint8_t expected_kind,
                                uint16_t& payload_len)
{
  if (packet == nullptr || size < kHeader || packet[0] != expected_kind ||
      packet[2] != 0U || packet[3] != 1U)
  {
    return false;
  }
  const uint16_t total = GetU16(packet + 4);
  if (static_cast<int>(kHeader) + static_cast<int>(total) != size)
  {
    return false;
  }
  payload_len = total;
  return true;
}

uint16_t FragmentLength(uint16_t total, uint16_t fragment, uint8_t index)
{
  const uint32_t offset = static_cast<uint32_t>(index) * fragment;
  if (offset >= total)
  {
    return 0U;
  }
  const uint32_t rest = total - offset;
  return static_cast<uint16_t>(rest < fragment ? rest : fragment);
}

}  // namespace

uint8_t FragmentCount(uint16_t total, uint16_t fragment)
{
  if (total == 0U)
  {
    return 1U;
  }
  return static_cast<uint8_t>((total + fragment - 1U) / fragment);
}

uint16_t BuildFragment(uint8_t kind, uint8_t sequence, const uint8_t* message,
                       uint16_t total, uint16_t fragment, uint8_t index, uint8_t* out)
{
  const uint16_t length = FragmentLength(total, fragment, index);
  PutHeader(out, kind, sequence, index, FragmentCount(total, fragment), total);
  if (length != 0U)
  {
    std::memcpy(out + kHeader, message + static_cast<uint32_t>(index) * fragment, length);
  }
  return static_cast<uint16_t>(kHeader + length);
}

uint8_t BuildPing(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t* out)
{
  return BuildPing(kind, sequence, session, out, false);
}

uint8_t BuildPing(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t* out,
                  bool renew_only)
{
  if (renew_only && kind == kPing && session != 0U)
  {
    PutHeader(out, kind, sequence, 0, 1, kPingWithFlagsPayload);
    out[kHeader] = static_cast<uint8_t>(session);
    out[kHeader + 1] = static_cast<uint8_t>(session >> 8);
    out[kHeader + 2] = kPingFlagRenewOnly;
    return kHeader + kPingWithFlagsPayload;
  }
  PutHeader(out, kind, sequence, 0, 1, kPingPayload);
  out[kHeader] = static_cast<uint8_t>(session);
  out[kHeader + 1] = static_cast<uint8_t>(session >> 8);
  return kHeader + kPingPayload;
}

bool ParsePing(const uint8_t* packet, int size, uint16_t& session)
{
  if (packet == nullptr || size != kHeader + kPingPayload || packet[2] != 0U ||
      packet[3] != 1U || GetU16(packet + 4) != kPingPayload)
  {
    return false;
  }
  session = static_cast<uint16_t>(packet[kHeader] | packet[kHeader + 1] << 8);
  return true;
}

bool ParsePing(const uint8_t* packet, int size, uint16_t& session, bool& renew_only)
{
  if (packet == nullptr || size < kHeader + kPingPayload || packet[2] != 0U ||
      packet[3] != 1U)
  {
    return false;
  }
  const uint16_t total = GetU16(packet + 4);
  if (size == kHeader + kPingPayload && total == kPingPayload)
  {
    session = static_cast<uint16_t>(packet[kHeader] | packet[kHeader + 1] << 8);
    renew_only = false;
    return true;
  }
  if (size == kHeader + kPingWithFlagsPayload && total == kPingWithFlagsPayload)
  {
    const uint8_t flags = packet[kHeader + 2];
    if ((flags & ~kPingFlagRenewOnly) != 0U)
    {
      return false;
    }
    session = static_cast<uint16_t>(packet[kHeader] | packet[kHeader + 1] << 8);
    renew_only = (flags & kPingFlagRenewOnly) != 0U;
    return true;
  }
  return false;
}

uint8_t BuildChannel(uint8_t kind, uint8_t sequence, uint16_t session, uint8_t channel,
                     uint8_t* out)
{
  PutHeader(out, kind, sequence, 0, 1, kChannelPayload);
  out[kHeader] = static_cast<uint8_t>(session);
  out[kHeader + 1] = static_cast<uint8_t>(session >> 8);
  out[kHeader + 2] = channel;
  return kHeader + kChannelPayload;
}

bool ParseChannel(const uint8_t* packet, int size, uint16_t& session, uint8_t& channel)
{
  if (packet == nullptr || size != kHeader + kChannelPayload ||
      (packet[0] != kChannel && packet[0] != kChannelAck) || packet[2] != 0U ||
      packet[3] != 1U || GetU16(packet + 4) != kChannelPayload)
  {
    return false;
  }
  session = static_cast<uint16_t>(packet[kHeader] | packet[kHeader + 1] << 8);
  channel = packet[kHeader + 2];
  return true;
}

uint16_t BuildUartData(uint16_t seq, uint16_t ack, uint16_t rx_credit, uint8_t flags,
                       const uint8_t* data, uint16_t data_len, uint8_t* out,
                       uint16_t out_cap)
{
  if (out == nullptr || data_len > kUartMaxChunk || (data_len != 0U && data == nullptr) ||
      (flags & ~kUartFlagMask) != 0U)
  {
    return 0U;
  }
  const uint16_t payload_len = static_cast<uint16_t>(kUartDataHeader + data_len);
  const uint16_t total_len = static_cast<uint16_t>(kHeader + payload_len);
  if (out_cap < total_len)
  {
    return 0U;
  }
  PutHeader(out, kUartData, static_cast<uint8_t>(seq & 0xFFU), 0U, 1U, payload_len);
  PutU16(out + kHeader, seq);
  PutU16(out + kHeader + 2, ack);
  PutU16(out + kHeader + 4, rx_credit);
  out[kHeader + 6] = flags;
  out[kHeader + 7] = 0U;
  if (data_len != 0U)
  {
    std::memcpy(out + kHeader + kUartDataHeader, data, data_len);
  }
  return total_len;
}

bool ParseUartData(const uint8_t* packet, int size, UartDataPacket& out)
{
  uint16_t payload_len = 0U;
  if (!ValidateSinglePacketHeader(packet, size, kUartData, payload_len) ||
      payload_len < kUartDataHeader ||
      payload_len > static_cast<uint16_t>(kUartDataHeader + kUartMaxChunk))
  {
    return false;
  }
  out.seq = GetU16(packet + kHeader);
  out.ack = GetU16(packet + kHeader + 2);
  out.rx_credit = GetU16(packet + kHeader + 4);
  out.flags = packet[kHeader + 6];
  out.rsv = packet[kHeader + 7];
  if (packet[1] != static_cast<uint8_t>(out.seq & 0xFFU) ||
      (out.flags & ~kUartFlagMask) != 0U || out.rsv != 0U)
  {
    return false;
  }
  out.data_len = static_cast<uint16_t>(payload_len - kUartDataHeader);
  out.data = out.data_len != 0U ? (packet + kHeader + kUartDataHeader) : nullptr;
  return true;
}

uint8_t BuildUartAck(uint16_t ack, uint16_t rx_credit, uint8_t flags, uint8_t* out,
                     uint16_t out_cap)
{
  constexpr uint8_t kTotalLen = kHeader + kUartAckPayload;
  if (out == nullptr || out_cap < kTotalLen || (flags & ~kUartFlagMask) != 0U)
  {
    return 0U;
  }
  PutHeader(out, kUartAck, static_cast<uint8_t>(ack & 0xFFU), 0U, 1U, kUartAckPayload);
  PutU16(out + kHeader, ack);
  PutU16(out + kHeader + 2, rx_credit);
  out[kHeader + 4] = flags;
  out[kHeader + 5] = 0U;
  return kTotalLen;
}

bool ParseUartAck(const uint8_t* packet, int size, UartAckPacket& out)
{
  uint16_t payload_len = 0U;
  if (!ValidateSinglePacketHeader(packet, size, kUartAck, payload_len) ||
      payload_len != kUartAckPayload)
  {
    return false;
  }
  out.ack = GetU16(packet + kHeader);
  out.rx_credit = GetU16(packet + kHeader + 2);
  out.flags = packet[kHeader + 4];
  out.rsv = packet[kHeader + 5];
  if (packet[1] != static_cast<uint8_t>(out.ack & 0xFFU) ||
      (out.flags & ~kUartFlagMask) != 0U || out.rsv != 0U)
  {
    return false;
  }
  return true;
}

uint8_t BuildUartConfig(const UartConfigPacket& cfg, uint8_t* out, uint16_t out_cap)
{
  constexpr uint8_t kTotalLen = kHeader + kUartConfigPayload;
  if (out == nullptr || out_cap < kTotalLen)
  {
    return 0U;
  }
  PutHeader(out, kUartConfig, cfg.cfg_seq, 0U, 1U, kUartConfigPayload);
  out[kHeader] = cfg.cfg_seq;
  out[kHeader + 1] = cfg.data_bits;
  out[kHeader + 2] = cfg.parity;
  out[kHeader + 3] = cfg.stop_bits;
  PutU32(out + kHeader + 4, cfg.baud);
  out[kHeader + 8] = cfg.line_state;
  return kTotalLen;
}

bool ParseUartConfig(const uint8_t* packet, int size, UartConfigPacket& out)
{
  uint16_t payload_len = 0U;
  if (!ValidateSinglePacketHeader(packet, size, kUartConfig, payload_len) ||
      payload_len != kUartConfigPayload)
  {
    return false;
  }
  out.cfg_seq = packet[kHeader];
  if (packet[1] != out.cfg_seq)
  {
    return false;
  }
  out.data_bits = packet[kHeader + 1];
  out.parity = packet[kHeader + 2];
  out.stop_bits = packet[kHeader + 3];
  out.baud = GetU32(packet + kHeader + 4);
  out.line_state = packet[kHeader + 8];
  return true;
}

uint8_t BuildUartConfigAck(const UartConfigAckPacket& ack, uint8_t* out, uint16_t out_cap)
{
  constexpr uint8_t kTotalLen = kHeader + kUartConfigAckPayload;
  if (out == nullptr || out_cap < kTotalLen)
  {
    return 0U;
  }
  PutHeader(out, kUartConfigAck, ack.cfg_seq, 0U, 1U, kUartConfigAckPayload);
  out[kHeader] = ack.cfg_seq;
  out[kHeader + 1] = ack.status;
  PutU32(out + kHeader + 2, ack.applied_baud);
  return kTotalLen;
}

bool ParseUartConfigAck(const uint8_t* packet, int size, UartConfigAckPacket& out)
{
  uint16_t payload_len = 0U;
  if (!ValidateSinglePacketHeader(packet, size, kUartConfigAck, payload_len) ||
      payload_len != kUartConfigAckPayload)
  {
    return false;
  }
  out.cfg_seq = packet[kHeader];
  if (packet[1] != out.cfg_seq)
  {
    return false;
  }
  out.status = packet[kHeader + 1];
  out.applied_baud = GetU32(packet + kHeader + 2);
  return true;
}

Reassembler::Result Reassembler::Add(const uint8_t* packet, int size, uint16_t fragment)
{
  last_fragment_new_ = false;
  if (size < kHeader || fragment == 0U)
  {
    return Result::REJECTED;
  }
  const uint8_t sequence = packet[1];
  const uint8_t index = packet[2];
  const uint8_t count = packet[3];
  const uint16_t total = static_cast<uint16_t>(packet[4] | packet[5] << 8);
  const uint16_t length = static_cast<uint16_t>(size - kHeader);
  // 每一片自己就要符合规范：片数与总长相符，序号在片数之内，长度恰是序号对应的长度。
  // Each fragment must agree with the spec on its own: a count that matches the total,
  // an index inside it, and exactly the length the index implies.
  if (total > capacity_ || count == 0U || count > kMaxFragments ||
      count != FragmentCount(total, fragment) || index >= count ||
      length != FragmentLength(total, fragment, index))
  {
    return Result::REJECTED;
  }
  // 刚拼齐的消息的重发不再拼一次：内容已经齐了，到了一片就知道对方还要应答。
  // A resend of the message just completed is not assembled again: the content is
  // complete, and one fragment is enough to know that the peer still wants the answer.
  if (done_ && IsSameMessage(packet))
  {
    return Result::DUPLICATE;
  }
  done_ = false;
  if (mask_ == 0U || sequence != sequence_ || count != count_ || total != total_)
  {
    mask_ = 0;
    sequence_ = sequence;
    count_ = count;
    total_ = total;
  }
  const uint16_t bit = static_cast<uint16_t>(1U << index);
  const bool is_new = (mask_ & bit) == 0U;
  if (length != 0U && is_new)
  {
    std::memcpy(buffer_ + static_cast<uint32_t>(index) * fragment, packet + kHeader,
                length);
  }
  mask_ = static_cast<uint16_t>(mask_ | bit);
  last_fragment_new_ = is_new;
  if (mask_ != static_cast<uint16_t>((1U << count) - 1U))
  {
    return Result::INCOMPLETE;
  }
  mask_ = 0;
  done_ = true;
  return Result::COMPLETE;
}

}  // namespace XrDap::Radio
