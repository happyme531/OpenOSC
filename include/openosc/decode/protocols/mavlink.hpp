#pragma once
#include "openosc/decode/protocols/byte_replay.hpp"
#include "openosc/decode/protocols/uart.hpp"

namespace openosc::decoding::protocols {
struct MavlinkOptions {
    uint32_t baud = 57600; // SiK telemetry radios; autopilots are often 57600 or 115200.
    bool inverted = false; // A normal (idle high) UART line; true for a line that idles low.
    bool valid() const { return baud != 0; }
};
// MAVLink v1 (STX 0xFE) and v2 (STX 0xFD) on one UART line, 8N1, LSB first, MARK = 1 (plan §8.1, modelled
// on the Modbus decoder). The version is taken from each frame's start byte; the length byte delimits the
// frame, so a 0xFE/0xFD inside a payload is data. A start byte seen while hunting may still be one inside
// a payload (the record began mid-frame, or a byte was lost): such a frame proves false and is read again
// from its second byte (ByteReplay), its start byte then a fragment, so the frames it swallowed decode.
// A frame proves false, and is read again when a start byte follows its own, when:
//   - its CRC_EXTRA is known and the CRC does not match;
//   - v2, an incompatibility flag other than signed is set, and the CRC cannot be checked (a receiver
//     drops such a frame; with a known CRC_EXTRA a matching CRC keeps it, flagged IncompatUnknown). Found
//     at the header's end: with no start byte after its own, its bytes so far become a fragment and the
//     hunt goes on;
//   - its CRC cannot be checked and the byte after it is neither a start byte nor after an idle gap of a
//     character or more (a real frame ends where the next begins or the line rests), or a start byte
//     inside it follows such a gap (the start of a frame it swallowed).
// A frame with no start byte after its own stays as decoded (CheckFailed or NotChecked): reading it again
// could find nothing, and a real frame damaged on the line keeps its fields and its CRC verdict.
// Limits: the payload is read back from the result pool, so a frame whose payload the pool could not
// hold, or one found false once ReplayBudget bytes were read again in the record, also stays as decoded. A false frame still open at the record's end cannot be told and stays Cut. Bytes read
// again have estimated times (FrameTape) and no framing verdict.
//   v1 layout  STX, LEN, SEQ, SYSID, COMPID, MSGID(1), payload[LEN], CRC low, CRC high
//   v2 layout  STX, LEN, INCOMPAT, COMPAT, SEQ, SYSID, COMPID, MSGID(3), payload[LEN], CRC low, CRC high,
//              and a 13-byte signature when INCOMPAT bit 0 (0x01) is set
//   CRC        MAVLink's CRC-16/X.25 (crc_accumulate) over every byte from LEN to the end of the payload,
//              from FFFFh, then one more accumulate of the message's CRC_EXTRA seed. The seed is known only
//              for the messages in the common-dialect table below; other IDs decode but are NotChecked.
// One MavlinkFrame event from the STX to the last CRC (or signature) byte:
//   field  bits 0-23 the message ID, bit 24 v2, bit 25 signed, bit 26 the CRC was checked, bit 27 an
//          unsupported incompatibility flag is set (the decode may be wrong)
//   aux    bits 0-7 SYSID, bits 8-15 COMPID, bits 16-23 SEQ, bits 24-31 the segment group
//   payload the message payload bytes (0..255), one element each
// Flags: CheckFailed (the CRC), Framing (a UART stop bit at space inside the frame), NotChecked (no
// CRC_EXTRA for this ID, or the record cut the frame before its CRC), Note (an unsupported incompat flag),
// Cut (the frame runs past the record), FsLow.
// Bytes before the first STX, between frames, or of a false frame are a Cut MavlinkFragment.
class MavlinkDecoder final : public ProtocolDecoder {
public:
    static constexpr uint8_t StxV1 = 0xFE, StxV2 = 0xFD;
    static constexpr unsigned MaxPayload = 255, SignatureBytes = 13;
    static constexpr uint8_t IncompatSigned = 0x01;
    // Field bits above the 24-bit message ID. IncompatUnknown: a v2 frame carries an incompatibility flag
    // other than signed, so a receiver must drop it (MAVLink spec); the analyser still decodes it as a
    // standard v2 frame but the layout may be wrong, so the frame is flagged.
    static constexpr uint32_t V2 = 1u << 24, Signed = 1u << 25, CrcChecked = 1u << 26, IncompatUnknown = 1u << 27;
    static constexpr unsigned HeadBytes = 10, TailBytes = 2 + SignatureBytes; // A v2 STX..MSGID; CRC, signature.
    static constexpr unsigned ReplayBudget = 1024; // Bytes read again in one record: a quarter of the pool.
    // False (nothing decoded) for invalid options or a bit outside 2..2^24 points.
    bool configure(const MavlinkOptions &options, const Rational &samplesPerSecond);
    void start(ResultSet &result, int initialLevel) override;
    void feed(const Transition *transitions, unsigned count, ResultSet &result) override;
    void finish(uint32_t samples, ResultSet &result) override;
    uint32_t dropped() const { return writer_.dropped(); }
    // One byte of MAVLink's CRC-16/X.25, the register from FFFFh (crc_accumulate).
    static uint16_t crcAccumulate(uint16_t crc, uint8_t byte);
    // Event field / aux readers.
    static uint32_t messageId(const DecodeEvent &e) { return e.field & 0xFFFFFFu; }
    static bool v2(const DecodeEvent &e) { return e.field & V2; }
    static bool isSigned(const DecodeEvent &e) { return e.field & Signed; }
    static bool crcChecked(const DecodeEvent &e) { return e.field & CrcChecked; }
    static bool incompatUnknown(const DecodeEvent &e) { return e.field & IncompatUnknown; }
    static unsigned sysId(const DecodeEvent &e) { return e.aux & 0xFFu; }
    static unsigned compId(const DecodeEvent &e) { return (e.aux >> 8) & 0xFFu; }
    static unsigned sequence(const DecodeEvent &e) { return (e.aux >> 16) & 0xFFu; }
    // The message's name from the common dialect, or nullptr (an unknown ID).
    static const char *messageName(uint32_t id);
    // The message's CRC_EXTRA seed; false when the ID is not in the table.
    static bool crcExtra(uint32_t id, uint8_t &out);
private:
    enum class State : uint8_t { Hunt, Header, Payload, Crc, Signature, Confirm };
    using Tape = FrameTape<HeadBytes, TailBytes>;
    void edge(uint32_t index, int level, ResultSet &result);
    void character(ResultSet &result);
    // A byte from the line, then every byte read again because of it (character()); one byte (handle()).
    void handle(uint8_t value, uint32_t first, uint32_t last, ResultSet &result);
    void beginFrame(uint8_t stx, uint32_t first, uint32_t last, ResultSet &result);
    void headerDone(ResultSet &result);
    // The open frame is false: its start byte becomes a fragment and its bytes are read again. False: it
    // cannot be (see the limits above) and the caller closes it as it is. `abandon`: when it cannot be
    // read again, all its bytes so far become the fragment instead (a header that cannot be a frame).
    bool reject(bool withCurrent, uint8_t value, uint32_t first, uint32_t last, ResultSet &result, bool abandon = false);
    static bool isStx(uint8_t b) { return b == StxV1 || b == StxV2; }
    void closeFrame(uint32_t last, uint16_t flags, ResultSet &result);
    uint16_t verdict() const { return uint16_t(crcKnown_ ? (crcReceived_ != crcCalc_ ? CheckFailed : 0) : NotChecked); }
    void flushFragment(ResultSet &result);
    uint32_t slack() const { return charPoints_ / 20u; } // Half a bit of the 10-bit character: a later start is a gap.
    uint16_t base() const { return clock_.low() ? uint16_t(FsLow) : uint16_t(0); }
    BitClock clock_;
    CharacterFormat format_;
    CharacterReceiver rx_;
    EventWriter writer_;
    ByteReplay<Tape, ReplayBudget> replay_;
    uint32_t frameFirst_ = 0, fragmentFirst_ = 0, fragmentLast_ = 0, lastByteEnd_ = 0;
    uint32_t messageId_ = 0, charPoints_ = 0;
    uint16_t crc_ = 0xFFFF, crcReceived_ = 0, crcCalc_ = 0, frameAt_ = 0;
    uint8_t len_ = 0, payloadSeen_ = 0, headerSeen_ = 0, headerNeed_ = 0, crcSeen_ = 0, signatureSeen_ = 0;
    uint8_t sysId_ = 0, compId_ = 0, seq_ = 0, incompat_ = 0, crcSeed_ = 0;
    State state_ = State::Hunt;
    int8_t level_ = -1;
    bool configured_ = false, inverted_ = false, v2_ = false, signed_ = false, crcKnown_ = false, fragment_ = false;
    bool fragmentStored_ = false; // The open fragment is the set's last event (a false frame recast).
    bool restingStx_ = false;     // A start byte after an idle gap inside the open frame.
};
} // namespace openosc::decoding::protocols
