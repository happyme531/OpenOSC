#pragma once
#include "openosc/decode/protocols/types.hpp"

namespace openosc::decoding::protocols {
// Infrared remote codes on the output of an IR receiver module (its OUT pin: idle high, low while a
// burst of carrier is received). The carrier itself is not decoded: a raw 38 kHz line never makes a
// leader and stays one fragment. Formats: NEC (pulse distance), RC-5 and RC-6 (Manchester), told apart by
// their first burst after an idle line (NEC's 9 ms leader, RC-6's 2.666 ms leader, or a half bit of 889 us
// or two for RC-5).
// NEC, as Vishay "Data Formats for IR Remote Control" (document 80071) and TI SLAA644B (5.1) state it:
//   leader  a 9 ms burst, then 4.5 ms of space before a data frame (Vishay, TI) or 2.25 ms before the
//           repeat frame's 560 us burst (TI, Figure 14);
//   bit     a 560 us burst (TI); its value by the distance from its burst to the next one: 1.125 ms a 0,
//           2.25 ms a 1 (Vishay); 32 bits, each byte LSB first (TI, Figure 13): address, address
//           inverted, command, command inverted; a 560 us tail burst ends the last bit (TI).
// Neither document gives tolerances: every window below is this decoder's own choice. A burst of 6.75 ms
// or more is a leader. Distances and the leader's space are decided at the middle between their two
// values (1.6875 ms, 3.375 ms) and are SyncError outside +-25 % of them; a bit's burst is SyncError
// outside 280..1120 us (half to twice 560 us: receiver modules stretch and shorten bursts). A distance
// over 2.8125 ms (2.25 ms + 25 %) is no bit: it ends a frame. The frame periods the two documents give
// (108 and 110 ms) are not checked.
// RC-5, as TI SLAA644B (5.2) states it: 14 bits of 1.778 ms, each two halves of 889 us; a 1 is space then
// burst, a 0 burst then space (Figure 19): S1 and S2 (1), the toggle bit, 5 address bits and 6 command
// bits, MSB first (Figure 20). Extended RC-5 reuses S2 as the inverted command bit 6.
// The first edge seen is S1's middle (its first half is idle, at least 2.5 half bits). An interval between
// edges is one half bit within +-25 % of 889 us or two within +-25 % of 1.778 ms, the decoder's own windows.
// A frame is reported only when every interval is in them and all 14 bits are read; anything else is a
// fragment, never a frame with an error: NEC bits (560 us bursts) whose leader is not in the record would
// otherwise read as RC-5 frames now and then.
// RC-6, as SB-Projects' RC-6 page (sbprojects.net/knowledge/ir/rc6.php) states it: a unit t of 444 us (16
// periods of 36 kHz); a leader of 6t of burst and 2t of space; a start bit (always 1), three mode bits and
// the toggle bit, then the data bits, MSB first. A bit is two units, a 1 burst then space and a 0 space
// then burst (the opposite of RC-5); the toggle bit alone is four units. Mode 0 has 16 data bits, 8 of
// address and 8 of command. That page describes mode 0 only: a frame of another mode is noted and shown by
// position, its 1..64 data bits as bytes (the last one filled with zeros). The JP1 wiki's IRP notation and
// the Linux kernel's protocol list give 20, 24 and 32 data bits for mode 6.
// The source gives no tolerances: the windows are this decoder's own. The leader's burst is 2.222..3.333 ms
// (from the middle between RC-5's two half bits and 6t, to 6t + 25 %). An interval between edges after it
// is one, two or three units, decided at the middles between them (667 and 1111 us); under half a unit it
// is no part of a frame, and a space over 3.5 units (1.556 ms) is the idle line after one. As for RC-5, a
// frame is reported only when every interval and bit fits and the frame is whole (mode 0: 16 data bits);
// anything else is a fragment. At 10 kS/s a unit is 4.4 points: a receiver module that stretches its
// bursts by more than about 100 us can then move an interval past a decision; 20 kS/s leaves room for it.
// Events, each from its leader's first point (RC-5: S1's start) to the end of its last bit or burst:
//   IrNecFrame   field bits 0-7 the address low byte, 8-15 the command, 16-23 the extended address
//                high byte (when received), aux bits 0-5 the bits
//                received (32 for a whole frame), bits 24-31 the segment group; payload the whole bytes
//                received, as sent (address, ~address, command, ~command).
//   IrNecRepeat  the repeat frame (leader, 2.25 ms, a burst): no payload.
//   IrRc5Frame   field bits 0-4 the address, 8-14 the command, 24 the toggle bit, 25 S2; payload the address
//                and the command.
//   IrRc6Frame   field bits 0-7 the address and 8-15 the command (mode 0), 24 the toggle bit, 26-28 the
//                mode, aux bits 0-6 the data bits; payload the data bits as bytes. Note: not mode 0.
//   IrFragment   bursts before the record's first leader (Cut), or between frames (Framing).
// Flags: CheckFailed (NEC command check failed), Note (extended NEC address or RC-5 command, or a
// nonzero RC-6 mode), Framing, SyncError, Cut (the record ends inside a frame), FsLow (fewer than
// MinPointsPerBit samples per NEC burst or RC-6 unit).
class IrDecoder final : public ProtocolDecoder {
public:
    static constexpr uint32_t LeaderBurstUs = 9000, LeaderBurstMinUs = 6750, DataSpaceUs = 4500, RepeatSpaceUs = 2250,
                              BurstUs = 560, BurstMinUs = 280, BurstMaxUs = 1120, ZeroUs = 1125, OneUs = 2250,
                              Rc5HalfUs = 889, Rc6UnitUs = 444;
    static constexpr unsigned Bits = 32, Rc5Bits = 14, Rc6Bits = 16, Rc6MaxBits = 64;
    // False (nothing decoded) when 560 us are fewer than two points at this Fs.
    bool configure(const Rational &samplesPerSecond);
    void start(ResultSet &result, int initialLevel) override;
    void feed(const Transition *transitions, unsigned count, ResultSet &result) override;
    void finish(uint32_t samples, ResultSet &result) override;
    uint32_t dropped() const { return writer_.dropped(); }
    static unsigned addressBits(const DecodeEvent &e) { return e.flags & Note ? 16u : 8u; }
    static unsigned address(const DecodeEvent &e) { return (e.field & 0xFFu) | (e.field >> 8 & 0xFF00u); }
    static unsigned command(const DecodeEvent &e) { return e.field >> 8 & 0xFFu; }
    static unsigned bits(const DecodeEvent &e) { return e.aux & 63u; }
    static unsigned rc5Toggle(const DecodeEvent &e) { return e.field >> 24 & 1u; }
    static bool rc5Extended(const DecodeEvent &e) { return !(e.field >> 25 & 1u); }
    static unsigned rc6Toggle(const DecodeEvent &e) { return e.field >> 24 & 1u; }
    static unsigned rc6Mode(const DecodeEvent &e) { return e.field >> 26 & 7u; }
    static unsigned rc6Bits(const DecodeEvent &e) { return e.aux & 127u; }
private:
    enum class State : uint8_t { Hunt, Idle, Space, Bits, Repeat, Rc5, Rc6 };
    void rc5Start(uint32_t fall, uint32_t rise, ResultSet &result);
    bool rc5Edge(uint32_t index, int level, ResultSet &result); // False: the candidate failed, the edge is not its.
    void rc5Emit(uint32_t last, uint16_t flags, ResultSet &result);
    void rc5Fail();
    // Half bits in an interval: 1 or 2, 0 for neither.
    unsigned halves(uint32_t points) const {
        return within(points, half1Low_, half1High_) ? 1u : within(points, half2Low_, half2High_) ? 2u : 0u;
    }
    void rc6Start(uint32_t fall, uint32_t rise);
    bool rc6Edge(uint32_t index, int level, ResultSet &result); // False: the candidate ended, the edge is not its.
    bool rc6Unit(bool burst);       // One unit after the leader. False: no RC-6 frame.
    bool rc6Whole(uint32_t &last);  // The line went idle after the frame: is it a whole one, and where it ends.
    void rc6Emit(uint32_t last, uint16_t flags, ResultSet &result);
    void rc6Fail();
    // Units in an interval: 1, 2 or 3, 0 for neither.
    unsigned units(uint32_t points) const {
        return points + 1 < unitHalf_ || points > unit35_ + 1 ? 0u : points < unit15_ ? 1u : points < unit25_ ? 2u : 3u;
    }
    unsigned rc6Mode() const { return rc6Header_ >> 1 & 7u; }
    void fall(uint32_t index, ResultSet &result);
    void rise(uint32_t index, ResultSet &result);
    void close(uint32_t last, uint16_t flags, ResultSet &result); // The open frame, whole or not.
    void stray(uint32_t first, uint32_t last);                     // A burst outside any frame.
    void fragment(uint32_t end, ResultSet &result);
    uint16_t base() const { return low_ ? uint16_t(FsLow) : uint16_t(0); }
    bool within(uint32_t points, uint32_t low, uint32_t high) const { return points + 1 >= low && points <= high + 1; }
    EventWriter writer_;
    // Points of each limit (pointsOfNs).
    uint32_t leaderMin_ = 0, leaderLow_ = 0, leaderHigh_ = 0, spaceDecide_ = 0, dataLow_ = 0, dataHigh_ = 0, repeatLow_ = 0,
             repeatHigh_ = 0, burstLow_ = 0, burstHigh_ = 0, bitDecide_ = 0, zeroLow_ = 0, zeroHigh_ = 0,
             oneLow_ = 0, oneHigh_ = 0;
    uint32_t half_ = 0, half1Low_ = 0, half1High_ = 0, half2Low_ = 0, half2High_ = 0;
    uint32_t rc5First_ = 0, rc5Last_ = 0, rc5Mid_ = 0; // S1's start, the last edge, the last bit's middle.
    uint16_t rc5Shift_ = 0;
    uint8_t rc5Phase_ = 0, rc5Count_ = 0; // Half bits since S1's middle; bits read.
    bool rc5FromHunt_ = false, rc5Ended_ = false; // rc5Ended_: the 14th bit's closing rise was seen (a 1).
    uint32_t unit_ = 0, unitHalf_ = 0, unit15_ = 0, unit25_ = 0, unit35_ = 0, rc6LeaderLow_ = 0, rc6LeaderHigh_ = 0;
    uint32_t rc6First_ = 0, rc6Last_ = 0; // The leader's start, the last edge.
    uint8_t rc6Data_[Rc6MaxBits / 8] = {};
    uint8_t rc6Units_ = 0, rc6DataBits_ = 0, rc6Header_ = 0, rc6Byte_ = 0; // rc6Header_: start, mode, toggle.
    bool rc6Leader_ = false, rc6Half_ = false, rc6FromHunt_ = false, rc6Low_ = false; // rc6Half_: the open bit began with a burst.
    uint32_t burstStart_ = 0, leaderStart_ = 0, leaderEnd_ = 0, lastBurst_ = 0, lastRise_ = 0, fragmentFirst_ = 0,
             fragmentLast_ = 0, shift_ = 0;
    uint16_t flags_ = 0;
    int8_t level_ = -1;
    State state_ = State::Hunt;
    uint8_t bits_ = 0;
    bool configured_ = false, low_ = false, open_ = false, fragment_ = false, fragmentCut_ = false, burstKnown_ = false;
};
} // namespace openosc::decoding::protocols
