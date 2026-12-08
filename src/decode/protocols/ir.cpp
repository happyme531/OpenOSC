#include "openosc/decode/protocols/ir.hpp"

namespace openosc::decoding::protocols {
namespace {
constexpr uint32_t Us = 1000; // ns
} // namespace
bool IrDecoder::configure(const Rational &fs) {
    // Compare the actual sample rate before rounding times to whole sample indices.
    const auto atLeast = [&](uint32_t us, uint32_t points) {
        return uint64_t(us) * fs.numerator >= uint64_t(points) * 1000000u * fs.denominator;
    };
    configured_ = fs.valid() && atLeast(BurstUs, 2);
    if (!configured_) return false;
    low_ = !atLeast(BurstUs, MinPointsPerBit);
    rc6Low_ = !atLeast(Rc6UnitUs, MinPointsPerBit);
    const auto at = [&](uint32_t us) { return pointsOfNs(fs, us * Us); };
    leaderMin_ = at(LeaderBurstMinUs);
    leaderLow_ = at(LeaderBurstUs * 3 / 4); leaderHigh_ = at(LeaderBurstUs * 5 / 4);
    spaceDecide_ = at((DataSpaceUs + RepeatSpaceUs) / 2);
    dataLow_ = at(DataSpaceUs * 3 / 4); dataHigh_ = at(DataSpaceUs * 5 / 4);
    repeatLow_ = at(RepeatSpaceUs * 3 / 4); repeatHigh_ = at(RepeatSpaceUs * 5 / 4);
    burstLow_ = at(BurstMinUs); burstHigh_ = at(BurstMaxUs);
    bitDecide_ = pointsOfNs(fs, (ZeroUs + OneUs) * Us / 2);
    zeroLow_ = pointsOfNs(fs, ZeroUs * Us * 3 / 4); zeroHigh_ = pointsOfNs(fs, ZeroUs * Us * 5 / 4);
    oneLow_ = pointsOfNs(fs, OneUs * Us * 3 / 4); oneHigh_ = pointsOfNs(fs, OneUs * Us * 5 / 4);
    half_ = pointsOfNs(fs, Rc5HalfUs * Us);
    half1Low_ = pointsOfNs(fs, Rc5HalfUs * Us * 3 / 4); half1High_ = pointsOfNs(fs, Rc5HalfUs * Us * 5 / 4);
    half2Low_ = pointsOfNs(fs, Rc5HalfUs * Us * 3 / 2); half2High_ = pointsOfNs(fs, Rc5HalfUs * Us * 5 / 2);
    unit_ = pointsOfNs(fs, Rc6UnitUs * Us); unitHalf_ = pointsOfNs(fs, Rc6UnitUs * Us / 2);
    unit15_ = pointsOfNs(fs, Rc6UnitUs * Us * 3 / 2); unit25_ = pointsOfNs(fs, Rc6UnitUs * Us * 5 / 2);
    unit35_ = pointsOfNs(fs, Rc6UnitUs * Us * 7 / 2);
    rc6LeaderLow_ = half2High_; rc6LeaderHigh_ = pointsOfNs(fs, Rc6UnitUs * Us * 6 * 5 / 4);
    return true;
}
void IrDecoder::start(ResultSet &result, int initialLevel) {
    writer_.reset();
    burstStart_ = leaderStart_ = leaderEnd_ = lastBurst_ = lastRise_ = fragmentFirst_ = fragmentLast_ = shift_ = 0;
    flags_ = 0; bits_ = 0;
    level_ = int8_t(initialLevel < 0 ? -1 : initialLevel ? 1 : 0);
    state_ = State::Hunt;
    open_ = fragment_ = fragmentCut_ = false;
    burstKnown_ = level_ == 1; // Low from the record's first point: that burst's start is not known.
    result.initialLevel = int8_t(initialLevel);
}
void IrDecoder::feed(const Transition *transitions, unsigned count, ResultSet &result) {
    if (!configured_) return;
    for (unsigned i = 0; i < count; ++i) {
        const int level = transitions[i].level ? 1 : 0;
        if (level_ < 0) { level_ = int8_t(level ^ 1); burstKnown_ = level_ == 1; }
        if (level == level_) continue;
        level_ = int8_t(level);
        if (level) rise(transitions[i].index, result); else fall(transitions[i].index, result);
    }
}
// A burst starts. In a frame its distance from the burst before it is the bit that burst began.
void IrDecoder::fall(uint32_t index, ResultSet &result) {
    burstStart_ = index; burstKnown_ = true;
    if (state_ == State::Rc5 && rc5Edge(index, 0, result)) return;
    if (state_ == State::Rc6 && rc6Edge(index, 0, result)) return;
    switch (state_) {
    case State::Space: { // The leader's space: a data frame or the repeat frame.
        const uint32_t space = index - leaderEnd_;
        DecodeEvent h;
        h.first = h.last = leaderStart_;
        h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
        h.flags = uint16_t(base() | flags_);
        if (space >= spaceDecide_) {
            if (!within(space, dataLow_, dataHigh_)) h.flags |= SyncError;
            h.kind = IrNecFrame; h.format = makeFormat(DecodeEvent::Bytes, 8);
            writer_.begin(result, h);
            open_ = true;
            state_ = State::Bits; bits_ = 0; shift_ = 0; flags_ = 0; lastBurst_ = index;
        } else {
            if (!within(space, repeatLow_, repeatHigh_)) h.flags |= SyncError;
            h.kind = IrNecRepeat;
            writer_.begin(result, h);
            open_ = true;
            state_ = State::Repeat; flags_ = 0;
        }
        return;
    }
    case State::Bits: {
        const uint32_t distance = index - lastBurst_;
        if (distance > oneHigh_ + 1) { // No bit: the frame ended at its last burst, short of its 32 bits.
            close(lastRise_, Framing, result);
            state_ = State::Idle;
            return;
        }
        const bool one = distance >= bitDecide_;
        if (!(one ? within(distance, oneLow_, oneHigh_) : within(distance, zeroLow_, zeroHigh_)))
            writer_.edit(result).flags |= SyncError;
        if (one) shift_ |= 1u << bits_;
        ++bits_;
        lastBurst_ = index;
        if (bits_ % 8 == 0) writer_.push(result, uint8_t(shift_ >> (bits_ - 8)), index, index);
        return;
    }
    default: return;
    }
}
// A burst ends: a leader by its length, else a bit's burst, the tail, the repeat's burst or a stray one.
void IrDecoder::rise(uint32_t index, ResultSet &result) {
    const uint32_t before = lastRise_; // The end of the burst before this one.
    lastRise_ = index;
    if (state_ == State::Rc5 && rc5Edge(index, 1, result)) return;
    if (state_ == State::Rc6 && rc6Edge(index, 1, result)) return;
    if (!burstKnown_) { stray(0, index); fragmentCut_ = true; return; } // Low since the record began.
    const uint32_t burst = index - burstStart_;
    if (burst >= leaderMin_) {
        if (open_) close(before, Framing, result); // A leader inside a frame: it ended short.
        fragment(burstStart_, result);
        leaderStart_ = burstStart_; leaderEnd_ = index;
        flags_ = within(burst, leaderLow_, leaderHigh_) ? uint16_t(0) : uint16_t(SyncError);
        state_ = State::Space;
        return;
    }
    const bool shapely = within(burst, burstLow_, burstHigh_);
    switch (state_) {
    case State::Bits:
        if (!shapely) writer_.edit(result).flags |= SyncError;
        if (bits_ == Bits) { close(index, 0, result); state_ = State::Idle; } // The tail burst.
        return;
    case State::Repeat:
        if (!shapely) writer_.edit(result).flags |= SyncError;
        close(index, 0, result);
        state_ = State::Idle;
        return;
    default: // Hunt or Idle: an RC-5 frame's first burst or an RC-6 leader after an idle line, else a burst outside any frame.
        if (burstStart_ - before > half2High_ + 1 && halves(burst)) { rc5Start(burstStart_, index, result); return; }
        if (burstStart_ - before > unit35_ + 1 && within(burst, rc6LeaderLow_, rc6LeaderHigh_)) { rc6Start(burstStart_, index); return; }
        if (state_ == State::Hunt) fragmentCut_ = true;
        stray(burstStart_, index);
        return;
    }
}
// S1's middle is the burst's fall: S1 = 1. Its rise is the first interval.
void IrDecoder::rc5Start(uint32_t fall, uint32_t rise, ResultSet &result) {
    rc5FromHunt_ = state_ == State::Hunt;
    state_ = State::Rc5;
    rc5First_ = fall > half_ ? fall - half_ : 0;
    rc5Last_ = rc5Mid_ = fall;
    rc5Shift_ = 1; rc5Count_ = 1; rc5Phase_ = 0; rc5Ended_ = false;
    rc5Edge(rise, 1, result); // One or two half bits: the caller checked halves().
}
// An edge of a candidate frame. At an even half bit it is a bit's middle (a fall a 1, a rise a 0); at an
// odd one a boundary between two equal bits (edges alternate, so its direction is always the right one).
bool IrDecoder::rc5Edge(uint32_t index, int level, ResultSet &result) {
    const uint32_t interval = index - rc5Last_;
    const unsigned n = halves(interval);
    if (rc5Count_ == Rc5Bits) { // Whole: it ends at its last bit's end, once the line stays idle after it.
        const bool lastOne = rc5Shift_ & 1u;
        if (lastOne && !rc5Ended_ && level == 1 && n == 1) { rc5Ended_ = true; rc5Last_ = index; return true; }
        if ((rc5Ended_ || !lastOne) && interval > half2High_ + 1) { // No 15th bit: the next frame or a stray burst.
            rc5Emit(lastOne ? rc5Last_ : rc5Mid_ + half_, 0, result);
            return false;
        }
        rc5Fail(); // A 15th bit: no RC-5 frame.
        return false;
    }
    if (!n) { rc5Fail(); return false; }
    rc5Phase_ = uint8_t(rc5Phase_ + n);
    rc5Last_ = index;
    if (rc5Phase_ & 1u) return true; // A boundary: the line goes back to where the bit before it began.
    rc5Shift_ = uint16_t(rc5Shift_ << 1 | (level ? 0u : 1u));
    ++rc5Count_;
    rc5Mid_ = index;
    return true;
}
void IrDecoder::rc5Emit(uint32_t last, uint16_t flags, ResultSet &result) {
    fragment(rc5First_, result);
    const unsigned s2 = rc5Shift_ >> 12 & 1u, toggle = rc5Shift_ >> 11 & 1u;
    const uint8_t address = uint8_t(rc5Shift_ >> 6 & 0x1Fu);
    const uint8_t command = uint8_t((rc5Shift_ & 0x3Fu) | (s2 ? 0u : 0x40u)); // S2 is the inverted command bit 6.
    DecodeEvent h;
    h.kind = IrRc5Frame; h.first = rc5First_; h.last = last;
    h.field = address | uint32_t(command) << 8 | toggle << 24 | s2 << 25;
    h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
    h.format = makeFormat(DecodeEvent::Bytes, 8);
    h.flags = uint16_t(base() | flags | (s2 ? 0 : Note));
    const uint8_t bytes[2] = {address, command};
    writer_.block(result, h, bytes, 2, nullptr, 0);
    state_ = State::Idle;
}
void IrDecoder::rc5Fail() { // Not an RC-5 frame: its bursts are stray ones.
    if (rc5FromHunt_) fragmentCut_ = true;
    stray(rc5First_ + half_, rc5Last_);
    state_ = rc5FromHunt_ ? State::Hunt : State::Idle;
}
// The leader's burst ended: its space of two units and the start bit's burst follow.
void IrDecoder::rc6Start(uint32_t fall, uint32_t rise) {
    rc6FromHunt_ = state_ == State::Hunt;
    state_ = State::Rc6;
    rc6First_ = fall; rc6Last_ = rise;
    rc6Leader_ = true;
    rc6Units_ = rc6DataBits_ = rc6Header_ = rc6Byte_ = 0;
}
// An edge of a candidate frame: the line was low (a rise) or high (a fall) for the interval before it.
bool IrDecoder::rc6Edge(uint32_t index, int level, ResultSet &result) {
    const uint32_t interval = index - rc6Last_;
    const unsigned n = units(interval);
    if (rc6Leader_) { // The leader's space.
        if (n != 2) { rc6Fail(); return false; }
        rc6Leader_ = false;
        rc6Last_ = index;
        return true;
    }
    if (!level && interval > unit35_ + 1) { // The line was idle: the frame ended before this burst.
        uint32_t last;
        if (rc6Whole(last)) rc6Emit(last, 0, result); else rc6Fail();
        return false;
    }
    if (!n) { rc6Fail(); return false; }
    for (unsigned i = 0; i < n; ++i)
        if (!rc6Unit(level == 1)) { rc6Fail(); return false; }
    rc6Last_ = index;
    return true;
}
// Units 0-7 are the start bit and the mode bits, 8-11 the toggle bit (two units a half), the rest data bits.
// The start bit needs no check: its first half is the burst that ended the leader's space, so it is a 1.
bool IrDecoder::rc6Unit(bool burst) {
    const unsigned at = rc6Units_++;
    const bool wide = at >= 8 && at < 12;
    const unsigned part = wide ? at - 8 : at & 1u;
    if (part == 0) { rc6Half_ = burst; return true; }
    if (wide && part == 1) return burst == rc6Half_;
    if (burst == rc6Half_) return false; // Both halves alike: no bit.
    if (wide && part == 2) return true;
    const unsigned bit = rc6Half_ ? 1u : 0u;
    if (at < 12) { rc6Header_ = uint8_t(rc6Header_ << 1 | bit); return true; }
    if (rc6DataBits_ == Rc6MaxBits) return false; // More bits than any frame shown.
    rc6Byte_ = uint8_t(rc6Byte_ << 1 | bit);
    if (++rc6DataBits_ % 8 == 0) rc6Data_[rc6DataBits_ / 8 - 1] = rc6Byte_;
    return true;
}
// A last 1 ends in space: its second half is the idle line, and the frame ends a unit after the last burst.
bool IrDecoder::rc6Whole(uint32_t &last) {
    last = rc6Last_;
    if (rc6Leader_ || rc6Units_ < 12) return false;
    if (rc6Units_ & 1u) {
        if (!rc6Half_ || !rc6Unit(false)) return false;
        last += unit_;
    }
    return rc6Mode() ? rc6DataBits_ > 0 : rc6DataBits_ == Rc6Bits;
}
void IrDecoder::rc6Emit(uint32_t last, uint16_t flags, ResultSet &result) {
    fragment(rc6First_, result);
    const unsigned mode = rc6Mode(), count = (rc6DataBits_ + 7u) / 8u;
    if (rc6DataBits_ % 8) rc6Data_[count - 1] = uint8_t(rc6Byte_ << (8 - rc6DataBits_ % 8));
    DecodeEvent h;
    h.kind = IrRc6Frame; h.first = rc6First_; h.last = last;
    h.field = uint32_t(rc6Header_ & 1u) << 24 | uint32_t(mode) << 26;
    if (!mode) h.field |= rc6Data_[0] | uint32_t(rc6Data_[1]) << 8;
    h.aux = uint32_t(writer_.nextGroup()) << GroupShift | rc6DataBits_;
    h.format = makeFormat(DecodeEvent::Bytes, 8);
    h.flags = uint16_t(flags | (rc6Low_ ? FsLow : 0) | (mode ? Note : 0));
    writer_.block(result, h, rc6Data_, count, nullptr, 0);
    state_ = State::Idle;
}
void IrDecoder::rc6Fail() { // Not an RC-6 frame: its bursts are stray ones.
    if (rc6FromHunt_) fragmentCut_ = true;
    stray(rc6First_, rc6Last_);
    state_ = rc6FromHunt_ ? State::Hunt : State::Idle;
}
void IrDecoder::close(uint32_t last, uint16_t flags, ResultSet &result) {
    if (!open_) return;
    open_ = false;
    auto &e = writer_.edit(result);
    if (e.kind == IrNecFrame) {
        const uint8_t a = uint8_t(shift_), na = uint8_t(shift_ >> 8), c = uint8_t(shift_ >> 16), nc = uint8_t(shift_ >> 24);
        e.aux |= bits_;
        if (bits_ >= 8) e.field |= a;
        if (bits_ >= 24) e.field |= uint32_t(c) << 8;
        if (bits_ >= 16 && uint8_t(~a) != na) {
            e.field |= uint32_t(na) << 16;
            flags |= Note; // A 16-bit address.
        }
        if (bits_ == Bits && uint8_t(~c) != nc) flags |= CheckFailed;
    }
    writer_.end(result, last, flags);
}
void IrDecoder::stray(uint32_t first, uint32_t last) {
    if (!fragment_) { fragment_ = true; fragmentFirst_ = first; }
    fragmentLast_ = last;
}
void IrDecoder::fragment(uint32_t end, ResultSet &result) {
    if (fragment_) {
        DecodeEvent h;
        h.kind = IrFragment; h.first = fragmentFirst_;
        h.flags = uint16_t(base() | (fragmentCut_ ? uint16_t(DecodeEvent::Cut) : uint16_t(Framing)));
        h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
        writer_.begin(result, h);
        writer_.end(result, fragmentLast_ < end ? fragmentLast_ : end);
    }
    fragment_ = fragmentCut_ = false;
}
void IrDecoder::finish(uint32_t samples, ResultSet &result) {
    if (!configured_) return;
    if (state_ == State::Rc5) { // Whole and idle after it: complete; else the record cuts the candidate.
        const bool lastOne = rc5Shift_ & 1u, ended = rc5Ended_ || !lastOne;
        const uint32_t end = lastOne ? rc5Last_ : rc5Mid_ + half_;
        // Idle long enough after the 14th bit: whole. Else a 15th bit may still come: Cut.
        if (rc5Count_ == Rc5Bits && ended && level_ == 1 && samples - rc5Last_ > half2High_ + 1) rc5Emit(end, 0, result);
        else if (rc5Count_ == Rc5Bits) rc5Emit(ended && level_ == 1 ? end : samples, DecodeEvent::Cut, result);
        else { fragmentCut_ = true; stray(rc5First_ + half_, samples); state_ = State::Idle; }
        fragment(samples, result);
        clampToRecord(result, samples);
        return;
    }
    if (state_ == State::Rc6) { // Idle after it: it ended. Else the record cuts the candidate.
        const bool ended = level_ == 1 && samples - rc6Last_ > unit35_ + 1;
        uint32_t last;
        // Whole, but not idle long enough after it: a further bit may still come: Cut.
        if (level_ == 1 && rc6Whole(last)) rc6Emit(last, ended ? uint16_t(0) : uint16_t(DecodeEvent::Cut), result);
        else if (ended) rc6Fail();
        else { fragmentCut_ = true; stray(rc6First_, samples); state_ = State::Idle; }
        fragment(samples, result);
        clampToRecord(result, samples);
        return;
    }
    const bool inBurst = level_ == 0;
    const auto leaderOnly = [&](uint32_t first, uint16_t flags) { // A leader whose frame is past the record.
        fragment(first, result);
        DecodeEvent h;
        h.kind = IrNecFrame; h.first = first; h.format = makeFormat(DecodeEvent::Bytes, 8);
        h.flags = uint16_t(base() | flags | DecodeEvent::Cut);
        h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
        writer_.begin(result, h);
        writer_.end(result, samples);
    };
    if (open_) { // Idle since a burst that is no bit: the frame ended there, short; else the record cuts it.
        const bool ended = state_ == State::Bits && !inBurst && samples - lastBurst_ > oneHigh_ + 1;
        close(ended ? lastRise_ : samples, ended ? uint16_t(Framing) : uint16_t(DecodeEvent::Cut), result);
    } else if (state_ == State::Space) {
        leaderOnly(leaderStart_, flags_);
    } else if (inBurst && burstKnown_ && samples - burstStart_ >= leaderMin_) {
        leaderOnly(burstStart_, 0);
    } else if (inBurst) { // A burst the record cuts, outside any frame.
        if (!burstKnown_ || state_ == State::Hunt) fragmentCut_ = true;
        stray(burstKnown_ ? burstStart_ : 0, samples);
    }
    fragment(samples, result);
    clampToRecord(result, samples);
}
} // namespace openosc::decoding::protocols
