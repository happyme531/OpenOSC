#pragma once
#include "openosc/decode/protocols/types.hpp"

namespace openosc::decoding::protocols {
// Resynchronisation of a length-delimited UART protocol (MAVLink, CRSF) after a frame start proves false:
// a sync byte inside a payload, or a record that begins mid-frame, opens a frame whose length field is
// arbitrary, and the real frames it swallowed must be found again by reading its bytes once more from its
// second byte. No copy of the frame is kept: its head (the bytes before the payload) and tail (after it)
// are here, its payload is read back from the result pool where the frame's elements were stored.
//
// FrameTape: one frame's bytes and where each began. A byte is taken to follow the one before it back to
// back at the character time; each gap re-anchors the estimate at the byte's real start (the first
// Anchors gaps; past them later starts are estimated from the last anchor and may be early).
template <unsigned HeadMax, unsigned TailMax>
class FrameTape {
public:
    static constexpr unsigned Anchors = 4;
    void reset() { headLen_ = payloadLen_ = tailLen_ = anchors_ = 0; payloadAt_ = 0xFFFF; }
    // A byte of the frame: before the payload, in it (the writer stores its value), or after it.
    void head(uint8_t value, uint32_t first, uint32_t last, uint32_t slack) {
        if (headLen_ < HeadMax) head_[headLen_++] = value;
        timed(first, last, slack);
    }
    void payload(uint32_t first, uint32_t last, uint32_t slack) { ++payloadLen_; timed(first, last, slack); }
    void tail(uint8_t value, uint32_t first, uint32_t last, uint32_t slack) {
        if (tailLen_ < TailMax) tail_[tailLen_++] = value;
        timed(first, last, slack);
    }
    unsigned payloadLength() const { return payloadLen_; }
    void payloadAt(uint16_t offset) { payloadAt_ = offset; }
    unsigned length() const { return unsigned(headLen_) + payloadLen_ + tailLen_; }
    // Whether a byte after the first passes `sync`: only then can reading the frame again find another.
    template <class Sync> bool syncAfterFirst(const ResultSet &result, Sync sync) const {
        for (unsigned i = 1; i < length(); ++i)
            if (sync(byte(result, i))) return true;
        return false;
    }
    uint8_t byte(const ResultSet &result, unsigned i) const {
        if (i < headLen_) return head_[i];
        i -= headLen_;
        if (i < payloadLen_) return payloadAt_ == 0xFFFF ? 0 : result.pool(uint16_t(payloadAt_ + i))[0];
        i -= payloadLen_;
        return i < tailLen_ ? tail_[i] : 0;
    }
    // The start of byte i, from the last anchor at or before it.
    uint32_t start(unsigned i, const BitClock &clock, uint32_t charMilliBits) const {
        unsigned a = 0;
        while (a + 1 < anchors_ && anchorPos_[a + 1] <= i) ++a;
        return anchors_ ? anchorStart_[a] + clock.points((i - anchorPos_[a]) * charMilliBits) : 0;
    }
private:
    void timed(uint32_t first, uint32_t last, uint32_t slack) {
        const unsigned at = length() - 1;
        if ((at == 0 || first > lastEnd_ + slack) && anchors_ < Anchors) {
            anchorPos_[anchors_] = uint16_t(at); anchorStart_[anchors_] = first; ++anchors_;
        }
        lastEnd_ = last;
    }
    uint32_t anchorStart_[Anchors]{}, lastEnd_ = 0;
    uint16_t anchorPos_[Anchors]{}, payloadAt_ = 0xFFFF;
    uint8_t head_[HeadMax]{}, tail_[TailMax]{};
    uint8_t headLen_ = 0, payloadLen_ = 0, tailLen_ = 0, anchors_ = 0;
};

// ByteReplay: the open frame is recorded on live(); when it proves false it becomes the source and its
// bytes from the second are handed out again (next()), ahead of the byte that proved it, if that one was
// not part of the frame. A frame begun in the source and found false before the source is used up lies
// inside it, so the source is only read again from that frame's second byte; one that ran on into
// received bytes was recorded whole on the other tape, which then becomes the source. Restarts move
// forward through the source. Budget caps the bytes read again in one record (a restart within it reads
// its source to the end, so at most one frame more): that bounds the extra time, and the pool a replay
// costs (the false frames' payloads left unreferenced and the frames found in them stored again, about
// twice that). Past it a false frame is reported as it is.
template <class Tape, unsigned Budget>
class ByteReplay {
public:
    static constexpr uint16_t Received = 0xFFFF; // position(): a byte from the line.
    void reset() {
        tapes_[0].reset(); tapes_[1].reset();
        live_ = 0; source_ = 1; cursor_ = 0; spent_ = 0;
        active_ = fromSource_ = deferred_ = false;
    }
    Tape &live() { return tapes_[live_]; }
    // Where the byte just handed over is in the source (a frame starting on it records this).
    uint16_t position() const { return fromSource_ ? uint16_t(cursor_ - 1) : Received; }
    // The open frame, begun at `at` (position() of its first byte), is false: read it again from its
    // second byte. `withCurrent`: the byte (value, first, last) that proved it follows the frame and is
    // handed out after it. False (nothing changed): the budget is spent.
    bool restart(uint16_t at, bool withCurrent, uint8_t value, uint32_t first, uint32_t last) {
        if (spent_ >= Budget) return false;
        if (fromSource_ && at != Received) { // Inside the source, the proving byte with it.
            cursor_ = uint16_t(at + 1u);
            live().reset();
            return true;
        }
        source_ = live_; live_ ^= 1u; live().reset();
        cursor_ = 1; active_ = true;
        deferred_ = withCurrent;
        deferredValue_ = value; deferredFirst_ = first; deferredLast_ = last;
        return true;
    }
    // The next byte to handle again; false once none is pending (the replay is over).
    bool next(const ResultSet &result, const BitClock &clock, uint32_t charMilliBits, uint8_t &value, uint32_t &first,
              uint32_t &last) {
        if (active_) {
            const Tape &source = tapes_[source_];
            if (cursor_ < source.length()) {
                value = source.byte(result, cursor_);
                first = source.start(cursor_, clock, charMilliBits);
                last = first + clock.points(charMilliBits);
                ++cursor_; ++spent_;
                fromSource_ = true;
                return true;
            }
            active_ = false;
        }
        fromSource_ = false;
        if (!deferred_) return false;
        deferred_ = false;
        value = deferredValue_; first = deferredFirst_; last = deferredLast_;
        return true;
    }
private:
    Tape tapes_[2];
    uint32_t deferredFirst_ = 0, deferredLast_ = 0;
    uint16_t cursor_ = 0, spent_ = 0;
    uint8_t live_ = 0, source_ = 1, deferredValue_ = 0;
    bool active_ = false, fromSource_ = false, deferred_ = false;
};
} // namespace openosc::decoding::protocols
