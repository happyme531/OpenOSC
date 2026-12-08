#include "openosc/decode/protocols/dshot.hpp"

namespace openosc::decoding::protocols {
namespace {
// GCR nibble -> 5-bit quintet (bidirectional DShot reply), from the Betaflight / BLHeli_32 table.
constexpr uint8_t kEncode[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
                                 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F};
uint8_t gcr12(uint16_t v12) { return uint8_t((v12 ^ (v12 >> 4) ^ (v12 >> 8)) & 0x0Fu); }
// The 20-bit GCR of a 12-bit reply value (its inverted CRC appended, then each nibble encoded).
uint32_t gcrOf(unsigned v12) {
    const uint16_t d16 = uint16_t((v12 << 4) | ((~gcr12(uint16_t(v12))) & 0x0Fu));
    uint32_t g = 0;
    for (int n = 3; n >= 0; --n) g = (g << 5) | kEncode[(d16 >> (n * 4)) & 0xF];
    return g;
}
} // namespace
uint8_t DshotDecoder::encodeNibble(uint8_t nibble) { return kEncode[nibble & 0xF]; }
uint8_t DshotDecoder::decodeQuintet(uint8_t quintet) {
    for (uint8_t n = 0; n < 16; ++n)
        if (kEncode[n] == (quintet & 0x1F)) return n;
    return 0xFF;
}
bool DshotDecoder::configure(const DshotOptions &options, const Rational &fs) {
    bidirectional_ = options.bidirectional;
    maxBitPoints_ = pointsOfNs(fs, MaxBitNs);
    configured_ = fs.valid() && maxBitPoints_ != 0;
    return configured_;
}
void DshotDecoder::start(ResultSet &result, int initialLevel) {
    writer_.reset();
    riseIndex_ = frameFirst_ = lastFall_ = frameT_ = tPeriod_ = cmdEnd_ = cmdPeriod_ = 0;
    bits_ = 0; replyCount_ = 0; replyOverflow_ = false;
    state_ = State::Hunt;
    frameTKnown_ = false;
    const int eff = initialLevel < 0 ? -1 : (initialLevel ? 1 : 0) ^ (bidirectional_ ? 1 : 0);
    level_ = int8_t(eff);
    result.initialLevel = int8_t(initialLevel);
}
void DshotDecoder::feed(const Transition *transitions, unsigned count, ResultSet &result) {
    if (!configured_) return;
    for (unsigned i = 0; i < count; ++i) {
        const int eff = (transitions[i].level ? 1 : 0) ^ (bidirectional_ ? 1 : 0);
        edge(transitions[i].index, eff, result);
    }
}
void DshotDecoder::edge(uint32_t index, int level, ResultSet &result) {
    if (level_ < 0) level_ = int8_t(level ^ 1);
    if (level == level_) return;
    level_ = int8_t(level);
    for (;;) { // Twice at most: an edge that ends a reply burst is then handled in the state that follows.
        switch (state_) {
        case State::Hunt:
        case State::Frame:
            command(index, level, result);
            return;
        case State::ReplyWait:
            if (level) { // The first edge of the ESC reply (rising from the idle-low effective stream).
                if (index - cmdEnd_ > cmdPeriod_ * 40u) { // Too late to be a reply: treat as the next command.
                    state_ = State::Hunt;
                    command(index, level, result);
                } else {
                    replyCount_ = 0; replyOverflow_ = false; replyEdges_[replyCount_++] = index;
                    state_ = State::ReplyCollect;
                }
            }
            return;
        case State::ReplyCollect: {
            // End the current run when the line has stayed level far longer than one reply cell. The reply
            // cell is not the command bit: some ESCs reply slower than the command (cell > cmdPeriod), so a
            // bound tied only to cmdPeriod truncates a legitimate multi-cell GCR run (its runs are at most
            // three cells) and the burst is lost as a fragment. Once two edges are in, bound the run at four
            // times the reply's own smallest gap; before that, and never tighter than the earlier
            // command-based bound, use a generous command-based fallback that spans a slow opening run.
            uint32_t limit = cmdPeriod_ * 6u;
            if (replyCount_ >= 2) {
                uint32_t minGap = 0xFFFFFFFFu;
                for (unsigned i = 1; i < replyCount_; ++i) {
                    const uint32_t g = replyEdges_[i] - replyEdges_[i - 1];
                    if (g < minGap) minGap = g;
                }
                limit = minGap * 4u;
                if (limit < cmdPeriod_ * 3u) limit = cmdPeriod_ * 3u;
            }
            if (index - replyEdges_[replyCount_ - 1] <= limit) {
                if (replyCount_ < MaxReplyEdges) replyEdges_[replyCount_++] = index;
                else replyOverflow_ = true;
                return;
            }
            // The run ended. Too few edges to be a GCR reply: this run was a lead-in low or a glitch, not
            // the burst. The real reply can still arrive within the window (the ESC may hold the line a few
            // cells before the GCR data). Resume waiting rather than failing here and letting the burst fall
            // through to the command parser as a fragment.
            if (replyCount_ < MinReplyEdges && index - cmdEnd_ <= cmdPeriod_ * 40u) {
                if (level) { replyEdges_[0] = index; replyCount_ = 1; replyOverflow_ = false; } // Restart on the rising edge.
                else state_ = State::ReplyWait;                                                 // Wait for the next rising edge.
                return;
            }
            state_ = State::Hunt;
            if (!decodeReply(result)) unanswered(result);
            continue; // Then this edge: the next command's first, or the reply to a replayed command.
        }
        }
    }
}
bool DshotDecoder::replayCommand(ResultSet &result) {
    // No reply came back and the next command started inside the reply window (a fast loop at a slow
    // DShot rate): the burst is that command's 16 rising and 16 falling edges, the rising ones a bit period
    // apart. Feed it to the command parser so the command is decoded and its own reply is awaited.
    const unsigned n = replyCount_;
    if (replyOverflow_ || n != 2 * BitsPerFrame) return false;
    const uint32_t span = replyEdges_[n - 2] - replyEdges_[0], t = span / (BitsPerFrame - 1);
    if (!t) return false;
    for (unsigned i = 2; i < n; i += 2) {
        const uint32_t g = replyEdges_[i] - replyEdges_[i - 2];
        if (g * 4u < t * 3u || g * 4u > t * 5u) return false; // Not evenly spaced bits: not a command.
    }
    for (unsigned i = 0; i < n; ++i) command(replyEdges_[i], (i & 1u) ? 0 : 1, result);
    return true;
}
void DshotDecoder::command(uint32_t index, int level, ResultSet &result) {
    if (level) { // Rising edge: a command bit (or frame) begins.
        if (state_ == State::Frame) {
            const uint32_t lowGap = index - lastFall_;
            if (frameTKnown_ && lowGap > (frameT_ * 3u) / 4u) {
                emitFragment(lastFall_, result);
                state_ = State::Hunt;
            } else if (bits_ == 1 && !frameTKnown_) {
                if (index - frameFirst_ > maxBitPoints_) { // Longer than any DShot bit: a lone glitch before idle.
                    emitFragment(lastFall_, result);
                    state_ = State::Hunt;
                } else {
                    frameT_ = index - frameFirst_;
                    tPeriod_ = frameT_;
                    frameTKnown_ = true;
                }
            }
        }
        if (state_ == State::Hunt) {
            state_ = State::Frame;
            frameFirst_ = index;
            bits_ = 0;
            frameTKnown_ = false;
        }
        riseIndex_ = index;
        return;
    }
    lastFall_ = index;
    if (state_ != State::Frame) return;
    if (bits_ < BitsPerFrame) highTimes_[bits_] = index - riseIndex_;
    ++bits_;
    if (bits_ == BitsPerFrame) {
        emitFrame(result);
        if (bidirectional_) {
            state_ = State::ReplyWait;
            cmdEnd_ = lastFall_;
            cmdPeriod_ = frameT_ ? frameT_ : tPeriod_;
            replyCount_ = 0; replyOverflow_ = false;
        } else {
            state_ = State::Hunt;
        }
    }
}
void DshotDecoder::emitFrame(ResultSet &result) {
    const uint32_t t = frameT_ ? frameT_ : tPeriod_;
    const uint32_t threshold = (t * 9u) / 16u;
    uint16_t frame = 0;
    bool ambiguous = false; // A real DShot bit sits near 0.375 T (0) or 0.75 T (1); a width in the middle
    for (unsigned i = 0; i < BitsPerFrame; ++i) { // band (0.4375..0.6875 T) is not a valid code (e.g. a 50 % square wave).
        const uint32_t h = highTimes_[i];
        if (h * 16u > t * 7u && h * 16u < t * 11u) ambiguous = true;
        frame = uint16_t(frame << 1 | (h >= threshold ? 1u : 0u));
    }
    const unsigned throttle = (frame >> 5) & 0x7FFu;
    const unsigned telem = (frame >> 4) & 1u;
    const unsigned crcRecv = frame & 0x0Fu;
    const unsigned core = crcCore(frame);
    const unsigned crcCalc = bidirectional_ ? (~core) & 0x0Fu : core;
    DecodeEvent h;
    h.kind = DshotFrame;
    h.first = frameFirst_;
    h.last = lastFall_;
    h.field = uint32_t(throttle) | uint32_t(telem) << 11 | uint32_t(crcRecv) << 12 | uint32_t(crcCalc) << 16;
    h.aux = (t & 0xFFFFFFu) | uint32_t(writer_.nextGroup()) << GroupShift;
    h.format = DecodeEvent::None;
    uint16_t flags = 0;
    if (crcRecv != crcCalc) flags |= CheckFailed;
    if (t < MinBitPoints) flags |= FsLow;
    if (ambiguous) flags |= Ambiguous; // Pulse widths unlike DShot's codes: the capture may not be DShot.
    h.flags = flags;
    writer_.block(result, h, nullptr, 0, nullptr, 0);
    bits_ = 0;
}
void DshotDecoder::emitFragment(uint32_t last, ResultSet &result) {
    if (!bits_ || last <= frameFirst_) { bits_ = 0; return; }
    DecodeEvent h;
    h.kind = DshotFragment;
    h.first = frameFirst_;
    h.last = last;
    h.flags = uint16_t(DecodeEvent::Cut);
    h.aux = uint32_t(writer_.nextGroup()) << GroupShift;
    writer_.block(result, h, nullptr, 0, nullptr, 0);
    bits_ = 0;
}
unsigned DshotDecoder::replyLevelAt(uint32_t t) const { // Idle-low effective stream; each edge flips it.
    unsigned n = 0;
    for (unsigned i = replyBase_; i < replyCount_; ++i) n += replyEdges_[i] <= t;
    return n & 1u;
}
bool DshotDecoder::verifyReply(unsigned v12, int64_t origin, uint64_t periodQ16, uint64_t *residualOut) const {
    // The reply begins with the idle->active edge, so bit cell 0 starts at that first edge (origin). Build
    // the full level sequence idle, 21 samples (cell 0 differs from idle), idle and match its edges. The
    // period is fractional (Q16), so the expected edge at origin + j*period keeps its sub-sample part and
    // does not drift across the frame; the tolerance is 45 % of a period, also in Q16. residualOut, when
    // given, receives the total edge misfit so callers can rank several passing candidates by timing fit.
    const uint32_t gcr = gcrOf(v12);
    uint8_t lvl[23];
    lvl[0] = 0; lvl[22] = 0; lvl[1] = 1; // Idle, then the first sample (active), ... , idle.
    for (int i = 0; i < 20; ++i) lvl[i + 2] = uint8_t(lvl[i + 1] ^ ((gcr >> (19 - i)) & 1u));
    const int64_t tol = int64_t((periodQ16 * 45u) / 100u);
    uint64_t residual = 0;
    unsigned expected = replyBase_;
    for (int j = 0; j < 22; ++j) { // An edge at origin + j*period wherever the level changes.
        if (lvl[j] == lvl[j + 1]) continue;
        const int64_t atQ16 = (origin << 16) + int64_t(periodQ16) * j;
        if (expected >= replyCount_) return false;
        const int64_t eQ16 = int64_t(replyEdges_[expected]) << 16;
        const int64_t d = eQ16 > atQ16 ? eQ16 - atQ16 : atQ16 - eQ16;
        if (d > tol) return false;
        residual += uint64_t(d);
        ++expected;
    }
    if (expected != replyCount_) return false; // Every observed edge accounted for, in order.
    if (residualOut) *residualOut = residual;
    return true;
}
bool DshotDecoder::tryReply(uint64_t periodQ16, unsigned &v12Out, uint32_t &periodOut, uint64_t &residualOut) const {
    if (periodQ16 < (2ull << 16)) return false;
    const int64_t origin = int64_t(replyEdges_[replyBase_]); // Cell 0 starts at the first (idle->active) edge.
    uint32_t v = 0;
    for (int k = 0; k < 21; ++k) {
        // Cell k's centre is origin + (k + 0.5) * period, rounded to the nearest whole sample.
        const int64_t centreQ16 = int64_t(periodQ16) * (2 * k + 1) / 2 + 0x8000;
        const int64_t t = origin + (centreQ16 >> 16);
        v = (v << 1) | replyLevelAt(uint32_t(t));
    }
    const uint32_t gcr = (v ^ (v >> 1)) & 0xFFFFFu;
    uint16_t d16 = 0;
    for (int q = 3; q >= 0; --q) {
        const uint8_t n = decodeQuintet(uint8_t((gcr >> (q * 5)) & 0x1F));
        if (n == 0xFF) return false;
        d16 = uint16_t(d16 << 4 | n);
    }
    uint16_t csum = uint16_t(d16 ^ (d16 >> 8));
    csum = uint16_t(csum ^ (csum >> 4));
    if ((csum & 0x0Fu) != 0x0Fu) return false;
    const unsigned v12 = d16 >> 4;
    uint64_t residual = 0;
    if (!verifyReply(v12, origin, periodQ16, &residual)) return false;
    v12Out = v12;
    // An eRPM period only for a real eRPM value; 0x0FFF is "stopped" and EDT frames carry no period.
    const bool edt = (v12 & 0x100u) == 0u && (v12 & 0xE00u) != 0u;
    periodOut = (v12 == 0x0FFFu || edt) ? 0u : (uint32_t(v12 & 0x1FFu) << (v12 >> 9));
    residualOut = residual;
    return true;
}
bool DshotDecoder::decodeReply(ResultSet &result) {
    // The burst normally opens on the reply's first cell. Some ESCs pull the line for a few cells before the
    // GCR data (a lead-in pulse that did not outlast the run timeout), so the reply may also open on the
    // third edge; every observed edge after the opening one must still fit the re-encoded reply.
    uint64_t bestResidual = 0, bestCand = 0;
    unsigned bestV12 = 0, bestBase = 0;
    uint32_t bestPeriodUs = 0;
    bool found = false;
    for (replyBase_ = 0; !replyOverflow_ && replyBase_ <= 2 && replyCount_ >= replyBase_ + MinReplyEdges; replyBase_ += 2) {
        const unsigned base = replyBase_;
        uint64_t cands[6]; // Candidate bit periods in Q16 samples (16 fractional bits).
        unsigned nc = 0;
        uint32_t minGap = 0xFFFFFFFFu;
        for (unsigned i = base + 1; i < replyCount_; ++i) {
            const uint32_t g = replyEdges_[i] - replyEdges_[i - 1];
            if (g < minGap) minGap = g;
        }
        const uint32_t span = replyEdges_[replyCount_ - 1] - replyEdges_[base];
        cands[nc++] = uint64_t(minGap) << 16;
        // span / div keeps its fractional part: the reply need not be a whole number of samples a bit.
        for (unsigned div = 18; div <= 20; ++div) cands[nc++] = (uint64_t(span) << 16) / div;
        if (cmdPeriod_) cands[nc++] = (uint64_t(cmdPeriod_) << 16) * 4u / 5u;
        // More than one candidate period can pass the CRC; a wrong one occasionally does. Keep the passing
        // candidate whose edges fit the observed burst best (smallest residual), not merely the first.
        for (unsigned ci = 0; ci < nc; ++ci) {
            unsigned v12; uint32_t periodUs; uint64_t residual;
            if (tryReply(cands[ci], v12, periodUs, residual) && (!found || residual < bestResidual)) {
                found = true; bestResidual = residual; bestCand = cands[ci]; bestV12 = v12; bestPeriodUs = periodUs;
                bestBase = base;
            }
        }
    }
    if (!found) return false;
    uint16_t flags = 0;
    if (bestV12 == 0x0FFFu) flags |= Note;                          // Motor stopped.
    if (bestCand < (uint64_t(MinBitPoints) << 16)) flags |= FsLow; // Too few points a bit to trust the codes.
    emitTelemetry(replyEdges_[bestBase], replyEdges_[replyCount_ - 1], bestV12, bestPeriodUs, flags, result);
    return true;
}
// Out of line so a command replayed here is not decoded inside decodeReply's frame: the stack stays the
// reply decode's own depth.
[[gnu::noinline]] void DshotDecoder::unanswered(ResultSet &result) {
    if (replayCommand(result)) return;
    const uint32_t first = replyCount_ ? replyEdges_[0] : cmdEnd_;
    const uint32_t last = replyCount_ ? replyEdges_[replyCount_ - 1] : cmdEnd_;
    emitTelemetry(first, last, 0, 0, CheckFailed, result); // The reply could not be decoded.
}
void DshotDecoder::emitTelemetry(uint32_t first, uint32_t last, unsigned v12, uint32_t periodUs, uint16_t flags, ResultSet &result) {
    DecodeEvent h;
    h.kind = DshotTelemetry;
    h.first = first;
    h.last = last;
    h.field = v12 & 0x0FFFu;
    h.aux = (periodUs & 0xFFFFFFu) | uint32_t(writer_.nextGroup()) << GroupShift;
    h.format = DecodeEvent::None;
    h.flags = flags;
    writer_.block(result, h, nullptr, 0, nullptr, 0);
}
void DshotDecoder::finish(uint32_t samples, ResultSet &result) {
    if (!configured_ || level_ < 0) return;
    if (state_ == State::Frame && bits_) emitFragment(level_ ? samples : lastFall_, result);
    else if (state_ == State::ReplyCollect) {
        state_ = State::Hunt;
        if (!decodeReply(result)) unanswered(result);
    }
    clampToRecord(result, samples);
}
} // namespace openosc::decoding::protocols
