// IR remote decoder, NEC, RC-5 and RC-6 (src/decode/protocols/ir.cpp), on a synthetic receiver output: idle
// high, low during a burst. 1 MS/s: a point a microsecond. A frame here is a 9 ms leader burst, 4.5 ms
// of space, 32 bits of a 560 us burst and a distance of 1125 us (0) or 2250 us (1), and a 560 us tail.
#include "openosc/decode/export/csv_stream.hpp"
#include "openosc/decode/protocols/ir.hpp"
#include "openosc/decode/table_text.hpp"
#include <unity.h>
#include <cstring>
#include <string>
#include <vector>

using namespace openosc;
using namespace openosc::decoding;
using namespace openosc::decoding::protocols;

namespace {
ResultSet result;
constexpr uint16_t Problems = uint16_t(ErrorFlags | NotChecked | FsLow | Note) | uint16_t(DecodeEvent::Cut);
// TI SLAA644B, Figure 13: the example frame's 32 bits as sent, each byte LSB first: A8 57 6D 92.
const char TiBits[] = "00010101111010101011011001001001";
// Vishay 80071: "the transmission of the address word ... is performed by sending the bits".
const char VishayBits[] = "00110111110010000001101011100101";

struct Line {
    std::vector<uint8_t> levels;
    uint32_t unit = 1; // Microseconds a point.
    void hold(int level, uint32_t us) { levels.insert(levels.end(), us / unit, uint8_t(level)); }
    void burst(uint32_t us = 560) { hold(0, us); }
    void space(uint32_t us) { hold(1, us); }
    void bit(int value, uint32_t burstUs = 560) { burst(burstUs); space((value ? 2250u : 1125u) - burstUs); } // burstUs < the distance.
    void leader(uint32_t burstUs = 9000, uint32_t spaceUs = 4500) { burst(burstUs); space(spaceUs); }
    void bits(const char *sent) { for (const char *c = sent; *c; ++c) bit(*c == '1'); }
    void bytes(std::initializer_list<uint8_t> values) { for (const uint8_t v : values) for (unsigned i = 0; i < 8; ++i) bit((v >> i) & 1); }
    void frame(std::initializer_list<uint8_t> values) { leader(); bytes(values); burst(); }
    void repeat() { leader(9000, 2250); burst(); }
    // RC-5 (TI SLAA644B, Figure 19): a 1 is 889 us of space then a burst, a 0 a burst then space. `half`
    // stretches every half bit (us); `bits` MSB first.
    void rc5(const char *sent, uint32_t half = 889) {
        for (const char *c = sent; *c; ++c) {
            if (*c == '1') { space(half); burst(half); } else { burst(half); space(half); }
        }
    }
    // RC-6 (SB-Projects): a leader of 6 units of burst and 2 of space, then the bits MSB first: a 1 is a
    // burst then space, a 0 space then a burst, each a unit `t`; the fifth bit (the toggle bit) twice that.
    void rc6(const char *sent, uint32_t t = 444) {
        burst(6 * t); space(2 * t);
        for (unsigned i = 0; sent[i]; ++i) {
            const uint32_t half = i == 4 ? 2 * t : t;
            if (sent[i] == '1') { burst(half); space(half); } else { space(half); burst(half); }
        }
    }
    // Bursts (positive) and spaces (negative) in units, as an IRP duration list.
    void units(std::initializer_list<int> runs, uint32_t t = 444) { for (const int r : runs) hold(r > 0 ? 0 : 1, uint32_t(r > 0 ? r : -r) * t); }
    // The same line sampled every `us` microseconds from `phase` (this one is a point a microsecond).
    Line every(uint32_t us, uint32_t phase) const {
        Line out;
        out.unit = us;
        for (uint32_t i = phase; i < levels.size(); i += us) out.levels.push_back(levels[i]);
        return out;
    }
    uint32_t points() const { return uint32_t(levels.size()); }
    std::vector<Transition> transitions() const {
        std::vector<Transition> out;
        for (uint32_t i = 1; i < levels.size(); ++i)
            if (levels[i] != levels[i - 1]) out.push_back({i, levels[i], 0});
        return out;
    }
};

void decode(const Line &line) {
    IrDecoder decoder;
    const Rational fs{1000000 / line.unit, 1};
    TEST_ASSERT_TRUE(decoder.configure(fs));
    result.reset(RecordKey{}, 0, Protocol::Ir);
    result.samplesPerSecond = fs;
    decoder.start(result, line.levels.front());
    const auto t = line.transitions();
    decoder.feed(t.data(), unsigned(t.size()), result);
    decoder.finish(line.points(), result);
}
// A frame between idle stretches: its one event.
const DecodeEvent &only(const Line &line) {
    decode(line);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    return result.event(0);
}
Line framed(std::initializer_list<uint8_t> values) {
    Line line;
    line.space(20000);
    line.frame(values);
    line.space(20000);
    return line;
}
void assertBytes(const DecodeEvent &e, std::initializer_list<uint8_t> values) {
    TEST_ASSERT_EQUAL_UINT8(values.size(), e.count);
    unsigned k = 0;
    for (const uint8_t v : values) TEST_ASSERT_EQUAL_HEX8(v, result.pool(e.payload)[k++]);
}
} // namespace

void setUp() {}
void tearDown() {}

void test_ti_example_frame() {
    Line line;
    line.space(20000);
    line.leader();
    line.bits(TiBits);
    line.burst();
    const uint32_t end = line.points();
    line.space(20000);
    const auto &e = only(line);
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, e.kind);
    assertBytes(e, {0xA8, 0x57, 0x6D, 0x92});
    TEST_ASSERT_EQUAL_HEX8(0xA8, IrDecoder::address(e));
    TEST_ASSERT_EQUAL_HEX8(0x6D, IrDecoder::command(e));
    TEST_ASSERT_EQUAL_UINT(32, IrDecoder::bits(e));
    TEST_ASSERT_EQUAL_UINT32(20000, e.first); // The leader's first point.
    TEST_ASSERT_EQUAL_UINT32(end, e.last);    // The end of the tail burst.
    TEST_ASSERT_BITS_LOW(Problems, e.flags);
}

// Both inverse pairs hold however the bits are read: this checks the layout, TI's figure the bit order.
void test_vishay_example_bits() {
    Line line;
    line.space(20000);
    line.leader();
    line.bits(VishayBits);
    line.burst();
    line.space(20000);
    const auto &e = only(line);
    assertBytes(e, {0xEC, 0x13, 0x58, 0xA7});
    TEST_ASSERT_BITS_LOW(Problems, e.flags);
}

void test_frame_then_repeat_frames() {
    Line line;
    line.space(20000);
    line.frame({0x00, 0xFF, 0x45, 0xBA});
    line.space(40000);
    line.repeat();
    line.space(96000);
    line.repeat();
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(3, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(0).kind);
    TEST_ASSERT_EQUAL_HEX8(0x45, IrDecoder::command(result.event(0)));
    for (unsigned i = 1; i < 3; ++i) {
        const auto &e = result.event(i);
        TEST_ASSERT_EQUAL_HEX8(IrNecRepeat, e.kind);
        TEST_ASSERT_EQUAL_UINT8(0, e.count);
        TEST_ASSERT_EQUAL_UINT32(9000 + 2250 + 560, e.last - e.first);
        TEST_ASSERT_BITS_LOW(Problems, e.flags);
    }
}

void test_inverse_checks() {
    const Line badLine = framed({0x00, 0xFF, 0x45, 0xBB}); // The command's inverse is wrong.
    const auto &bad = only(badLine);
    TEST_ASSERT_BITS_HIGH(CheckFailed, bad.flags);
    TEST_ASSERT_BITS_LOW(Note, bad.flags);
    const Line wideLine = framed({0x04, 0x10, 0x45, 0xBA}); // A 16-bit address: no error, both bytes shown.
    const auto &wide = only(wideLine);
    TEST_ASSERT_BITS_HIGH(Note, wide.flags);
    TEST_ASSERT_BITS_LOW(ErrorFlags, wide.flags);
    assertBytes(wide, {0x04, 0x10, 0x45, 0xBA});
    TEST_ASSERT_EQUAL_UINT(16, IrDecoder::addressBits(wide));
    TEST_ASSERT_EQUAL_HEX16(0x1004, IrDecoder::address(wide));
    char label[16];
    TableText::label(result, 0, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("1004:45", label);
}

// The distance decides at 1.6875 ms. The individual nominal distances have a tolerance of 25%.
void test_bit_distance() {
    const struct { uint32_t distance; int one; bool timing; } cases[] = {
        {1125, 0, false}, {1406, 0, false}, {1430, 0, true}, {1680, 0, true}, {1700, 1, false},
        {2250, 1, false}, {2800, 1, false},
        {850, 0, false}, {800, 0, true}};
    for (const auto &c : cases) {
        Line line;
        line.space(20000);
        line.leader();
        line.bytes({0x00, 0xFF});
        for (unsigned i = 0; i < 16; ++i) { line.burst(); line.space(c.distance - 560); } // Command and its inverse alike.
        line.burst();
        line.space(20000);
        const auto &e = only(line);
        TEST_ASSERT_EQUAL_UINT(32, IrDecoder::bits(e));
        TEST_ASSERT_EQUAL_HEX8(c.one ? 0xFF : 0x00, IrDecoder::command(e));
        TEST_ASSERT_EQUAL(c.timing, (e.flags & SyncError) != 0);
    }
    Line gap; // 3 ms after the burst that ends bit 20: the frame ends there.
    gap.space(20000);
    gap.leader();
    gap.bytes({0x00, 0xFF});
    for (unsigned i = 0; i < 4; ++i) gap.bit(1);
    gap.burst();
    gap.space(3000);
    gap.frame({0x01, 0xFE, 0x02, 0xFD});
    gap.space(20000);
    decode(gap);
    TEST_ASSERT_EQUAL_UINT(2, result.count()); // The short frame (its last burst ends bit 20) and the next frame.
    TEST_ASSERT_BITS_HIGH(Framing, result.event(0).flags);
    TEST_ASSERT_EQUAL_UINT(20, IrDecoder::bits(result.event(0)));
    assertBytes(result.event(0), {0x00, 0xFF});
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);
    TEST_ASSERT_EQUAL_HEX8(0x02, IrDecoder::command(result.event(1)));
    TEST_ASSERT_BITS_LOW(Problems, result.event(1).flags);
}

void test_burst_and_leader_windows() {
    const struct { uint32_t burst; bool timing; } bursts[] = {{280, false}, {1120, false}, {250, true}, {1200, true}};
    for (const auto &c : bursts) {
        Line line;
        line.space(20000);
        line.leader();
        for (unsigned i = 0; i < 32; ++i) { // The burst under test in every 1 (a 0 is too short for 1200 us).
            const int one = (0xBA45FF00u >> i) & 1;
            line.bit(one, one || c.burst < 1125 ? c.burst : 560);
        }
        line.burst();
        line.space(20000);
        const auto &e = only(line);
        TEST_ASSERT_EQUAL_HEX8(0x45, IrDecoder::command(e));
        TEST_ASSERT_EQUAL(c.timing, (e.flags & SyncError) != 0);
    }
    const struct { uint32_t burst, space; uint8_t kind; bool timing; } leaders[] = {
        {9000, 4500, IrNecFrame, false}, {7000, 4500, IrNecFrame, false}, {12000, 4500, IrNecFrame, true},
        {9000, 3500, IrNecFrame, false}, {9000, 6000, IrNecFrame, true}, {9000, 3200, IrNecRepeat, true}};
    for (const auto &c : leaders) {
        Line line;
        line.space(20000);
        line.leader(c.burst, c.space);
        if (c.kind == IrNecFrame) { line.bytes({0x00, 0xFF, 0x45, 0xBA}); line.burst(); } else line.burst();
        line.space(20000);
        const auto &e = only(line);
        TEST_ASSERT_EQUAL_HEX8(c.kind, e.kind);
        TEST_ASSERT_EQUAL(c.timing, (e.flags & SyncError) != 0);
    }
    Line shortLeader; // 6 ms is no leader: the bursts after it are no frame.
    shortLeader.space(20000);
    shortLeader.leader(6000, 4500);
    shortLeader.bytes({0x00, 0xFF, 0x45, 0xBA});
    shortLeader.burst();
    shortLeader.space(20000);
    decode(shortLeader);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
}

// A transmitter's LED drive (38 kHz carrier, no receiver module) makes no leader: one fragment, no
// flood of events.
void test_raw_carrier_is_one_fragment() {
    Line line;
    line.space(5000);
    for (unsigned i = 0; i < 760; ++i) { line.burst(13); line.space(13); } // 20 ms of carrier.
    line.space(20000);
    line.frame({0x00, 0xFF, 0x45, 0xBA});
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);
    TEST_ASSERT_EQUAL_UINT32(5000, result.event(0).first);
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);
    TEST_ASSERT_BITS_LOW(Problems, result.event(1).flags);
}

void test_record_edges() {
    Line cut; // The record ends after 12 bits.
    cut.space(20000);
    cut.leader();
    cut.bytes({0x00});
    for (unsigned i = 0; i < 4; ++i) cut.bit(1);
    cut.burst(300);
    const auto &e = only(cut);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, e.flags);
    TEST_ASSERT_EQUAL_UINT(12, IrDecoder::bits(e));
    assertBytes(e, {0x00});

    Line begins; // Low from the first point, then a whole frame.
    begins.burst(400);
    begins.space(20000);
    begins.frame({0x00, 0xFF, 0x45, 0xBA});
    begins.space(20000);
    decode(begins);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);
    TEST_ASSERT_EQUAL_UINT32(0, result.event(0).first);

    Line leader; // The record ends in a leader's space.
    leader.space(20000);
    leader.frame({0x00, 0xFF, 0x45, 0xBA});
    leader.space(40000);
    leader.leader(9000, 1000);
    decode(leader);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_BITS_LOW(Problems, result.event(0).flags);
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(1).flags);
    TEST_ASSERT_EQUAL_UINT8(0, result.event(1).count);

    Line between; // Stray bursts between two frames: a Framing fragment.
    between.space(20000);
    between.frame({0x00, 0xFF, 0x45, 0xBA});
    between.space(30000);
    between.burst(500); between.space(3000); between.burst(500);
    between.space(30000);
    between.frame({0x00, 0xFF, 0x46, 0xB9});
    between.space(20000);
    decode(between);
    TEST_ASSERT_EQUAL_UINT(3, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(1).kind);
    TEST_ASSERT_BITS_HIGH(Framing, result.event(1).flags);
    TEST_ASSERT_BITS_LOW(DecodeEvent::Cut, result.event(1).flags);
    TEST_ASSERT_EQUAL_HEX8(0x46, IrDecoder::command(result.event(2)));
}

void test_sample_rate_limits() {
    Line slow; // 5 kS/s: 560 us are 2.8 points.
    slow.unit = 200;
    slow.space(20000);
    slow.frame({0x00, 0xFF, 0x45, 0xBA});
    slow.space(20000);
    const auto &e = only(slow);
    TEST_ASSERT_BITS_HIGH(FsLow, e.flags);
    TEST_ASSERT_EQUAL_HEX8(0x45, IrDecoder::command(e)); // On clean edges it still reads.
    IrDecoder decoder;
    TEST_ASSERT_TRUE(decoder.configure(Rational{10000, 1}));  // 5.6 points.
    TEST_ASSERT_TRUE(decoder.configure(Rational{25000, 7}));  // 2.0 points exactly.
    TEST_ASSERT_FALSE(decoder.configure(Rational{3000, 1}));  // 1.68 points: not rounded up to 2.
    TEST_ASSERT_FALSE(decoder.configure(Rational{0, 1}));
}

// What the table, Detail, the annotation strip and Save CSV make of a frame.
void test_table_and_csv_texts() {
    Settings settings;
    settings.protocol = Protocol::Ir;
    settings.channel = 1;
    TEST_ASSERT_EQUAL_UINT(2, settings.sources()); // The chosen channel is read: CH2.
    TEST_ASSERT_EQUAL_STRING("IR remote", Protocols::name(Protocol::Ir));
    Line line;
    line.space(20000);
    line.frame({0xA8, 0x57, 0x6D, 0x92});
    line.space(40000);
    line.repeat();
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    result.channel = 1;
    TableText::Line text;
    TableText::row(result, 0, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, " A8   A8 57 6D 92")); // The address, then the bytes as sent.
    TEST_ASSERT_NOT_NULL(std::strstr(text, "ok"));
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, "repeat"));
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 0, text));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "IR NEC frame"));
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("NEC addr A8 cmd 6D  IR CH2", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 0, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("addr 8 bit + inverse  cmd + inverse ok", text);
    char label[16];
    TableText::label(result, 0, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("A8:6D", label);
    TableText::label(result, 1, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("RPT", label);
    DecodeEvent bad = result.event(0);
    bad.flags = SyncError;
    TEST_ASSERT_EQUAL_STRING("TIM", TableText::code(bad));
    bad.flags = CheckFailed;
    TEST_ASSERT_EQUAL_STRING("CHK", TableText::code(bad));

    RecordKey key;
    key.valid = true;
    DecodeEvent first = result.event(0), second = result.event(1);
    uint8_t bytes[4];
    std::memcpy(bytes, result.pool(first.payload), 4);
    result.reset(key, 0, Protocol::Ir); // The same events under a valid record key.
    result.samplesPerSecond = Rational{1000000, 1};
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    first.payload = result.reserve(4);
    std::memcpy(result.pool(first.payload), bytes, 4);
    TEST_ASSERT_TRUE(result.append(first));
    TEST_ASSERT_TRUE(result.append(second));
    exporting::DecodeCsvStream stream;
    exporting::CsvContext context;
    context.lines[0].role = "IR";
    context.lineCount = 1;
    TEST_ASSERT_TRUE(stream.begin(result, context)); // Every descriptor readable: its kind named, its family the protocol's.
    std::string csv;
    uint8_t chunk[64];
    for (size_t n; (n = stream.read(chunk, sizeof chunk)) != 0;) csv.append(reinterpret_cast<const char *>(chunk), n);
    TEST_ASSERT_TRUE(stream.done());
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "# protocol=ir\r\n"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "ir_nec_frame"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "ir_nec_repeat"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), ",A8,8,"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "A8 57 6D 92"));
}

// TI SLAA644B, Figure 20: S1 S2 T, address MSB first, command MSB first.
const char TiRc5[] = "11010011101110";

void test_rc5_ti_example_frame() {
    Line line;
    line.space(20000);
    const uint32_t first = line.points();
    line.rc5(TiRc5);
    const uint32_t end = line.points(); // The 14th bit is a 0: its second half is space.
    line.space(20000);
    const auto &e = only(line);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, e.kind);
    TEST_ASSERT_EQUAL_HEX8(0x13, IrDecoder::address(e));
    TEST_ASSERT_EQUAL_HEX8(0x2E, IrDecoder::command(e));
    TEST_ASSERT_EQUAL_UINT(0, IrDecoder::rc5Toggle(e));
    TEST_ASSERT_FALSE(IrDecoder::rc5Extended(e));
    assertBytes(e, {0x13, 0x2E});
    TEST_ASSERT_EQUAL_UINT32(first, e.first); // S1's start (its first half is idle).
    TEST_ASSERT_EQUAL_UINT32(end, e.last);
    TEST_ASSERT_BITS_LOW(Problems, e.flags);
}

void test_rc5_bits_and_last_bit_one() {
    Line line; // Toggle 1, address 0x05, command 0x3F: the frame ends in a burst.
    line.space(20000);
    line.rc5("11100101111111");
    const uint32_t end = line.points();
    line.space(20000);
    line.frame({0x00, 0xFF, 0x45, 0xBA}); // The next edge, not the record's end, closes the RC-5 frame.
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    const auto &e = result.event(0);
    TEST_ASSERT_EQUAL_HEX8(0x05, IrDecoder::address(e));
    TEST_ASSERT_EQUAL_HEX8(0x3F, IrDecoder::command(e));
    TEST_ASSERT_EQUAL_UINT(1, IrDecoder::rc5Toggle(e));
    TEST_ASSERT_EQUAL_UINT32(end, e.last); // The end of the last burst.
    TEST_ASSERT_BITS_LOW(Problems, e.flags);
    Line ext; // S2 = 0: extended RC-5, noted.
    ext.space(20000);
    ext.rc5("10000000000000");
    ext.space(20000);
    const auto &x = only(ext);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, x.kind);
    TEST_ASSERT_TRUE(IrDecoder::rc5Extended(x));
    TEST_ASSERT_EQUAL_HEX8(0x40, IrDecoder::command(x));
    assertBytes(x, {0x00, 0x40});
    TEST_ASSERT_BITS_HIGH(Note, x.flags);
    TEST_ASSERT_BITS_LOW(ErrorFlags, x.flags);
}

// Every half bit 20 % long or short still decodes. At 30 % the frame is a fragment, and so is a frame with
// a single half bit 35 % long: an RC-5 frame is shown only when every interval is in its window.
void test_rc5_timing_windows() {
    const struct { uint32_t half; bool frame; } cases[] = {{889, true}, {1067, true}, {711, true}, {1156, false}, {622, false}};
    for (const auto &c : cases) {
        Line line;
        line.space(20000);
        line.rc5(TiRc5, c.half);
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(c.frame ? IrRc5Frame : IrFragment, result.event(0).kind);
        if (!c.frame) continue;
        TEST_ASSERT_EQUAL_HEX8(0x2E, IrDecoder::command(result.event(0)));
        TEST_ASSERT_BITS_LOW(Problems, result.event(0).flags);
    }
    Line slow; // 10 kS/s: a half bit is 8 points.
    slow.unit = 100;
    slow.space(20000);
    slow.rc5(TiRc5);
    slow.space(20000);
    const auto &s = only(slow);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, s.kind);
    TEST_ASSERT_EQUAL_HEX8(0x2E, IrDecoder::command(s));
    for (const uint32_t extra : {222u, 311u}) { // S1's burst 1111 us (+25 %) and 1200 us (+35 %).
        Line stretched;
        stretched.space(20000);
        stretched.rc5(TiRc5);
        stretched.levels.insert(stretched.levels.begin() + 20000 + 889, extra, uint8_t(0)); // After S1's idle first half.
        stretched.space(20000);
        decode(stretched);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(extra == 222 ? IrRc5Frame : IrFragment, result.event(0).kind);
    }
}

// A two-half-bit interval: S2's burst runs into the toggle bit's (S2 = 1, T = 0), 1.778 ms of low from
// 22667 us. Within 1.5..2.5 half bits (1333..2222 us) it is read; outside it the frame is a fragment.
void test_rc5_two_half_bit_window() {
    const struct { int change; bool frame; } cases[] = {{+400, true}, {+500, false}, {-400, true}, {-480, false}};
    for (const auto &c : cases) {
        Line line;
        line.space(20000);
        line.rc5(TiRc5);
        const auto at = line.levels.begin() + 22667 + 100;
        if (c.change > 0) line.levels.insert(at, uint32_t(c.change), uint8_t(0));
        else line.levels.erase(at, at + (-c.change));
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(c.frame ? IrRc5Frame : IrFragment, result.event(0).kind);
        if (c.frame) TEST_ASSERT_EQUAL_HEX8(0x2E, IrDecoder::command(result.event(0)));
    }
}

// NEC bits whose leader is not in the record (560 us bursts, 0.63 of a half bit) are never an RC-5 frame,
// at 1 MS/s or at 10 kS/s (a point of 100 us, where the windows' one point of tolerance is widest).
void test_leaderless_nec_is_no_rc5_frame() {
    for (const uint32_t unit : {1u, 100u})
    for (unsigned skip = 0; skip < 32; ++skip)
        for (const uint32_t word : {0x00000000u, 0xFFFFFFFFu, 0xBA45FF00u, 0x5555AAAAu, 0x936DA857u}) {
            Line line;
            line.unit = unit;
            line.space(20000);
            for (unsigned i = skip; i < 32; ++i) line.bit((word >> i) & 1);
            line.burst();
            line.space(20000);
            decode(line);
            for (unsigned i = 0; i < result.count(); ++i) TEST_ASSERT_NOT_EQUAL(IrRc5Frame, result.event(i).kind);
        }
}

void test_rc5_broken_frames_are_fragments() {
    Line shortFrame; // 13 bits.
    shortFrame.space(20000);
    shortFrame.rc5("1101001110111");
    shortFrame.space(20000);
    shortFrame.frame({0x00, 0xFF, 0x45, 0xBA});
    shortFrame.space(20000);
    decode(shortFrame);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags); // Before the record's first frame.
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);

    for (const char *bits : {"110100111011101", "110100111011100", "110100111011111", "110100111011110"}) {
        Line longFrame; // 15 bits, the last two each way: no RC-5 frame.
        longFrame.space(20000);
        longFrame.rc5(bits);
        longFrame.space(20000);
        decode(longFrame);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    }

    Line late; // The record ends 1 ms after a whole frame: a 15th bit may still come.
    late.space(20000);
    late.rc5(TiRc5);
    late.space(1000);
    decode(late);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);
    TEST_ASSERT_EQUAL_HEX8(0x2E, IrDecoder::command(result.event(0)));

    Line cut; // The record ends inside the frame.
    cut.space(20000);
    cut.rc5("1101001");
    decode(cut);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);
}

// A frame starts after an idle line (more than 2.5 half bits): a burst 1 ms before it is no frame's S1,
// and the frame after it is not read as starting there.
void test_rc5_needs_idle_before_it() {
    Line line;
    line.space(20000);
    line.burst(500);
    line.space(1000 - 889); // With S1's idle first half: 1 ms of idle before S1's burst.
    line.rc5(TiRc5);
    line.space(20000);
    decode(line);
    for (unsigned i = 0; i < result.count(); ++i) TEST_ASSERT_NOT_EQUAL(IrRc5Frame, result.event(i).kind);
}

void test_rc5_and_nec_in_one_record() {
    Line line;
    line.space(20000);
    line.frame({0x00, 0xFF, 0x45, 0xBA});
    line.space(40000);
    line.rc5(TiRc5);
    line.space(40000);
    line.repeat();
    line.space(40000);
    line.rc5("11100101111111");
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(4, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(0).kind);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, result.event(1).kind);
    TEST_ASSERT_EQUAL_HEX8(IrNecRepeat, result.event(2).kind);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, result.event(3).kind);
    for (unsigned i = 0; i < 4; ++i) TEST_ASSERT_BITS_LOW(Problems, result.event(i).flags);
    Settings settings;
    settings.protocol = Protocol::Ir;
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 0, text));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "IR RC-5 frame"));
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("RC-5 addr 13 cmd 2E  IR CH1", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 3, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("toggle 1  S2 1", text);
    char label[16];
    TableText::label(result, 1, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("13:2E", label);
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, " 13   13 2E"));

    RecordKey key;
    key.valid = true;
    DecodeEvent frame = result.event(1);
    uint8_t bytes[2];
    std::memcpy(bytes, result.pool(frame.payload), 2);
    result.reset(key, 0, Protocol::Ir); // The RC-5 frame alone under a valid record key.
    result.samplesPerSecond = Rational{1000000, 1};
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    frame.payload = result.reserve(2);
    std::memcpy(result.pool(frame.payload), bytes, 2);
    TEST_ASSERT_TRUE(result.append(frame));
    exporting::DecodeCsvStream stream;
    exporting::CsvContext context;
    context.lines[0].role = "IR";
    context.lineCount = 1;
    TEST_ASSERT_TRUE(stream.begin(result, context));
    std::string csv;
    uint8_t chunk[64];
    for (size_t n; (n = stream.read(chunk, sizeof chunk)) != 0;) csv.append(reinterpret_cast<const char *>(chunk), n);
    TEST_ASSERT_TRUE(stream.done());
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "ir_rc5_frame"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), ",13,5,")); // The address and its five bits.
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "13 2E"));  // The address and the command.
}

// RC-6 mode 0, toggle 1, address 27h, command 5Ah: start 1, mode 000, T 1, 00100111, 01011010.
const char Rc6Frame[] = "100010010011101011010";
// Mode 6 with 32 data bits: 80 0F 04 0C.
const char Rc6Mode6[] = "1110010000000000011110000010000001100";

// The frame written out as the JP1 wiki's IRP notation gives it, not through Line::rc6():
// {36k,444,msb}<-1,1|1,-1>(6,-2,1:1,0:3,<-2,2|2,-2>(T:1),D:8,F:8) with T = 1, D = 27h, F = 5Ah.
void test_rc6_frame_from_irp_durations() {
    Line line;
    line.space(20000);
    const uint32_t first = line.points();
    line.units({+6, -2, +1, -2, +1, -1, +1, -1, +3, -3, +1, -1, +2, -2, +1, -1, +2, -1, +1, -1, +1, -2, +2, -2, +2, -1, +1, -2, +2, -2, +1});
    const uint32_t end = line.points(); // The last bit is a 0: it ends with its burst.
    line.space(20000);
    const auto &e = only(line);
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, e.kind);
    TEST_ASSERT_EQUAL_UINT(0, IrDecoder::rc6Mode(e));
    TEST_ASSERT_EQUAL_UINT(1, IrDecoder::rc6Toggle(e));
    TEST_ASSERT_EQUAL_UINT(16, IrDecoder::rc6Bits(e));
    TEST_ASSERT_EQUAL_HEX8(0x27, IrDecoder::address(e));
    TEST_ASSERT_EQUAL_HEX8(0x5A, IrDecoder::command(e));
    assertBytes(e, {0x27, 0x5A});
    TEST_ASSERT_EQUAL_UINT32(first, e.first); // The leader's first point.
    TEST_ASSERT_EQUAL_UINT32(end, e.last);
    TEST_ASSERT_BITS_LOW(Problems, e.flags);

    Line same; // Line::rc6() writes the same line.
    same.space(20000);
    same.rc6(Rc6Frame);
    same.space(20000);
    TEST_ASSERT_TRUE(same.levels == line.levels);
}

// The toggle bit is four units: with the bits around it, a burst or a space of three. A last 1 ends in
// space: the frame ends a unit after its last burst, and the next burst closes it.
void test_rc6_toggle_and_last_bit() {
    const struct { const char *bits; unsigned toggle; uint8_t address, command; } cases[] = {
        {"100000000000000000000", 0, 0x00, 0x00},  // T 0 (space, burst) then a 0: bursts of 2 and 1.
        {"100001000000011111111", 0, 0x80, 0xFF},  // T 0 then a 1: a burst of three units.
        {"100010000000100000001", 1, 0x01, 0x01},  // T 1 (burst, space) then a 0: a space of three units.
        {"100011111111101010101", 1, 0xFF, 0x55}}; // T 1 then a 1.
    for (const auto &c : cases) {
        Line line;
        line.space(20000);
        line.rc6(c.bits);
        const bool lastOne = c.command & 1u;
        const uint32_t end = line.points(); // After a last 1's space half.
        line.space(20000);
        line.frame({0x00, 0xFF, 0x45, 0xBA});
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(2, result.count());
        const auto &e = result.event(0);
        TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, e.kind);
        TEST_ASSERT_EQUAL_UINT(c.toggle, IrDecoder::rc6Toggle(e));
        TEST_ASSERT_EQUAL_HEX8(c.address, IrDecoder::address(e));
        TEST_ASSERT_EQUAL_HEX8(c.command, IrDecoder::command(e));
        TEST_ASSERT_EQUAL_UINT32(end, e.last);
        TEST_ASSERT_TRUE(lastOne == (line.levels[end - 1] == 1));
        TEST_ASSERT_BITS_LOW(Problems, e.flags);
        TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);
    }
}

// An interval is one, two or three units, decided at 1.5 and 2.5 units. A frame with every unit 12 % long
// or 10 % short decodes; at +26 % and -23 % its three-unit intervals and its leader are out: a fragment.
// A receiver module that stretches every burst by 150 us and shortens every space by as much still decodes.
void test_rc6_unit_windows() {
    const struct { uint32_t t; bool frame; } cases[] = {{444, true}, {500, true}, {400, true}, {560, false}, {340, false}};
    for (const auto &c : cases) {
        Line line;
        line.space(20000);
        line.rc6(Rc6Frame, c.t);
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(c.frame ? IrRc6Frame : IrFragment, result.event(0).kind);
        if (!c.frame) continue;
        TEST_ASSERT_EQUAL_HEX8(0x5A, IrDecoder::command(result.event(0)));
        TEST_ASSERT_BITS_LOW(Problems, result.event(0).flags);
    }
    Line clean, stretched;
    clean.rc6(Rc6Frame);
    stretched.space(20000);
    for (uint32_t i = 0; i < clean.points();) { // Every burst 150 us longer, at the cost of the space after it.
        uint32_t n = i;
        while (n < clean.points() && clean.levels[n] == clean.levels[i]) ++n;
        stretched.hold(clean.levels[i], clean.levels[i] ? n - i - 150 : n - i + 150);
        i = n;
    }
    stretched.space(20000);
    const auto &s = only(stretched);
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, s.kind);
    TEST_ASSERT_EQUAL_HEX8(0x27, IrDecoder::address(s));
    TEST_ASSERT_EQUAL_HEX8(0x5A, IrDecoder::command(s));
    for (const uint32_t extra : {200u, 260u}) { // The start bit's burst 644 us (under 1.5 units) and 704 us (two units: no bit).
        Line one;
        one.space(20000);
        one.rc6(Rc6Frame);
        one.levels.insert(one.levels.begin() + 20000 + 8 * 444 + 100, extra, uint8_t(0));
        one.space(20000);
        decode(one);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(extra == 200 ? IrRc6Frame : IrFragment, result.event(0).kind);
    }
}

// The leader's burst is 2.222..3.333 ms and an interval under half a unit (222 us) is no part of a frame.
void test_rc6_leader_and_shortest_interval() {
    const struct { int change; bool frame; } leaders[] = {{0, true}, {+500, true}, {+700, false}, {-350, true}};
    for (const auto &c : leaders) { // A leader of 2664, 3164, 3364 and 2314 us.
        Line line;
        line.space(20000);
        line.rc6(Rc6Frame);
        const auto at = line.levels.begin() + 20000 + 100;
        if (c.change > 0) line.levels.insert(at, uint32_t(c.change), uint8_t(0));
        else line.levels.erase(at, at + (-c.change));
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(c.frame ? IrRc6Frame : IrFragment, result.event(0).kind);
    }
    Line shorter; // 2164 us: no RC-6 leader (the bursts after it are no RC-5 frame either).
    shorter.space(20000);
    shorter.rc6(Rc6Frame);
    shorter.levels.erase(shorter.levels.begin() + 20000 + 100, shorter.levels.begin() + 20000 + 600);
    shorter.space(20000);
    decode(shorter);
    for (unsigned i = 0; i < result.count(); ++i) TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(i).kind);
    for (const uint32_t cut : {200u, 300u}) { // The start bit's burst 244 us (over half a unit) and 144 us.
        Line line;
        line.space(20000);
        line.rc6(Rc6Frame);
        const auto at = line.levels.begin() + 20000 + 8 * 444 + 50;
        line.levels.erase(at, at + cut);
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(cut == 200 ? IrRc6Frame : IrFragment, result.event(0).kind);
    }
}

// A space over 3.5 units (1.556 ms) is the idle line after a frame: a second frame 2 ms later is its own.
// A burst 1.5 ms after a mode 0 frame is a 17th bit: no frame.
void test_rc6_idle_after_a_frame() {
    Line two;
    two.space(20000);
    two.rc6(Rc6Frame);
    two.space(2000);
    two.rc6("100000001001000110100");
    two.space(20000);
    decode(two);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(0).kind);
    TEST_ASSERT_EQUAL_HEX8(0x5A, IrDecoder::command(result.event(0)));
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(1).kind);
    TEST_ASSERT_EQUAL_HEX8(0x12, IrDecoder::address(result.event(1)));
    TEST_ASSERT_EQUAL_HEX8(0x34, IrDecoder::command(result.event(1)));
    Line more;
    more.space(20000);
    more.rc6(Rc6Frame);
    more.space(1500);
    more.burst(444);
    more.space(20000);
    decode(more);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
}

// 10 kS/s (a unit is 4.4 points) and 20 kS/s at every sampling phase: the frame decodes each time.
void test_rc6_at_low_sample_rates() {
    for (const char *bits : {Rc6Frame, Rc6Mode6, "100001000000011111111", "100010000000100000001"}) {
        Line line;
        line.space(20000);
        line.rc6(bits);
        line.space(20000);
        const auto &reference = only(line);
        const uint32_t field = reference.field, dataBits = IrDecoder::rc6Bits(reference);
        TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, reference.kind);
        for (const uint32_t us : {100u, 50u})
            for (uint32_t phase = 0; phase < us; ++phase) {
                const Line sampled = line.every(us, phase);
                const auto &e = only(sampled);
                TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, e.kind);
                TEST_ASSERT_EQUAL_HEX32(field, e.field);
                TEST_ASSERT_EQUAL_UINT(dataBits, IrDecoder::rc6Bits(e));
                TEST_ASSERT_BITS(FsLow, us == 100 ? FsLow : 0, e.flags);
                TEST_ASSERT_BITS_LOW(ErrorFlags, e.flags);
            }
    }
}

// SB-Projects describes mode 0 only. A frame of another mode is noted and shown by position: the mode and
// its data bits as bytes, the last one filled with zeros.
void test_rc6_other_modes() {
    Line line;
    line.space(20000);
    line.rc6(Rc6Mode6);
    line.space(20000);
    line.rc6("11101" "10100101" "11110000" "1001"); // Mode 6, toggle 1, 20 data bits.
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    const auto &wide = result.event(0);
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, wide.kind);
    TEST_ASSERT_EQUAL_UINT(6, IrDecoder::rc6Mode(wide));
    TEST_ASSERT_EQUAL_UINT(0, IrDecoder::rc6Toggle(wide));
    TEST_ASSERT_EQUAL_UINT(32, IrDecoder::rc6Bits(wide));
    assertBytes(wide, {0x80, 0x0F, 0x04, 0x0C});
    TEST_ASSERT_BITS_HIGH(Note, wide.flags);
    TEST_ASSERT_BITS_LOW(ErrorFlags, wide.flags);
    const auto &odd = result.event(1);
    TEST_ASSERT_EQUAL_UINT(6, IrDecoder::rc6Mode(odd));
    TEST_ASSERT_EQUAL_UINT(1, IrDecoder::rc6Toggle(odd));
    TEST_ASSERT_EQUAL_UINT(20, IrDecoder::rc6Bits(odd));
    assertBytes(odd, {0xA5, 0xF0, 0x90});
    TEST_ASSERT_BITS_HIGH(Note, odd.flags);

    std::string longest = "11100"; // 64 data bits are read, 65 are no frame.
    for (unsigned i = 0; i < 64; ++i) longest += (i % 3) ? '1' : '0';
    for (const bool over : {false, true}) {
        Line many;
        many.space(20000);
        many.rc6((longest + (over ? "1" : "")).c_str());
        many.space(20000);
        decode(many);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(over ? IrFragment : IrRc6Frame, result.event(0).kind);
        if (!over) TEST_ASSERT_EQUAL_UINT(64, IrDecoder::rc6Bits(result.event(0)));
    }
}

void test_rc6_broken_frames_are_fragments() {
    // Mode 0 with 15 and with 17 data bits, a start bit of 0, a bit with both halves alike (the mode's
    // second bit as two bursts), a leader alone, and a leader with a space of four units.
    for (const char *bits : {"10001001001110101101", "1000100100111010110100", "1000100100111010110101",
                             "000010010011101011010", ""}) {
        Line line;
        line.space(20000);
        line.rc6(bits);
        line.space(20000);
        line.frame({0x00, 0xFF, 0x45, 0xBA});
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(2, result.count());
        TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
        TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags); // Before the record's first frame.
        TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(1).kind);
    }
    // In units: the mode's first bit as two bursts; the IRP frame with a leader space of one, three and four
    // units; a toggle bit whose first half is a burst then space, and one whose second half ends in a burst.
    for (const auto &runs : {std::initializer_list<int>{+6, -2, +1, -1, +2, -1, +1, -1, +1},
                             std::initializer_list<int>{+6, -1, +1, -2, +1, -1, +1, -1, +3, -3, +1, -1, +2, -2, +1, -1, +2, -1, +1, -1, +1, -2, +2, -2, +2, -1, +1, -2, +2, -2, +1},
                             std::initializer_list<int>{+6, -3, +1, -2, +1, -1, +1, -1, +3, -3, +1, -1, +2, -2, +1, -1, +2, -1, +1, -1, +1, -2, +2, -2, +2, -1, +1, -2, +2, -2, +1},
                             std::initializer_list<int>{+6, -4, +1, -2, +1, -1, +1, -1, +3, -3, +1, -1, +2, -2, +1, -1, +2, -1, +1, -1, +1, -2, +2, -2, +2, -1, +1, -2, +2, -2, +1},
                             std::initializer_list<int>{+6, -2, +1, -2, +1, -1, +1, -1, +2, -3, +1, -2, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1,
                                                        -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1},
                             std::initializer_list<int>{+6, -2, +1, -2, +1, -1, +1, -1, +3, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1,
                                                        -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1, -1, +1}}) {
        Line line;
        line.space(20000);
        line.units(runs);
        line.space(20000);
        decode(line);
        TEST_ASSERT_EQUAL_UINT(1, result.count());
        TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    }

    Line late; // The record ends 1 ms after a whole frame: idle for less than 3.5 units, so Cut.
    late.space(20000);
    late.rc6(Rc6Frame);
    late.space(1000);
    decode(late);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);
    TEST_ASSERT_EQUAL_HEX8(0x5A, IrDecoder::command(result.event(0)));

    Line cut; // The record ends inside the frame.
    cut.space(20000);
    cut.rc6("1000100100");
    decode(cut);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(0).kind);
    TEST_ASSERT_BITS_HIGH(DecodeEvent::Cut, result.event(0).flags);

    Line between; // A broken frame after a good one is a fragment between frames, not a cut one.
    between.space(20000);
    between.rc6(Rc6Frame);
    between.space(20000);
    between.rc6("10001001001110101101");
    between.space(20000);
    decode(between);
    TEST_ASSERT_EQUAL_UINT(2, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(0).kind);
    TEST_ASSERT_EQUAL_HEX8(IrFragment, result.event(1).kind);
    TEST_ASSERT_BITS_HIGH(Framing, result.event(1).flags);
    TEST_ASSERT_BITS_LOW(DecodeEvent::Cut, result.event(1).flags);
}

// A leader counts after an idle line (more than 3.5 units): a burst 1 ms before it makes it a stray one.
void test_rc6_needs_idle_before_it() {
    Line line;
    line.space(20000);
    line.burst(500);
    line.space(1000);
    line.rc6(Rc6Frame);
    line.space(20000);
    decode(line);
    for (unsigned i = 0; i < result.count(); ++i) TEST_ASSERT_NOT_EQUAL(IrRc6Frame, result.event(i).kind);
}

// NEC bits without their leader, NEC frames and RC-5 frames are never an RC-6 frame, and RC-6 frames are
// never an NEC or RC-5 one, at 1 MS/s and at 10 kS/s.
void test_rc6_rc5_and_nec_are_not_each_other() {
    for (const uint32_t us : {1u, 100u}) {
        for (unsigned skip = 0; skip < 32; ++skip)
            for (const uint32_t word : {0x00000000u, 0xFFFFFFFFu, 0xBA45FF00u, 0x5555AAAAu, 0x936DA857u}) {
                Line line;
                line.space(20000);
                if (!skip) line.leader();
                for (unsigned i = skip; i < 32; ++i) line.bit((word >> i) & 1);
                line.burst();
                line.space(20000);
                decode(line.every(us, 0));
                for (unsigned i = 0; i < result.count(); ++i) TEST_ASSERT_NOT_EQUAL(IrRc6Frame, result.event(i).kind);
            }
        for (unsigned value = 0; value < 4096; value += 37) {
            char rc5[15] = "11";
            for (unsigned i = 0; i < 12; ++i) rc5[2 + i] = (value >> (11 - i) & 1u) ? '1' : '0';
            Line line;
            line.space(20000);
            line.rc5(rc5);
            line.space(20000);
            const Line sampled = line.every(us, 0);
            const auto &e = only(sampled);
            TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, e.kind);
        }
        for (unsigned value = 0; value < 65536; value += 997) {
            char rc6[22] = "10000";
            for (unsigned i = 0; i < 16; ++i) rc6[5 + i] = (value >> (15 - i) & 1u) ? '1' : '0';
            rc6[4] = (value & 4u) ? '1' : '0';
            Line line;
            line.space(20000);
            line.rc6(rc6);
            line.space(20000);
            const Line sampled = line.every(us, 0);
            const auto &e = only(sampled);
            TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, e.kind);
            TEST_ASSERT_EQUAL_HEX16(value, IrDecoder::address(e) << 8 | IrDecoder::command(e));
        }
    }
}

void test_rc6_with_nec_and_rc5_in_one_record() {
    Line line;
    line.space(20000);
    line.frame({0x00, 0xFF, 0x45, 0xBA});
    line.space(40000);
    line.rc6(Rc6Frame);
    line.space(40000);
    line.rc5(TiRc5);
    line.space(40000);
    line.repeat();
    line.space(40000);
    line.rc6(Rc6Mode6);
    line.space(20000);
    decode(line);
    TEST_ASSERT_EQUAL_UINT(5, result.count());
    TEST_ASSERT_EQUAL_HEX8(IrNecFrame, result.event(0).kind);
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(1).kind);
    TEST_ASSERT_EQUAL_HEX8(IrRc5Frame, result.event(2).kind);
    TEST_ASSERT_EQUAL_HEX8(IrNecRepeat, result.event(3).kind);
    TEST_ASSERT_EQUAL_HEX8(IrRc6Frame, result.event(4).kind);
    for (unsigned i = 0; i < 4; ++i) TEST_ASSERT_BITS_LOW(Problems, result.event(i).flags);
    Settings settings;
    settings.protocol = Protocol::Ir;
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    TableText::Line text;
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 0, text));
    TEST_ASSERT_NOT_NULL(std::strstr(text, "IR RC-6 frame"));
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("RC-6 addr 27 cmd 5A  IR CH1", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 1, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("toggle 1  mode 0", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 4, settings, 5, text));
    TEST_ASSERT_EQUAL_STRING("RC-6 mode 6, 32 bits  IR CH1", text);
    TEST_ASSERT_TRUE(TableText::detail(result, 4, settings, 6, text));
    TEST_ASSERT_EQUAL_STRING("toggle 0  mode 6", text);
    char label[16];
    TableText::label(result, 1, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("27:5A", label);
    TableText::label(result, 4, label, sizeof label);
    TEST_ASSERT_EQUAL_STRING("M6", label); // Not mode 0: the mode.
    TableText::row(result, 1, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, " 27   27 5A"));
    TableText::row(result, 4, TableText::unit(result), false, text);
    TEST_ASSERT_NOT_NULL(std::strstr(text, " --   M6 80 0F 04 0C"));

    RecordKey key;
    key.valid = true;
    DecodeEvent first = result.event(1), second = result.event(4);
    uint8_t bytes[6];
    std::memcpy(bytes, result.pool(first.payload), 2);
    std::memcpy(bytes + 2, result.pool(second.payload), 4);
    result.reset(key, 0, Protocol::Ir); // The two RC-6 frames under a valid record key.
    result.samplesPerSecond = Rational{1000000, 1};
    result.status = DecodeStatus::Done;
    result.samples = result.processed = line.points();
    first.payload = result.reserve(2);
    std::memcpy(result.pool(first.payload), bytes, 2);
    TEST_ASSERT_TRUE(result.append(first));
    second.payload = result.reserve(4);
    std::memcpy(result.pool(second.payload), bytes + 2, 4);
    TEST_ASSERT_TRUE(result.append(second));
    exporting::DecodeCsvStream stream;
    exporting::CsvContext context;
    context.lines[0].role = "IR";
    context.lineCount = 1;
    TEST_ASSERT_TRUE(stream.begin(result, context));
    std::string csv;
    uint8_t chunk[64];
    for (size_t n; (n = stream.read(chunk, sizeof chunk)) != 0;) csv.append(reinterpret_cast<const char *>(chunk), n);
    TEST_ASSERT_TRUE(stream.done());
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), "ir_rc6_frame"));
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), ",0000,27,8,,,8,2,27 5A,"));       // Mode 0: the address and its eight bits.
    TEST_ASSERT_NOT_NULL(std::strstr(csv.c_str(), ",NOTE,8000,,,,,8,4,80 0F 04 0C,")); // Mode 6: no ID, the data alone.
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_ti_example_frame);
    RUN_TEST(test_vishay_example_bits);
    RUN_TEST(test_frame_then_repeat_frames);
    RUN_TEST(test_inverse_checks);
    RUN_TEST(test_bit_distance);
    RUN_TEST(test_burst_and_leader_windows);
    RUN_TEST(test_raw_carrier_is_one_fragment);
    RUN_TEST(test_record_edges);
    RUN_TEST(test_sample_rate_limits);
    RUN_TEST(test_table_and_csv_texts);
    RUN_TEST(test_rc5_ti_example_frame);
    RUN_TEST(test_rc5_bits_and_last_bit_one);
    RUN_TEST(test_rc5_timing_windows);
    RUN_TEST(test_rc5_two_half_bit_window);
    RUN_TEST(test_leaderless_nec_is_no_rc5_frame);
    RUN_TEST(test_rc5_broken_frames_are_fragments);
    RUN_TEST(test_rc5_needs_idle_before_it);
    RUN_TEST(test_rc5_and_nec_in_one_record);
    RUN_TEST(test_rc6_frame_from_irp_durations);
    RUN_TEST(test_rc6_toggle_and_last_bit);
    RUN_TEST(test_rc6_unit_windows);
    RUN_TEST(test_rc6_leader_and_shortest_interval);
    RUN_TEST(test_rc6_idle_after_a_frame);
    RUN_TEST(test_rc6_at_low_sample_rates);
    RUN_TEST(test_rc6_other_modes);
    RUN_TEST(test_rc6_broken_frames_are_fragments);
    RUN_TEST(test_rc6_needs_idle_before_it);
    RUN_TEST(test_rc6_rc5_and_nec_are_not_each_other);
    RUN_TEST(test_rc6_with_nec_and_rc5_in_one_record);
    return UNITY_END();
}
