// =============================================================================
//  test_es_splitter.cpp
// =============================================================================
#include <mpegmech/es_splitter.hpp>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <system_error>


using namespace mpegmech;

namespace {

/// 极简的测试断言（mpegmech 还没有测试框架，先内联一个）。
#define EXPECT(cond, msg)                                                      \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::printf("  [FAIL] %s (line %d)\n", (msg), __LINE__);           \
            ++g_fail;                                                          \
        }                                                                      \
    } while (0)

int g_fail = 0;

/// 把文件读成字节。
std::vector<std::uint8_t> read_file(const char* path)
{
    std::vector<std::uint8_t> out;
    std::FILE* f = std::fopen(path, "rb");
    if (!f) { return out; }
    std::uint8_t buf[64 * 1024];
    std::size_t n = 0;
    while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) {
        out.insert(out.end(), buf, buf + n);
    }
    std::fclose(f);
    return out;
}

/// 统计一个 AnnexB 缓冲里的帧数（用同样的切帧器）。
std::size_t count_frames(const std::vector<std::uint8_t>& raw, Codec codec,
                         std::size_t chunk /* 0 = 一次喂完 */)
{
    EsSplitter::Config cfg;
    cfg.codec = codec;
    std::error_code ec;
    auto sp = EsSplitter::create(cfg, ec);
    if (!sp) { return 0; }

    std::size_t frames = 0;
    auto cb = [&frames](span<const std::uint8_t>) { ++frames; };

    if (chunk == 0) {
        sp->feed(span<const std::uint8_t>(raw.data(), raw.size()), cb);
    } else {
        for (std::size_t off = 0; off < raw.size(); off += chunk) {
            const std::size_t n = std::min(chunk, raw.size() - off);
            sp->feed(span<const std::uint8_t>(raw.data() + off, n), cb);
        }
    }
    sp->flush(cb);
    return frames;
}

} // namespace

// -----------------------------------------------------------------------------
// 1. 带 AUD 的 H264：切出来的帧数应该等于 AUD 的个数
// -----------------------------------------------------------------------------
void test_h264_aud_frame_count()
{
    const auto raw = read_file("/tmp/test_h264_aud.h264");
    if (raw.empty()) {
        std::printf("  (跳过：没有 /tmp/test_h264_aud.h264)\n");
        return;
    }

    // 数 AUD（NAL type 9）
    std::size_t aud_count = 0;
    for (std::size_t i = 0; i + 4 < raw.size(); ++i) {
        if (raw[i] == 0 && raw[i+1] == 0 && raw[i+2] == 1) {
            const std::uint8_t t = raw[i+3] & 0x1F;
            if (t == 9) { ++aud_count; }
        }
    }

    const std::size_t frames = count_frames(raw, Codec::h264, 0);
    std::printf("  H264(带AUD): AUD %zu 个，切出 %zu 帧\n", aud_count, frames);
    EXPECT(frames == aud_count, "帧数应等于 AUD 个数");
}

// -----------------------------------------------------------------------------
// 2. 分块喂 → 帧数必须一致（验证跨块起始码）
// -----------------------------------------------------------------------------
void test_chunked_equals_whole()
{
    const auto raw = read_file("/tmp/test_h264_aud.h264");
    if (raw.empty()) { return; }

    const std::size_t whole = count_frames(raw, Codec::h264, 0);
    const std::size_t c1    = count_frames(raw, Codec::h264, 1);
    const std::size_t c7    = count_frames(raw, Codec::h264, 7);
    const std::size_t c100  = count_frames(raw, Codec::h264, 100);

    std::printf("  一次喂完 %zu；按 1 字节 %zu；按 7 字节 %zu；按 100 字节 %zu\n",
                whole, c1, c7, c100);
    EXPECT(c1 == whole,   "1 字节切分应与整体一致");
    EXPECT(c7 == whole,   "7 字节切分应与整体一致");
    EXPECT(c100 == whole, "100 字节切分应与整体一致");
}

// -----------------------------------------------------------------------------
// 3. 非开头输入：前面的残片应该被丢弃并计数
// -----------------------------------------------------------------------------
void test_leading_partial_dropped()
{
    const auto raw = read_file("/tmp/test_h264_aud.h264");
    if (raw.empty()) { return; }

    EsSplitter::Config cfg;
    cfg.codec = Codec::h264;
    std::error_code ec;
    auto sp = EsSplitter::create(cfg, ec);

    std::size_t frames = 0;
    auto cb = [&frames](span<const std::uint8_t>) { ++frames; };

    // 从第 100 字节开始喂（大概率在帧中间）
    sp->feed(span<const std::uint8_t>(raw.data() + 100, raw.size() - 100), cb);
    sp->flush(cb);

    std::printf("  从 offset=100 开始：%zu 帧，丢弃残片 %zu 字节\n",
                frames, static_cast<std::size_t>(sp->stats().dropped_leading_bytes));
    EXPECT(frames > 0, "应该切出帧");
    EXPECT(sp->stats().dropped_leading_bytes > 0, "应该记录丢弃的残片");

    // 注意：这里**不能**断言"帧数 = AUD 数"。
    //
    // offset=100 之后第一个能当帧开头的 NAL 是一个 IDR（没有 AUD 标记），
    // 于是第一帧是"无 AUD 的 IDR 帧"，后面 74 个 AUD 各是一帧 —— 共 75。
    //
    // 这不算 bug：IDR 本身就是完整一帧，只是缺了 AUD 这个"分隔符"。真实
    // 设备送的裸流也经常这样（第一个 IDR 前面没有 AUD）。
    // 期望值从素材推导（整体切帧数 = 起始残片之后的完整帧数）：
    // 以前硬编码 75，换一份帧数不同的素材就必然假失败。
    const std::size_t expected = count_frames(raw, Codec::h264, 0);
    EXPECT(frames == expected, "起始残片之后的帧数应与整体一致");
}

// -----------------------------------------------------------------------------
// 4. H265
// -----------------------------------------------------------------------------
void test_h265()
{
    const auto raw = read_file("/tmp/test_nob.h265");
    if (raw.empty()) {
        std::printf("  (跳过：没有 /tmp/test_nob.h265)\n");
        return;
    }
    const std::size_t frames = count_frames(raw, Codec::h265, 0);
    std::printf("  H265: 切出 %zu 帧\n", frames);
    EXPECT(frames > 0, "H265 应该切出帧");
}

// -----------------------------------------------------------------------------
// 5. 参数校验
// -----------------------------------------------------------------------------
void test_invalid_config()
{
    std::error_code ec;
    EsSplitter::Config cfg;
    cfg.codec = Codec::h264;
    cfg.max_frame_bytes = 0;
    EXPECT(EsSplitter::create(cfg, ec) == nullptr, "max_frame_bytes=0 应被拒");

    cfg.max_frame_bytes = 1024;
    cfg.codec = Codec::aac;
    EXPECT(EsSplitter::create(cfg, ec) == nullptr, "非 H26x 应被拒");
}

// -----------------------------------------------------------------------------
// 6. C1 回归：H.265 NAL 头跨 feed 边界（自包含，不依赖素材）
// -----------------------------------------------------------------------------
namespace {

/// 按指定切点喂入，收集每帧字节。cuts 为空 = 一次喂完。
std::vector<std::vector<std::uint8_t>> collect_frames(
    const std::vector<std::uint8_t>& raw, Codec codec,
    const std::vector<std::size_t>& cuts)
{
    EsSplitter::Config cfg;
    cfg.codec = codec;
    std::error_code ec;
    auto sp = EsSplitter::create(cfg, ec);
    std::vector<std::vector<std::uint8_t>> frames;
    if (!sp) { return frames; }
    auto cb = [&frames](span<const std::uint8_t> f) {
        frames.emplace_back(f.begin(), f.end());
    };
    if (cuts.empty()) {
        sp->feed(span<const std::uint8_t>(raw.data(), raw.size()), cb);
    } else {
        std::size_t prev = 0;
        for (std::size_t c : cuts) {
            if (c > prev && c <= raw.size()) {
                sp->feed(span<const std::uint8_t>(raw.data() + prev, c - prev), cb);
                prev = c;
            }
        }
        if (prev < raw.size()) {
            sp->feed(span<const std::uint8_t>(raw.data() + prev, raw.size() - prev), cb);
        }
    }
    sp->flush(cb);
    return frames;
}

/// 构造无 AUD 的 H.265 小流：3 帧，第 2 帧含 2 个 slice。
/// NAL 头 2 字节：type=19（IDR_W_RADL）→ byte0=0x26、byte1=0x01；
/// payload 首 bit = first_slice_segment_in_pic_flag。
std::vector<std::uint8_t> make_h265_stream()
{
    std::vector<std::uint8_t> s;
    auto nal = [&s](std::uint8_t first_flag, std::uint8_t fill) {
        s.insert(s.end(), {0x00, 0x00, 0x00, 0x01, 0x26, 0x01});
        s.push_back(first_flag);
        s.insert(s.end(), 4, fill);
    };
    nal(0x80, 0x11);   // 帧 1：第一片
    nal(0x80, 0x22);   // 帧 2：第一片
    nal(0x00, 0x33);   // 帧 2：后续片（vcl_more，不得切出新帧）
    nal(0x80, 0x44);   // 帧 3：第一片
    return s;
}

} // namespace

void test_h265_split_invariance_selfcontained()
{
    const auto raw = make_h265_stream();
    const auto base = collect_frames(raw, Codec::h265, {});
    EXPECT(base.size() == 3, "H265 应切出 3 帧（第 2 帧含 2 片）");

    // 固定块长（1 字节会逐字节走过所有边界）
    for (std::size_t chunk : {std::size_t(1), std::size_t(3), std::size_t(4),
                              std::size_t(5), std::size_t(7)}) {
        std::vector<std::size_t> cuts;
        for (std::size_t off = chunk; off < raw.size(); off += chunk) {
            cuts.push_back(off);
        }
        const auto got = collect_frames(raw, Codec::h265, cuts);
        EXPECT(got == base, "H265 固定块长应与整块一致");
    }
    // 穷举单切点：覆盖 C1 的"起始码后恰好 1 字节"边界（曾下溢越界读）
    for (std::size_t cut = 1; cut < raw.size(); ++cut) {
        const auto got = collect_frames(raw, Codec::h265, {cut});
        EXPECT(got == base, "H265 任意单切点应与整块一致（C1）");
    }
}

// -----------------------------------------------------------------------------
// 7. m8：flush 不得把未同步的垃圾当帧吐出
// -----------------------------------------------------------------------------
void test_flush_garbage_not_emitted()
{
    EsSplitter::Config cfg;
    cfg.codec = Codec::h264;
    std::error_code ec;
    auto sp = EsSplitter::create(cfg, ec);
    EXPECT(sp != nullptr, "创建");
    if (!sp) { return; }
    std::size_t frames = 0;
    auto cb = [&frames](span<const std::uint8_t>) { ++frames; };
    const std::vector<std::uint8_t> junk(100, 0x5A);   // 没有任何起始码
    sp->feed(span<const std::uint8_t>(junk.data(), junk.size()), cb);
    sp->flush(cb);
    EXPECT(frames == 0, "无起始码的垃圾不得在 flush 时当帧吐出");
    EXPECT(sp->stats().dropped_leading_bytes == 100, "垃圾应计入丢弃残片");
}

// -----------------------------------------------------------------------------
// 8. drop_leading_partial=false：残片要当帧开头交出去（头文件契约）
// -----------------------------------------------------------------------------
void test_leading_partial_kept_when_configured()
{
    EsSplitter::Config cfg;
    cfg.codec = Codec::h264;
    cfg.drop_leading_partial = false;
    std::error_code ec;
    auto sp = EsSplitter::create(cfg, ec);
    EXPECT(sp != nullptr, "创建");
    if (!sp) { return; }
    std::vector<std::vector<std::uint8_t>> frames;
    auto cb = [&frames](span<const std::uint8_t> f) {
        frames.emplace_back(f.begin(), f.end());
    };
    // 3 字节残片 + 一个完整 H.264 IDR 帧（first_mb=0 → payload 首字节 0x80）
    const std::vector<std::uint8_t> raw = {0xAA, 0xBB, 0xCC,
                                           0x00, 0x00, 0x00, 0x01, 0x65, 0x80, 0x11, 0x22};
    sp->feed(span<const std::uint8_t>(raw.data(), raw.size()), cb);
    sp->flush(cb);
    EXPECT(frames.size() == 1, "应切出 1 帧");
    if (frames.size() == 1) {
        EXPECT(frames[0] == raw,
               "drop_leading_partial=false 时残片应包含在帧开头（曾丢弃）");
    }
}

int main()
{
    std::printf("=== EsSplitter 测试 ===\n");

    test_h264_aud_frame_count();
    test_chunked_equals_whole();
    test_leading_partial_dropped();
    test_h265();
    test_invalid_config();
    test_h265_split_invariance_selfcontained();
    test_flush_garbage_not_emitted();
    test_leading_partial_kept_when_configured();

    std::printf("\n%s（%d 个失败）\n", g_fail == 0 ? "PASS" : "FAIL", g_fail);
    return g_fail == 0 ? 0 : 1;
}
