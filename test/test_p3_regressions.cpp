// =============================================================================
//  test_p3_regressions.cpp —— 第三批 P2 修复的回归用例（全部自包含）
//
//  覆盖：
//    T7  TS 解封装校验 PAT/PMT CRC；PS 解封装校验 PSM CRC
//    T8  max_buffered_bytes == 0 表示"不限制"
//    T9  PS 取消按 stream_id 猜 codec（缺 PSM 时返回 unknown）
//    T10 TS 包长常量去重（两个内部头可同时包含）
//    T11 PS 自动 stream_id 超范围时返回 capacity_exceeded
// =============================================================================
#include <mpegmech/demuxer.hpp>
#include <mpegmech/muxer.hpp>

#include "ps_muxer.hpp"
#include "ts_demuxer.hpp"
#include "ts_muxer.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <system_error>
#include <vector>

using namespace mpegmech;

namespace {

int g_fail = 0;
#define EXPECT(c, m) do { if (!(c)) { std::printf("  [FAIL] %s (line %d)\n", (m), __LINE__); ++g_fail; } } while (0)

const std::uint8_t kFrame264[] = {0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21};

std::uint32_t crc32_mpeg2_local(const std::uint8_t* data, std::size_t len)
{
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<std::uint32_t>(data[i]) << 24;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80000000u) ? ((crc << 1) ^ 0x04C11DB7u) : (crc << 1);
        }
    }
    return crc;
}

void append_crc(std::vector<std::uint8_t>& sec)
{
    const std::uint32_t c = crc32_mpeg2_local(sec.data(), sec.size());
    sec.push_back(static_cast<std::uint8_t>(c >> 24));
    sec.push_back(static_cast<std::uint8_t>((c >> 16) & 0xFF));
    sec.push_back(static_cast<std::uint8_t>((c >> 8) & 0xFF));
    sec.push_back(static_cast<std::uint8_t>(c & 0xFF));
}

void append_packet(std::vector<std::uint8_t>& out, std::uint16_t pid, bool pusi,
                   std::uint8_t cc, const std::uint8_t* payload, std::size_t n)
{
    out.push_back(0x47);
    out.push_back(static_cast<std::uint8_t>((pusi ? 0x40 : 0x00) | ((pid >> 8) & 0x1F)));
    out.push_back(static_cast<std::uint8_t>(pid & 0xFF));
    out.push_back(static_cast<std::uint8_t>(0x10 | (cc & 0x0F)));
    if (n != 0) { out.insert(out.end(), payload, payload + n); }
    out.insert(out.end(), 184 - n, 0xFF);
}

void put_timestamp(std::vector<std::uint8_t>& v, std::uint8_t prefix, std::int64_t ts)
{
    const std::uint64_t t = static_cast<std::uint64_t>(ts) & 0x1FFFFFFFFull;
    v.push_back(static_cast<std::uint8_t>((prefix << 4) | ((t >> 29) & 0x0E) | 0x01));
    v.push_back(static_cast<std::uint8_t>((t >> 22) & 0xFF));
    v.push_back(static_cast<std::uint8_t>(((t >> 14) & 0xFE) | 0x01));
    v.push_back(static_cast<std::uint8_t>((t >> 7) & 0xFF));
    v.push_back(static_cast<std::uint8_t>(((t << 1) & 0xFE) | 0x01));
}

// 构造一段 PS：PackHeader + PSM（可选损坏 CRC / 可选缺失）+ 一个 PES 帧
std::vector<std::uint8_t> make_ps(bool with_psm, bool corrupt_psm_crc, bool complete)
{
    std::vector<std::uint8_t> buf;
    detail::build_pack_header(buf, 0, 80000);
    if (with_psm) {
        std::vector<std::uint8_t> psm;
        detail::build_psm(psm, {{0x90, 0xC0}}, 0);   // G.711A
        if (corrupt_psm_crc) { psm.back() ^= 0xFF; }
        buf.insert(buf.end(), psm.begin(), psm.end());
    }
    const std::uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    detail::build_pes_header(buf, 0xC0, 90000, 90000, sizeof payload,
                             /*explicit_len=*/complete);
    buf.insert(buf.end(), payload, payload + sizeof payload);
    return buf;
}

/// 跑 PS 解封装，返回第一帧的 codec / 错误码。
struct PsResult {
    std::error_code ec;
    int             frames = 0;
    Codec           codec  = Codec::unknown;
};

PsResult demux_ps(const std::vector<std::uint8_t>& buf, DemuxerConfig cfg)
{
    PsResult r;
    cfg.container = Container::ps;
    auto d = Demuxer::create(cfg, [&r](const FrameInfo& fi, span<const std::uint8_t>) {
        ++r.frames;
        r.codec = fi.codec;
    }, nullptr, r.ec);
    if (!d) { return r; }
    r.ec = d->feed(span<const std::uint8_t>(buf.data(), buf.size()));
    if (!r.ec) { d->flush(); }
    return r;
}

// ---------------------------------------------------------------------------
// T7-a：坏 CRC 的 PAT 必须被拒绝（不能注册任何流）
// ---------------------------------------------------------------------------
void test_pat_bad_crc_rejected()
{
    std::vector<std::uint8_t> pat_sec = {0x00, 0xB0, 0x0D, 0x00, 0x01, 0xC1,
                                         0x00, 0x00, 0x00, 0x01, 0xF0, 0x00};
    append_crc(pat_sec);
    pat_sec.back() ^= 0xFF;   // 故意破坏 CRC

    std::vector<std::uint8_t> pat_payload(1, 0x00);
    pat_payload.insert(pat_payload.end(), pat_sec.begin(), pat_sec.end());

    std::vector<std::uint8_t> pmt_sec = {0x02, 0xB0, 0x12, 0x00, 0x01, 0xC1,
                                         0x00, 0x00, 0xE1, 0x00, 0xF0, 0x00,
                                         0x1B, 0xE1, 0x00, 0xF0, 0x00};
    append_crc(pmt_sec);
    std::vector<std::uint8_t> pmt_payload(1, 0x00);
    pmt_payload.insert(pmt_payload.end(), pmt_sec.begin(), pmt_sec.end());

    std::vector<std::uint8_t> ts;
    append_packet(ts, 0x0000, true, 0, pat_payload.data(), pat_payload.size());
    append_packet(ts, 0x1000, true, 0, pmt_payload.data(), pmt_payload.size());
    append_packet(ts, 0x1FFF, false, 0, nullptr, 0);

    detail::TsDemuxer demux;
    std::vector<detail::TsDemuxer::Frame> frames;
    demux.feed(ts.data(), ts.size(), frames);
    EXPECT(demux.streams().empty(), "坏 CRC 的 PAT 不应注册任何节目/流");
    EXPECT(demux.bad_packets() >= 1, "坏 CRC 应计入 bad_packets");
}

// ---------------------------------------------------------------------------
// T7-b：坏 CRC 的 PMT 必须被拒绝
// ---------------------------------------------------------------------------
void test_pmt_bad_crc_rejected()
{
    std::vector<std::uint8_t> pat_sec = {0x00, 0xB0, 0x0D, 0x00, 0x01, 0xC1,
                                         0x00, 0x00, 0x00, 0x01, 0xF0, 0x00};
    append_crc(pat_sec);
    std::vector<std::uint8_t> pat_payload(1, 0x00);
    pat_payload.insert(pat_payload.end(), pat_sec.begin(), pat_sec.end());

    std::vector<std::uint8_t> pmt_sec = {0x02, 0xB0, 0x12, 0x00, 0x01, 0xC1,
                                         0x00, 0x00, 0xE1, 0x00, 0xF0, 0x00,
                                         0x1B, 0xE1, 0x00, 0xF0, 0x00};
    append_crc(pmt_sec);
    pmt_sec.back() ^= 0xFF;

    std::vector<std::uint8_t> pmt_payload(1, 0x00);
    pmt_payload.insert(pmt_payload.end(), pmt_sec.begin(), pmt_sec.end());

    std::vector<std::uint8_t> ts;
    append_packet(ts, 0x0000, true, 0, pat_payload.data(), pat_payload.size());
    append_packet(ts, 0x1000, true, 0, pmt_payload.data(), pmt_payload.size());
    append_packet(ts, 0x1FFF, false, 0, nullptr, 0);

    detail::TsDemuxer demux;
    std::vector<detail::TsDemuxer::Frame> frames;
    demux.feed(ts.data(), ts.size(), frames);
    EXPECT(demux.streams().empty(), "坏 CRC 的 PMT 不应注册任何 ES");
}

// ---------------------------------------------------------------------------
// T7-c：坏 CRC 的 PSM 必须被拒绝（PS 路径）
// ---------------------------------------------------------------------------
void test_psm_bad_crc_rejected()
{
    const auto r = demux_ps(make_ps(/*with_psm=*/true, /*corrupt=*/true, true),
                            DemuxerConfig{});
    EXPECT(r.ec.value() == 0, "feed 不应报错");
    EXPECT(r.frames == 1, "应解出 1 帧");
    EXPECT(r.codec == Codec::unknown,
           "坏 CRC 的 PSM 应被忽略（当初会按 PSM 认成 G.711A）");
}

// ---------------------------------------------------------------------------
// T7-d：合法 PSM 仍能被识别（防止 CRC 校验误杀）
// ---------------------------------------------------------------------------
void test_psm_good_crc_accepted()
{
    const auto r = demux_ps(make_ps(/*with_psm=*/true, /*corrupt=*/false, true),
                            DemuxerConfig{});
    EXPECT(r.frames == 1, "应解出 1 帧");
    EXPECT(r.codec == Codec::g711a, "合法 PSM 应把流识别成 G.711A");
}

// ---------------------------------------------------------------------------
// T12：SystemHeader 位布局（48 位固定头 + 24 位/流）
// ---------------------------------------------------------------------------
void test_system_header_layout()
{
    std::vector<std::uint8_t> sh;
    detail::build_system_header(sh, 80000, {{0xE0, 32 * 1024}, {0xC0, 32 * 1024}});

    std::size_t i = 0;
    for (; i + 4 <= sh.size(); ++i) {
        if (sh[i] == 0 && sh[i + 1] == 0 && sh[i + 2] == 1 && sh[i + 3] == 0xBB) {
            break;
        }
    }
    EXPECT(i + 4 <= sh.size(), "应能找到 SystemHeader 起始码");
    if (i + 4 > sh.size()) { return; }

    const std::size_t body = i + 4;
    const std::size_t len = (static_cast<std::size_t>(sh[body]) << 8) | sh[body + 1];
    EXPECT(body + 2 + len == sh.size(), "header_length 应等于其后的字节数");

    struct BitReader {
        const std::uint8_t* p;
        std::size_t         nbits;
        std::size_t         pos = 0;
        bool get(std::uint32_t& out, int n)
        {
            out = 0;
            for (int k = 0; k < n; ++k) {
                if (pos >= nbits) { return false; }
                out = (out << 1) | ((p[pos >> 3] >> (7 - (pos & 7))) & 1u);
                ++pos;
            }
            return true;
        }
    } br{sh.data() + body + 2, len * 8};

    std::uint32_t marker = 0, rate = 0, marker2 = 0, audio = 0, fixed = 0,
                  csps = 0, video = 0, restr = 0, reserved = 0;
    EXPECT(br.get(marker, 1) && marker == 1, "marker_bit");
    EXPECT(br.get(rate, 22) && rate == 80000, "rate_bound");
    EXPECT(br.get(marker2, 1) && marker2 == 1, "第二个 marker_bit");
    EXPECT(br.get(audio, 6) && audio == 1, "audio_bound == 1");
    EXPECT(br.get(fixed, 1) && fixed == 1, "fixed_flag");
    EXPECT(br.get(csps, 1) && csps == 0, "CSPS_flag");
    // ★ CSPS_flag 之后还有 3 位（旧实现漏了，本用例曾按错误的 45 位布局
    //   断言"通过"，把 bug 固化成了回归基准 —— 现按 ISO 13818-1 的 48 位修正）。
    std::uint32_t alock = 0, vlock = 0, marker3 = 0;
    EXPECT(br.get(alock, 1) && alock == 1, "system_audio_lock_flag");
    EXPECT(br.get(vlock, 1) && vlock == 1, "system_video_lock_flag");
    EXPECT(br.get(marker3, 1) && marker3 == 1, "第三个 marker_bit");
    EXPECT(br.get(video, 5) && video == 1, "video_bound == 1");
    EXPECT(br.get(restr, 1) && restr == 1, "packet_rate_restriction_flag");
    EXPECT(br.get(reserved, 7) && reserved == 0x7F, "reserved_bits 全 1");

    const std::uint32_t expect_ids[2] = {0xE0, 0xC0};
    for (int k = 0; k < 2; ++k) {
        std::uint32_t sid = 0, rsrv = 0, scale = 0, bound = 0;
        EXPECT(br.get(sid, 8) && sid == expect_ids[k], "流条目 stream_id");
        EXPECT(br.get(rsrv, 2) && rsrv == 3, "流条目 '11'");
        EXPECT(br.get(scale, 1) && scale == 1, "P-STD_buffer_bound_scale");
        EXPECT(br.get(bound, 13) && bound == 32, "P-STD_buffer_size_bound");
    }
}

// ---------------------------------------------------------------------------
// T9：缺 PSM 时不再按 stream_id 猜 codec
// ---------------------------------------------------------------------------
void test_codec_fallback_unknown()
{
    const auto r = demux_ps(make_ps(/*with_psm=*/false, false, true), DemuxerConfig{});
    EXPECT(r.frames == 1, "应解出 1 帧");
    EXPECT(r.codec == Codec::unknown,
           "缺 PSM 时 codec 应为 unknown（曾把 0xE0 猜成 H.264、0xC0 猜成 AAC）");
}

// ---------------------------------------------------------------------------
// T8：max_buffered_bytes == 0 表示不限制
// ---------------------------------------------------------------------------
void test_max_buffered_zero_means_unlimited()
{
    std::vector<std::uint8_t> buf;
    detail::build_pack_header(buf, 0, 80000);
    // 不定长 PES：5 MiB 数据但没有下一个起始码 → 会一直留在内部缓冲
    buf.push_back(0x00); buf.push_back(0x00); buf.push_back(0x01); buf.push_back(0xE0);
    buf.push_back(0x00); buf.push_back(0x00);
    buf.push_back(0x80); buf.push_back(0x80);
    buf.push_back(0x05);
    put_timestamp(buf, 0x02, 90000);
    buf.resize(buf.size() + 5u * 1024u * 1024u, 0xAB);

    DemuxerConfig cfg;
    cfg.container          = Container::ps;
    cfg.max_buffered_bytes = 0;   // 不限制
    std::error_code ec;
    auto d = Demuxer::create(cfg, [](const FrameInfo&, span<const std::uint8_t>) {},
                             nullptr, ec);
    if (!d) { EXPECT(false, "Demuxer 创建"); return; }
    const auto fe = d->feed(span<const std::uint8_t>(buf.data(), buf.size()));
    EXPECT(!fe, "max_buffered_bytes=0 时不应触发 buffer_overflow");
    EXPECT(d->buffered() >= 5u * 1024u * 1024u, "不限制时数据应留在内部缓冲");
    d->reset();
}

// ---------------------------------------------------------------------------
// T14：psi_period_ms 按 PTS 差重发（不再假设 40ms/帧）
// ---------------------------------------------------------------------------
int count_ts_pid(const std::vector<std::uint8_t>& ts, std::uint16_t pid)
{
    int n = 0;
    for (std::size_t i = 0; i + 188 <= ts.size(); i += 188) {
        if (ts[i] != 0x47) { continue; }
        const std::uint16_t p = static_cast<std::uint16_t>(((ts[i + 1] & 0x1F) << 8) | ts[i + 2]);
        if (p == pid) { ++n; }
    }
    return n;
}

void test_psi_period_time_based()
{
    MuxerConfig mc;
    mc.container     = Container::ts;
    mc.psi_period_ms = 500;
    std::vector<std::uint8_t> out;
    std::error_code ec;
    auto mx = Muxer::create(mc, [&out](span<const std::uint8_t> d) {
        out.insert(out.end(), d.begin(), d.end());
    }, ec);
    if (!mx) { EXPECT(false, "TS 复用器创建"); return; }
    StreamConfig s;
    s.codec = Codec::h264;
    auto sid = mx->addStream(s, ec);
    if (!sid) { EXPECT(false, "addStream"); return; }

    const std::int64_t step = 18000;   // 200ms/帧（5fps），故意不是 40ms
    const int frames = 30;
    for (int i = 0; i < frames; ++i) {
        mx->write(*sid, FrameFlag::none, step * i, step * i,
                  span<const std::uint8_t>(kFrame264, sizeof kFrame264));
    }
    mx->flush();

    // 期望重发次数按 PTS 差独立推导
    int expected = 1;
    std::int64_t last = 0;
    for (int i = 1; i < frames; ++i) {
        if (step * i - last >= 500 * 90) {
            ++expected;
            last = step * i;
        }
    }
    EXPECT(expected == 10, "推导出的期望重发次数应为 10");
    EXPECT(count_ts_pid(out, 0x0000) == expected,
           "PAT 应按 PTS 差重发（旧实现假设 40ms/帧，会少发到 3 次）");
}

// ---------------------------------------------------------------------------
// T11：PS 自动 stream_id 用尽（视频 0xE0..0xEF / 音频 0xC0..0xDF）
// ---------------------------------------------------------------------------
void test_ps_streamid_exhausted()
{
    MuxerConfig mc;
    mc.container = Container::ps;
    std::error_code ec;
    auto mx = Muxer::create(mc, [](span<const std::uint8_t>) {}, ec);
    if (!mx) { EXPECT(false, "PS 复用器创建"); return; }

    StreamConfig video;
    video.codec = Codec::h264;
    for (int i = 0; i < 16; ++i) {
        EXPECT(mx->addStream(video, ec).has_value(), "PS 前 16 条视频流应成功");
    }
    const auto id = mx->addStream(video, ec);
    EXPECT(!id.has_value(), "第 17 条视频流应失败（stream_id 区间用尽）");
    EXPECT(ec == MpegErrc::capacity_exceeded, "应返回 capacity_exceeded");
}

// ---------------------------------------------------------------------------
// T15：PackHeader 位级布局（SCR / SCR_extension / mux_rate）
//      旧实现 mux_rate 首字节错位（声明值约减半）、SCR_extension=384 超范围。
// ---------------------------------------------------------------------------
void test_pack_header_layout()
{
    const std::int64_t  scr  = 0x123456789;   // 33 bit
    const std::uint32_t rate = 4000000;       // 22 bit（0x3D0900）
    std::vector<std::uint8_t> ph;
    detail::build_pack_header(ph, scr, rate);
    EXPECT(ph.size() == 14, "MPEG-2 pack header 14 字节");
    if (ph.size() < 14) { return; }
    EXPECT(ph[0] == 0 && ph[1] == 0 && ph[2] == 1 && ph[3] == 0xBA, "起始码");

    const std::uint8_t b0 = ph[4], b1 = ph[5], b2 = ph[6], b3 = ph[7],
                       b4 = ph[8], b5 = ph[9];
    EXPECT((b0 & 0xC0) == 0x40, "'01' 标志");
    EXPECT((b0 & 0x04) && (b2 & 0x04) && (b4 & 0x04) && (b5 & 0x01),
           "各 marker_bit");
    const std::uint64_t got_scr =
        (static_cast<std::uint64_t>((b0 >> 3) & 0x07) << 30) |
        (static_cast<std::uint64_t>(b0 & 0x03) << 28) |
        (static_cast<std::uint64_t>(b1) << 20) |
        (static_cast<std::uint64_t>((b2 >> 3) & 0x1F) << 15) |
        (static_cast<std::uint64_t>(b2 & 0x03) << 13) |
        (static_cast<std::uint64_t>(b3) << 5) |
        (static_cast<std::uint64_t>((b4 >> 3) & 0x1F));
    EXPECT(got_scr == static_cast<std::uint64_t>(scr), "SCR 位级往返");
    const std::uint32_t ext =
        (static_cast<std::uint32_t>(b4 & 0x03) << 7) | (b5 >> 1);
    EXPECT(ext == 0, "SCR_extension 应为 0（曾写 384，超出 0..299）");

    const std::uint32_t got_rate =
        (static_cast<std::uint32_t>(ph[10] >> 1) << 15) |
        (static_cast<std::uint32_t>(ph[11]) << 7) |
        (static_cast<std::uint32_t>(ph[12] >> 1));
    EXPECT(got_rate == rate, "mux_rate 位级往返（曾首字节错位约减半）");
    EXPECT((ph[10] & 0x01) == 1 && (ph[12] & 0x01) == 1, "mux_rate marker_bit");
    EXPECT(ph[13] == 0xF8, "pack_stuffing_length = 0");
}

// ---------------------------------------------------------------------------
// T16：kNoTimestamp 不得被编码成假 PTS（旧实现写成 0x1FFFFFFFF）
// ---------------------------------------------------------------------------
void test_no_timestamp_not_faked()
{
    for (const Container c : {Container::ps, Container::ts}) {
        MuxerConfig mc;
        mc.container = c;
        std::vector<std::uint8_t> out;
        std::error_code ec;
        auto mx = Muxer::create(mc, [&out](span<const std::uint8_t> d) {
            out.insert(out.end(), d.begin(), d.end());
        }, ec);
        if (!mx) { EXPECT(false, "复用器创建"); return; }
        StreamConfig sc;
        sc.codec = Codec::h264;
        const auto sid = mx->addStream(sc, ec);
        if (!sid) { EXPECT(false, "addStream"); return; }

        EXPECT(!mx->write(*sid, FrameFlag::key, 90000, 90000,
                          span<const std::uint8_t>(kFrame264, sizeof kFrame264)),
               "首帧（带 PTS）");
        // 无时间戳帧：不得报单调性错，也不得写出假 PTS
        EXPECT(!mx->write(*sid, FrameFlag::none, kNoTimestamp, kNoTimestamp,
                          span<const std::uint8_t>(kFrame264, sizeof kFrame264)),
               "kNoTimestamp 帧应当成功");
        mx->flush();

        DemuxerConfig dc;
        dc.container = c;
        std::vector<std::int64_t> pts_list;
        auto dx = Demuxer::create(dc, [&](const FrameInfo& fi, span<const std::uint8_t>) {
            pts_list.push_back(fi.pts);
        }, nullptr, ec);
        if (!dx) { EXPECT(false, "解封装器创建"); return; }
        dx->feed(span<const std::uint8_t>(out.data(), out.size()));
        dx->flush();
        EXPECT(pts_list.size() == 2, "应解出 2 帧");
        if (pts_list.size() == 2) {
            EXPECT(pts_list[0] == 90000, "首帧 PTS 正确");
            EXPECT(pts_list[1] == kNoTimestamp,
                   "kNoTimestamp 不得被编码成假 PTS（曾为 0x1FFFFFFFF）");
        }
    }
}

// ---------------------------------------------------------------------------
// T17：addStream 显式 ID 范围校验 + 自动 PID 避开 PMT
// ---------------------------------------------------------------------------
void test_addstream_id_validation()
{
    std::error_code ec;
    // PS：非法 stream_id（0xBA 会让 PES 起始码变成 pack header）
    {
        MuxerConfig mc;
        mc.container = Container::ps;
        auto mx = Muxer::create(mc, [](span<const std::uint8_t>) {}, ec);
        if (!mx) { EXPECT(false, "PS 复用器创建"); return; }
        StreamConfig sc;
        sc.codec = Codec::h264;
        sc.stream_id = 0xBA;
        EXPECT(!mx->addStream(sc, ec).has_value(), "stream_id=0xBA 应被拒");
        EXPECT(ec == MpegErrc::invalid_argument, "返回 invalid_argument");
        sc.stream_id = 0xBD;   // private_stream_1 合法
        EXPECT(mx->addStream(sc, ec).has_value(), "stream_id=0xBD 应合法");
    }
    // TS：显式 PID 范围 + 自动分配避开 pmt_pid
    {
        MuxerConfig mc;
        mc.container = Container::ts;
        mc.pmt_pid   = 0x0100;   // 故意设到视频自动分配段
        std::vector<std::uint8_t> out;
        auto mx = Muxer::create(mc, [&out](span<const std::uint8_t> d) {
            out.insert(out.end(), d.begin(), d.end());
        }, ec);
        if (!mx) { EXPECT(false, "TS 复用器创建"); return; }
        StreamConfig sc;
        sc.codec = Codec::h264;
        sc.pid = 0x0001;   // 0x0000 是自动分配哨兵，用保留值 0x0001（CAT）测范围
        EXPECT(!mx->addStream(sc, ec).has_value(), "pid=0x0001（保留）应被拒");
        sc.pid = 0x1FFF;
        EXPECT(!mx->addStream(sc, ec).has_value(), "pid=0x1FFF（NULL）应被拒");
        sc.pid = 0x0100;
        EXPECT(!mx->addStream(sc, ec).has_value(), "pid 与 PMT 撞车应被拒");
        sc.pid = 0;   // 自动：必须避开 pmt_pid=0x0100
        const auto sid = mx->addStream(sc, ec);
        EXPECT(sid.has_value(), "自动分配应成功");
        if (!sid) { return; }
        mx->write(*sid, FrameFlag::key, 0, 0,
                  span<const std::uint8_t>(kFrame264, sizeof kFrame264));
        mx->flush();

        detail::TsDemuxer ts;
        std::vector<detail::TsDemuxer::Frame> frames;
        ts.feed(out.data(), out.size(), frames);
        EXPECT(ts.streams().size() == 1u && ts.streams()[0].pid == 0x0101,
               "自动 PID 应避开 PMT（0x0100 → 0x0101）");
    }
}

// ---------------------------------------------------------------------------
// T18：PCR 未实现期间 PMT 的 PCR_PID 必须是 0x1FFF（无 PCR）
// ---------------------------------------------------------------------------
void test_pmt_pcr_pid_is_null()
{
    MuxerConfig mc;
    mc.container = Container::ts;
    std::vector<std::uint8_t> out;
    std::error_code ec;
    auto mx = Muxer::create(mc, [&out](span<const std::uint8_t> d) {
        out.insert(out.end(), d.begin(), d.end());
    }, ec);
    if (!mx) { EXPECT(false, "TS 复用器创建"); return; }
    StreamConfig sc;
    sc.codec = Codec::h264;
    const auto sid = mx->addStream(sc, ec);
    if (!sid) { EXPECT(false, "addStream"); return; }
    mx->write(*sid, FrameFlag::key, 0, 0,
              span<const std::uint8_t>(kFrame264, sizeof kFrame264));
    mx->flush();

    bool found = false;
    for (std::size_t i = 0; i + 188 <= out.size(); i += 188) {
        const std::uint16_t pid = static_cast<std::uint16_t>(
            ((out[i + 1] & 0x1F) << 8) | out[i + 2]);
        if (pid != 0x1000) { continue; }
        std::size_t off = 4;
        const std::uint8_t afc = (out[i + 3] >> 4) & 0x03;
        if ((afc & 0x02) != 0) { off += 1 + out[i + off]; }
        const std::uint8_t* sec = out.data() + i + off + 1;   // +1 pointer_field
        const std::uint16_t pcr = static_cast<std::uint16_t>(
            ((sec[8] & 0x1F) << 8) | sec[9]);
        EXPECT(pcr == 0x1FFF, "不发 PCR 就不该声明 PCR 载体（曾指向视频 PID）");
        found = true;
        break;
    }
    EXPECT(found, "应找到 PMT 包");
}

} // namespace

int main()
{
    std::printf("=== mpegmech P3 回归用例 ===\n");
    test_pat_bad_crc_rejected();
    test_pmt_bad_crc_rejected();
    test_system_header_layout();
    test_psm_bad_crc_rejected();
    test_psm_good_crc_accepted();
    test_codec_fallback_unknown();
    test_max_buffered_zero_means_unlimited();
    test_ps_streamid_exhausted();
    test_psi_period_time_based();
    test_pack_header_layout();
    test_no_timestamp_not_faked();
    test_addstream_id_validation();
    test_pmt_pcr_pid_is_null();
    if (g_fail == 0) {
        std::printf("全部通过\n");
        return 0;
    }
    std::printf("%d 项失败\n", g_fail);
    return 1;
}
