// =============================================================================
//  muxer.cpp —— 复用器（当前实现：PS）
// =============================================================================
#include <mpegmech/muxer.hpp>

#include "adts.hpp"
#include "ts_muxer.hpp"
#include "ps_muxer.hpp"

#include <algorithm>
#include <cstring>
#include <map>
#include <optional>
#include <memory>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <system_error>
#include <utility>

namespace mpegmech {

namespace detail {

/// 视频码率未知时的默认值，**单位 50 bytes/s**（PS PackHeader/SystemHeader
/// 的 rate 字段单位）。32 Mbps = 4,000,000 bytes/s = 80000 个单位。
/// 以前直接写 32e6/8（bytes/s）当 50 bytes/s 用，声明码率被放大 50 倍。
/// 只是个声明值，对带宽估算没有实际影响。
constexpr std::uint32_t kDefaultMuxRate = 32u * 1000u * 1000u / 8u / 50u;

} // namespace detail

// =============================================================================
//  Impl
// =============================================================================

struct Muxer::Impl {
public:
    Impl(const MuxerConfig& c, OutputCallback cb)
        : cfg(c), on_out(std::move(cb)) {}

    MuxerConfig    cfg;
    OutputCallback on_out;
    MuxStats       stats;

    struct StreamState {
        StreamConfig             cfg;
        int                      id = -1;
        std::uint8_t             stream_id = 0xE0;   ///< PS 用
        std::int64_t             last_pts = 0;
        bool                     has_pts = false;
        bool                     sent_header = false;

        /// AAC 的 ADTS 参数（仅 audio + add_adts 时有效）
        detail::AacConfig        aac{};
        bool                     add_adts = false;

        /// TS：PID + continuity_counter
        std::uint16_t            pid = 0;
        std::uint8_t             cc  = 0;
    };

    // TS：PAT/PMT 的 cc
    std::uint8_t pat_cc = 0;
    std::uint8_t pmt_cc = 0;
    /// PSI 版本号（5 位循环）。addStream 改变流表时 +1 —— 版本不变的话，
    /// 解码器会按旧表继续解释 PID，新加的流永远解不出来。
    std::uint8_t psi_version = 0;
    std::uint64_t frames_since_psi = 0;
    bool          ts_psi_sent_once = false;
    /// 上次发 PAT/PMT 时的 PTS（kNoTimestamp = 该流还没带过 PTS）。
    std::int64_t  last_psi_pts = kNoTimestamp;

    std::vector<StreamState> streams;
    detail::Bytes            buf;        ///< 组包缓冲（复用，减少分配）
    bool                     flushed = false;
    bool                     failed  = false;
    std::error_code          fail_ec;

    // ---- 输出 ----

    void emit()
    {
        if (buf.empty()) {
            return;
        }
        stats.bytes_out += buf.size();
        on_out(span<const std::uint8_t>(buf.data(), buf.size()));
        buf.clear();
    }

    std::error_code fail(std::error_code ec)
    {
        failed  = true;
        fail_ec = ec;
        return ec;
    }

    // ---- PS 专用 ----

    /// 输出 PAT + PMT。
    void emit_ts_psi()
    {
        std::vector<std::pair<std::uint16_t, std::uint16_t>> progs;
        progs.emplace_back(cfg.program_number, cfg.pmt_pid);
        detail::build_pat(buf, cfg.program_number, progs, psi_version & 0x1F, pat_cc);

        std::vector<detail::TsEsEntry> es;
        for (const auto& s : streams) {
            es.push_back({stream_type_of(s.cfg.codec), s.pid});
        }
        // ★ PCR_PID 写 0x1FFF（无 PCR）：本库不发送 PCR（见 muxer.hpp 文件头），
        //   以前却把 PCR_PID 指向视频 PID——"声明了 PCR 载体却不发 PCR"
        //   对严格解码器/GB28181 平台是协议不一致。PCR 落地后再改回。
        detail::build_pmt(buf, cfg.program_number, cfg.pmt_pid,
                          0x1FFF, es, psi_version & 0x1F, pmt_cc);

        ++stats.psi_sent;
        frames_since_psi = 0;
    }

    /// 输出"每个关键帧前都要带的"三件套。
    void emit_ps_headers()
    {
        std::vector<detail::SystemStreamEntry> sys;
        std::vector<detail::PsmStreamEntry>    psm;

        for (const auto& s : streams) {
            sys.push_back({s.stream_id, 32 * 1024});
            psm.push_back({stream_type_of(s.cfg.codec), s.stream_id});
        }

        detail::build_pack_header(buf, 0, detail::kDefaultMuxRate);
        if (cfg.ps_system_header) {
            detail::build_system_header(buf, detail::kDefaultMuxRate, sys);
        }
        detail::build_psm(buf, psm, psi_version & 0x1F);
        ++stats.psi_sent;
    }

    static std::uint8_t stream_type_of(Codec c) noexcept
    {
        switch (c) {
        case Codec::h264:  return 0x1B;
        case Codec::h265:  return 0x24;
        case Codec::h266:  return 0x33;
        case Codec::mpeg2_video: return 0x02;
        case Codec::mpeg4_video: return 0x10;
        case Codec::aac:   return 0x0F;
        case Codec::mp3:   return 0x03;
        case Codec::g711a: return 0x90;
        case Codec::g711u: return 0x91;
        default:           return 0x06;
        }
    }

    // ---- 对外 ----

    std::error_code write(int sid, FrameFlag flags, std::int64_t pts,
                          std::int64_t dts, span<const std::uint8_t> es)
    {
        if (failed) {
            return fail_ec;
        }
        if (flushed) {
            return make_error_code(MpegErrc::already_flushed);
        }
        if (sid < 0 || static_cast<std::size_t>(sid) >= streams.size()) {
            return make_error_code(MpegErrc::stream_not_found);
        }
        if (es.empty()) {
            return make_error_code(MpegErrc::invalid_argument);
        }

        auto& st = streams[static_cast<std::size_t>(sid)];

        // PTS 单调性检查。
        //
        // 这是**调用方**传错了时间戳（L1），不是流数据坏了（L2）——
        // 按 error.hpp 的分级应当返回 invalid_argument：调用方看到 malformed
        // 会去怀疑输入数据，而真正该改的是它自己的时间轴。
        // kNoTimestamp 表示"无时间戳"，不参与比较。
        if (st.has_pts && pts != kNoTimestamp && pts < st.last_pts &&
            !cfg.allow_pts_rewind) {
            return make_error_code(MpegErrc::invalid_argument);
        }

        // ---- PS 超长预检 ----
        //
        // ★ 必须在 emit_ps_headers() **之前**：以前先写 pack/system/PSM 再查
        //   超长，拒收返回后这些头留在 buf 里，下一次成功 write 会连同新头
        //   一起 emit —— 关键帧场景下输出连续两套 pack header。
        //
        //   PS 里 PES_packet_length 是 16 位，而 PS **没有**"不定长"这个逃生口
        //   （不定长是 TS 的用法，靠 PUSI + 188 包边界分界；ffmpeg 对 PS 里的
        //   length=0 直接报 "could not find codec parameters"）。1080p 的 IDR
        //   普遍 50~200 KB，超过 65535 是常态而不是例外 —— 必须在这里拦住。
        std::size_t payload_len = es.size();
        if (st.add_adts) {
            payload_len += 7;
        }
        const bool has_pts = (pts != kNoTimestamp);
        const bool has_dts = has_pts && (dts != kNoTimestamp) && (dts != pts);
        if (cfg.container == Container::ps) {
            const std::size_t hdr = 3 + (has_pts ? 5 : 0) + (has_dts ? 5 : 0);
            if (hdr + payload_len > 0xFFFF) {
                ++stats.oversize_drops;
                return make_error_code(MpegErrc::invalid_argument);
            }
        }

        // ---- 容器相关的头部 ----
        if (cfg.container == Container::ps) {
            // PS：每个关键帧前带 PackHeader + SystemHeader + PSM
            if ((flags & FrameFlag::key) != FrameFlag::none || !st.sent_header) {
                emit_ps_headers();
                st.sent_header = true;
            }
        } else {
            // TS：PAT/PMT 按周期重发；第一帧前必发。
            //
            // 以前用 `frames_since_psi >= psi_period_ms / 40` 估算 —— 只有
            // 25 fps 时才是对的。现在优先按 **PTS 差**（90 kHz）计算，
            // 没有 PTS 时才退回 40 ms/帧 的帧数估算。
            ++frames_since_psi;
            bool send_psi = !st.sent_header || !ts_psi_sent_once;
            if (!send_psi && cfg.psi_period_ms > 0) {
                const std::int64_t period_90k =
                    static_cast<std::int64_t>(cfg.psi_period_ms) * (kClockHz / 1000);
                if (pts != kNoTimestamp && last_psi_pts != kNoTimestamp) {
                    send_psi = (pts - last_psi_pts) >= period_90k;
                } else {
                    send_psi = frames_since_psi >=
                               static_cast<std::size_t>(cfg.psi_period_ms / 40);
                }
            }
            if (send_psi) {
                emit_ts_psi();
                st.sent_header   = true;
                ts_psi_sent_once = true;
                last_psi_pts     = pts;
            }
        }

        // ★ PS 的 PES **必须填真实长度**。
        //
        //   早先我按"不定长（length=0）"实现，理由是可以流式封装不用缓冲
        //   整帧。但实测 ffmpeg 直接报 "could not find codec parameters" ——
        //   它不接受 PS 里的不定长 PES（不定长是 TS 的用法，那边靠 PUSI
        //   和 188 包边界分界，PS 没有这个机制）。
        // ---- 组装 PES ----
        std::vector<std::uint8_t> pes;
        detail::build_pes_header(pes, st.stream_id, pts, dts, payload_len,
                                 /*explicit_len=*/true);
        if (st.add_adts) {
            // 帧长装不进 ADTS 的 13 位（>8183）：报错，不要写出撒谎的头
            if (!detail::build_adts_header(pes, st.aac, payload_len)) {
                return make_error_code(MpegErrc::invalid_argument);
            }
        }
        pes.insert(pes.end(), es.begin(), es.end());

        if (cfg.container == Container::ps) {
            buf.insert(buf.end(), pes.begin(), pes.end());
        } else {
            // TS：把整个 PES 切成 188 字节包
            detail::write_ts_packets(buf, st.pid, pes.data(), pes.size(),
                                     /*pusi=*/true, st.cc);
        }

        if (pts != kNoTimestamp) {
            st.last_pts = pts;
            st.has_pts  = true;
        }

        ++stats.frames_in;
        stats.bytes_in += es.size();
        ++stats.packets_out;               // PS: 一个 PES 算一次

        emit();
        return {};
    }

    std::error_code flush()
    {
        if (failed) {
            return fail_ec;
        }
        flushed = true;
        emit();
        return {};
    }

    std::error_code add_stream(const StreamConfig& sc, std::optional<int>& out_id)
    {
        if (failed) {
            return fail_ec;
        }
        if (sc.codec == Codec::unknown) {
            return make_error_code(MpegErrc::invalid_argument);
        }

        // 容量上限（见 error.hpp：TS 单节目 16 路 / PS 32 路）。
        // 以前不检查，capacity_exceeded 这个错误码从来没有返回点。
        const std::size_t max_streams = (cfg.container == Container::ts) ? 16u : 32u;
        if (streams.size() >= max_streams) {
            return make_error_code(MpegErrc::capacity_exceeded);
        }

        // 显式指定的 PID / stream_id 不能重复，也不能占用保留值。
        if (cfg.container == Container::ts) {
            if (sc.pid != 0) {
                // 合法范围 [0x0010, 0x1FFE]：0x0000 是 PAT、0x0001..0x000F 保留、
                // 0x1FFF 是 NULL 包；再避开本节目的 PMT PID。
                if (sc.pid < 0x0010 || sc.pid > 0x1FFE || sc.pid == cfg.pmt_pid) {
                    return make_error_code(MpegErrc::invalid_argument);
                }
                for (const auto& s : streams) {
                    if (s.pid == sc.pid) {
                        return make_error_code(MpegErrc::invalid_argument);
                    }
                }
            }
        } else if (sc.stream_id != 0) {
            // ★ 显式 stream_id 必须在规范允许的集合里：以前只查重复，传
            //   0xBA 会让 PES 起始码变成 pack header，流直接损坏。
            const std::uint8_t id = sc.stream_id;
            const bool valid_id = (id == 0xBD) ||                  // private_stream_1
                                  (id >= 0xC0 && id <= 0xDF) ||    // 音频
                                  (id >= 0xE0 && id <= 0xEF);      // 视频
            if (!valid_id) {
                return make_error_code(MpegErrc::invalid_argument);
            }
            for (const auto& s : streams) {
                if (s.stream_id == sc.stream_id) {
                    return make_error_code(MpegErrc::invalid_argument);
                }
            }
        }

        StreamState st;
        st.cfg = sc;
        st.id  = static_cast<int>(streams.size());
        // PS 的 stream_id：视频 0xE0 起，音频 0xC0 起
        if (sc.stream_id != 0) {
            st.stream_id = sc.stream_id;
        } else {
            // 只看同类流（视频/音频各用一段区间），取"已用的最大 id + 1"。
            // 以前的条件把"区间基址"和"当前 base"比较：base 一变，后续同类
            // 流就全被跳过 —— 第 3 条同类流会拿到重复的 stream_id。
            std::uint8_t base = isVideo(sc.codec) ? 0xE0 : 0xC0;
            for (const auto& s : streams) {
                if (isVideo(s.cfg.codec) != isVideo(sc.codec)) { continue; }
                if (s.stream_id >= base) {
                    base = static_cast<std::uint8_t>(s.stream_id + 1);
                }
            }
            st.stream_id = base;
        }

        // PS 的 stream_id 区间是规范硬约束：视频 0xE0..0xEF、音频 0xC0..0xDF。
        // 自动分配越过上限时必须拒绝（以前会给出 0xF0+，对端解不了）。
        if (sc.stream_id == 0) {
            const std::uint8_t limit = isVideo(sc.codec) ? 0xEF : 0xDF;
            if (st.stream_id > limit) {
                return make_error_code(MpegErrc::capacity_exceeded);
            }
        }

        // AAC + add_adts：从 extradata（AudioSpecificConfig）解析 ADTS 参数
        if (sc.codec == Codec::aac && sc.add_adts) {
            st.add_adts = true;
            st.aac = detail::parse_asc(sc.extradata.data(), sc.extradata.size());
            if (!st.aac.valid) {
                // ASC 缺失或不合法：退回默认（AAC-LC / 44.1k / 立体声）
                st.aac.profile        = 2;
                st.aac.sampling_index = 4;
                st.aac.channel_config = 2;
                st.aac.valid          = true;
            }
        }

        // TS：分配 PID（视频 0x0100 起，音频 0x0110 起）
        if (cfg.container == Container::ts) {
            if (sc.pid != 0) {
                st.pid = sc.pid;
            } else {
                // ★ 自动分配也要避开 PMT PID：以前只查已有流，用户把
                //   pmt_pid 设到 0x0100 段时首条视频 PID 会与 PMT 撞车。
                std::uint16_t base = isVideo(sc.codec) ? 0x0100 : 0x0110;
                bool taken = true;
                while (taken) {
                    if (base > 0x1FFE) {
                        return make_error_code(MpegErrc::capacity_exceeded);
                    }
                    taken = (base == cfg.pmt_pid);
                    for (const auto& e : streams) {
                        if (e.pid == base) { taken = true; break; }
                    }
                    if (taken) { ++base; }
                }
                st.pid = base;
            }
        }

        streams.push_back(std::move(st));
        out_id = streams.back().id;

        // 流表已变化：PSI 版本号 +1（5 位循环），下次发送 PAT/PMT/PSM 时
        // 解码器才会重新加载。不递增时晚加的流对端永远看不到。
        psi_version = static_cast<std::uint8_t>((psi_version + 1) & 0x1F);
        return {};
    }
};

// =============================================================================
//  Muxer
// =============================================================================

Muxer::Muxer(std::unique_ptr<Impl> impl) noexcept : impl_(std::move(impl)) {}
Muxer::~Muxer() = default;
Muxer::Muxer(Muxer&&) noexcept = default;
Muxer& Muxer::operator=(Muxer&&) noexcept = default;

std::unique_ptr<Muxer> Muxer::create(const MuxerConfig& cfg, OutputCallback on_out,
                                     std::error_code& ec)
{
    ec.clear();
    if (!on_out) {
        ec = make_error_code(MpegErrc::invalid_argument);
        return nullptr;
    }
    if (cfg.container == Container::unknown) {
        ec = make_error_code(MpegErrc::unsupported_container);
        return nullptr;
    }
    return std::unique_ptr<Muxer>(new Muxer(std::make_unique<Impl>(cfg, std::move(on_out))));
}

std::optional<int> Muxer::addStream(const StreamConfig& cfg, std::error_code& ec)
{
    std::optional<int> id;
    ec = impl_->add_stream(cfg, id);
    return ec ? std::nullopt : id;
}

std::error_code Muxer::write(int stream_id, FrameFlag flags, std::int64_t pts,
                             std::int64_t dts, span<const std::uint8_t> es)
{
    return impl_->write(stream_id, flags, pts, dts, es);
}

std::error_code Muxer::flush()
{
    return impl_->flush();
}

const MuxStats& Muxer::stats() const noexcept
{
    return impl_->stats;
}

std::size_t Muxer::streamCount() const noexcept
{
    return impl_->streams.size();
}

} // namespace mpegmech
