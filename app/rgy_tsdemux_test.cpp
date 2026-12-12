#include "rgy_tsdemux.h"
#include <algorithm>
#include <cstdio>

static std::vector<uint8_t> makePackets(int unitSize, int count) {
    std::vector<uint8_t> data(unitSize * count, 0xff);
    for (int i = 0; i < count; i++) {
        auto *packet = data.data() + unitSize * i;
        packet[0] = 0x47;
        packet[1] = 0x1f;
        packet[2] = 0xff;
        packet[3] = 0x10 | (i & 15);
        packet[4] = static_cast<uint8_t>(i);
    }
    return data;
}

// 192/204バイト単位の入力から、188バイトのTSパケットだけを取り出した期待値を作る。
static std::vector<uint8_t> to188(const std::vector<uint8_t>& packets, int unitSize) {
    std::vector<uint8_t> expected;
    for (size_t pos = 0; pos + 188 <= packets.size(); pos += unitSize) {
        expected.insert(expected.end(), packets.begin() + pos, packets.begin() + pos + 188);
    }
    return expected;
}

// 入力の分割位置にかかわらず、188バイトに変換されたパケットの内容と消費位置が一致することを確認する。
static bool testSplit(std::vector<uint8_t> input, const std::vector<uint8_t>& expected,
    int unitSize, size_t chunkSize) {
    RGYTSPacketSplitter splitter;
    splitter.init(nullptr);
    std::vector<uint8_t> output;
    size_t packetCount = 0;
    for (size_t pos = 0; pos < input.size();) {
        // 192/204バイトの初回判定には、複数の同期バイトが見える入力を渡す。
        const auto readSize = std::min(input.size() - pos,
            pos == 0 && unitSize != 188 ? std::max(chunkSize, size_t(unitSize * 2 + 7)) : chunkSize);
        auto [err, packets] = splitter.split(input.data() + pos, readSize);
        pos += readSize;
        if (err != RGY_ERR_NONE) {
            std::fprintf(stderr, "パケット分割に失敗しました: %d/%zu\n", unitSize, chunkSize);
            return false;
        }
        for (const auto& packet : packets) {
            if (packet->packet.size() != 188
                || packet->header.Sync != 0x47
                || packet->header.pos > static_cast<int64_t>(input.size())
                || (packetCount + 1) * 188 > expected.size()
                || !std::equal(packet->packet.begin(), packet->packet.end(),
                    expected.begin() + packetCount * 188)) {
                std::fprintf(stderr, "パケットサイズまたは内容が一致しません: %d/%zu\n", unitSize, chunkSize);
                return false;
            }
            output.insert(output.end(), packet->packet.begin(), packet->packet.end());
            packetCount++;
        }
    }
    // 入力終端に残った最後のパケットも取り出す
    for (const auto& packet : splitter.flush()) {
        output.insert(output.end(), packet->packet.begin(), packet->packet.end());
        packetCount++;
    }
    if (output != expected || packetCount != expected.size() / 188) {
        std::fprintf(stderr, "分割結果が一致しません: %d/%zu、出力%zu、期待%zu\n",
            unitSize, chunkSize, output.size(), expected.size());
        return false;
    }
    return true;
}

// BDAV形式のm2ts (4バイトのTP_extra_header + 188バイトのTSパケット) を確認する。
static bool testBdav() {
    const auto tsPackets = makePackets(188, 80);
    std::vector<uint8_t> input;
    for (size_t pos = 0; pos < tsPackets.size(); pos += 188) {
        // TP_extra_header (到着時刻など) は同期バイトを含まない値にする
        input.insert(input.end(), { 0xc3, 0xbe, 0x58, 0xcd });
        input.insert(input.end(), tsPackets.begin() + pos, tsPackets.begin() + pos + 188);
    }
    for (const size_t chunkSize : {size_t(1), size_t(187), size_t(1024), input.size()}) {
        if (!testSplit(input, tsPackets, 192, chunkSize)) return false;
    }
    return true;
}

static uint32_t crc32Mpeg(const uint8_t *data, size_t length) {
    uint32_t crc = 0xffffffff;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint32_t)data[i] << 24;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04c11db7 : crc << 1;
        }
    }
    return crc;
}

static std::vector<uint8_t> makeSectionPacket(int pid, std::vector<uint8_t> section) {
    const uint32_t crc = crc32Mpeg(section.data(), section.size());
    section.push_back((crc >> 24) & 0xff);
    section.push_back((crc >> 16) & 0xff);
    section.push_back((crc >> 8) & 0xff);
    section.push_back(crc & 0xff);
    std::vector<uint8_t> packet(188, 0xff);
    packet[0] = 0x47;
    packet[1] = 0x40 | ((pid >> 8) & 0x1f);
    packet[2] = pid & 0xff;
    packet[3] = 0x10;
    packet[4] = 0x00; // pointer_field
    std::copy(section.begin(), section.end(), packet.begin() + 5);
    return packet;
}

// パーシャルTSのPAT (program_number=0がSITのPIDを指す) で、
// SITがPMTとして扱われないことを確認する。
static bool testPartialTsDemux() {
    RGYTSDemuxer demuxer;
    demuxer.init(nullptr, 0);
    auto parsePacket = [&demuxer](const std::vector<uint8_t>& data) {
        RGYTSPacketSplitter splitter;
        splitter.init(nullptr);
        auto [err, packets] = splitter.split(const_cast<uint8_t *>(data.data()), data.size());
        if (err != RGY_ERR_NONE || packets.size() != 1) return RGYTSPacketType::UNKNOWN;
        return std::get<1>(demuxer.parse(packets[0].get())).type;
    };
    // PAT: TSID=0x7fe0, program 0 -> PID 0x001f (SIT), program 0x0400 -> PMT PID 0x01f0
    const auto pat = makeSectionPacket(0x0000,
        { 0x00, 0xb0, 0x11, 0x7f, 0xe0, 0xc1, 0x00, 0x00,
          0x00, 0x00, 0xe0, 0x1f, 0x04, 0x00, 0xe1, 0xf0 });
    if (parsePacket(pat) != RGYTSPacketType::PAT) {
        std::fprintf(stderr, "PATを判定できません\n");
        return false;
    }
    // SIT (table_id=0x7f) はPMTではない
    const auto sit = makeSectionPacket(0x001f,
        { 0x7f, 0xf0, 0x0b, 0xff, 0xff, 0xc1, 0x00, 0x00, 0xf0, 0x00 });
    if (parsePacket(sit) == RGYTSPacketType::PMT) {
        std::fprintf(stderr, "SITがPMTとして扱われています\n");
        return false;
    }
    // PMT: program 0x0400, PCR PID 0x01ff, 映像 0x0100 / 音声 0x0110
    const auto pmt = makeSectionPacket(0x01f0,
        { 0x02, 0xb0, 0x1d, 0x04, 0x00, 0xc1, 0x00, 0x00, 0xe1, 0xff, 0xf0, 0x00,
          0x02, 0xe1, 0x00, 0xf0, 0x03, 0x52, 0x01, 0x00,
          0x0f, 0xe1, 0x10, 0xf0, 0x03, 0x52, 0x01, 0x10 });
    if (parsePacket(pmt) != RGYTSPacketType::PMT
        || demuxer.service() == nullptr
        || demuxer.service()->vid.stream.pid != 0x0100
        || demuxer.service()->aud0.stream.pid != 0x0110) {
        std::fprintf(stderr, "PMTを判定できません\n");
        return false;
    }
    return true;
}

int main() {
    for (const int unitSize : {188, 192, 204}) {
        const auto packets = makePackets(unitSize, 80);
        const auto expected = to188(packets, unitSize);
        for (const size_t chunkSize : {size_t(1), size_t(187), size_t(1024), packets.size()}) {
            if (!testSplit(packets, expected, unitSize, chunkSize)) return 1;
        }
        // 先頭のごみと、読み込み境界で途切れた再同期先を確認する。
        auto prefixed = packets;
        prefixed.insert(prefixed.begin(), 7, 0);
        for (const size_t chunkSize : {size_t(unitSize), prefixed.size()}) {
            if (!testSplit(prefixed, expected, unitSize, chunkSize)) return 1;
        }
        // 同期確立後の短いごみ、およびパケット幅より長いごみから復帰する。
        for (const int gap : {3, unitSize * 3 + 5}) {
            auto corrupted = packets;
            corrupted.insert(corrupted.begin() + unitSize * 40, gap, 0);
            if (!testSplit(corrupted, expected, unitSize, unitSize * 40)) return 1;
        }
        // 同期バイトが壊れたパケットだけを飛ばし、前後の正常なパケットを保持する。
        auto brokenSync = packets;
        brokenSync[unitSize * 40] = 0;
        auto withoutBroken = packets;
        withoutBroken.erase(withoutBroken.begin() + unitSize * 40, withoutBroken.begin() + unitSize * 41);
        if (!testSplit(brokenSync, to188(withoutBroken, unitSize), unitSize, unitSize * 40)) return 1;
    }
    if (!testBdav()) return 1;
    if (!testPartialTsDemux()) return 1;
    return 0;
}
