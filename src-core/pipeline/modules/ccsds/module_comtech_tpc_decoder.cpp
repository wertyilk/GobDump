#include "module_comtech_tpc_decoder.h"

#include "common/codings/soft_reader.h"
#include "core/exception.h"
#include "imgui/imgui.h"
#include "logger.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>

uint64_t getFilesize(std::string filepath);

namespace
{
    constexpr uint32_t UW = 0xF8DD4258;
    constexpr int UW_BITS = 32;
    constexpr int SIDE = 128;
    constexpr int DATA_SIDE = 120;
    constexpr int SHORTENED = 96;
    constexpr int BLOCK_BITS = SIDE * SIDE - SHORTENED;
    constexpr int FRAME_BITS = UW_BITS + BLOCK_BITS;
    constexpr int DATA_BITS = DATA_SIDE * DATA_SIDE - SHORTENED - 24;
    constexpr int ITERATIONS_DEFAULT = 8;
    constexpr int UW_ERRORS = 3;
    constexpr int UW_FRAMES = 3;
    constexpr int UW_LOST = 4;
    constexpr int WEAK_BITS = 4;
    constexpr uint8_t POLY = 0x89; // x^7 + x^3 + 1

    struct Orientation
    {
        int rotation;
        bool mirrored;
        const char *name;
    };

    uint8_t syndrome(const uint8_t *bits, int length)
    {
        uint8_t remainder = 0;
        for (int i = 0; i < length; i++)
        {
            remainder = static_cast<uint8_t>((remainder << 1) | bits[i]);
            if (remainder & 0x80)
                remainder ^= POLY;
        }
        return remainder;
    }

    bool hamming_decode(const uint8_t *word, uint8_t *out, const std::array<int, 128> &locate)
    {
        std::memcpy(out, word, SIDE);
        const uint8_t syn = syndrome(out, SIDE - 1);
        uint8_t parity = 0;
        for (int i = 0; i < SIDE; i++)
            parity ^= out[i];

        if (syn == 0 && parity == 0)
            return true;
        if (syn == 0)
        {
            out[SIDE - 1] ^= 1;
            return true;
        }
        if (parity && locate[syn] >= 0)
        {
            out[locate[syn]] ^= 1;
            return true;
        }
        return false;
    }

    class ProductCode
    {
    private:
        std::array<int, 128> locate{};

        bool is_codeword(const std::vector<uint8_t> &bits) const
        {
            std::array<uint8_t, SIDE> line{};
            std::array<uint8_t, SIDE> corrected{};
            for (int row = 0; row < SIDE; row++)
            {
                const uint8_t *src = &bits[row * SIDE];
                if (!hamming_decode(src, corrected.data(), locate) || !std::equal(src, src + SIDE, corrected.begin()))
                    return false;
            }
            for (int col = 0; col < SIDE; col++)
            {
                for (int row = 0; row < SIDE; row++)
                    line[row] = bits[row * SIDE + col];
                if (!hamming_decode(line.data(), corrected.data(), locate) || line != corrected)
                    return false;
            }
            return true;
        }

        void siso(const float *input, std::vector<float> &extrinsic, std::vector<uint8_t> &decision) const
        {
            std::array<uint8_t, SIDE> hard{};
            std::array<int, SIDE> order{};
            for (int i = 0; i < SIDE; i++)
            {
                hard[i] = input[i] < 0.0f;
                order[i] = i;
            }
            std::sort(order.begin(), order.end(), [&input](int a, int b) { return std::abs(input[a]) < std::abs(input[b]); });

            struct Candidate
            {
                float metric;
                std::array<uint8_t, SIDE> word;
            };
            std::vector<Candidate> candidates;
            std::array<uint8_t, SIDE> test{};
            std::array<uint8_t, SIDE> corrected{};
            for (int pattern = 0; pattern < (1 << WEAK_BITS); pattern++)
            {
                test = hard;
                for (int i = 0; i < WEAK_BITS; i++)
                    if (pattern & (1 << i))
                        test[order[i]] ^= 1;
                if (!hamming_decode(test.data(), corrected.data(), locate))
                    continue;
                if (std::none_of(candidates.begin(), candidates.end(), [&corrected](const Candidate &candidate) { return candidate.word == corrected; }))
                {
                    float metric = 0.0f;
                    for (int i = 0; i < SIDE; i++)
                        metric += corrected[i] ? input[i] : -input[i];
                    candidates.push_back({metric, corrected});
                }
            }

            extrinsic.resize(SIDE);
            decision.resize(SIDE);
            if (candidates.empty())
            {
                for (int i = 0; i < SIDE; i++)
                {
                    decision[i] = hard[i];
                    extrinsic[i] = 0.2f * (input[i] < 0.0f ? -1.0f : 1.0f);
                }
                return;
            }
            std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) { return a.metric < b.metric; });
            decision.assign(candidates.front().word.begin(), candidates.front().word.end());
            for (int i = 0; i < SIDE; i++)
            {
                const auto competitor = std::find_if(candidates.begin() + 1, candidates.end(), [i, &candidates](const Candidate &candidate) {
                    return candidate.word[i] != candidates.front().word[i];
                });
                const float sign = decision[i] ? -1.0f : 1.0f;
                extrinsic[i] = competitor == candidates.end() ? sign : (competitor->metric - candidates.front().metric) * sign * 0.5f - input[i];
            }
        }

    public:
        ProductCode()
        {
            locate.fill(-1);
            std::array<uint8_t, SIDE - 1> one{};
            for (int bit = 0; bit < SIDE - 1; bit++)
            {
                one.fill(0);
                one[bit] = 1;
                locate[syndrome(one.data(), SIDE - 1)] = bit;
            }
        }

        bool decode(const std::vector<float> &channel, std::vector<uint8_t> &data, int iterations) const
        {
            float mean = 0.0f;
            for (float value : channel)
                mean += std::abs(value);
            mean /= channel.size();

            std::vector<float> received(channel.size());
            for (size_t i = 0; i < channel.size(); i++)
                received[i] = channel[i] / std::max(mean, 1e-6f);
            std::vector<float> weights(channel.size(), 0.0f);
            std::vector<uint8_t> decisions(channel.size());
            std::vector<float> input(SIDE), extrinsic;
            std::vector<uint8_t> line_decision;

            bool converged = false;
            for (int iteration = 0; iteration < iterations; iteration++)
            {
                for (bool rows : {true, false})
                {
                    std::vector<float> new_weights(channel.size());
                    for (int line = 0; line < SIDE; line++)
                    {
                        for (int position = 0; position < SIDE; position++)
                        {
                            const int index = rows ? line * SIDE + position : position * SIDE + line;
                            input[position] = received[index] + weights[index] * std::min(1.0f, 0.2f + 0.1f * iteration);
                        }
                        siso(input.data(), extrinsic, line_decision);
                        for (int position = 0; position < SIDE; position++)
                        {
                            const int index = rows ? line * SIDE + position : position * SIDE + line;
                            new_weights[index] = extrinsic[position];
                            decisions[index] = line_decision[position];
                        }
                    }
                    weights.swap(new_weights);
                }
                if (is_codeword(decisions))
                {
                    converged = true;
                    break;
                }
            }

            data.clear();
            data.reserve(DATA_BITS);
            for (int row = 0; row < DATA_SIDE; row++)
                for (int col = 0; col < DATA_SIDE; col++)
                    if (row * DATA_SIDE + col >= SHORTENED && static_cast<int>(data.size()) < DATA_BITS)
                        data.push_back(decisions[row * SIDE + col]);
            return converged;
        }
    };

    void soft_bits(const int8_t *symbols, size_t symbol_count, bool qpsk, Orientation orientation, std::vector<float> &bits)
    {
        bits.clear();
        bits.reserve(symbol_count * (qpsk ? 2 : 1));
        for (size_t i = 0; i < symbol_count; i++)
        {
            float re = qpsk ? symbols[i * 2] : symbols[i];
            float im = qpsk ? symbols[i * 2 + 1] : 0.0f;
            if (orientation.mirrored)
            {
                if (qpsk)
                    im = -im;
                else
                    re = -re;
            }
            for (int rotation = 0; rotation < orientation.rotation; rotation++)
            {
                const float old_re = re;
                re = im;
                im = -old_re;
            }
            bits.push_back(re);
            if (qpsk)
                bits.push_back(im);
        }
    }

    int uw_errors(const std::vector<float> &bits, size_t start)
    {
        int errors = 0;
        for (int bit = 0; bit < UW_BITS; bit++)
        {
            const bool expected = (UW >> (UW_BITS - 1 - bit)) & 1;
            if ((bits[start + bit] < 0.0f) != expected)
                errors++;
        }
        return errors;
    }

    void pack_bits(const std::vector<uint8_t> &bits, std::vector<uint8_t> &bytes)
    {
        bytes.assign((bits.size() + 7) / 8, 0);
        for (size_t i = 0; i < bits.size(); i++)
            bytes[i / 8] |= bits[i] << (7 - (i % 8));
    }
}

namespace satdump::pipeline::comtech
{
    ComtechTPCDecoderModule::ComtechTPCDecoderModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters)
        : ProcessingModule(input_file, output_file_hint, parameters),
          d_constellation(parameters.value("constellation", std::string("qpsk"))),
          d_iterations(parameters.value("iterations", ITERATIONS_DEFAULT)),
          d_buffer_size(parameters.value("buffer_size", 16384))
    {
        if (d_constellation != "bpsk" && d_constellation != "qpsk")
            throw satdump_exception("Comtech TPC decoder: constellation must be bpsk or qpsk");
        if (d_iterations < 1 || d_iterations > 16)
            throw satdump_exception("Comtech TPC decoder: iterations must be between 1 and 16");
        if (d_buffer_size < 256)
            throw satdump_exception("Comtech TPC decoder: buffer_size must be at least 256 soft values");
        if (d_constellation == "qpsk" && d_buffer_size % 2 != 0)
            throw satdump_exception("Comtech TPC decoder: QPSK buffer_size must be even (interleaved I/Q soft values)");
    }

    std::vector<ModuleDataType> ComtechTPCDecoderModule::getInputTypes() { return {DATA_FILE, DATA_STREAM}; }
    std::vector<ModuleDataType> ComtechTPCDecoderModule::getOutputTypes() { return {DATA_FILE, DATA_STREAM}; }

    void ComtechTPCDecoderModule::process()
    {
        if (input_data_type == DATA_FILE)
        {
            filesize = getFilesize(d_input_file);
            data_in.open(d_input_file, std::ios::binary);
        }
        if (output_data_type == DATA_FILE)
        {
            d_output_file = d_output_file_hint + ".frm";
            data_out.open(d_output_file, std::ios::binary);
        }
        else
            d_output_file = d_output_file_hint + ".frm";

        logger->info("Comtech TPC 7/8: reading %s soft symbols", d_input_file.c_str());
        logger->info("Comtech TPC 7/8: writing 14280-bit decoded frames to %s", d_output_file.c_str());

        const bool qpsk = d_constellation == "qpsk";
        const int per_symbol = qpsk ? 2 : 1;
        const std::vector<Orientation> orientations = qpsk
            ? std::vector<Orientation>{{0, false, "0 degrees"}, {1, false, "90 degrees"}, {2, false, "180 degrees"}, {3, false, "270 degrees"}, {0, true, "mirrored"}, {1, true, "mirrored, 90 degrees"}, {2, true, "mirrored, 180 degrees"}, {3, true, "mirrored, 270 degrees"}}
            : std::vector<Orientation>{{0, false, "upright"}, {0, true, "inverted"}};

        SoftSymbolReader reader(data_in, input_fifo, input_data_type, d_parameters);
        ProductCode code;
        std::vector<int8_t> read_buffer(d_buffer_size);
        std::vector<int8_t> held;
        std::vector<float> bits;
        std::vector<float> candidate;
        std::vector<uint8_t> decoded;
        std::vector<uint8_t> packed;
        std::optional<Orientation> locked_orientation;
        size_t next = 0;
        int misses = 0;

        while (input_data_type == DATA_FILE ? !data_in.eof() : input_active.load())
        {
            reader.readSoftSymbols(read_buffer.data(), d_buffer_size);
            held.insert(held.end(), read_buffer.begin(), read_buffer.end());
            const size_t symbols = held.size() / per_symbol;

            if (!locked_orientation)
            {
                const size_t need_bits = FRAME_BITS * UW_FRAMES + UW_BITS;
                if (symbols * per_symbol < need_bits)
                    continue;
                const size_t start_symbol = symbols - (need_bits + per_symbol - 1) / per_symbol;
                bool found = false;
                for (const Orientation orientation : orientations)
                {
                    soft_bits(held.data() + start_symbol * per_symbol, symbols - start_symbol, qpsk, orientation, bits);
                    for (size_t offset = 0; offset < static_cast<size_t>(FRAME_BITS); offset++)
                    {
                        if (offset + static_cast<size_t>((UW_FRAMES - 1) * FRAME_BITS + UW_BITS) > bits.size())
                            break;
                        bool match = true;
                        for (int frame = 0; frame < UW_FRAMES; frame++)
                            if (uw_errors(bits, offset + frame * FRAME_BITS) > UW_ERRORS)
                                match = false;
                        if (match)
                        {
                            locked_orientation = orientation;
                            next = start_symbol * per_symbol + offset;
                            d_orientation = orientation.name;
                            d_locked = true;
                            misses = 0;
                            logger->info("Comtech TPC 7/8: unique word lock (%s)", orientation.name);
                            found = true;
                            break;
                        }
                    }
                    if (found)
                        break;
                }
                if (!locked_orientation)
                {
                    const size_t keep = (need_bits + per_symbol - 1) / per_symbol * per_symbol;
                    if (held.size() > keep)
                        held.erase(held.begin(), held.end() - keep);
                    continue;
                }
            }

            while (locked_orientation && next + FRAME_BITS <= held.size())
            {
                soft_bits(held.data(), held.size() / per_symbol, qpsk, *locked_orientation, bits);
                const bool uw_ok = uw_errors(bits, next) <= UW_ERRORS;
                if (!uw_ok)
                {
                    d_uw_misses++;
                    if (++misses >= UW_LOST)
                    {
                        logger->warn("Comtech TPC 7/8: lost unique-word lock");
                        locked_orientation.reset();
                        d_locked = false;
                        break;
                    }
                }
                else
                    misses = 0;

                candidate.assign(SHORTENED, 8.0f);
                candidate.insert(candidate.end(), bits.begin() + next + UW_BITS, bits.begin() + next + FRAME_BITS);
                d_frames++;
                const bool ok = code.decode(candidate, decoded, d_iterations);
                if (ok)
                {
                    d_decoded++;
                    pack_bits(decoded, packed);
                    if (output_data_type == DATA_FILE)
                        data_out.write(reinterpret_cast<const char *>(packed.data()), packed.size());
                    else
                        output_fifo->write(packed.data(), packed.size());
                }
                else
                    d_failed++;

                next += FRAME_BITS;
                const size_t retain_bits = 4 * per_symbol;
                if (next > retain_bits)
                {
                    const size_t drop = next - retain_bits;
                    held.erase(held.begin(), held.begin() + drop);
                    next -= drop;
                }
            }

            if (input_data_type == DATA_FILE)
                progress = static_cast<uint64_t>(data_in.tellg());
        }

        if (data_out.is_open())
            data_out.close();
        if (data_in.is_open())
            data_in.close();
    }

    nlohmann::json ComtechTPCDecoderModule::getModuleStats()
    {
        nlohmann::json v;
        v["progress"] = filesize ? static_cast<double>(progress) / static_cast<double>(filesize) : 0.0;
        v["uw_locked"] = d_locked;
        v["orientation"] = d_orientation;
        v["frames"] = d_frames;
        v["decoded"] = d_decoded;
        v["failed"] = d_failed;
        v["uw_misses"] = d_uw_misses;
        return v;
    }

    void ComtechTPCDecoderModule::drawUI(bool window)
    {
        ImGui::Begin("Comtech TPC 7/8 Decoder", nullptr, window ? 0 : NOWINDOW_FLAGS);
        ImGui::Text("Unique word: %s", d_locked ? "LOCKED" : "SEARCHING");
        if (!d_orientation.empty())
            ImGui::Text("Orientation: %s", d_orientation.c_str());
        ImGui::Text("Frames: %llu  Decoded: %llu  Failed: %llu", static_cast<unsigned long long>(d_frames), static_cast<unsigned long long>(d_decoded), static_cast<unsigned long long>(d_failed));
        ImGui::Text("UW misses: %llu", static_cast<unsigned long long>(d_uw_misses));
        if (!d_is_streaming_input && filesize)
            ImGui::ProgressBar(static_cast<float>(progress) / static_cast<float>(filesize), ImVec2(ImGui::GetContentRegionAvail().x, 20 * ui_scale));
        ImGui::End();
    }

    std::string ComtechTPCDecoderModule::getID() { return "comtech_tpc_decoder"; }

    nlohmann::json ComtechTPCDecoderModule::getParams()
    {
        return {{"constellation", "qpsk"}, {"iterations", ITERATIONS_DEFAULT}, {"buffer_size", 16384}, {"hard_symbols", false}};
    }

    std::shared_ptr<ProcessingModule> ComtechTPCDecoderModule::getInstance(std::string input_file, std::string output_file_hint, nlohmann::json parameters)
    {
        return std::make_shared<ComtechTPCDecoderModule>(input_file, output_file_hint, parameters);
    }
}
