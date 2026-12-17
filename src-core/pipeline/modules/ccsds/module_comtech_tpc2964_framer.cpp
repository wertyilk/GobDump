#include "module_comtech_tpc2964_framer.h"

#include "common/codings/soft_reader.h"
#include "core/exception.h"
#include "imgui/imgui.h"
#include "logger.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <limits>

uint64_t getFilesize(std::string filepath);

namespace
{
    constexpr uint32_t UW = 0xF50B8;
    constexpr size_t UW_BITS = 20;
    constexpr size_t BLOCK_BITS = 64 * 46;
    constexpr size_t FRAME_BITS = UW_BITS + BLOCK_BITS;
    constexpr size_t BITS_PER_SYMBOL = 3;
    constexpr int UW_ERRORS = 3;
    constexpr int UW_FRAMES = 3;
    constexpr int UW_LOST = 4;

    struct Orientation
    {
        int rotation;
        bool mirrored;
        std::string name;
    };

    // The RCV-20x manual's 8PSK: label k^(k>>1) on the point k*45 degrees.
    // This returns positive LLRs for zero, three values per symbol, MSB first.
    void demap_8psk(const int8_t *iq, size_t symbols, Orientation orientation, std::vector<float> &bits)
    {
        constexpr float pi = 3.14159265358979323846f;
        bits.clear();
        bits.reserve(symbols * BITS_PER_SYMBOL);
        for (size_t i = 0; i < symbols; i++)
        {
            float re = iq[i * 2];
            float im = iq[i * 2 + 1];
            if (orientation.mirrored)
                im = -im;

            std::array<std::array<float, 2>, 3> best;
            for (auto &bit : best)
                bit = {-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
            for (int k = 0; k < 8; k++)
            {
                const float angle = 2.0f * pi * static_cast<float>((k + orientation.rotation) % 8) / 8.0f;
                const float correlation = re * std::cos(angle) + im * std::sin(angle);
                const int label = k ^ (k >> 1);
                for (int bit = 0; bit < 3; bit++)
                    best[bit][(label >> (2 - bit)) & 1] = std::max(best[bit][(label >> (2 - bit)) & 1], correlation);
            }
            for (const auto &bit : best)
                bits.push_back(bit[0] - bit[1]);
        }
    }

    int uw_errors(const std::vector<float> &bits, size_t at)
    {
        int errors = 0;
        for (size_t bit = 0; bit < UW_BITS; bit++)
        {
            const bool expected = (UW >> (UW_BITS - 1 - bit)) & 1;
            if ((bits[at + bit] < 0.0f) != expected)
                errors++;
        }
        return errors;
    }

    void pack_hard(const std::vector<float> &soft, size_t first, size_t length, std::vector<uint8_t> &out)
    {
        out.assign((length + 7) / 8, 0);
        for (size_t bit = 0; bit < length; bit++)
            if (soft[first + bit] < 0.0f)
                out[bit / 8] |= 1U << (7 - (bit % 8));
    }
}

namespace satdump::pipeline::comtech
{
    ComtechTPC2964FramerModule::ComtechTPC2964FramerModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters)
        : ProcessingModule(input_file, output_file_hint, parameters), d_buffer_size(parameters.value("buffer_size", 16384))
    {
        if (d_buffer_size < 512 || d_buffer_size % 2)
            throw satdump_exception("Comtech TPC 2964 framer: buffer_size must be an even value of at least 512 (interleaved I/Q soft values)");
    }

    // Live pipelines feed psk_demod's interleaved I/Q soft symbols directly.
    // Offline runs retain a .soft file first, which is useful for acquisition
    // inspection and can then be framed by the same module.
    std::vector<ModuleDataType> ComtechTPC2964FramerModule::getInputTypes() { return {DATA_FILE, DATA_STREAM}; }
    std::vector<ModuleDataType> ComtechTPC2964FramerModule::getOutputTypes() { return {DATA_FILE, DATA_STREAM}; }

    void ComtechTPC2964FramerModule::process()
    {
        if (input_data_type == DATA_FILE)
        {
            filesize = getFilesize(d_input_file);
            data_in.open(d_input_file, std::ios::binary);
        }
        d_output_file = d_output_file_hint + ".tpc2964";
        if (output_data_type == DATA_FILE)
            data_out.open(d_output_file, std::ios::binary);

        logger->info("Comtech TPC 2964: reading 8PSK soft symbols from %s", d_input_file.c_str());
        logger->info("Comtech TPC 2964: writing framed 2944-bit codewords to %s", d_output_file.c_str());

        std::vector<Orientation> orientations;
        for (bool mirrored : {false, true})
            for (int rotation = 0; rotation < 8; rotation++)
                orientations.push_back({rotation, mirrored, std::to_string(rotation * 45) + " degrees" + (mirrored ? ", mirrored" : "")});

        SoftSymbolReader reader(data_in, input_fifo, input_data_type, d_parameters);
        std::vector<int8_t> input(d_buffer_size);
        std::vector<int8_t> held;
        std::vector<float> soft;
        std::vector<uint8_t> packed;
        std::optional<Orientation> orientation;
        size_t next = 0;
        int misses = 0;

        while (input_data_type == DATA_FILE ? !data_in.eof() : input_active.load())
        {
            reader.readSoftSymbols(input.data(), d_buffer_size);
            held.insert(held.end(), input.begin(), input.end());
            const size_t symbols = held.size() / 2;

            if (!orientation)
            {
                const size_t required_bits = FRAME_BITS * UW_FRAMES + UW_BITS;
                const size_t required_symbols = (required_bits + BITS_PER_SYMBOL - 1) / BITS_PER_SYMBOL;
                if (symbols < required_symbols)
                    continue;
                const size_t start_symbol = symbols - required_symbols;
                bool found = false;
                for (const auto &candidate : orientations)
                {
                    demap_8psk(held.data() + start_symbol * 2, required_symbols, candidate, soft);
                    for (size_t offset = 0; offset < FRAME_BITS && offset + (UW_FRAMES - 1) * FRAME_BITS + UW_BITS <= soft.size(); offset++)
                    {
                        bool cadence = true;
                        for (int frame = 0; frame < UW_FRAMES; frame++)
                            cadence &= uw_errors(soft, offset + frame * FRAME_BITS) <= UW_ERRORS;
                        if (cadence)
                        {
                            orientation = candidate;
                            next = start_symbol * BITS_PER_SYMBOL + offset;
                            d_orientation = candidate.name;
                            d_locked = true;
                            misses = 0;
                            logger->info("Comtech TPC 2964: unique-word lock (%s)", d_orientation.c_str());
                            found = true;
                            break;
                        }
                    }
                    if (found)
                        break;
                }
                if (!orientation)
                {
                    const size_t keep = required_symbols * 2;
                    if (held.size() > keep)
                        held.erase(held.begin(), held.end() - keep);
                    continue;
                }
            }

            demap_8psk(held.data(), held.size() / 2, *orientation, soft);
            while (orientation && next + FRAME_BITS <= soft.size())
            {
                const bool uw_ok = uw_errors(soft, next) <= UW_ERRORS;
                if (!uw_ok)
                {
                    d_uw_misses++;
                    if (++misses >= UW_LOST)
                    {
                        logger->warn("Comtech TPC 2964: lost unique-word lock");
                        orientation.reset();
                        d_locked = false;
                        break;
                    }
                }
                else
                    misses = 0;

                pack_hard(soft, next + UW_BITS, BLOCK_BITS, packed);
                if (output_data_type == DATA_FILE)
                    data_out.write(reinterpret_cast<const char *>(packed.data()), packed.size());
                else
                    output_fifo->write(packed.data(), packed.size());
                d_frames++;

                next += FRAME_BITS;
                const size_t retain_bits = 2 * BITS_PER_SYMBOL;
                if (next > retain_bits)
                {
                    const size_t drop_symbols = (next - retain_bits) / BITS_PER_SYMBOL;
                    held.erase(held.begin(), held.begin() + drop_symbols * 2);
                    next -= drop_symbols * BITS_PER_SYMBOL;
                    demap_8psk(held.data(), held.size() / 2, *orientation, soft);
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

    nlohmann::json ComtechTPC2964FramerModule::getModuleStats()
    {
        return {{"progress", filesize ? static_cast<double>(progress) / static_cast<double>(filesize) : 0.0}, {"uw_locked", d_locked}, {"orientation", d_orientation}, {"frames", d_frames}, {"uw_misses", d_uw_misses}};
    }

    void ComtechTPC2964FramerModule::drawUI(bool window)
    {
        ImGui::Begin("Comtech TPC 2964 Framer", nullptr, window ? 0 : NOWINDOW_FLAGS);
        ImGui::Text("Unique word: %s", d_locked ? "LOCKED" : "SEARCHING");
        if (!d_orientation.empty())
            ImGui::Text("Orientation: %s", d_orientation.c_str());
        ImGui::Text("Frames: %llu  UW misses: %llu", static_cast<unsigned long long>(d_frames), static_cast<unsigned long long>(d_uw_misses));
        if (!d_is_streaming_input && filesize)
            ImGui::ProgressBar(static_cast<float>(progress) / static_cast<float>(filesize), ImVec2(ImGui::GetContentRegionAvail().x, 20 * ui_scale));
        ImGui::End();
    }

    std::string ComtechTPC2964FramerModule::getID() { return "comtech_tpc2964_framer"; }
    nlohmann::json ComtechTPC2964FramerModule::getParams() { return {{"buffer_size", 16384}, {"hard_symbols", false}}; }
    std::shared_ptr<ProcessingModule> ComtechTPC2964FramerModule::getInstance(std::string input_file, std::string output_file_hint, nlohmann::json parameters)
    {
        return std::make_shared<ComtechTPC2964FramerModule>(input_file, output_file_hint, parameters);
    }
}
