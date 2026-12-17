#pragma once

#include "pipeline/module.h"
#include <atomic>
#include <fstream>
#include <string>
#include <vector>

namespace satdump
{
    namespace pipeline
    {
        namespace comtech
        {
            // Framer for the IESS-315 / Comtech TPC-2964 physical layer.
            // Input is the interleaved I/Q soft-symbol file emitted by
            // psk_demod configured for 8PSK.  Blocks written to .tpc2964 are
            // the 2944 received code bits after the 20-bit unique word;
            // they are packed MSB first and intentionally remain coded.
            class ComtechTPC2964FramerModule : public ProcessingModule
            {
            protected:
                int d_buffer_size;
                std::ifstream data_in;
                std::ofstream data_out;
                std::atomic<uint64_t> filesize{0};
                std::atomic<uint64_t> progress{0};
                uint64_t d_frames = 0;
                uint64_t d_uw_misses = 0;
                bool d_locked = false;
                std::string d_orientation;

            public:
                ComtechTPC2964FramerModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters);
                void process() override;
                void drawUI(bool window) override;
                std::vector<ModuleDataType> getInputTypes() override;
                std::vector<ModuleDataType> getOutputTypes() override;
                nlohmann::json getModuleStats() override;

                static std::string getID();
                std::string getIDM() override { return getID(); }
                static nlohmann::json getParams();
                static std::shared_ptr<ProcessingModule> getInstance(std::string input_file, std::string output_file_hint, nlohmann::json parameters);
            };
        }
    }
}
