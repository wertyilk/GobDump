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
            // Comtech CDM TPC 7/8 (16K block) post-demodulator.  It accepts
            // the int8 soft symbols emitted by psk_demod: one value/symbol for
            // BPSK, or I/Q pairs for QPSK.
            class ComtechTPCDecoderModule : public ProcessingModule
            {
            protected:
                std::string d_constellation;
                int d_iterations;
                int d_buffer_size;
                std::ifstream data_in;
                std::ofstream data_out;
                std::atomic<uint64_t> filesize{0};
                std::atomic<uint64_t> progress{0};

                uint64_t d_frames = 0;
                uint64_t d_decoded = 0;
                uint64_t d_failed = 0;
                uint64_t d_uw_misses = 0;
                bool d_locked = false;
                std::string d_orientation;

            public:
                ComtechTPCDecoderModule(std::string input_file, std::string output_file_hint, nlohmann::json parameters);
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
