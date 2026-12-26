// Shared by engine-sim-gravar and engine-sim-dyno: loads an engine script and
// prepares the simulator and its synthesizer the way the app does.
#ifndef ATG_ENGINE_SIM_OFFLINE_COMMON_H
#define ATG_ENGINE_SIM_OFFLINE_COMMON_H

#include "../../include/engine.h"
#include "../../include/exhaust_system.h"
#include "../../include/impulse_response.h"
#include "../../include/simulator.h"
#include "../../include/synthesizer.h"
#include "../../include/transmission.h"
#include "../../include/units.h"
#include "../../include/vehicle.h"
#include "../../scripting/include/compiler.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace offline {

    inline bool readWav16(const std::string &path, std::vector<int16_t> *out) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;

        char riff[12];
        f.read(riff, 12);
        if (!f || std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(riff + 8, "WAVE", 4) != 0) {
            return false;
        }

        uint16_t channels = 1, bits = 16;
        while (f) {
            char id[4];
            uint32_t size = 0;
            f.read(id, 4);
            f.read(reinterpret_cast<char *>(&size), 4);
            if (!f) break;

            if (std::memcmp(id, "fmt ", 4) == 0) {
                std::vector<char> fmt(size);
                f.read(fmt.data(), size);
                std::memcpy(&channels, fmt.data() + 2, 2);
                std::memcpy(&bits, fmt.data() + 14, 2);
            }
            else if (std::memcmp(id, "data", 4) == 0) {
                if (bits != 16) return false;
                std::vector<int16_t> raw(size / 2);
                f.read(reinterpret_cast<char *>(raw.data()), size);
                out->clear();
                for (size_t i = 0; i + channels <= raw.size(); i += channels) {
                    out->push_back(raw[i]);
                }
                return true;
            }
            else {
                f.seekg(size + (size & 1), std::ios::cur);
            }
        }

        return false;
    }

    struct Loaded {
        Engine *engine = nullptr;
        Vehicle *vehicle = nullptr;
        Transmission *transmission = nullptr;
        Simulator *simulator = nullptr;
    };

    // Compiles a complete engine script (one that calls main() or run(...)
    // itself, like the ones made to be pasted into assets/). Moves the
    // working directory to the assets folder, where the scripts' imports
    // resolve. ES_PIPES=1 / 0 forces the exhaust pipe model on or off.
    inline bool load(const char *path, Loaded *out) {
        std::error_code error;
        const std::string file = std::filesystem::canonical(path, error).generic_string();
        if (error) {
            std::printf("nao achei %s\n", path);
            return false;
        }

        std::filesystem::current_path(ES_DIR, error);
        if (error) {
            std::printf("nao achei a pasta %s\n", ES_DIR);
            return false;
        }

        es_script::Compiler compiler;
        compiler.initialize();
        if (!compiler.compile(file.c_str())) {
            std::ifstream f("error_log.log");
            std::cout << "ERRO DE COMPILACAO\n" << f.rdbuf();
            return false;
        }

        const es_script::Compiler::Output output = compiler.execute();
        compiler.destroy();
        out->engine = output.engine;
        out->vehicle = output.vehicle;
        out->transmission = output.transmission;
        if (out->engine == nullptr || out->vehicle == nullptr || out->transmission == nullptr) {
            std::ifstream f("error_log.log");
            std::cout << "SEM MOTOR/VEICULO/CAMBIO\n" << f.rdbuf();
            return false;
        }

        out->engine->calculateDisplacement();
        if (const char *v = std::getenv("ES_PIPES")) {
            out->engine->setExhaustPipeModel(std::atoi(v) != 0);
        }

        out->simulator = out->engine->createSimulator(out->vehicle, out->transmission);
        out->simulator->setSimulationFrequency(static_cast<int>(out->engine->getSimulationFrequency()));
        return true;
    }

    // Audio settings from the script, as the app applies them, and the
    // exhaust impulse responses
    inline bool setupAudio(const Loaded &l) {
        Synthesizer &synth = l.simulator->synthesizer();
        Synthesizer::AudioParameters params = synth.getAudioParameters();
        params.inputSampleNoise = static_cast<float>(l.engine->getInitialJitter());
        params.airNoise = static_cast<float>(l.engine->getInitialNoise());
        params.dF_F_mix = static_cast<float>(l.engine->getInitialHighFrequencyGain());
        params.exhaustRasp = static_cast<float>(l.engine->getInitialExhaustRasp());
        params.exhaustResonance = static_cast<float>(l.engine->getInitialExhaustResonance());
        params.intakeVolume = static_cast<float>(l.engine->getInitialIntakeVolume());
        params.mechanicalVolume = static_cast<float>(l.engine->getInitialMechanicalVolume());
        synth.setAudioParameters(params);

        for (int i = 0; i < l.engine->getExhaustSystemCount(); ++i) {
            ImpulseResponse *response = l.engine->getExhaustSystem(i)->getImpulseResponse();
            std::vector<int16_t> ir;
            if (!readWav16(response->getFilename(), &ir)) {
                std::printf("SEM IMPULSE RESPONSE %s\n", response->getFilename().c_str());
                return false;
            }

            synth.initializeImpulseResponse(
                ir.data(), static_cast<unsigned int>(ir.size()), static_cast<float>(response->getVolume()), i);
        }

        return true;
    }

    // For tools that don't listen: drops the frame's synthesizer input
    // (call before Simulator::endFrame)
    inline void discardAudioInput(Simulator *simulator) {
        Synthesizer &synth = simulator->synthesizer();
        synth.m_inputSamplesRead =
            static_cast<int>(synth.m_inputChannels[0].data[Synthesizer::Stream_Pressure].size());
    }

} /* namespace offline */

#endif /* ATG_ENGINE_SIM_OFFLINE_COMMON_H */
