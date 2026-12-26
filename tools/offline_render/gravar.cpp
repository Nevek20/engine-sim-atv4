// engine-sim-gravar: records an engine's sound loops for a game, with the
// dyno holding each rpm. Same procedure and output as the recorder of the
// ATV Offroad Fury 4 remake (tools/engine_sim_dyno/gravar.cpp there), whose
// loop script (tools/gravar_loops.py) cuts and levels the loops, but with
// this version's synthesizer.
//
//   engine-sim-gravar <engine.mr> <out dir> [rpm step] [first rpm]
//
// Writes, as float32 mono 44100 Hz:
//   lenta.f32      idle
//   on_RRRR.f32    throttle wide open, the dyno holding RRRR rpm
//   off_RRRR.f32   throttle closed, the engine dragged at RRRR rpm
// The sound is taken before the automatic gain stages (see
// Synthesizer::setRawOutput), so the recordings keep their real difference
// in loudness. No afterfire pops (a loop would repeat the same pop every
// few seconds; ES_AFTERFIRE puts them back). One line per recording on
// stdout:
//   <lenta|on|off> <rpm> <measured rpm> <samples>

#include "offline_common.h"

#include "../../include/ignition_module.h"

namespace {

offline::Loaded loaded;

// One frame. With `out`, keeps the frame's sound.
void frame(std::vector<float> *out) {
    Simulator *sim = loaded.simulator;
    Synthesizer &synth = sim->synthesizer();
    sim->startFrame(1 / 120.0);
    while (sim->simulateStep()) {}
    sim->endFrame();

    if (synth.m_inputChannels[0].data[Synthesizer::Stream_Pressure].size() > 0) {
        synth.renderAudio();
    }

    // The leveled output is not used; keep its buffer from filling up
    static std::vector<int16_t> scratch;
    const int available = static_cast<int>(synth.m_audioBuffer.size());
    if (available > 0) {
        if (static_cast<int>(scratch.size()) < available) scratch.resize(available);
        sim->readAudioOutput(available, scratch.data());
    }

    if (out != nullptr) {
        out->insert(out->end(), synth.m_rawSamples.begin(), synth.m_rawSamples.end());
    }
    synth.m_rawSamples.clear();
}

void run(double seconds, std::vector<float> *out = nullptr, double *rpm = nullptr) {
    const int frames = static_cast<int>(seconds * 120 + 0.5);
    double sum = 0;
    for (int i = 0; i < frames; ++i) {
        frame(out);
        sum += loaded.engine->getRpm();
    }
    if (rpm != nullptr) *rpm = sum / frames;
}

void save(const std::string &path, const std::vector<float> &samples) {
    FILE *f = std::fopen(path.c_str(), "wb");
    std::fwrite(samples.data(), sizeof(float), samples.size(), f);
    std::fclose(f);
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 3) {
        std::printf("uso: engine-sim-gravar arquivo.mr pasta_saida [passo_rpm] [rpm_min]\n");
        return 1;
    }

    std::error_code error;
    const std::string dir = std::filesystem::canonical(argv[2], error).string();
    if (error) {
        std::printf("caminho invalido %s\n", argv[2]);
        return 1;
    }
    const int step = argc > 3 ? std::atoi(argv[3]) : 500;
    const int firstRpm = argc > 4 ? std::atoi(argv[4]) : 1000;

    if (!offline::load(argv[1], &loaded)) return 1;
    if (!offline::setupAudio(loaded)) return 1;
    Engine *e = loaded.engine;
    const char *afterfire = std::getenv("ES_AFTERFIRE");
    e->setAfterfire((afterfire != nullptr) ? std::atof(afterfire) : 0.0);
    Simulator *sim = loaded.simulator;
    sim->synthesizer().setRawOutput(true);

    // Start and idle
    e->getIgnitionModule()->m_enabled = true;
    e->setSpeedControl(0.0);
    sim->m_starterMotor.m_enabled = true;
    run(1.0);
    sim->m_starterMotor.m_enabled = false;
    run(3.0);

    std::vector<float> samples;
    double rpm;
    run(3.0, &samples, &rpm);
    save(dir + "/lenta.f32", samples);
    std::printf("lenta 0 %.0f %zu\n", rpm, samples.size());
    std::fflush(stdout);

    const double redline = units::toRpm(e->getRedline());
    sim->m_dyno.m_enabled = true;
    sim->m_dyno.m_hold = true;
    for (int mode = 0; mode < 2; ++mode) {
        const char *name = (mode == 0) ? "on" : "off";
        e->setSpeedControl(mode == 0 ? 1.0 : 0.0);
        for (int r = firstRpm; r <= static_cast<int>(redline + 1); r += step) {
            sim->m_dyno.m_rotationSpeed = units::rpm(r);
            run(1.5);
            samples.clear();
            run(3.0, &samples, &rpm);

            char file[64];
            std::snprintf(file, sizeof(file), "/%s_%04d.f32", name, r);
            save(dir + file, samples);
            std::printf("%s %d %.0f %zu\n", name, r, rpm, samples.size());
            std::fflush(stdout);
        }
    }

    return 0;
}
