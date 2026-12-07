// engine-sim-render: headless renderer for engine-sim.
//
// Loads an engine script (.mr), runs a scripted driving scenario through the
// physics simulation and the audio synthesizer, and writes the result to a
// 16-bit mono .wav file. Used to A/B test changes to the sound pipeline
// without the graphical application.
//
// Usage (run from the repository's assets/ folder so that ../es/ resolves):
//   engine-sim-render <engine.mr> <out.wav> [scenario] [seconds]
//
// Scenarios:
//   full  (default) start -> idle -> blips -> free rev -> dyno pull -> lift off
//   idle  start and idle
//   pull  start, then dyno pull to redline and lift off
//   limiter  start, then hold full throttle against the rev limiter and lift off
//   on:RPM / off:RPM  dyno holds RPM, throttle open / closed (like the game loops)
//
// The engine script must define `public node main` (all bundled engines do).

#include "../../include/engine.h"
#include "../../include/combustion_chamber.h"
#include "../../include/cylinder_head.h"
#include "../../include/intake.h"
#include "../../include/simulator.h"
#include "../../include/piston_engine_simulator.h"
#include "../../include/units.h"
#include "../../include/vehicle.h"
#include "../../include/transmission.h"
#include "../../scripting/include/compiler.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <functional>
#include <string>
#include <vector>

namespace {

bool readWav16(const std::string &path, std::vector<int16_t> *out) {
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
                out->push_back(raw[i]); // first channel only
            }
            return true;
        }
        else {
            f.seekg(size + (size & 1), std::ios::cur);
        }
    }

    return false;
}

void writeWav16(const std::string &path, const std::vector<int16_t> &samples, int sampleRate) {
    std::ofstream f(path, std::ios::binary);
    const uint32_t dataSize = static_cast<uint32_t>(samples.size() * 2);
    const uint32_t riffSize = 36 + dataSize;
    const uint16_t fmtTag = 1, channels = 1, bits = 16, blockAlign = 2;
    const uint32_t fmtSize = 16, byteRate = sampleRate * 2, sr = sampleRate;

    f.write("RIFF", 4); f.write(reinterpret_cast<const char *>(&riffSize), 4);
    f.write("WAVE", 4);
    f.write("fmt ", 4); f.write(reinterpret_cast<const char *>(&fmtSize), 4);
    f.write(reinterpret_cast<const char *>(&fmtTag), 2);
    f.write(reinterpret_cast<const char *>(&channels), 2);
    f.write(reinterpret_cast<const char *>(&sr), 4);
    f.write(reinterpret_cast<const char *>(&byteRate), 4);
    f.write(reinterpret_cast<const char *>(&blockAlign), 2);
    f.write(reinterpret_cast<const char *>(&bits), 2);
    f.write("data", 4); f.write(reinterpret_cast<const char *>(&dataSize), 4);
    f.write(reinterpret_cast<const char *>(samples.data()), dataSize);
}

struct Controls {
    double throttle = 0.0;
    bool starter = false;
    bool ignition = true;
    bool dyno = false;
    double dynoRpm = 0.0;
};

Controls scenario(const std::string &name, double t, double redline, bool running) {
    Controls c;
    // The key is turned a moment after the start, so the solenoid click is
    // not lost while the output leveler wakes up.
    // If it has not caught (still turning) 0.8 s after the first try, a second,
    // longer one (the ATVs crank at 1200 rpm, faster than some of them idle,
    // so the rpm alone does not tell while the starter turns).
    c.starter = (t >= 0.3 && t < 1.1) || (t >= 2.0 && t < 3.4 && !running);

    const double pullStart = (name == "pull") ? 2.5 : 10.0;
    const double pullLength = 6.0;
    const double pullFrom = 2000.0;
    const double pullTo = 0.92 * redline;

    if (name == "idle") return c;

    // on:RPM / off:RPM: like the game's loops, the dyno holds a fixed rpm with
    // the throttle wide open (on) or closed (off). Ramps there from idle.
    if (name.rfind("on:", 0) == 0 || name.rfind("off:", 0) == 0) {
        const bool on = (name[1] == 'n');
        const double target = std::atof(name.c_str() + name.find(':') + 1);
        if (t >= 2.5) {
            const double s = std::min(1.0, (t - 2.5) / 1.5);
            c.dyno = true;
            c.dynoRpm = 1000.0 + (target - 1000.0) * s;
            c.throttle = on ? 1.0 : 0.0;
        }
        return c;
    }

    if (name == "limiter") {
        // Free rev up to the rev limiter, hold it there, then lift off
        if (t >= 3.0 && t < 7.0) c.throttle = 1.0;
        return c;
    }

    if (name == "full") {
        if (t >= 3.0 && t < 3.25) c.throttle = 1.0;           // blip
        else if (t >= 4.5 && t < 4.8) c.throttle = 1.0;       // blip
        else if (t >= 6.0 && t < 7.2) c.throttle = 1.0;       // free rev, high rpm
        else if (t >= 7.2 && t < pullStart) c.throttle = 0.0; // overrun
    }

    if (t >= pullStart && t < pullStart + pullLength) {
        const double s = (t - pullStart) / pullLength;
        c.throttle = 1.0;
        c.dyno = true;
        c.dynoRpm = pullFrom + (pullTo - pullFrom) * s;
    }
    else if (t >= pullStart + pullLength && t < pullStart + pullLength + 2.5) {
        // Lift off while the dyno drags the engine down (engine braking).
        const double s = (t - pullStart - pullLength) / 2.5;
        c.throttle = 0.0;
        c.dyno = true;
        c.dynoRpm = pullTo + (1500.0 - pullTo) * s;
    }

    return c;
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 3) {
        std::fprintf(stderr,
            "usage: %s <engine.mr> <out.wav> [full|idle|pull|limiter] [seconds]\n", argv[0]);
        return 1;
    }

    const std::string enginePath = argv[1];
    const std::string outPath = argv[2];
    const std::string scenarioName = (argc > 3) ? argv[3] : "full";
    double duration = (argc > 4) ? std::atof(argv[4]) : 0.0;
    if (duration <= 0) {
        duration = (scenarioName == "idle") ? 4.0
            : (scenarioName == "pull") ? 12.0
            : (scenarioName == "limiter") ? 10.0
            : (scenarioName.find(':') != std::string::npos) ? 7.0
            : 20.0;
    }

    std::srand(1);

    // Generate a small main script next to the engine so relative imports work.
    const std::string mainPath =
        "__offline_render_main_" + std::to_string(std::hash<std::string>()(outPath)) + ".mr";
    {
        // A complete main script (ends with a top-level "main()" call, like
        // the files meant to be pasted into assets/main.mr) is compiled as
        // is; otherwise the engine file is imported and its main() called.
        std::ifstream in(enginePath);
        const std::string content(
            (std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        const bool completeScript =
            content.find("\nmain()") != std::string::npos
            || content.rfind("main()", 0) == 0;

        std::ofstream m(mainPath);
        if (completeScript) {
            m << content << "\n";
        }
        else {
            m << "import \"engine_sim.mr\"\n";
            m << "import \"" << enginePath << "\"\n";
            m << "main()\n";
        }
    }

    es_script::Compiler compiler;
    compiler.initialize();
    if (!compiler.compile(mainPath.c_str())) {
        std::fprintf(stderr, "Script compilation failed, see error_log.log\n");
        compiler.destroy();
        std::remove(mainPath.c_str());
        return 1;
    }

    const es_script::Compiler::Output output = compiler.execute();
    compiler.destroy();
    std::remove(mainPath.c_str());

    Engine *engine = output.engine;
    Vehicle *vehicle = output.vehicle;
    Transmission *transmission = output.transmission;
    if (engine == nullptr) {
        std::fprintf(stderr, "Script did not produce an engine\n");
        return 1;
    }

    if (vehicle == nullptr) {
        Vehicle::Parameters vehParams;
        vehParams.mass = units::mass(1597, units::kg);
        vehParams.diffRatio = 3.42;
        vehParams.tireRadius = units::distance(10, units::inch);
        vehParams.dragCoefficient = 0.25;
        vehParams.crossSectionArea = units::distance(6.0, units::foot) * units::distance(6.0, units::foot);
        vehParams.rollingResistance = 2000.0;
        vehicle = new Vehicle;
        vehicle->initialize(vehParams);
    }

    if (transmission == nullptr) {
        static const double gearRatios[] = { 2.97, 2.07, 1.43, 1.00, 0.84, 0.56 };
        Transmission::Parameters tParams;
        tParams.GearCount = 6;
        tParams.GearRatios = gearRatios;
        tParams.MaxClutchTorque = units::torque(1000.0, units::ft_lb);
        transmission = new Transmission;
        transmission->initialize(tParams);
    }

    engine->calculateDisplacement();
#ifndef ES_ORIGINAL_SYNTH
    // ES_PIPES=1: real exhaust pipes (1D) instead of boxes
    if (const char *v = std::getenv("ES_PIPES")) engine->setExhaustPipeModel(std::atoi(v) != 0);
#endif
    Simulator *simulator = engine->createSimulator(vehicle, transmission);
    simulator->setSimulationFrequency(static_cast<int>(engine->getSimulationFrequency()));

    Synthesizer &synth = simulator->synthesizer();
    Synthesizer::AudioParameters audioParams = synth.getAudioParameters();
    audioParams.inputSampleNoise = static_cast<float>(engine->getInitialJitter());
    audioParams.airNoise = static_cast<float>(engine->getInitialNoise());
    audioParams.dF_F_mix = static_cast<float>(engine->getInitialHighFrequencyGain());
#ifndef ES_ORIGINAL_SYNTH
    audioParams.exhaustRasp = static_cast<float>(engine->getInitialExhaustRasp());
    audioParams.exhaustResonance = static_cast<float>(engine->getInitialExhaustResonance());
    audioParams.intakeVolume = static_cast<float>(engine->getInitialIntakeVolume());
    audioParams.mechanicalVolume = static_cast<float>(engine->getInitialMechanicalVolume());
#endif

    // Optional overrides for A/B testing, e.g. ES_RASP=0 ES_INTAKE=2
    auto envOverride = [](const char *name, float *target) {
        const char *v = std::getenv(name);
        if (v != nullptr) *target = static_cast<float>(std::atof(v));
    };
#ifndef ES_ORIGINAL_SYNTH
    envOverride("ES_RASP", &audioParams.exhaustRasp);
    envOverride("ES_RESONANCE", &audioParams.exhaustResonance);
    envOverride("ES_INTAKE", &audioParams.intakeVolume);
    envOverride("ES_MECH", &audioParams.mechanicalVolume);
    envOverride("ES_COMPRESSION", &audioParams.levelerCompression);
    envOverride("ES_EXHAUST", &audioParams.exhaustVolume);
    envOverride("ES_STARTER", &audioParams.starterVolume);
#endif
    envOverride("ES_CONVOLUTION", &audioParams.convolution);
    envOverride("ES_JITTER", &audioParams.inputSampleNoise);
    envOverride("ES_HFGAIN", &audioParams.dF_F_mix);
    envOverride("ES_NOISE", &audioParams.airNoise);
#ifndef ES_ORIGINAL_SYNTH
    if (const char *v = std::getenv("ES_AFTERFIRE")) engine->setAfterfire(std::atof(v));
#endif
    synth.setAudioParameters(audioParams);

    for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *response = engine->getExhaustSystem(i)->getImpulseResponse();
        std::vector<int16_t> ir;
        if (!readWav16(response->getFilename(), &ir)) {
            std::fprintf(stderr, "Could not read impulse response: %s\n",
                response->getFilename().c_str());
            ir.assign(1, INT16_MAX);
        }

        synth.initializeImpulseResponse(
            ir.data(), static_cast<unsigned int>(ir.size()), static_cast<float>(response->getVolume()), i);
    }

    // The synthesizer pre-fills its output with one second of silence.
    std::vector<int16_t> scratch(44100 * 2);
    simulator->readAudioOutput(44100, scratch.data());

    std::vector<int16_t> audio;
    audio.reserve(static_cast<size_t>(duration * 44100) + 44100);

    const double frameDt = 1.0 / 120.0;
    const double redline = units::toRpm(engine->getRedline());
    double t = 0.0;
    double speedSetting = 0.0;
    double lastReport = -1.0;
    bool running = false;
    const bool probe = std::getenv("ENGINE_SIM_PROBE") != nullptr;
    double pr_q = 0, pr_dp = 0, pr_qin = 0, pr_qin_sum = 0; int pr_qin_n = 0;
    double pr_vmax = 0, pr_pcyl = 0, pr_fuel = 0, pr_exP = -1e9, pr_plmin = 1e12, pr_plmax = 0;
    double pr_vout = 0, pr_vout_sum = 0; int pr_vout_n = 0;

    std::printf("engine: %s  cylinders: %d  exhaust systems: %d  sim freq: %d Hz  redline: %.0f rpm\n",
        engine->getName().c_str(), engine->getCylinderCount(), engine->getExhaustSystemCount(),
        simulator->getSimulationFrequency(), redline);

    while (t < duration) {
        // Running = turning on its own with the starter off
        if (t >= 1.9 && !simulator->m_starterMotor.m_enabled && engine->getRpm() > 500.0) running = true;
        const Controls c = scenario(scenarioName, t, redline, running);

        speedSetting = c.throttle * 0.5 + speedSetting * 0.5;
        engine->setSpeedControl(speedSetting);
        engine->getIgnitionModule()->m_enabled = c.ignition;
        simulator->m_starterMotor.m_enabled = c.starter;
        simulator->m_dyno.m_enabled = c.dyno;
        simulator->m_dyno.m_hold = c.dyno;
        simulator->m_dyno.m_rotationSpeed = units::rpm(c.dynoRpm);

        simulator->startFrame(frameDt);
        const int steps = simulator->getFrameIterationCount();
        while (simulator->simulateStep()) {
#ifndef ES_ORIGINAL_SYNTH
            static FILE *trace = (std::getenv("ES_TRACE") != nullptr) ? std::fopen(std::getenv("ES_TRACE"), "w") : nullptr;
            static const double traceFrom = (std::getenv("ES_TRACE_FROM") != nullptr) ? std::atof(std::getenv("ES_TRACE_FROM")) : 5.0;
            if (trace != nullptr && t > traceFrom && t < traceFrom + 0.2) {
                CombustionChamber *ch = engine->getChamber(0);
                CylinderHead *hd = ch->getCylinderHead();
                const int ci = ch->getPiston()->getCylinderIndex();
                std::fprintf(trace, "%.7f %.4f %.0f %.0f %.0f %.5f %.5f %.0f %.0f %.4g",
                    t + simulator->getCurrentIteration() * simulator->getTimestep(),
                    engine->getOutputCrankshaft()->getCycleAngle(),
                    ch->m_system.pressure(), ch->m_exhaustRunnerAndPrimary.pressure(),
                    ch->m_intakeRunnerAndManifold.pressure(),
                    hd->exhaustValveLift(ci), hd->intakeValveLift(ci),
                    engine->getExhaustSystem(0)->getSystem()->pressure(), ch->m_system.temperature(),
                    ch->m_system.mix().p_inert);
                if (ch->isPipeModel()) {
                    GasPipe &pp = ch->m_primaryPipe;
                    const int n = pp.getCellCount();
                    GasPipe &tp = engine->getExhaustSystem(0)->getTailpipe();
                    const int m = tp.getCellCount();
                    std::fprintf(trace, " %.0f %.0f %.0f %.1f %.0f %.0f %.2f",
                        pp.getCell(0).p, pp.getCell(n / 2).p, pp.getCell(n - 1).p, pp.getCell(0).u,
                        tp.getCell(0).p, tp.getCell(m / 2).p, tp.getCell(m - 1).u);
                }
                std::fprintf(trace, "\n");
            }
#endif
            if (probe) {
                const double dt = simulator->getTimestep();
                for (int i = 0; i < engine->getCylinderCount(); ++i) {
                    CombustionChamber *ch = engine->getChamber(i);
                    const double c = ch->m_system.n() / ch->m_system.volume();
                    const double A = ch->getCylinderHead()->getExhaustRunnerCrossSectionArea();
                    const double v = std::abs(ch->getLastTimestepExhaustFlow() / dt) / (c * A);
                    pr_vmax = std::max(pr_vmax, v);
                    const double rho = c * 0.029;
                    const double q = 0.5 * rho * v * v;
                    const double dP = std::max(0.0, ch->m_system.pressure() - ch->m_exhaustRunnerAndPrimary.pressure());
                    const double flowOn = (ch->getLastTimestepExhaustFlow() != 0.0) ? 1.0 : 0.0;
                    pr_q = std::max(pr_q, q);
                    pr_dp = std::max(pr_dp, dP * flowOn);
                    pr_pcyl = std::max(pr_pcyl, ch->m_system.pressure());
                    const GasSystem::Mix mx = ch->m_exhaustRunnerAndPrimary.mix();
                    pr_fuel = std::max(pr_fuel, mx.p_fuel);
                    pr_exP = std::max(pr_exP, ch->m_exhaustRunnerAndPrimary.pressure() - units::pressure(1.0, units::atm));
                }
                {
                    // Tailpipe outlet velocity of the first exhaust system
                    ExhaustSystem *ex = engine->getExhaustSystem(0);
                    GasSystem *gs = ex->getSystem();
                    const double fdt = dt / static_cast<PistonEngineSimulator *>(simulator)->getFluidSimulationSteps();
                    const double conc = gs->n() / gs->volume();
                    double v = std::abs(ex->getFlow()) / fdt / (conc * ex->getCollectorCrossSectionArea());
#ifndef ES_ORIGINAL_SYNTH
                    if (ex->isPipeModel()) {
                        GasPipe &tp = ex->getTailpipe();
                        v = std::abs(tp.getCell(tp.getCellCount() - 1).u);
                    }
#endif
                    pr_vout = std::max(pr_vout, v);
                    pr_vout_sum += v; ++pr_vout_n;
                }
                for (int i = 0; i < engine->getIntakeCount(); ++i) {
                    Intake *in = engine->getIntake(i);
                    const double fdt = dt / 8;
                    const double cAir = units::pressure(1.0, units::atm) / (constants::R * units::celcius(25.0));
                    const double vIn = std::abs(in->m_flow) / fdt / (cAir * in->getPlenumCrossSectionArea());
                    const double qIn = 0.5 * cAir * 0.029 * vIn * vIn;
                    pr_qin = std::max(pr_qin, qIn);
                    pr_qin_sum += qIn; ++pr_qin_n;
                    const double p = engine->getIntake(i)->m_system.pressure();
                    pr_plmin = std::min(pr_plmin, p); pr_plmax = std::max(pr_plmax, p);
                }
            }
        }
        simulator->endFrame();

#ifndef ES_ORIGINAL_SYNTH
        if (synth.m_inputChannels[0].data[Synthesizer::Stream_Pressure].size() > 0) {
#else
        if (synth.m_inputChannels[0].data.size() > 0) {
#endif
            synth.renderAudio();
        }

        const int available = static_cast<int>(synth.m_audioBuffer.size());
        if (available > 0) {
            if ((int)scratch.size() < available) scratch.resize(available);
            simulator->readAudioOutput(available, scratch.data());
            audio.insert(audio.end(), scratch.begin(), scratch.begin() + available);
        }

        t += steps * simulator->getTimestep();

        if (t - lastReport >= 1.0) {
            lastReport = t;
            std::printf("t=%5.2fs rpm=%6.0f throttle=%.2f dyno=%s\n",
                t, engine->getRpm(), c.throttle, c.dyno ? "on" : "off");
#ifndef ES_ORIGINAL_SYNTH
            if (probe) {
                std::printf("   rasp: F=%.0f Hz env=%.3g  pipe: T=%.0f K round trip=%.2f ms\n",
                    synth.m_filters[0].turbulenceFrequency.value(), synth.m_filters[0].turbulenceEnvelope.value(),
                    synth.m_filters[0].pipeTemperature, 1000.0f * synth.m_filters[0].pipe.getDelaySeconds());
                std::printf("   gains: exhaust=%.3g intake=%.3g mech=%.3g master=%.3g\n",
                    synth.m_exhaustBus.getAttenuation(), synth.m_intakeBus.getAttenuation(),
                    synth.m_mechanicalBus.getAttenuation(), synth.m_levelingFilter.getAttenuation());
            }
#endif
            if (probe) {
                std::printf("   vmax=%.0f m/s  q=%.1f kPa  dP=%.1f kPa  pcyl=%.2f MPa  exP=%.1f kPa  plenum=[%.1f..%.1f] kPa\n",
                    pr_vmax, pr_q / 1e3, pr_dp / 1e3, pr_pcyl / 1e6, pr_exP / 1e3, pr_plmin / 1e3, pr_plmax / 1e3);
                std::printf("   intake q: max=%.3f kPa mean=%.3f kPa\n", pr_qin / 1e3, pr_qin_sum / std::max(1, pr_qin_n) / 1e3);
                {
                    // Air drawn in, against the displacement filled with air
                    // at 25 C and 1 atm (volumetric efficiency)
                    const double air = engine->getIntakeFlowRate() * units::AirMolecularMass;
                    const double ideal = engine->getDisplacement() * std::abs(engine->getRpm()) / 120.0
                        * units::pressure(1.0, units::atm) / (constants::R * units::celcius(25.0))
                        * units::AirMolecularMass;
                    std::printf("   air: %.1f g/s  volumetric efficiency %.0f%%\n",
                        air * 1E3, (ideal > 0) ? 100.0 * air / ideal : 0.0);
                }
                std::printf("   tailpipe v: max=%.1f m/s mean=%.1f m/s\n", pr_vout, pr_vout_sum / std::max(1, pr_vout_n));
                std::printf("   dyno torque=%.1f N m  power=%.2f kW\n",
                    simulator->getFilteredDynoTorque(), simulator->getDynoPower() / 1000.0);
#ifndef ES_ORIGINAL_SYNTH
                if (engine->getExhaustSystem(0)->isPipeModel()) {
                    CombustionChamber *ch = engine->getChamber(0);
                    GasPipe &pp = ch->m_primaryPipe;
                    GasPipe &tp = engine->getExhaustSystem(0)->getTailpipe();
                    GasSystem *jb = engine->getExhaustSystem(0)->getSystem();
                    std::printf("   pipes: port T=%.0f K | primary T in/mid/out=%.0f/%.0f/%.0f K wall=%.0f K"
                        " | junction p=%.1f kPa T=%.0f K | tail T=%.0f/%.0f K wall=%.0f K\n",
                        ch->m_exhaustRunnerAndPrimary.temperature(),
                        pp.getTemperature(0), pp.getTemperature(pp.getCellCount() / 2),
                        pp.getTemperature(pp.getCellCount() - 1), pp.getWallTemperature(),
                        jb->pressure() / 1000.0, jb->temperature(),
                        tp.getTemperature(0), tp.getTemperature(tp.getCellCount() - 1), tp.getWallTemperature());
                }
#endif
                pr_vout = pr_vout_sum = 0; pr_vout_n = 0;
                pr_q = pr_dp = 0; pr_qin = 0; pr_qin_sum = 0; pr_qin_n = 0;
                pr_vmax = pr_pcyl = pr_fuel = pr_plmax = 0; pr_exP = -1e9; pr_plmin = 1e12;
            }
        }
    }

    writeWav16(outPath, audio, 44100);
    std::printf("wrote %s (%.2f s)\n", outPath.c_str(), audio.size() / 44100.0);

    simulator->releaseSimulation();
    delete simulator;

    return 0;
}
