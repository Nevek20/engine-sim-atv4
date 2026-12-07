// engine-sim-dyno: dynamometer without a window. Compiles an engine script,
// measures the idle speed and the full throttle power curve (the dyno holds
// each rpm). Same output as the dyno of the ATV Offroad Fury 4 remake
// (tools/engine_sim_dyno there), which its tuning script reads.
//
//   engine-sim-dyno <engine.mr> [lenta] [rpm step]
//
// "lenta": idle only.

#include "offline_common.h"

#include "../../include/ignition_module.h"

namespace {

void run(Simulator *simulator, double seconds) {
    const int frames = static_cast<int>(seconds * 60);
    for (int f = 0; f < frames; ++f) {
        simulator->startFrame(1 / 60.0);
        while (simulator->simulateStep()) {}
        offline::discardAudioInput(simulator);
        simulator->endFrame();
    }
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 2) {
        std::printf("uso: engine-sim-dyno arquivo.mr [lenta] [passo_rpm]\n");
        return 1;
    }

    offline::Loaded l;
    if (!offline::load(argv[1], &l)) return 1;
    Engine *e = l.engine;
    Simulator *sim = l.simulator;

    const bool idleOnly = argc > 2 && std::string(argv[2]) == "lenta";
    e->getIgnitionModule()->m_enabled = true;
    e->setSpeedControl(0.0);
    sim->m_starterMotor.m_enabled = true;
    run(sim, 1.0);
    sim->m_starterMotor.m_enabled = false;
    run(sim, 4.0);

    double sum = 0, lo = 1E9, hi = 0;
    int n = 0;
    for (int k = 0; k < 120; ++k) {
        run(sim, 1 / 60.0);
        const double r = e->getRpm();
        sum += r;
        ++n;
        lo = std::min(lo, r);
        hi = std::max(hi, r);
    }
    std::printf("lenta %.0f rpm (min %.0f max %.0f)  cilindrada %.0f cc\n",
        sum / n, lo, hi, units::convert(e->getDisplacement(), units::cc));
    if (idleOnly) return 0;

    const double redline = units::toRpm(e->getRedline());
    sim->m_dyno.m_enabled = true;
    sim->m_dyno.m_hold = true;
    e->setSpeedControl(1.0);
    double peakHp = 0, rpmHp = 0, peakT = 0, rpmT = 0;
    const int step = argc > 3 ? std::atoi(argv[3]) : 500;
    for (int rpm = 1500; rpm <= static_cast<int>(redline + 1); rpm += step) {
        sim->m_dyno.m_rotationSpeed = units::rpm(rpm);
        run(sim, 1.2);
        double t = 0;
        int m = 0;
        for (int k = 0; k < 30; ++k) {
            run(sim, 1 / 60.0);
            t += sim->getFilteredDynoTorque();
            ++m;
        }
        t /= m;
        const double tNm = units::convert(t, units::Nm);
        const double hp = units::convert(t * units::rpm(rpm), units::hp);
        std::printf("  %5d rpm  %6.1f N.m  %6.1f hp\n", rpm, tNm, hp);
        if (hp > peakHp) { peakHp = hp; rpmHp = rpm; }
        if (tNm > peakT) { peakT = tNm; rpmT = rpm; }
    }
    std::printf("pico %.0f hp @ %.0f rpm, %.0f N.m @ %.0f rpm\n", peakHp, rpmHp, peakT, rpmT);
    return 0;
}
