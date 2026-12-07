#include "../include/pipe_network.h"

#include "../include/constants.h"
#include "../include/units.h"

#include <algorithm>
#include <cmath>

GasPipe::Parameters pipe_network::defaultParameters() {
    GasPipe::Parameters params;
    params.gamma = GasSystem::heatCapacityRatio(5);
    params.gasConstant = constants::R / units::AirMolecularMass;
    params.ambientTemperature = units::celcius(25.0);
    return params;
}

GasPipe::Reservoir pipe_network::reservoir(const GasSystem &box) {
    GasPipe::Reservoir r;
    r.p = box.pressure();
    r.T = box.temperature();
    const GasSystem::Mix mix = box.mix();
    r.y[0] = mix.p_fuel;
    r.y[1] = mix.p_o2;
    return r;
}

GasPipe::Reservoir pipe_network::atmosphere() {
    GasPipe::Reservoir r;
    r.p = units::pressure(1.0, units::atm);
    r.T = units::celcius(25.0);
    r.y[0] = 0.0;
    r.y[1] = 0.0;
    r.radiating = true;
    return r;
}

void pipe_network::apply(GasSystem *box, const GasPipe::EndFlux &flux) {
    if (box == nullptr) return;

    const double dn = -flux.mass / units::AirMolecularMass;
    GasSystem::Mix mix;
    if (flux.mass < 0) {
        const double mass = -flux.mass;
        mix.p_fuel = std::clamp(-flux.species[0] / mass, 0.0, 1.0);
        mix.p_o2 = std::clamp(-flux.species[1] / mass, 0.0, 1.0);
        mix.p_inert = std::max(0.0, 1.0 - mix.p_fuel - mix.p_o2);
    }

    box->exchange(dn, -flux.energy, mix);
}

double pipe_network::run(GasPipe *pipe, GasSystem *left, GasSystem *right, double dt) {
    const GasPipe::Reservoir air = atmosphere();
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / pipe->maxTimestep(0.8) - 1E-9)));
    const double h = dt / steps;

    double outflow = 0.0;
    for (int i = 0; i < steps; ++i) {
        const GasPipe::Reservoir l = (left != nullptr) ? reservoir(*left) : air;
        const GasPipe::Reservoir r = (right != nullptr) ? reservoir(*right) : air;

        GasPipe::EndFlux lf, rf;
        pipe->step(h, l, r, &lf, &rf);

        apply(left, lf);
        apply(right, rf);
        outflow -= rf.mass;
    }

    return outflow;
}

void pipe_network::Clock::tick(double dt) {
    pending += dt;
    if (pending + dt <= limit) {
        runTime = 0.0;
        return;
    }

    runTime = pending;
    pending = 0.0;
    limit = 1E9;
}

void pipe_network::Clock::report(double maxTimestep) {
    limit = std::min(limit, maxTimestep);
}

double pipe_network::advance(GasPipe *pipe, GasSystem *left, GasSystem *right, Clock *clock) {
    if (clock->runTime <= 0.0) {
        return 0.0;
    }

    const double outflow = run(pipe, left, right, clock->runTime);
    clock->report(pipe->maxTimestep(0.8));
    return outflow;
}
