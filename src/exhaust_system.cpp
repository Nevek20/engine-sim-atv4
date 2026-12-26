#include "../include/exhaust_system.h"

#include "../include/units.h"
#include "../include/pipe_network.h"

#include <algorithm>

ExhaustSystem::ExhaustSystem() {
    m_primaryFlowRate = 0;
    m_outletFlowRate = 0;
    m_collectorCrossSectionArea = 0;
    m_length = 0;
    m_primaryTubeLength = 0;
    m_audioVolume = 0;
    m_velocityDecay = 0;
    m_silencer = 0;
    m_flow = 0;
    m_index = -1;
    m_impulseResponse = nullptr;
    m_pipeModel = false;
    m_outletVolume = 0;
    m_pipeClock = nullptr;
}

ExhaustSystem::~ExhaustSystem() {
    /* void */
}

void ExhaustSystem::initialize(const Parameters &params) {
    const double systemWidth = std::sqrt(params.collectorCrossSectionArea);
    const double volume = params.collectorCrossSectionArea * params.length;
    const double systemLength = params.length;
    m_system.initialize(
            units::pressure(1.0, units::atm),
            volume,
            units::celcius(25.0));
    m_system.setGeometry(
        systemLength,
        systemWidth,
        1.0,
        0.0);

    m_atmosphere.initialize(
        units::pressure(1.0, units::atm),
        units::volume(1000.0, units::m3),
        units::celcius(25.0));
    m_atmosphere.setGeometry(
        units::distance(10.0, units::m),
        units::distance(10.0, units::m),
        1.0,
        0.0);

    m_primaryFlowRate = params.primaryFlowRate;
    m_audioVolume = params.audioVolume;
    m_outletFlowRate = params.outletFlowRate;
    m_collectorCrossSectionArea = params.collectorCrossSectionArea;
    m_velocityDecay = params.velocityDecay;
    m_silencer = params.silencer;
    m_impulseResponse = params.impulseResponse;
    m_length = params.length;
    m_primaryTubeLength = params.primaryTubeLength;
}

void ExhaustSystem::destroy() {
    /* void */
}

void ExhaustSystem::enablePipeModel(double junctionVolume, pipe_network::Clock *clock) {
    m_pipeClock = clock;
    const double area = std::max(m_collectorCrossSectionArea, units::area(1.0, units::cm2));
    m_system.initialize(
        units::pressure(1.0, units::atm),
        junctionVolume,
        units::celcius(25.0));
    m_system.setGeometry(
        junctionVolume / area,
        std::sqrt(area),
        1.0,
        0.0);

    GasPipe::Parameters params = pipe_network::defaultParameters();
    params.length = std::max(m_length, units::distance(5.0, units::cm));
    params.area = area;
    params.wallTemperature = units::celcius(150.0);
    params.absorption = m_silencer;
    m_tailpipe.initialize(params, units::pressure(1.0, units::atm), units::celcius(25.0));

    m_pipeModel = true;
    m_outletVolume = 0;
}

double ExhaustSystem::takeOutletVolume() {
    const double volume = m_outletVolume;
    m_outletVolume = 0;
    return volume;
}

void ExhaustSystem::process(double dt) {
    if (m_pipeModel) {
        pipe_network::advance(&m_tailpipe, &m_system, nullptr, m_pipeClock);

        // Spread evenly over the fluid steps (the pipe runs every few)
        const double mass = m_tailpipe.getRightOutflow() * dt;
        m_outletVolume += mass / m_tailpipe.getCell(m_tailpipe.getCellCount() - 1).rho;
        m_flow = -mass / units::AirMolecularMass;

        m_system.dissipateExcessVelocity();
        m_system.updateVelocity(dt, m_velocityDecay);
        return;
    }

    GasSystem::Mix airMix;
    airMix.p_fuel = 0;
    airMix.p_inert = 1.0;
    airMix.p_o2 = 0.0;

    m_atmosphere.reset(units::pressure(1.0, units::atm), units::celcius(25.0), airMix);
    GasSystem::FlowParameters flowParams;
    flowParams.crossSectionArea_0 = m_collectorCrossSectionArea;
    flowParams.crossSectionArea_1 = units::area(10, units::m2);
    flowParams.direction_x = 1.0;
    flowParams.direction_y = 0.0;
    flowParams.dt = dt;
    flowParams.system_0 = &m_atmosphere;
    flowParams.system_1 = &m_system;
    flowParams.k_flow = m_outletFlowRate;

    m_flow = m_system.flow(flowParams);

    m_system.dissipateExcessVelocity();
    m_system.updateVelocity(dt, m_velocityDecay);
}
