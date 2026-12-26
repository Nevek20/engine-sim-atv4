#include "../include/piston_engine_simulator.h"

#include "../include/constants.h"
#include "../include/units.h"
#include "../include/utilities.h"
#include "../include/intake.h"
#include "../include/pipe_network.h"

#include <cmath>
#include <assert.h>
#include <chrono>
#include <set>
#include <vector>

namespace {
    // Header primaries (digital waveguides at the simulation rate)
    constexpr float HeaderValveClosedReflection = 0.9f; // closed valve: rigid end
    constexpr float HeaderValveOpenReflection = 0.5f;   // open valve: the cylinder soaks up part of it
    constexpr float HeaderLoss = 0.92f;                 // wall friction, per pass
    constexpr double HeaderLossCutoff = 3000.0;         // [Hz] friction takes the highs
    constexpr double HeaderValveSmoothing = 0.0005;     // [s]
    constexpr double HeaderHeatingTime = 0.8;           // [s]
    constexpr double HeaderCoolingTime = 3.0;           // [s]
}

PistonEngineSimulator::PistonEngineSimulator() {
    m_engine = nullptr;
    m_transmission = nullptr;
    m_vehicle = nullptr;
    m_headers = nullptr;
    m_exhaustAcoustics = nullptr;
    m_acousticsFrequency = 0.0;
    m_headerResonance = 1.0f;
    m_acousticsCounter = 0;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_crankshaftLinks = nullptr;

    m_exhaustInputStaging = nullptr;
    m_lastExhaustValveLift = nullptr;
    m_lastIntakeValveLift = nullptr;
    m_afterfire = nullptr;
    m_exhaustHeat = 0.0;
    m_starterArmature = 0.0;
    m_starterLoad = 0.0;
    m_afterfireNoise.seed(0xA5F1E2Du);

    m_derivativeFilter.m_dt = 1.0;
    m_fluidSimulationSteps = 8;
}

PistonEngineSimulator::~PistonEngineSimulator() {
    assert(m_crankConstraints == nullptr);
    assert(m_cylinderWallConstraints == nullptr);
    assert(m_linkConstraints == nullptr);
    assert(m_crankshaftFrictionConstraints == nullptr);
    assert(m_exhaustInputStaging == nullptr);
    assert(m_headers == nullptr);
    assert(m_exhaustAcoustics == nullptr);
}

void PistonEngineSimulator::loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission) {
    Simulator::loadSimulation(engine, vehicle, transmission);

    m_engine = engine;
    m_vehicle = vehicle;
    m_transmission = transmission;

    const int crankCount = m_engine->getCrankshaftCount();
    const int cylinderCount = m_engine->getCylinderCount();
    const int linkCount = cylinderCount * 2;

    if (crankCount <= 0) return;

    m_crankConstraints = new atg_scs::FixedPositionConstraint[crankCount];
    m_cylinderWallConstraints = new atg_scs::LineConstraint[cylinderCount];
    m_linkConstraints = new atg_scs::LinkConstraint[linkCount];
    m_crankshaftFrictionConstraints = new atg_scs::RotationFrictionConstraint[crankCount];
    m_crankshaftLinks = new atg_scs::ClutchConstraint[crankCount - 1];
    m_headers = new HeaderPipe[cylinderCount];
    m_exhaustAcoustics = new ExhaustAcoustics[m_engine->getExhaustSystemCount()];
    m_lastExhaustValveLift = new double[cylinderCount];
    m_lastIntakeValveLift = new double[cylinderCount];
    m_afterfire = new AfterfireState[cylinderCount];
    for (int i = 0; i < cylinderCount; ++i) {
        m_lastExhaustValveLift[i] = 0.0;
        m_lastIntakeValveLift[i] = 0.0;
    }

    const double ks = 5000;
    const double kd = 10;

    for (int i = 0; i < crankCount; ++i) {
        Crankshaft *outputShaft = m_engine->getCrankshaft(0);
        Crankshaft *crankshaft = m_engine->getCrankshaft(i);

        m_crankConstraints[i].setBody(&crankshaft->m_body);
        m_crankConstraints[i].setWorldPosition(
            crankshaft->getPosX(),
            crankshaft->getPosY());
        m_crankConstraints[i].setLocalPosition(0.0, 0.0);
        m_crankConstraints[i].m_kd = kd;
        m_crankConstraints[i].m_ks = ks;

        crankshaft->m_body.p_x = crankshaft->getPosX();
        crankshaft->m_body.p_y = crankshaft->getPosY();
        crankshaft->m_body.theta = 0;
        crankshaft->m_body.m =
            crankshaft->getMass() + crankshaft->getFlywheelMass();
        crankshaft->m_body.I = crankshaft->getMomentOfInertia();

        m_crankshaftFrictionConstraints[i].m_minTorque = -crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].m_maxTorque = crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].setBody(&m_engine->getCrankshaft(i)->m_body);

        m_system->addRigidBody(&m_engine->getCrankshaft(i)->m_body);
        m_system->addConstraint(&m_crankConstraints[i]);
        m_system->addConstraint(&m_crankshaftFrictionConstraints[i]);

        if (crankshaft != outputShaft) {
            atg_scs::ClutchConstraint *crankLink = &m_crankshaftLinks[i - 1];
            crankLink->setBody1(&outputShaft->m_body);
            crankLink->setBody2(&crankshaft->m_body);

            m_system->addConstraint(crankLink);
        }
    }

    m_transmission->addToSystem(m_system, &m_vehicleMass, m_vehicle, m_engine);
    m_vehicle->addToSystem(m_system, &m_vehicleMass);

    m_vehicleDrag.initialize(&m_vehicleMass, m_vehicle);
    m_system->addConstraint(&m_vehicleDrag);

    m_vehicleMass.reset();
    m_vehicleMass.m = 1.0;
    m_vehicleMass.I = 1.0;
    m_system->addRigidBody(&m_vehicleMass);

    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        ConnectingRod *connectingRod = piston->getRod();

        CylinderBank *bank = piston->getCylinderBank();
        const double dx = std::cos(bank->getAngle() + constants::pi / 2);
        const double dy = std::sin(bank->getAngle() + constants::pi / 2);

        m_cylinderWallConstraints[i].setBody(&piston->m_body);
        m_cylinderWallConstraints[i].m_dx = dx;
        m_cylinderWallConstraints[i].m_dy = dy;
        m_cylinderWallConstraints[i].m_local_x = 0.0;
        m_cylinderWallConstraints[i].m_local_y = piston->getWristPinLocation();
        m_cylinderWallConstraints[i].m_p0_x = bank->getX();
        m_cylinderWallConstraints[i].m_p0_y = bank->getY();
        m_cylinderWallConstraints[i].m_ks = ks;
        m_cylinderWallConstraints[i].m_kd = kd;

        piston->setCylinderConstraint(&m_cylinderWallConstraints[i]);

        m_linkConstraints[i * 2 + 0].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 0].setBody2(&piston->m_body);
        m_linkConstraints[i * 2 + 0]
            .setLocalPosition1(0.0, connectingRod->getLittleEndLocal());
        m_linkConstraints[i * 2 + 0].setLocalPosition2(0.0, piston->getWristPinLocation());
        m_linkConstraints[i * 2 + 0].m_ks = ks;
        m_linkConstraints[i * 2 + 0].m_kd = kd;

        double journal_x = 0.0, journal_y = 0.0;
        if (connectingRod->getMasterRod() == nullptr) {
            Crankshaft *crankshaft = connectingRod->getCrankshaft();
            crankshaft->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&crankshaft->m_body);
        }
        else {
            connectingRod->getMasterRod()->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&connectingRod->getMasterRod()->m_body);
        }

        m_linkConstraints[i * 2 + 1].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition1(0.0, connectingRod->getBigEndLocal());
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition2(journal_x, journal_y);
        m_linkConstraints[i * 2 + 1].m_ks = ks;
        m_linkConstraints[i * 2 + 0].m_kd = kd;

        piston->m_body.m = piston->getMass();
        piston->m_body.I = 1.0;

        connectingRod->m_body.m = connectingRod->getMass();
        connectingRod->m_body.I = connectingRod->getMomentOfInertia();

        m_system->addRigidBody(&piston->m_body);
        m_system->addRigidBody(&connectingRod->m_body);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 0]);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 1]);
        m_system->addConstraint(&m_cylinderWallConstraints[i]);
        m_system->addForceGenerator(m_engine->getChamber(i));
    }

    m_dyno.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_system->addConstraint(&m_dyno);

    m_starterMotor.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_starterMotor.m_maxTorque = m_engine->getStarterTorque();
    m_starterMotor.m_rotationSpeed = -m_engine->getStarterSpeed();
    m_system->addConstraint(&m_starterMotor);

    placeAndInitialize();
    initializeSynthesizer();

    // Exhaust pipe geometry for the synthesizer's tube resonance: from the
    // exhaust valve (average header primary of the cylinders feeding this
    // system) to the tailpipe.
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        double headerLength = 0.0;
        int cylinders = 0;
        for (int j = 0; j < m_engine->getCylinderCount(); ++j) {
            Piston *piston = m_engine->getChamber(j)->getPiston();
            CylinderHead *head = m_engine->getChamber(j)->getCylinderHead();
            if (head->getExhaustSystem(piston->getCylinderIndex()) != exhaust) continue;
            headerLength += head->getHeaderPrimaryLength(piston->getCylinderIndex());
            ++cylinders;
        }

        const double length = exhaust->getLength() + ((cylinders > 0) ? headerLength / cylinders : 0.0);
        const double radius = std::sqrt(exhaust->getCollectorCrossSectionArea() / constants::pi);
        synthesizer().setExhaustPipe(
            exhaust->getIndex(),
            static_cast<float>(units::convert(length, units::m)),
            static_cast<float>(units::convert(radius, units::m)));
    }

    if (m_exhaustPipeModel) {
        enableExhaustPipeModel();
    }
}

void PistonEngineSimulator::enableExhaustPipeModel() {
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);

        // Where the primaries merge: about one diameter of the wider of the
        // collector and the primaries together
        double primaryArea = 0.0;
        for (int j = 0; j < cylinderCount; ++j) {
            Piston *piston = m_engine->getChamber(j)->getPiston();
            CylinderHead *head = m_engine->getChamber(j)->getCylinderHead();
            if (head->getExhaustSystem(piston->getCylinderIndex()) != exhaust) continue;
            primaryArea += head->getExhaustRunnerCrossSectionArea();
        }

        const double area = std::max(primaryArea, exhaust->getCollectorCrossSectionArea());
        const double diameter = std::sqrt(4 * area / constants::pi);
        exhaust->enablePipeModel(area * diameter, &m_pipeClock);
        synthesizer().setExhaustPipeSimulated(exhaust->getIndex(), true);
    }

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->enablePipeModel(&m_pipeClock);
    }
}

double PistonEngineSimulator::getAverageOutputSignal() const {
    double sum = 0.0;
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        sum += m_engine->getExhaustSystem(i)->getSystem()->pressure();
    }

    return sum / m_engine->getExhaustSystemCount();
}

void PistonEngineSimulator::placeAndInitialize() {
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        ConnectingRod *rod = m_engine->getConnectingRod(i);

        if (rod->getRodJournalCount() != 0) {
            placeCylinder(i);
        }
    }

    for (int i = 0; i < cylinderCount; ++i) {
        placeCylinder(i);
    }

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->m_system.initialize(
            units::pressure(1.0, units::atm),
            m_engine->getChamber(i)->getVolume(),
            units::celcius(25.0)
        );
    }

    initializeAcoustics(getSimulationFrequency());

    m_engine->getIgnitionModule()->reset();

    m_exhaustInputStaging = new Synthesizer::ExhaustInput[m_engine->getExhaustSystemCount()];
}

void PistonEngineSimulator::initializeAcoustics(double simulationFrequency) {
    // The delays run at the simulation rate, so they are rebuilt (and
    // cleared) whenever the simulation frequency changes.
    const int cylinderCount = m_engine->getCylinderCount();
    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    const double slowestSound = 300.0; // [m/s], cold air with some margin

    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        ExhaustAcoustics &acoustics = m_exhaustAcoustics[i];
        acoustics = ExhaustAcoustics();
        acoustics.length = units::convert(exhaust->getLength(), units::m);
        acoustics.areaSum = units::convert(exhaust->getCollectorCrossSectionArea(), units::m2);

        const int maxDelay = static_cast<int>(acoustics.length * simulationFrequency / slowestSound) + 8;
        acoustics.pressure.initialize(maxDelay);
        acoustics.pulse.initialize(maxDelay);
        acoustics.turbulence.initialize(maxDelay);
        acoustics.turbulenceFrequency.initialize(maxDelay);
    }

    std::vector<double> primaryArea(exhaustSystemCount, 0.0);
    std::vector<int> primaries(exhaustSystemCount, 0);
    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getChamber(i)->getPiston();
        CylinderHead *head = m_engine->getChamber(i)->getCylinderHead();
        ExhaustSystem *exhaust = head->getExhaustSystem(piston->getCylinderIndex());

        // Same primary tube as the physics: the system's primary tube plus
        // this cylinder's own extra length
        HeaderPipe &header = m_headers[i];
        header = HeaderPipe();
        header.length = units::convert(
            exhaust->getPrimaryTubeLength() + head->getHeaderPrimaryLength(piston->getCylinderIndex()),
            units::m);
        header.area = units::convert(head->getExhaustRunnerCrossSectionArea(), units::m2);

        const int maxDelay = static_cast<int>(header.length * simulationFrequency / slowestSound) + 8;
        header.forward.initialize(maxDelay);
        header.backward.initialize(maxDelay);
        header.pulse.initialize(maxDelay);
        header.turbulence.initialize(maxDelay);
        header.turbulenceFrequency.initialize(maxDelay);

        const int system = exhaust->getIndex();
        m_exhaustAcoustics[system].areaSum += header.area;
        primaryArea[system] += header.area;
        ++primaries[system];
    }

    // Scattering junction: a wave arriving from a primary passes on with
    // T = 2 A / sum(A) (to the collector and to every other primary) and
    // bounces back with T - 1. The output is normalized by T, so the direct
    // path has unit gain and the sound level is unchanged.
    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustAcoustics &acoustics = m_exhaustAcoustics[i];
        if (primaries[i] > 0 && primaryArea[i] > 0 && acoustics.areaSum > 0) {
            const double meanArea = primaryArea[i] / primaries[i];
            acoustics.directGain = acoustics.areaSum / (2.0 * meanArea);
        }
    }

    m_acousticsFrequency = simulationFrequency;
}

void PistonEngineSimulator::placeCylinder(int i) {
    ConnectingRod *rod = m_engine->getConnectingRod(i);
    Piston *piston = m_engine->getPiston(i);
    CylinderBank *bank = piston->getCylinderBank();

    double p_x, p_y;
    if (rod->getMasterRod() != nullptr) {
        rod->getMasterRod()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }
    else {
        rod->getCrankshaft()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }

    // (bank->m_x + bank->m_dx * s - p_x)^2 + (bank->m_y + bank->m_dy * s - p_y)^2 = (rod->m_length)^2
    const double a = bank->getDx() * bank->getDx() + bank->getDy() * bank->getDy();
    const double b = -2 * bank->getDx() * (p_x - bank->getX()) - 2 * bank->getDy() * (p_y - bank->getY());
    const double c =
        (p_x - bank->getX()) * (p_x - bank->getX())
        + (p_y - bank->getY()) * (p_y - bank->getY())
        - rod->getLength() * rod->getLength();

    const double det = b * b - 4 * a * c;
    if (det < 0) return;

    const double sqrt_det = std::sqrt(det);
    const double s0 = (-b + sqrt_det) / (2 * a);
    const double s1 = (-b - sqrt_det) / (2 * a);

    const double s = std::max(s0, s1);
    if (s < 0) return;

    const double e_x = s * bank->getDx() + bank->getX();
    const double e_y = s * bank->getDy() + bank->getY();

    const double theta = ((e_y - p_y) > 0)
        ? std::acos((e_x - p_x) / rod->getLength())
        : 2 * constants::pi - std::acos((e_x - p_x) / rod->getLength());
    rod->m_body.theta = theta - constants::pi / 2;

    double cl_x, cl_y;
    rod->m_body.localToWorld(0, rod->getBigEndLocal(), &cl_x, &cl_y);
    rod->m_body.p_x += p_x - cl_x;
    rod->m_body.p_y += p_y - cl_y;

    piston->m_body.p_x = e_x;
    piston->m_body.p_y = e_y;
    piston->m_body.theta = bank->getAngle() + constants::pi;
}

void PistonEngineSimulator::simulateStep_() {
    const double timestep = getTimestep();
    IgnitionModule *im = m_engine->getIgnitionModule();
    im->update(timestep);

    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        if (im->getIgnitionEvent(i)) {
            m_engine->getChamber(i)->ignite();
        }
        else if (im->getCutEvent(i)) {
            m_afterfire[i].unburntCharge = true;
        }

        m_engine->getChamber(i)->update(timestep);
    }

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->resetLastTimestepExhaustFlow();
        m_engine->getChamber(i)->resetLastTimestepIntakeFlow();
    }

    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    const int intakeCount = m_engine->getIntakeCount();
    const double fluidTimestep = timestep / m_fluidSimulationSteps;
    for (int i = 0; i < m_fluidSimulationSteps; ++i) {
        m_pipeClock.tick(fluidTimestep);

        for (int j = 0; j < exhaustSystemCount; ++j) {
            m_engine->getExhaustSystem(j)->process(fluidTimestep);
        }

        for (int j = 0; j < intakeCount; ++j) {
            m_engine->getIntake(j)->process(fluidTimestep);
            m_engine->getIntake(j)->m_flowRate += m_engine->getIntake(j)->m_flow;
        }

        for (int j = 0; j < cylinderCount; ++j) {
            m_engine->getChamber(j)->flow(fluidTimestep);
        }
    }

    im->resetIgnitionEvents();
}

double PistonEngineSimulator::getTotalExhaustFlow() const {
    double totalFlow = 0.0;
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        totalFlow += m_engine->getChamber(i)->getLastTimestepExhaustFlow();
    }

    return totalFlow;
}

void PistonEngineSimulator::endFrame() {
    Simulator::endFrame();

    if (m_engine == nullptr) {
        return;
    }

    const double frameTimestep = simulationSteps() * getTimestep();
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        m_engine->getIntake(i)->m_flowRate /= frameTimestep;
    }
}

void PistonEngineSimulator::destroy() {
    if (m_system != nullptr) m_system->reset();

    if (m_crankConstraints != nullptr) delete[] m_crankConstraints;
    if (m_cylinderWallConstraints != nullptr) delete[] m_cylinderWallConstraints;
    if (m_linkConstraints != nullptr) delete[] m_linkConstraints;
    if (m_crankshaftLinks != nullptr) delete[] m_crankshaftLinks;
    if (m_crankshaftFrictionConstraints != nullptr) delete[] m_crankshaftFrictionConstraints;
    if (m_exhaustInputStaging != nullptr) delete[] m_exhaustInputStaging;
    if (m_system != nullptr) delete m_system;
    if (m_headers != nullptr) delete[] m_headers;
    if (m_exhaustAcoustics != nullptr) delete[] m_exhaustAcoustics;
    if (m_lastExhaustValveLift != nullptr) delete[] m_lastExhaustValveLift;
    if (m_lastIntakeValveLift != nullptr) delete[] m_lastIntakeValveLift;
    if (m_afterfire != nullptr) delete[] m_afterfire;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftLinks = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_exhaustInputStaging = nullptr;
    m_system = nullptr;

    m_vehicle = nullptr;
    m_transmission = nullptr;
    m_engine = nullptr;
    m_headers = nullptr;
    m_exhaustAcoustics = nullptr;
    m_lastExhaustValveLift = nullptr;
    m_lastIntakeValveLift = nullptr;
    m_afterfire = nullptr;

    Simulator::destroy();
}

double PistonEngineSimulator::updateAfterfire(int cylinder, bool exhaustValveOpened, double probability) {
    AfterfireState &state = m_afterfire[cylinder];
    const double timestep = getTimestep();

    if (exhaustValveOpened && state.remainingSteps <= 0 && probability > 0) {
        const double u = 0.5 * (m_afterfireNoise.uniform() + 1.0);
        if (u < probability) {
            // Unburnt mixture ignites in the hot exhaust a few milliseconds
            // after the valve opens: a short, sharp pressure spike.
            const double r0 = 0.5 * (m_afterfireNoise.uniform() + 1.0);
            const double r1 = 0.5 * (m_afterfireNoise.uniform() + 1.0);
            const int onset = static_cast<int>((0.002 + 0.010 * r0) / timestep);
            // 6-20 ms: a "bang" with body, not a click
            double length = 0.006 + 0.014 * r1;
            state.amplitude =
                units::pressure(25.0 + 50.0 * r1, units::kPa) * (0.4 + 0.6 * m_exhaustHeat);
            if (m_exhaustPipeModel) {
                // The mixture burns in the header (energy released into the
                // gas there): an explosive burn of a few milliseconds, same
                // energy. The pipe gives it its body.
                const double shorter = 4.0;
                length /= shorter;
                state.amplitude *= shorter;
            }
            state.lengthSteps = std::max(4, static_cast<int>(length / timestep));
            state.remainingSteps = state.lengthSteps + onset;
            state.crackle = 1.0;
        }
    }

    if (state.remainingSteps <= 0) return 0.0;

    const int step = state.lengthSteps - state.remainingSteps;
    --state.remainingSteps;
    if (step < 0) return 0.0;

    const double t = static_cast<double>(step) / state.lengthSteps;
    const double envelope = std::min(1.0, 6.0 * t) * std::exp(-4.0 * t);

    // Irregular burning, band limited to ~700 Hz. A new random value on
    // every simulation step was white noise up to the simulation's Nyquist
    // frequency: each pop became a sharp click that made the impulse
    // responses ring (e.g. the 2.5 kHz peak of real_engine_2).
    const double target = 0.4 + 1.2 * 0.5 * (m_afterfireNoise.uniform() + 1.0);
    const double smoothing = 1.0 - std::exp(-2.0 * constants::pi * 700.0 * timestep);
    state.crackle += smoothing * (target - state.crackle);

    return state.amplitude * envelope * state.crackle;
}

void PistonEngineSimulator::writeToSynthesizer() {
    if (getSimulationFrequency() != m_acousticsFrequency) {
        initializeAcoustics(getSimulationFrequency());
    }

    // Header reflections follow the exhaust resonance setting (P key), capped
    // at 1: the waveguide network must lose energy on every round trip.
    if ((m_acousticsCounter++ & 255) == 0) {
        m_headerResonance = static_cast<float>(
            clamp(static_cast<double>(synthesizer().getAudioParameters().exhaustResonance), 0.0, 1.0));
    }

    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    for (int i = 0; i < exhaustSystemCount; ++i) {
        m_exhaustInputStaging[i] = Synthesizer::ExhaustInput();
    }

    const double attenuation = std::min(std::abs(filteredEngineSpeed()), 40.0) / 40.0;
    const double attenuation_3 = attenuation * attenuation * attenuation;
    const double gain = attenuation_3 * 1600;

    const double timestep = getTimestep();
    const double atmosphere = units::pressure(1.0, units::atm);
    const double rpm = m_engine->getRpm();
    const int cylinderCount = m_engine->getCylinderCount();
    const int intakeCount = m_engine->getIntakeCount();

    // Speed of sound in the exhaust. The simulated gas does not lose heat to
    // the walls and gets far too hot (2000+ K) under load; real exhaust gas
    // is ~500 K at idle and up to ~1200 K near the valves at full load.
    const double sampleRate = 1.0 / timestep;
    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustAcoustics &acoustics = m_exhaustAcoustics[i];
        const double T = m_engine->getExhaustSystem(i)->getSystem()->temperature();
        const double tau = (T > acoustics.temperature) ? HeaderHeatingTime : HeaderCoolingTime;
        acoustics.temperature += (T - acoustics.temperature) * (1.0 - std::exp(-timestep / tau));

        const double excess = std::max(0.0, acoustics.temperature - 300.0);
        const double heating = 1.0 - std::exp(-excess / 900.0);
        const double headerGas = 300.0 + 900.0 * heating;
        const double pipeGas = 300.0 + 750.0 * heating;
        acoustics.headerDelayPerMeter = static_cast<float>(sampleRate / (19.6 * std::sqrt(headerGas)));
        acoustics.pipeDelayPerMeter = static_cast<float>(sampleRate / (19.6 * std::sqrt(pipeGas)));
        acoustics.junctionPressure = 0.0f;
        acoustics.pipeScale = 0.0;
        acoustics.pipeCylinders = 0;
    }

    // Waves reaching the collectors
    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        CylinderHead *head = m_engine->getHead(piston->getCylinderBank()->getIndex());
        ExhaustAcoustics &acoustics =
            m_exhaustAcoustics[head->getExhaustSystem(piston->getCylinderIndex())->getIndex()];
        HeaderPipe &header = m_headers[i];
        header.arrival = header.forward.read(static_cast<float>(header.length) * acoustics.headerDelayPerMeter);
        acoustics.junctionPressure += static_cast<float>(header.area) * header.arrival;
    }

    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustAcoustics &acoustics = m_exhaustAcoustics[i];
        acoustics.junctionPressure = (acoustics.areaSum > 0)
            ? static_cast<float>(2.0 * acoustics.junctionPressure / acoustics.areaSum)
            : 0.0f;
    }

    const float headerLossCoefficient = static_cast<float>(
        1.0 - std::exp(-2.0 * constants::pi * std::min(HeaderLossCutoff, 0.45 * sampleRate) * timestep));
    const float valveSmoothing = static_cast<float>(1.0 - std::exp(-timestep / HeaderValveSmoothing));

    // Manifold absolute pressure (relative to atmosphere) is used as the
    // engine load for the afterfire model.
    double plenumPressure = 0.0;
    for (int i = 0; i < intakeCount; ++i) {
        plenumPressure += m_engine->getIntake(i)->m_system.pressure();
    }
    plenumPressure = (intakeCount > 0) ? plenumPressure / intakeCount : atmosphere;
    const double map = clamp(plenumPressure / atmosphere, 0.0, 1.5);

    // Exhaust temperature memory: heats up under load, cools down slowly.
    const double heatTarget = clamp(map, 0.0, 1.0) * clamp(rpm / 4500.0, 0.15, 1.0);
    const double heatTau = (heatTarget > m_exhaustHeat) ? 1.5 : 4.0;
    m_exhaustHeat += (heatTarget - m_exhaustHeat) * std::min(1.0, timestep / heatTau);

    // Pops happen when the throttle snaps shut at high rpm with a hot exhaust
    const double overrun =
        clamp((0.45 - map) / 0.3, 0.0, 1.0)
        * clamp((rpm - 1500.0) / 2000.0, 0.0, 1.0);
    // Per exhaust event, normalized to a V8: the same setting gives about the
    // same number of pops per second whatever the cylinder count (a V10
    // used to pop 25% more than a V8, a V12 50% more).
    const double afterfireProbability =
        clamp(m_engine->getAfterfire(), 0.0, 4.0) * 0.15 * overrun * m_exhaustHeat * m_exhaustHeat
        * clamp(8.0 / cylinderCount, 0.5, 4.0);

    // A cylinder whose spark the rev limiter skipped blows its whole charge
    // into the exhaust when the valve opens; a hot exhaust may light it:
    // the "pá-pá-pá" crackle against the limiter. Street cars mostly cut the
    // fuel instead (no pops), tuned ones cut the spark (lots of pops), so
    // this rises steeply with the afterfire setting: 0 never, 0.25 (default)
    // now and then, 0.6 tuned, 1 and up anti-lag style.
    const double afterfire = clamp(m_engine->getAfterfire(), 0.0, 4.0);
    const double unburntProbability =
        clamp(0.4 * afterfire * afterfire * afterfire * m_exhaustHeat, 0.0, 0.8);

    const double liftThreshold = units::distance(0.001, units::inch);
    const double molarMass = 0.029; // kg/mol
    const double airConcentration = atmosphere / (constants::R * units::celcius(25.0));

    Synthesizer::EngineBayInput engineBay;
    double engineBayScale = 0.0;

    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        CylinderBank *bank = piston->getCylinderBank();
        CylinderHead *head = m_engine->getHead(bank->getIndex());
        const int cylinderIndex = piston->getCylinderIndex();
        ExhaustSystem *exhaust = head->getExhaustSystem(cylinderIndex);
        CombustionChamber *chamber = m_engine->getChamber(i);

        const double exhaustLength =
            head->getHeaderPrimaryLength(cylinderIndex)
            + exhaust->getLength();

        // Valve events
        const double exhaustLift = head->exhaustValveLift(cylinderIndex);
        const double intakeLift = head->intakeValveLift(cylinderIndex);
        const bool exhaustOpened = m_lastExhaustValveLift[i] <= liftThreshold && exhaustLift > liftThreshold;
        const bool exhaustClosed = m_lastExhaustValveLift[i] > liftThreshold && exhaustLift <= liftThreshold;
        const bool intakeClosed = m_lastIntakeValveLift[i] > liftThreshold && intakeLift <= liftThreshold;
        m_lastExhaustValveLift[i] = exhaustLift;
        m_lastIntakeValveLift[i] = intakeLift;

        double popProbability = afterfireProbability;
        if (exhaustOpened && m_afterfire[i].unburntCharge) {
            popProbability += unburntProbability;
            m_afterfire[i].unburntCharge = false;
        }

        const double pop = updateAfterfire(i, exhaustOpened, popProbability);

        if (m_exhaustPipeModel && pop > 0) {
            // The unburnt mixture burns in the first centimetres of the
            // header: heat released at a rate that sends out pressure waves
            // of about "pop" both ways (p = (gamma - 1) Q / (2 c A)).
            GasPipe &pipe = chamber->m_primaryPipe;
            const GasPipe::Primitive cell = pipe.getCell(0);
            const double c = std::sqrt(1.4 * cell.p / cell.rho);
            const double heat = 2 * c * pipe.getArea() * pop / (1.4 - 1) * timestep;
            const int cells = std::max(1, std::min(pipe.getCellCount(),
                static_cast<int>(units::distance(12.0, units::cm) / pipe.getCellLength())));
            for (int k = 0; k < cells; ++k) {
                pipe.addEnergy(k, heat / cells);
            }
        }

        const double exhaustPressure =
            1.0 * (chamber->m_exhaustRunnerAndPrimary.pressure() - atmosphere)
            + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(1.0, 0.0)
            + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(-1.0, 0.0)
            + pop;

        // Turbulence at the exhaust valve, expressed as a modulation depth
        // (0..1) of this cylinder's own pressure pulse. The synthesizer
        // divides it by the pulse magnitude to recover the depth.
        double turbulence = 0.0;
        double turbulenceFrequency = 0.0;
        {
            const double V = chamber->m_system.volume();
            const double concentration = (V > 0) ? chamber->m_system.n() / V : 0.0;
            const double area = head->getExhaustRunnerCrossSectionArea();
            if (concentration > 1e-6 && area > 0) {
                const double molarFlowRate =
                    std::abs(chamber->getLastTimestepExhaustFlow()) / timestep;
                const double velocity = std::min(
                    molarFlowRate / (concentration * area),
                    units::distance(700.0, units::m));
                const double density = concentration * molarMass;
                const double diameter = std::sqrt(4 * area / constants::pi);

                // Dynamic pressure of the jet, weighted by the pressure drop
                // across the valve: the violent blowdown under load produces
                // the rasp, the weak flow on overrun barely does.
                const double pressureDrop = std::max(
                    0.0,
                    chamber->m_system.pressure() - chamber->m_exhaustRunnerAndPrimary.pressure());
                const double referenceDrop = units::pressure(200.0, units::kPa);

                const double jet =
                    0.5 * density * velocity * velocity
                    * pressureDrop / (pressureDrop + referenceDrop);
                const double referenceJet = units::pressure(10.0, units::kPa);
                const double depth = jet / (jet + referenceJet);

                turbulence = depth * std::abs(exhaustPressure);
                // Strouhal number 0.15 on the thickness of the jet through
                // the valve curtain, about a quarter of the port diameter.
                turbulenceFrequency = 0.15 * velocity / (0.25 * diameter);
            }

            turbulence += 0.2 * std::abs(pop);
        }

        const double scale =
            head->getSoundAttenuation(cylinderIndex)
            * exhaust->getAudioVolume() / cylinderCount
            * (1 / (exhaustLength * exhaustLength));

        {
            ExhaustAcoustics &acoustics = m_exhaustAcoustics[exhaust->getIndex()];
            acoustics.pipeScale += scale;
            ++acoustics.pipeCylinders;
        }

        // Header primary: the pulse runs down to the collector, where part
        // of it carries on, part spills into the other primaries and part
        // bounces back up to the valve, which reflects it again (strongly
        // when closed). The echoes give each header its own colour.
        {
            HeaderPipe &header = m_headers[i];
            ExhaustAcoustics &acoustics = m_exhaustAcoustics[exhaust->getIndex()];
            const float delay = static_cast<float>(header.length) * acoustics.headerDelayPerMeter;

            const float reflected = acoustics.junctionPressure - header.arrival;
            header.reflectionLowPass += headerLossCoefficient * (reflected - header.reflectionLowPass);

            const float valveArrival = header.backward.read(delay);
            header.backward.push(m_headerResonance * HeaderLoss * header.reflectionLowPass);

            const float valveTarget = (exhaustLift > liftThreshold)
                ? HeaderValveOpenReflection
                : HeaderValveClosedReflection;
            header.valveReflection += valveSmoothing * (valveTarget - header.valveReflection);

            const float source = static_cast<float>(gain * scale * exhaustPressure);
            header.forward.push(source + header.valveReflection * valveArrival);

            // The rasp inputs travel with the pulse (no echoes)
            Synthesizer::ExhaustInput &input = m_exhaustInputStaging[exhaust->getIndex()];
            input.pulseMagnitude += header.pulse.read(delay);
            input.turbulence += header.turbulence.read(delay);
            input.turbulenceFrequency += header.turbulenceFrequency.read(delay);
            header.pulse.push(std::abs(source));
            header.turbulence.push(static_cast<float>(gain * scale * turbulence));
            header.turbulenceFrequency.push(
                static_cast<float>(gain * scale * turbulence * turbulenceFrequency));
        }

        // Induction pulses: gas velocity in the intake runner converted to an
        // acoustic pressure (rho * c * v). A closed throttle blocks most of
        // the sound from reaching the air inlet.
        {
            const double runnerArea = head->getIntakeRunnerCrossSectionArea();
            if (runnerArea > 0) {
                const double runnerVelocity =
                    (chamber->getLastTimestepIntakeFlow() / timestep)
                    / (airConcentration * runnerArea);
                engineBay.intake +=
                    gain * scale * 412.0 * runnerVelocity * (0.15 + 0.85 * clamp(map, 0.0, 1.0));
            }
        }

        // Engine block: cylinder pressure and valves hitting their seats
        engineBay.combustion += gain * scale * (chamber->m_system.pressure() - atmosphere);
        const double impact = (exhaustClosed ? 1.0 : 0.0) + (intakeClosed ? 0.8 : 0.0);
        if (impact > 0) {
            engineBay.valvetrain +=
                gain * scale * impact
                * units::pressure(10.0, units::kPa) * (0.3 + rpm / 3000.0);
        }

        engineBayScale += scale;
    }

    // Collector to tailpipe
    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustAcoustics &acoustics = m_exhaustAcoustics[i];
        Synthesizer::ExhaustInput &input = m_exhaustInputStaging[i];
        const float delay = static_cast<float>(acoustics.length) * acoustics.pipeDelayPerMeter;

        const float pressure = acoustics.pressure.read(delay);
        const float pulse = acoustics.pulse.read(delay);
        const float turbulence = acoustics.turbulence.read(delay);
        const float turbulenceFrequency = acoustics.turbulenceFrequency.read(delay);
        acoustics.pressure.push(static_cast<float>(acoustics.junctionPressure * acoustics.directGain));
        acoustics.pulse.push(static_cast<float>(input.pulseMagnitude));
        acoustics.turbulence.push(static_cast<float>(input.turbulence));
        acoustics.turbulenceFrequency.push(static_cast<float>(input.turbulenceFrequency));

        input.pressure = pressure;

        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        if (exhaust->isPipeModel()) {
            // Sound radiated by the tailpipe: the volume of gas it pushes
            // out into the air (the synthesizer mixes in its derivative,
            // hf_gain), as
            // the pressure of a plane wave in air carrying that flow
            // (rho c u, 412 Pa per m/s), at the level of one cylinder's
            // pulse in the box model.
            const double velocity =
                exhaust->takeOutletVolume() / timestep / exhaust->getTailpipe().getArea();
            const double level = (acoustics.pipeCylinders > 0)
                ? acoustics.pipeScale / acoustics.pipeCylinders
                : 0.0;
            input.pressure = static_cast<float>(gain * level * 412.0 * velocity);
        }

        input.pulseMagnitude = pulse;
        input.turbulence = turbulence;
        input.turbulenceFrequency = turbulenceFrequency;
    }

    for (int i = 0; i < exhaustSystemCount; ++i) {
        Synthesizer::ExhaustInput &input = m_exhaustInputStaging[i];
        const double reference = 1E-9 + 1E-3 * std::abs(input.pressure);
        input.turbulenceFrequency =
            (input.turbulenceFrequency + reference * 1600.0) / (input.turbulence + reference);
        input.gasTemperature = m_engine->getExhaustSystem(i)->getSystem()->temperature();

        // Gas velocity at the tailpipe outlet (flow noise of the exhaust jet)
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        if (exhaust->isPipeModel()) {
            GasPipe &tailpipe = exhaust->getTailpipe();
            input.outletVelocity = std::max(0.0, tailpipe.getCell(tailpipe.getCellCount() - 1).u);
            continue;
        }

        GasSystem *gas = exhaust->getSystem();
        const double concentration = gas->n() / gas->volume();
        const double area = exhaust->getCollectorCrossSectionArea();
        input.outletVelocity = (concentration > 0 && area > 0)
            ? std::abs(exhaust->getFlow()) / (timestep / m_fluidSimulationSteps) / (concentration * area)
            : 0.0;
    }

    // Air rushing through the throttle / into the air filter
    if (intakeCount > 0) {
        const double fluidTimestep = timestep / m_fluidSimulationSteps;
        double intakeTurbulence = 0.0;
        for (int i = 0; i < intakeCount; ++i) {
            Intake *intake = m_engine->getIntake(i);
            const double area = intake->getPlenumCrossSectionArea();
            if (area <= 0) continue;

            const double velocity = std::min(
                std::abs(intake->m_flow) / fluidTimestep / (airConcentration * area),
                units::distance(400.0, units::m));
            intakeTurbulence += 0.5 * airConcentration * molarMass * velocity * velocity;
        }

        // Saturate: snapping the throttle open makes the plenum gulp air at
        // a huge rate for a few milliseconds, which would otherwise come
        // out as a click instead of a short "whoosh".
        const double restriction = clamp(1.0 - map, 0.0, 1.0);
        const double saturation = units::pressure(1.0, units::kPa);
        engineBay.intakeTurbulence =
            gain * engineBayScale * saturation
            * std::tanh(intakeTurbulence * (0.4 + 0.6 * restriction) / saturation);
    }

    // 0 = stopped, 0.5 = turned by the starter only, 1 = running (or driven
    // by the dyno). The starter only pushes, so an engine that has fired
    // outruns it.
    const double turning = clamp((std::abs(rpm) - 50.0) / 50.0, 0.0, 1.0);
    const bool cranking = m_starterMotor.m_enabled
        && std::abs(rpm) < 1.3 * units::toRpm(std::abs(m_starterMotor.m_rotationSpeed));
    engineBay.activity = cranking ? 0.5 * turning : turning;

    // Starter motor. Its pinion (11 teeth) drives the ring gear on the
    // flywheel (140 teeth). While it drives, the armature is locked to the
    // crankshaft through the gears and slows down with it on every
    // compression stroke, drawing more current. Once the engine outruns it,
    // the overrunning clutch frees the armature, which runs up to its
    // no-load speed while the pinion keeps meshing with the ring gear.
    {
        constexpr double RingGearTeeth = 140.0;
        constexpr double PinionTeeth = 11.0;
        constexpr double GearRatio = RingGearTeeth / PinionTeeth;

        const bool engaged = m_starterMotor.m_enabled;
        const double crankRps = std::abs(rpm) / 60.0;
        const double nominalRps = std::abs(m_starterMotor.m_rotationSpeed) / (2.0 * constants::pi);
        const double freeRps = std::max(1.0, 1.8 * nominalRps * GearRatio);
        const double driveRps = crankRps * GearRatio;

        const double target = engaged ? freeRps : 0.0;
        const double tau = engaged ? 0.12 : 0.4;
        m_starterArmature += (target - m_starterArmature) * std::min(1.0, timestep / tau);

        // Motor current follows the torque it delivers: it peaks on every
        // compression stroke, which gives cranking its "rur-rur-rur" rhythm.
        double load = 0.0;
        if (engaged && driveRps <= m_starterArmature) {
            m_starterArmature = driveRps;
            load = (m_starterMotor.m_maxTorque > 0)
                ? clamp(std::abs(m_starterMotor.F_t[0][0]) / m_starterMotor.m_maxTorque)
                : 0.0;
        }
        m_starterLoad += (load - m_starterLoad) * std::min(1.0, timestep / 0.003);

        engineBay.starterEngaged = engaged ? 1.0 : 0.0;
        engineBay.starterLoad = m_starterLoad;
        engineBay.starterMotorSpeed = m_starterArmature;
        engineBay.starterMesh = engaged ? crankRps * RingGearTeeth : 0.0;
    }

    synthesizer().writeInput(m_exhaustInputStaging, engineBay);
}
