#include "../include/gas_pipe.h"

#include <algorithm>
#include <cmath>

namespace {
    constexpr double Pi = 3.14159265358979323846;
    constexpr double MinDensity = 1E-5;         // [kg/m^3]
    constexpr double MinPressure = 100.0;       // [Pa]
    constexpr double MinTemperature = 50.0;     // [K]
    constexpr double Prandtl = 0.7;
    constexpr double MinHeatTransfer = 20.0;    // [W/(m^2 K)] pulsating flow at rest
    constexpr double Courant = 0.8;

    inline double vanLeer(double a, double b) {
        if (a * b <= 0) return 0.0;
        return 2 * a * b / (a + b);
    }
}

GasPipe::GasPipe() {
    m_cells = 0;
    m_length = 0.0;
    m_area = 0.0;
    m_diameter = 0.0;
    m_dx = 0.0;
    m_gamma = 1.4;
    m_R = 287.0;
    m_cp = 1004.5;
    m_friction = 0.0;
    m_wallTemperature = 0.0;
    m_wallHeatCapacity = 0.0;
    m_outsideHeatTransfer = 0.0;
    m_ambientTemperature = 0.0;
    m_heatTransferScale = 0.0;
    m_acousticDamping = 0.0;
    m_acousticOmega = 0.0;
    m_meanFlowTime = 0.02;
    m_absorption = 0.0;
    m_leftOutflow = 0.0;
    m_rightOutflow = 0.0;
    m_maxSpeed = 0.0;
    m_maxSpeedValid = false;
    m_radiationVelocity[0] = m_radiationVelocity[1] = 0.0;
}

GasPipe::~GasPipe() {
    /* void */
}

void GasPipe::initialize(const Parameters &params, double pressure, double temperature) {
    m_length = std::max(params.length, 1E-3);
    m_area = std::max(params.area, 1E-7);
    m_diameter = std::sqrt(4 * m_area / Pi);

    const int cells =
        static_cast<int>(std::lround(m_length / std::max(params.cellLength, 1E-3)));
    m_cells = std::clamp(cells, std::max(params.minCells, 2), std::max(params.maxCells, 2));
    m_dx = m_length / m_cells;

    m_gamma = params.gamma;
    m_R = params.gasConstant;
    m_cp = m_gamma * m_R / (m_gamma - 1);
    m_friction = params.frictionFactor;
    m_wallTemperature = params.wallTemperature;
    m_wallHeatCapacity = params.wallHeatCapacity;
    m_outsideHeatTransfer = params.outsideHeatTransfer;
    m_ambientTemperature = params.ambientTemperature;
    m_heatTransferScale = params.heatTransferScale;
    m_acousticDamping = params.acousticDamping;
    m_acousticOmega = 2 * Pi * params.acousticReferenceFrequency;
    m_meanFlowTime = std::max(params.meanFlowTime, 1E-4);

    // Damping the velocity at a rate r attenuates a wave by exp(-r t / 2)
    m_absorption = 2 * std::max(params.absorption, 0.0) * std::log(10.0) / 20 / m_length;

    Primitive W;
    W.p = std::max(pressure, MinPressure);
    W.rho = W.p / (m_R * std::max(temperature, MinTemperature));
    W.u = 0.0;

    m_W.assign(m_cells, W);
    m_U.assign(m_cells, toConserved(W));
    m_faceL.assign(m_cells, W);
    m_faceR.assign(m_cells, W);
    m_flux.assign(m_cells + 1, Conserved());
    m_meanVelocity.assign(m_cells, 0.0);

    m_leftOutflow = m_rightOutflow = 0.0;
    m_maxSpeedValid = false;
    m_radiationVelocity[0] = m_radiationVelocity[1] = 0.0;
}

double GasPipe::maxTimestep(double courant) const {
    if (!m_maxSpeedValid) {
        double maxSpeed = 1E-6;
        for (const Conserved &U : m_U) {
            const Primitive W = toPrimitive(U);
            maxSpeed = std::max(maxSpeed, std::abs(W.u) + soundSpeed(W));
        }

        m_maxSpeed = maxSpeed;
        m_maxSpeedValid = true;
    }

    return courant * m_dx / m_maxSpeed;
}

void GasPipe::step(
    double dt,
    const Reservoir &left,
    const Reservoir &right,
    EndFlux *leftFlux,
    EndFlux *rightFlux)
{
    EndFlux l, r;
    if (m_cells == 0 || dt <= 0) {
        if (leftFlux != nullptr) *leftFlux = l;
        if (rightFlux != nullptr) *rightFlux = r;
        return;
    }

    double wallHeat = 0.0;
    double remaining = dt;
    while (remaining > 0) {
        const double maxDt = maxTimestep(Courant);
        const int n = static_cast<int>(std::ceil(remaining / maxDt - 1E-9));
        const double h = (n <= 1) ? remaining : remaining / n;

        substep(h, left, right, &l, &r, &wallHeat);
        remaining = (n <= 1) ? 0.0 : remaining - h;
    }

    // Pipe wall: heated by the gas, cooled by the air around it
    const double wallArea = Pi * m_diameter * m_length;
    const double lost =
        m_outsideHeatTransfer * (m_wallTemperature - m_ambientTemperature) * wallArea * dt;
    m_wallTemperature += (wallHeat - lost) / (m_wallHeatCapacity * wallArea);
    m_wallTemperature = std::max(m_wallTemperature, MinTemperature);

    m_leftOutflow = -l.mass / dt;
    m_rightOutflow = -r.mass / dt;

    if (leftFlux != nullptr) *leftFlux = l;
    if (rightFlux != nullptr) *rightFlux = r;
}

void GasPipe::substep(
    double dt,
    const Reservoir &left,
    const Reservoir &right,
    EndFlux *leftFlux,
    EndFlux *rightFlux,
    double *wallHeat)
{
    const int N = m_cells;
    const double dtdx = dt / m_dx;

    for (int i = 0; i < N; ++i) {
        m_W[i] = toPrimitive(m_U[i]);
    }

    // MUSCL-Hancock: limited slopes, face values evolved by half a step
    const Primitive ghostL = ghost(m_W[0], left, -1.0);
    const Primitive ghostR = ghost(m_W[N - 1], right, 1.0);
    for (int i = 0; i < N; ++i) {
        const Primitive &W = m_W[i];
        const Primitive &Wm = (i == 0) ? ghostL : m_W[i - 1];
        const Primitive &Wp = (i == N - 1) ? ghostR : m_W[i + 1];

        Primitive d;
        d.rho = vanLeer(W.rho - Wm.rho, Wp.rho - W.rho);
        d.u = vanLeer(W.u - Wm.u, Wp.u - W.u);
        d.p = vanLeer(W.p - Wm.p, Wp.p - W.p);
        for (int k = 0; k < Species; ++k) {
            d.y[k] = vanLeer(W.y[k] - Wm.y[k], Wp.y[k] - W.y[k]);
        }

        Primitive a = W, b = W;
        a.rho -= 0.5 * d.rho; b.rho += 0.5 * d.rho;
        a.u -= 0.5 * d.u; b.u += 0.5 * d.u;
        a.p -= 0.5 * d.p; b.p += 0.5 * d.p;
        for (int k = 0; k < Species; ++k) {
            a.y[k] -= 0.5 * d.y[k];
            b.y[k] += 0.5 * d.y[k];
        }

        if (!valid(a) || !valid(b)) {
            m_faceL[i] = m_faceR[i] = W;
            continue;
        }

        const Conserved Fa = physicalFlux(a);
        const Conserved Fb = physicalFlux(b);
        Conserved Ua = toConserved(a);
        Conserved Ub = toConserved(b);
        const double s = 0.5 * dtdx;
        Ua.rho += s * (Fa.rho - Fb.rho); Ub.rho += s * (Fa.rho - Fb.rho);
        Ua.mom += s * (Fa.mom - Fb.mom); Ub.mom += s * (Fa.mom - Fb.mom);
        Ua.E += s * (Fa.E - Fb.E); Ub.E += s * (Fa.E - Fb.E);
        for (int k = 0; k < Species; ++k) {
            Ua.ry[k] += s * (Fa.ry[k] - Fb.ry[k]);
            Ub.ry[k] += s * (Fa.ry[k] - Fb.ry[k]);
        }

        const double kineticA = 0.5 * Ua.mom * Ua.mom / std::max(Ua.rho, MinDensity);
        const double kineticB = 0.5 * Ub.mom * Ub.mom / std::max(Ub.rho, MinDensity);
        if (Ua.rho < MinDensity || Ub.rho < MinDensity
            || (Ua.E - kineticA) * (m_gamma - 1) < MinPressure
            || (Ub.E - kineticB) * (m_gamma - 1) < MinPressure)
        {
            m_faceL[i] = m_faceR[i] = W;
            continue;
        }

        m_faceL[i] = toPrimitive(Ua);
        m_faceR[i] = toPrimitive(Ub);
    }

    m_flux[0] = hllc(radiatingGhost(m_faceL[0], left, -1.0, dt, 0), m_faceL[0]);
    for (int i = 1; i < N; ++i) {
        m_flux[i] = hllc(m_faceR[i - 1], m_faceL[i]);
    }
    m_flux[N] = hllc(m_faceR[N - 1], radiatingGhost(m_faceR[N - 1], right, 1.0, dt, 1));

    for (int i = 0; i < N; ++i) {
        Conserved &U = m_U[i];
        const Conserved &a = m_flux[i];
        const Conserved &b = m_flux[i + 1];
        U.rho += dtdx * (a.rho - b.rho);
        U.mom += dtdx * (a.mom - b.mom);
        U.E += dtdx * (a.E - b.E);
        for (int k = 0; k < Species; ++k) {
            U.ry[k] += dtdx * (a.ry[k] - b.ry[k]);
        }
    }

    // What went through the ends (positive into the pipe)
    const double scale = m_area * dt;
    leftFlux->mass += m_flux[0].rho * scale;
    leftFlux->energy += m_flux[0].E * scale;
    rightFlux->mass -= m_flux[N].rho * scale;
    rightFlux->energy -= m_flux[N].E * scale;
    for (int k = 0; k < Species; ++k) {
        leftFlux->species[k] += m_flux[0].ry[k] * scale;
        rightFlux->species[k] -= m_flux[N].ry[k] * scale;
    }

    applySources(dt, wallHeat);
}

void GasPipe::applySources(double dt, double *wallHeat) {
    const double cv = m_R / (m_gamma - 1);
    const double perimeterOverArea = 4 / m_diameter;
    const double stanton = (m_friction / 8) * std::pow(Prandtl, -2.0 / 3.0);
    const double cellVolume = m_area * m_dx;

    // Kirchhoff: attenuation sqrt(omega nu / 2) (1 + (gamma - 1) / sqrt(Pr)) / (a c)
    // per metre, i.e. a damping rate 2 c alpha on the velocity
    const double kirchhoff =
        m_acousticDamping * (2 / (0.5 * m_diameter)) * (1 + (m_gamma - 1) / std::sqrt(Prandtl));
    const double meanFlowBlend = dt / (m_meanFlowTime + dt);

    double maxSpeed = 1E-6;
    for (int i = 0; i < m_cells; ++i) {
        Conserved &U = m_U[i];
        if (U.rho < MinDensity) {
            U.rho = MinDensity;
        }

        // Wall friction (Darcy), implicit. The wall doesn't move so it does
        // no work: the kinetic energy lost turns into heat in the gas.
        const double u = U.mom / U.rho;
        U.mom /= 1 + dt * m_friction / (2 * m_diameter) * std::abs(u);

        // Boundary layer and silencer losses of the pulsating flow (implicit)
        if (kirchhoff > 0 || m_absorption > 0) {
            const double T = std::max(
                (m_gamma - 1) * (U.E - 0.5 * U.mom * U.mom / U.rho) / (U.rho * m_R),
                MinTemperature);
            // Air viscosity (Sutherland)
            const double mu = 1.458E-6 * T * std::sqrt(T) / (T + 110.4);
            const double rate =
                kirchhoff * std::sqrt(m_acousticOmega * mu / U.rho / 2)
                + m_absorption * std::sqrt(m_gamma * m_R * T);

            double &mean = m_meanVelocity[i];
            const double v = U.mom / U.rho;
            mean += meanFlowBlend * (v - mean);
            U.mom = U.rho * (mean + (v - mean) / (1 + rate * dt));
        }

        // Heat lost to the wall (Reynolds-Colburn analogy), exact for the
        // step at constant heat transfer coefficient
        const double v = U.mom / U.rho;
        const double kinetic = 0.5 * U.rho * v * v;
        const double internal = U.E - kinetic;
        const double T = internal / (U.rho * cv);
        const double h = m_heatTransferScale
            * std::max(MinHeatTransfer, stanton * U.rho * m_cp * std::abs(v));
        const double x = h * perimeterOverArea / (U.rho * cv) * dt;
        const double dQ = U.rho * cv * (T - m_wallTemperature) * x / (1 + x);

        U.E -= dQ;
        *wallHeat += dQ * cellVolume;

        const double p = std::max((m_gamma - 1) * (internal - dQ), MinPressure);
        maxSpeed = std::max(maxSpeed, std::abs(v) + std::sqrt(m_gamma * p / U.rho));
    }

    m_maxSpeed = maxSpeed;
    m_maxSpeedValid = true;
}

void GasPipe::addEnergy(int cell, double energy) {
    if (cell < 0 || cell >= m_cells) return;
    m_U[cell].E += energy / (m_area * m_dx);
    m_maxSpeedValid = false;
}

GasPipe::Primitive GasPipe::getCell(int i) const {
    return toPrimitive(m_U[i]);
}

void GasPipe::setCell(int i, const Primitive &W) {
    m_U[i] = toConserved(W);
    m_W[i] = W;
    m_meanVelocity[i] = W.u;
    m_maxSpeedValid = false;
}

double GasPipe::getTemperature(int i) const {
    const Primitive W = toPrimitive(m_U[i]);
    return W.p / (W.rho * m_R);
}

double GasPipe::totalMass() const {
    double m = 0.0;
    for (const Conserved &U : m_U) m += U.rho;
    return m * m_area * m_dx;
}

double GasPipe::totalEnergy() const {
    double E = 0.0;
    for (const Conserved &U : m_U) E += U.E;
    return E * m_area * m_dx;
}

bool GasPipe::valid(const Primitive &W) const {
    return W.rho >= MinDensity && W.p >= MinPressure;
}

GasPipe::Primitive GasPipe::toPrimitive(const Conserved &U) const {
    Primitive W;
    W.rho = std::max(U.rho, MinDensity);
    W.u = U.mom / W.rho;
    W.p = std::max((m_gamma - 1) * (U.E - 0.5 * U.mom * W.u), MinPressure);
    for (int k = 0; k < Species; ++k) {
        W.y[k] = std::clamp(U.ry[k] / W.rho, 0.0, 1.0);
    }

    return W;
}

GasPipe::Conserved GasPipe::toConserved(const Primitive &W) const {
    Conserved U;
    U.rho = W.rho;
    U.mom = W.rho * W.u;
    U.E = W.p / (m_gamma - 1) + 0.5 * W.rho * W.u * W.u;
    for (int k = 0; k < Species; ++k) {
        U.ry[k] = W.rho * W.y[k];
    }

    return U;
}

GasPipe::Conserved GasPipe::physicalFlux(const Primitive &W) const {
    const double E = W.p / (m_gamma - 1) + 0.5 * W.rho * W.u * W.u;

    Conserved F;
    F.rho = W.rho * W.u;
    F.mom = W.rho * W.u * W.u + W.p;
    F.E = W.u * (E + W.p);
    for (int k = 0; k < Species; ++k) {
        F.ry[k] = F.rho * W.y[k];
    }

    return F;
}

double GasPipe::soundSpeed(const Primitive &W) const {
    return std::sqrt(m_gamma * W.p / W.rho);
}

// HLLC approximate Riemann solver (Toro), Davis wave speed estimates
GasPipe::Conserved GasPipe::hllc(const Primitive &L, const Primitive &R) const {
    const double cL = soundSpeed(L);
    const double cR = soundSpeed(R);
    const double SL = std::min(L.u - cL, R.u - cR);
    const double SR = std::max(L.u + cL, R.u + cR);

    if (SL >= 0) return physicalFlux(L);
    if (SR <= 0) return physicalFlux(R);

    const double mL = L.rho * (SL - L.u);
    const double mR = R.rho * (SR - R.u);
    const double S = (R.p - L.p + L.u * mL - R.u * mR) / (mL - mR);

    const Primitive &W = (S >= 0) ? L : R;
    const double Sk = (S >= 0) ? SL : SR;
    const double m = (S >= 0) ? mL : mR;

    const Conserved F = physicalFlux(W);
    const Conserved U = toConserved(W);
    const double f = m / (Sk - S);

    Conserved Us;
    Us.rho = f;
    Us.mom = f * S;
    Us.E = f * (U.E / W.rho + (S - W.u) * (S + W.p / m));
    for (int k = 0; k < Species; ++k) {
        Us.ry[k] = f * W.y[k];
    }

    Conserved result;
    result.rho = F.rho + Sk * (Us.rho - U.rho);
    result.mom = F.mom + Sk * (Us.mom - U.mom);
    result.E = F.E + Sk * (Us.E - U.E);
    for (int k = 0; k < Species; ++k) {
        result.ry[k] = F.ry[k] + Sk * (Us.ry[k] - U.ry[k]);
    }

    return result;
}

// Open end into free air (unflanged pipe). The air just outside acts as a
// mass (the end correction, 0.6 radius long) in parallel with a resistance
// (rho c of the air, the sound carried away): low notes reflect almost
// entirely, high ones increasingly leave as sound. The pressure this load
// takes is added to the reservoir's.
GasPipe::Primitive GasPipe::radiatingGhost(
    const Primitive &W, const Reservoir &reservoir, double normal, double dt, int end)
{
    if (!reservoir.radiating || reservoir.closed) {
        return ghost(W, reservoir, normal);
    }

    const double rhoAir = reservoir.p / (m_R * reservoir.T);
    const double cAir = std::sqrt(m_gamma * m_R * reservoir.T);
    const double R = rhoAir * cAir;
    const double endCorrection = 0.6 * 0.5 * m_diameter;
    const double k = dt * cAir / endCorrection;    // dt R / M
    const double Rs = R / (1 + k);                  // with the mass's response over the step
    double &uM = m_radiationVelocity[end];

    // Velocity the end would have against the reservoir's pressure alone,
    // then shared with the load (linearized with the gas's impedance)
    const Primitive b0 = ghost(W, reservoir, normal);
    const double Z = std::sqrt(m_gamma * b0.p * b0.rho);
    const double u0 = b0.u * normal;
    const double u = (u0 + (Rs / Z) * uM) / (1 + Rs / Z);

    Reservoir loaded = reservoir;
    loaded.p = reservoir.p + Rs * (u - uM);
    const Primitive b = ghost(W, loaded, normal);

    uM = (uM + k * b.u * normal) / (1 + k);
    return b;
}

// State just outside an end of the pipe, from the characteristic that
// reaches the end from inside and the conditions in the reservoir.
// normal: -1 at the left end, +1 at the right end.
GasPipe::Primitive GasPipe::ghost(
    const Primitive &W, const Reservoir &reservoir, double normal) const
{
    if (reservoir.closed) {
        Primitive mirror = W;
        mirror.u = -W.u;
        return mirror;
    }

    const double g = 0.5 * (m_gamma - 1);
    const double c = soundSpeed(W);
    const double un = W.u * normal;     // > 0: leaving the pipe
    const double J = un + c / g;        // Riemann invariant coming from inside

    if (un >= c) {
        // Supersonic outflow: nothing travels back into the pipe
        return W;
    }

    const double p0 = std::max(reservoir.p, MinPressure);
    const double T0 = std::max(reservoir.T, MinTemperature);

    // Speed of sound of the gas in the cell if it was brought (isentropically)
    // to the reservoir's pressure
    const double cI0 = c * std::pow(p0 / W.p, (m_gamma - 1) / (2 * m_gamma));
    const double ub = J - cI0 / g;

    if (ub >= 0) {
        // Outflow: the gas leaves at the reservoir's pressure
        Primitive b = W;
        if (ub < cI0) {
            b.p = p0;
            b.rho = m_gamma * p0 / (cI0 * cI0);
            b.u = ub * normal;
        }
        else {
            // Choked: the exit is sonic and above the reservoir's pressure
            const double cb = g * J / (1 + g);
            b.p = W.p * std::pow(cb / c, 2 * m_gamma / (m_gamma - 1));
            b.rho = m_gamma * b.p / (cb * cb);
            b.u = cb * normal;
        }

        return b;
    }

    // Inflow: gas from the reservoir accelerates without loss (stagnation
    // enthalpy kept) up to the velocity the wave coming from inside allows.
    // The reservoir's gas and the pipe's gas may have different temperatures:
    // they meet at the end with the same pressure and velocity.
    const double c0_2 = m_gamma * m_R * T0;
    const double a = cI0 / g;
    const double bb = g / c0_2;
    const double D = std::max(0.0, 1 + bb * (a * a - J * J));
    double w = std::min(0.0, (J - a * std::sqrt(D)) / (1 + a * a * bb));

    double cb_2 = c0_2 - g * w * w;
    if (cb_2 < w * w) {
        // Can't enter faster than sound through a constant section
        cb_2 = c0_2 / (1 + g);
        w = -std::sqrt(cb_2);
    }

    const double Tb = cb_2 / (m_gamma * m_R);
    Primitive b;
    b.p = p0 * std::pow(Tb / T0, m_gamma / (m_gamma - 1));
    b.rho = b.p / (m_R * Tb);
    b.u = w * normal;
    for (int k = 0; k < Species; ++k) {
        b.y[k] = reservoir.y[k];
    }

    return b;
}
