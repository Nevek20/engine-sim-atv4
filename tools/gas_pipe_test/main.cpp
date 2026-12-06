// Checks of the 1D exhaust pipe solver (GasPipe) against textbook results.
//
//   g++ -O2 -std=c++17 -Iinclude src/gas_pipe.cpp tools/gas_pipe_test/main.cpp -o gas-pipe-test
//   ./gas-pipe-test
//
// Exit code 0 when every check passes.

#include "../../include/gas_pipe.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {
    constexpr double Pi = 3.14159265358979323846;
    constexpr double Atm = 101325.0;
    constexpr double R = 287.0;
    int failures = 0;

    void check(bool ok, const char *what) {
        std::printf("  %s  %s\n", ok ? "ok  " : "FAIL", what);
        if (!ok) ++failures;
    }

    GasPipe::Parameters lossless(double length, double area, double cell) {
        GasPipe::Parameters p;
        p.length = length;
        p.area = area;
        p.cellLength = cell;
        p.maxCells = 2000;
        p.gasConstant = R;
        p.frictionFactor = 0;
        p.heatTransferScale = 0;
        p.acousticDamping = 0;
        return p;
    }

    double isentropicDensity(double p, double T0) {
        return Atm / (R * T0) * std::pow(p / Atm, 1 / 1.4);
    }

    // Exact solution of Sod's shock tube (nondimensional, diaphragm at 0.5)
    double sodDensity(double x, double t) {
        const double cL = std::sqrt(1.4), ps = 0.30313, us = 0.92745;
        const double rL = 0.42632, rR = 0.26557, S = 1.75216;
        const double csL = cL * std::pow(ps, 0.4 / 2.8);
        const double xi = (x - 0.5) / t;
        if (xi < -cL) return 1.0;
        if (xi < us - csL) return std::pow((2 / 2.4) * (cL - 0.2 * xi) / cL, 5.0);
        if (xi < us) return rL;
        if (xi < S) return rR;
        return 0.125;
    }

    // Closed at the left, open at the right, started in mode `mode`.
    // Returns the frequency (zero crossings at the closed end) and the decay
    // time of the amplitude.
    void ringDown(GasPipe::Parameters p, int mode, bool radiating, double seconds,
        double measureAt, double *frequency, double *tau)
    {
        GasPipe pipe;
        pipe.initialize(p, Atm, 300);
        const int N = pipe.getCellCount();
        for (int i = 0; i < N; ++i) {
            GasPipe::Primitive W = pipe.getCell(i);
            const double x = (i + 0.5) / N;
            W.p = Atm + 200 * std::cos((2 * mode - 1) * Pi * x / 2);
            W.rho = isentropicDensity(W.p, 300);
            pipe.setCell(i, W);
        }

        GasPipe::Reservoir left, right;
        left.closed = true;
        right.p = Atm;
        right.T = 300;
        right.radiating = radiating;

        const double fs = 50000;
        const int n = static_cast<int>(seconds * fs);
        std::vector<double> s(n);
        GasPipe::EndFlux a, b;
        for (int k = 0; k < n; ++k) {
            pipe.step(1 / fs, left, right, &a, &b);
            s[k] = pipe.getCell(0).p - Atm;
        }

        std::vector<double> crossings;
        for (int k = 1; k < n / 3; ++k) {
            if (s[k - 1] < 0 && s[k] >= 0) crossings.push_back(k - 1 + s[k - 1] / (s[k - 1] - s[k]));
        }
        *frequency = (crossings.size() - 1) / ((crossings.back() - crossings.front()) / fs);

        auto peak = [&](double t0, double t1) {
            double m = 0;
            for (int k = static_cast<int>(t0 * fs); k < static_cast<int>(t1 * fs); ++k) m = std::max(m, std::abs(s[k]));
            return m;
        };
        const double t1 = measureAt;
        *tau = t1 / std::log(peak(0, 0.03) / peak(t1, t1 + 0.03));
    }
}

int main() {
    std::printf("Sod shock tube (100 cells)\n");
    {
        GasPipe pipe;
        pipe.initialize(lossless(1.0, 1E-3, 0.01), Atm, 300);
        const int N = pipe.getCellCount();
        for (int i = 0; i < N; ++i) {
            GasPipe::Primitive W;
            const bool left = (i + 0.5) / N < 0.5;
            W.rho = left ? 1.0 : 0.125;
            W.p = left ? 1E5 : 1E4;
            pipe.setCell(i, W);
        }

        GasPipe::Reservoir wall;
        wall.closed = true;
        const double scale = std::sqrt(1E5);
        const double end = 0.2 / scale;
        double t = 0;
        GasPipe::EndFlux a, b;
        while (t < end - 1E-12) {
            const double dt = std::min(pipe.maxTimestep(0.8), end - t);
            pipe.step(dt, wall, wall, &a, &b);
            t += dt;
        }

        double error = 0;
        for (int i = 0; i < N; ++i) {
            error += std::abs(pipe.getCell(i).rho - sodDensity((i + 0.5) / N, 0.2)) / N;
        }
        const GasPipe::Primitive star = pipe.getCell(static_cast<int>(0.6 * N));
        std::printf("  L1 density error %.4f, u* %.1f m/s (exact %.1f), p* %.0f Pa (exact %.0f)\n",
            error, star.u, 0.92745 * scale, star.p, 0.30313E5);
        check(error < 0.01, "density profile");
        check(std::abs(star.u / (0.92745 * scale) - 1) < 0.02, "velocity behind the shock");
        check(std::abs(star.p / 0.30313E5 - 1) < 0.02, "pressure behind the shock");
    }

    std::printf("Closed-open pipe, 1 m, 300 K: quarter-wave resonance\n");
    {
        double f, tau;
        ringDown(lossless(1.0, 1E-3, 0.03), 1, false, 0.5, 0.4, &f, &tau);
        const double c = std::sqrt(1.4 * R * 300);
        std::printf("  lossless: %.2f Hz (c/4L = %.2f Hz), decay %.2f s\n", f, c / 4, tau);
        check(std::abs(f / (c / 4) - 1) < 0.005, "frequency c/4L");
        check(tau > 1.0, "little numerical damping");

        GasPipe::Parameters p = lossless(1.0, 1E-3, 0.03);
        p.acousticDamping = 1;
        p.acousticReferenceFrequency = 87;
        ringDown(p, 1, false, 0.5, 0.4, &f, &tau);
        // Kirchhoff: alpha = sqrt(omega nu / 2) (1 + (gamma - 1) / sqrt(Pr)) / (a c)
        const double a = std::sqrt(1E-3 / Pi);
        const double nu = 1.846E-5 / (Atm / (R * 300));
        const double alpha = std::sqrt(2 * Pi * 87 * nu / 2) * (1 + 0.4 / std::sqrt(0.7)) / (a * c);
        std::printf("  wall layer losses: decay %.3f s (theory %.3f s)\n", tau, 1 / (alpha * c));
        check(std::abs(tau * alpha * c - 1) < 0.25, "boundary layer damping");
    }

    std::printf("Open end radiating into air (1.5 m, 10 cm diameter)\n");
    {
        GasPipe::Parameters p = lossless(1.5, Pi * 0.05 * 0.05, 0.02);
        const double c = std::sqrt(1.4 * R * 300);
        for (int mode = 1; mode <= 5; mode += 2) {
            double f, tau;
            ringDown(p, mode, true, 0.6, (mode == 1) ? 0.4 : 0.15, &f, &tau);
            const double expected = (2 * mode - 1) * c / (4 * (1.5 + 0.6 * 0.05));
            const double ka = 2 * Pi * f / c * 0.05;
            const double theory = (2 * 1.5 / c) / (ka * ka / 2);
            std::printf("  mode %d: %.1f Hz (with end correction %.1f Hz), decay %.3f s (unflanged pipe %.3f s)\n",
                mode, f, expected, tau, theory);
            check(std::abs(f / expected - 1) < 0.01, "frequency with end correction");
            if (mode > 1) check(tau < theory && tau > 0.3 * theory, "radiation losses");
        }
    }

    std::printf("Steady flow from a reservoir at 1.2 atm\n");
    {
        GasPipe pipe;
        pipe.initialize(lossless(0.5, 1E-3, 0.03), Atm, 300);
        GasPipe::Reservoir left, right;
        left.p = 1.2 * Atm;
        left.T = 300;
        right.p = Atm;
        right.T = 300;
        GasPipe::EndFlux a, b;
        for (int k = 0; k < 20000; ++k) pipe.step(2.5E-5, left, right, &a, &b);

        const double M2 = (std::pow(1.2, 0.4 / 1.4) - 1) / 0.2;
        const double T = 300 / (1 + 0.2 * M2);
        const double exact = Atm / (R * T) * std::sqrt(M2 * 1.4 * R * T) * 1E-3;
        std::printf("  in %.5f kg/s, out %.5f kg/s, isentropic nozzle %.5f kg/s\n",
            -pipe.getLeftOutflow(), pipe.getRightOutflow(), exact);
        check(std::abs(pipe.getRightOutflow() / exact - 1) < 0.002, "mass flow");
    }

    std::printf("Hot box (1 L, 3 atm, 900 K) emptying through a pipe\n");
    {
        GasPipe pipe;
        pipe.initialize(lossless(0.6, 8E-4, 0.03), Atm, 300);
        const double V = 1E-3, cv = R / 0.4;
        double m = 3 * Atm * V / (R * 900), U = m * cv * 900;
        double outMass = 0, outEnergy = 0;
        const double mass0 = m + pipe.totalMass(), energy0 = U + pipe.totalEnergy();
        GasPipe::EndFlux a, b;
        for (int k = 0; k < 4000; ++k) {
            GasPipe::Reservoir box, air;
            box.T = U / (m * cv);
            box.p = m * R * box.T / V;
            air.p = Atm;
            air.T = 300;
            pipe.step(2.5E-5, box, air, &a, &b);
            m -= a.mass;
            U -= a.energy;
            outMass -= b.mass;
            outEnergy -= b.energy;
        }

        const double massError = (m + pipe.totalMass() + outMass - mass0) / mass0;
        const double energyError = (U + pipe.totalEnergy() + outEnergy - energy0) / energy0;
        std::printf("  box at %.0f Pa after 0.1 s, mass error %.1e, energy error %.1e\n",
            m * R * (U / (m * cv)) / V, massError, energyError);
        check(std::abs(massError) < 1E-12, "mass conserved");
        check(std::abs(energyError) < 1E-12, "energy conserved");
    }

    std::printf(failures == 0 ? "All checks passed\n" : "%d check(s) failed\n", failures);
    return failures == 0 ? 0 : 1;
}
