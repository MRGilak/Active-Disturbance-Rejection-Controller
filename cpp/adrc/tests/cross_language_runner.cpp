// Runs the closed loops compared by python/tests/test_cross_language.py and
// writes them to a CSV file. Keep in sync with that file and with
// matlab/tests/cross_language_reference.m.
#include "adrc/ADRC.hpp"

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: adrc_cross_language <output.csv>\n";
        return 1;
    }

    const double dt = 0.001;
    const int steps = 4001;
    const int stepIndex = 2000; // the reference steps from 0 to 1 at 2 s
    const double inf = std::numeric_limits<double>::infinity();

    // Exact zero-order-hold discretization of 1 / (s^2 + 10 s + 16), poles -2 and -8.
    const double p = std::exp(-2.0 * dt), q = std::exp(-8.0 * dt);
    const double Ad[2][2] = {{(8 * p - 2 * q) / 6, (p - q) / 6},
                             {-16 * (p - q) / 6, (8 * q - 2 * p) / 6}};
    const double Bd[2] = {1.0 / 16 - p / 12 + q / 48, (p - q) / 6};

    ADRC standard(2), cascaded(2), constrained(2), firstOrder(1);
    standard.initialize(0.5, 10.0, 1.0, -inf, inf, dt);
    cascaded.initialize(12.0, {120.0, 240.0}, 1.0, -inf, inf, dt,
                        {}, 0.0, 0.0, "none", {}, false, 2, {2, 2});
    // Tracking differentiator, input delay and active saturation.
    constrained.initialize(8.0, {80.0}, 1.0, -5.0, 18.0, dt,
                           {}, 0.0, 0.005, "euler", {0.99});
    firstOrder.initialize(4.0, {40.0}, 0.125, -inf, inf, dt);
    std::array<ADRC *, 4> controllers = {&standard, &cascaded, &constrained, &firstOrder};

    std::ofstream file(argv[1]);
    if (!file)
    {
        std::cerr << "Cannot write " << argv[1] << "\n";
        return 1;
    }
    file << "time,y_standard,y_cascaded,y_constrained,y_first_order,"
            "fest_standard,fest_cascaded,fest_constrained,fest_first_order\n"
         << std::setprecision(17);

    double x[4][2] = {};
    for (int k = 0; k < steps; ++k)
    {
        const double reference = k >= stepIndex ? 1.0 : 0.0;
        double u[4];
        for (int i = 0; i < 4; ++i)
            u[i] = controllers[i]->step(reference, x[i][0]);

        file << k * dt;
        for (int i = 0; i < 4; ++i)
            file << ',' << x[i][0];
        for (int i = 0; i < 4; ++i)
            file << ',' << controllers[i]->getEstimatedDisturbance();
        file << '\n';

        for (int i = 0; i < 4; ++i)
        {
            const double x0 = x[i][0], x1 = x[i][1];
            x[i][0] = Ad[0][0] * x0 + Ad[0][1] * x1 + Bd[0] * u[i];
            x[i][1] = Ad[1][0] * x0 + Ad[1][1] * x1 + Bd[1] * u[i];
        }
    }
    return file ? 0 : 1;
}
