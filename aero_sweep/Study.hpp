#pragma once

#include <string>

namespace aero_sweep {

struct StudyOptions {
    int draws = 5000;               // random dispersion draws
    std::string caseName = "H20A10";  // mass case of the detailed sections
    double minFoldDeg = 25.0;       // [deg] usable fold range
    double maxFoldDeg = 80.0;       // [deg]
    double meanFoldDeg = 58.0;      // [deg] mean of the forward and aft folds
};

// Prints the tables behind docs/aero_trim_study.md as Markdown on stdout.
void runStudy(const StudyOptions& options);

}  // namespace aero_sweep
