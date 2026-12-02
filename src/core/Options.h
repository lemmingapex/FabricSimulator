/**
 * @file Options.h
 * Command-line options shared by the GUI (FabricSimulator) and the headless CLI (fabricsim).
 *
 * A positional shorthand is also accepted:
 *     FabricSimulator [Step Size] [System Size] [Integrator]
 */
#ifndef FABRIC_OPTIONS_H
#define FABRIC_OPTIONS_H

#include "Simulation.h"

#include <cstdint>
#include <string>
#include <vector>

namespace fabric {

struct Options {
	std::string scenario = "classic";
	std::string integrator = "RungeKutta4";
	int resolution = 0;      ///< 0 = scenario default
	int variant = 0;
	double timeStep = 0;     ///< 0 = scenario default
	std::uint32_t seed = 1;
	bool wind = false;
	bool tearing = false;
	bool selfCollision = false;
	bool driver = false;

	// Headless-only
	int steps = 500;
	bool stepsGiven = false; ///< True if --steps was passed (the benchmark uses its own default otherwise).
	std::string exportPath;  ///< Write the final frame (or a sequence with exportEvery) as OBJ.
	int exportEvery = 0;
	std::string csvPath;     ///< Per-step diagnostics as CSV ("-" for stdout).
	bool benchmark = false;
	bool listScenarios = false;
	bool quiet = false;

	// GUI-only
	std::string screenshotPath; ///< Simulate `steps` steps, save one frame as BMP, exit.
	std::string view;           ///< Initial view: shaded, springs, particles, strain.
	int smoothing = 2;          ///< Display subdivision levels for cloth surfaces (0-3).

	bool help = false;
	std::string error;       ///< Non-empty if parsing failed.
};

Options parseOptions(const std::vector<std::string>& args);
Options parseOptions(int argc, char* argv[]);

std::string usage(const std::string& program, bool headless);

/// Builds the requested scenario and applies integrator, time step and toggles.
/// Returns false and sets `error` if a name is not recognised.
bool makeSimulation(const Options& options, Simulation& out, std::string& error);

} // namespace fabric

#endif
