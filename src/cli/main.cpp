/**
 * fabricsim: headless driver for the physics core.
 *
 * Runs any scenario without a window: useful for benchmarking, regression
 * checks in CI, exporting OBJ sequences for offline rendering, and dumping
 * per-step diagnostics as CSV.
 */
#include "core/Builders.h"
#include "core/MeshIO.h"
#include "core/Options.h"
#include "core/Scenarios.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>

using namespace fabric;

namespace {

using Clock = std::chrono::steady_clock;

void listScenarios() {
	std::printf("%-3s %-12s %-26s %s\n", "#", "key", "title", "variants");
	int index = 1;
	for (const ScenarioInfo& s : scenarios()) {
		std::string variants;
		for (std::size_t v = 0; v < s.variants.size(); ++v) variants += (v ? ", " : "") + std::to_string(v) + "=" + s.variants[v];
		std::printf("%-3d %-12s %-26s %s\n", index++, s.key.c_str(), s.title.c_str(), variants.c_str());
	}
}

int runBenchmark(const Options& base) {
	const int sizes[] = {15, 30, 60};
	const int steps = base.stepsGiven && base.steps > 0 ? base.steps : 200;
	// One fixed step for every run so the stability column compares integrators on equal terms.
	const double dt = base.timeStep > 0 ? base.timeStep : 0.005;
	std::printf("Benchmark: classic scenario, dt=%g s, %d steps per run\n\n", dt, steps);
	std::printf("%-16s %6s %8s %10s %12s %10s %s\n", "integrator", "size", "springs", "evals/step", "ms/step", "steps/s",
	            "result");
	for (const std::string& name : integratorNames()) {
		for (int size : sizes) {
			Options o = base;
			o.scenario = "classic";
			o.integrator = name;
			o.resolution = size;
			o.timeStep = dt;
			Simulation sim;
			std::string error;
			if (!makeSimulation(o, sim, error)) {
				std::fprintf(stderr, "error: %s\n", error.c_str());
				return 1;
			}
			long evals = 0;
			const auto start = Clock::now();
			for (int i = 0; i < steps && !sim.exploded(); ++i) {
				sim.step();
				evals += sim.lastStepStats().evaluations;
			}
			const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
			const double perStep = ms / double(std::max<std::uint64_t>(1, sim.stepCount()));
			std::printf("%-16s %6d %8zu %10.1f %12.4f %10.0f %s\n", name.c_str(), size, sim.system().springs().size(),
			            double(evals) / double(sim.stepCount()), perStep, 1000.0 / perStep,
			            sim.exploded() ? "UNSTABLE" : "ok");
		}
	}
	return 0;
}

int runSimulation(const Options& o) {
	Simulation sim;
	std::string error;
	if (!makeSimulation(o, sim, error)) {
		std::fprintf(stderr, "error: %s\n", error.c_str());
		return 1;
	}
	const ScenarioInfo* info = findScenario(o.scenario);
	const ParticleSystem& sys = sim.system();
	// Human-readable output goes to stderr when stdout carries the CSV.
	FILE* text = o.csvPath == "-" ? stderr : stdout;
	if (!o.quiet) {
		std::fprintf(text, "Scenario:   %s (%s)\n", info->title.c_str(), sim.hints().variantName.c_str());
		std::fprintf(text, "Integrator: %s - %s\n", sim.integrator().name(), sim.integrator().description());
		std::fprintf(text, "Particles:  %zu   springs: %zu   triangles: %zu\n", sys.particleCount(), sys.springs().size(),
		             sys.triangles().size());
		std::fprintf(text, "Time step:  %g s   steps: %d   simulated: %g s\n", double(sim.settings().timeStep), o.steps,
		             o.steps * double(sim.settings().timeStep));
	}

	std::ofstream csvFile;
	std::ostream* csv = nullptr;
	if (!o.csvPath.empty()) {
		if (o.csvPath == "-") {
			csv = &std::cout;
		} else {
			csvFile.open(o.csvPath);
			if (!csvFile) {
				std::fprintf(stderr, "error: cannot write %s\n", o.csvPath.c_str());
				return 1;
			}
			csv = &csvFile;
		}
		*csv << "step,time,kinetic,potential,total,max_strain,contacts,self_contacts,broken_springs,evaluations,iterations,ms\n";
	}

	int exported = 0;
	auto exportFrame = [&](int frame) {
		const std::string path = o.exportEvery > 0 ? sequencePath(o.exportPath, frame) : o.exportPath;
		if (!writeObjFile(path, sys, info->key)) {
			std::fprintf(stderr, "error: cannot write %s\n", path.c_str());
			return false;
		}
		++exported;
		return true;
	};

	if (!o.exportPath.empty() && o.exportEvery > 0 && !exportFrame(0)) return 1;

	const auto start = Clock::now();
	for (int i = 1; i <= o.steps; ++i) {
		sim.step();
		if (csv) {
			const StepStats& st = sim.lastStepStats();
			char row[320];
			std::snprintf(row, sizeof row, "%d,%.6f,%.9g,%.9g,%.9g,%.6g,%d,%d,%d,%d,%d,%.5f\n", i, sim.time(),
			              double(sys.kineticEnergy()), double(sys.potentialEnergy()), double(sys.totalEnergy()),
			              double(sys.maxStrain()), st.contacts, st.selfContacts, sys.brokenSpringCount(), st.evaluations,
			              st.iterations, st.milliseconds);
			*csv << row;
		}
		if (!o.exportPath.empty() && o.exportEvery > 0 && i % o.exportEvery == 0 && !exportFrame(i / o.exportEvery)) return 1;
		if (sim.exploded()) break;
	}
	const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();

	if (!o.exportPath.empty() && o.exportEvery == 0 && !exportFrame(0)) return 1;

	if (!o.quiet) {
		if (sim.stepCount() > 0)
			std::fprintf(text, "\nWall time:  %.1f ms (%.4f ms/step, %.0f steps/s)\n", ms, ms / double(sim.stepCount()),
			             1000.0 * double(sim.stepCount()) / std::max(ms, 1e-9));
		std::fprintf(text, "Energy:     kinetic %.5g, total %.5g\n", double(sys.kineticEnergy()), double(sys.totalEnergy()));
		std::fprintf(text, "Max strain: %.2f%%   broken springs: %d\n", 100 * double(sys.maxStrain()), sys.brokenSpringCount());
		if (exported) std::fprintf(text, "Exported:   %d OBJ file(s)\n", exported);
	}
	if (sim.exploded()) {
		std::fprintf(stderr, "UNSTABLE: simulation blew up at step %llu (t=%.3f). Try a smaller --dt or --integrator implicit.\n",
		             static_cast<unsigned long long>(sim.stepCount()), sim.time());
		return 2;
	}
	return 0;
}

} // namespace

int main(int argc, char* argv[]) {
	const Options o = parseOptions(argc, argv);
	if (o.help) {
		std::cout << usage("fabricsim", true);
		return 0;
	}
	if (!o.error.empty()) {
		std::fprintf(stderr, "error: %s (see --help)\n", o.error.c_str());
		return 1;
	}
	if (o.listScenarios) {
		listScenarios();
		return 0;
	}
	if (o.benchmark) return runBenchmark(o);
	return runSimulation(o);
}
