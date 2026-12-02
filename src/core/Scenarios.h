/**
 * @file Scenarios.h
 * Catalogue of ready-made scenes ("situations") shared by the GUI, CLI and tests.
 */
#ifndef FABRIC_SCENARIOS_H
#define FABRIC_SCENARIOS_H

#include "Simulation.h"

#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace fabric {

struct ScenarioOptions {
	int resolution = 0;      ///< Particles per side (0 = scenario default).
	std::uint32_t seed = 1;  ///< Seeds every random choice (wind phase, random chain, ...).
	int variant = 0;         ///< Scenario-specific variant, e.g. pin style for "classic". Wraps around.
};

struct ScenarioInfo {
	std::string key;          ///< Short identifier used on the command line.
	std::string title;
	std::string description;
	std::vector<std::string> variants; ///< Names of the variants (at least one).
	int defaultResolution = 15;
	std::function<Simulation(const ScenarioOptions&)> build;
};

/// All scenarios in menu order (keys 1..9, 0 in the GUI map to the first ten).
const std::vector<ScenarioInfo>& scenarios();

/// Finds a scenario by key (case-insensitive) or 1-based menu number. Returns nullptr if not found.
const ScenarioInfo* findScenario(std::string_view keyOrNumber);

/// Convenience: build a scenario by key; throws std::invalid_argument for unknown keys.
Simulation buildScenario(std::string_view key, const ScenarioOptions& options = {});

} // namespace fabric

#endif
