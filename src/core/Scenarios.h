/**
 * @file Scenarios.h
 * Catalogue of ready-made scenes ("situations") shared by the web app and the tests.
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
	std::string key;          ///< Short identifier used in links (#s=flag).
	std::string title;
	std::string description;
	std::vector<std::string> variants; ///< Names of the variants (at least one).
	int defaultResolution = 15;
	std::function<Simulation(const ScenarioOptions&)> build;
	int minResolution = 4;    ///< Smallest size the scene supports.
	int maxResolution = 80;   ///< Largest size offered (equal to min: the size is fixed).

	/// The resolution actually built for a request: 0 (or less) means the default, others are clamped.
	int resolutionFor(int requested) const {
		if (requested <= 0) return defaultResolution;
		return requested < minResolution ? minResolution : (requested > maxResolution ? maxResolution : requested);
	}
};

/// All scenarios in menu order.
const std::vector<ScenarioInfo>& scenarios();

/// Finds a scenario by key (case-insensitive) or 1-based menu number. Returns nullptr if not found.
const ScenarioInfo* findScenario(std::string_view keyOrNumber);

/// Builds a scenario by key, clamping options.resolution with ScenarioInfo::resolutionFor.
/// Throws std::invalid_argument for unknown keys.
Simulation buildScenario(std::string_view key, const ScenarioOptions& options = {});

} // namespace fabric

#endif
