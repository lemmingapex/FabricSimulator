// Scenario catalogue, command-line options and OBJ export.
#include "TestFramework.h"

#include "core/MeshIO.h"
#include "core/Options.h"
#include "core/Scenarios.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>

using namespace fabric;

namespace {

int countLines(const std::string& text, const std::string& prefix) {
	std::istringstream in(text);
	std::string line;
	int count = 0;
	while (std::getline(in, line))
		if (line.compare(0, prefix.size(), prefix) == 0) ++count;
	return count;
}

} // namespace

TEST(Scenarios, EveryVariantRunsStably) {
	for (const ScenarioInfo& info : scenarios()) {
		for (int v = 0; v < int(info.variants.size()); ++v) {
			ScenarioOptions o;
			o.variant = v;
			Simulation sim = info.build(o);
			REQUIRE(sim.system().particleCount() > 0);
			CHECK(sim.settings().timeStep > 0);
			CHECK_EQ(sim.hints().variantName, info.variants[v]);
			for (int i = 0; i < 300 && !sim.exploded(); ++i) sim.step();
			if (sim.exploded()) std::printf("    scenario %s variant %d exploded\n", info.key.c_str(), v);
			CHECK(!sim.exploded());
		}
	}
}

TEST(Scenarios, EveryScenarioWorksWithTheImplicitSolver) {
	for (const ScenarioInfo& info : scenarios()) {
		Simulation sim = info.build(ScenarioOptions{});
		sim.setIntegrator(makeIntegrator("Implicit"));
		sim.settings().timeStep *= 4; // implicit tolerates much larger steps
		const Real initialStrain = sim.system().maxStrain();
		for (int i = 0; i < 100; ++i) sim.step();
		CHECK(!sim.exploded());
		CHECK(std::isfinite(sim.system().kineticEnergy()));
		// Large steps must not produce wild stretching (classic/pendulum sag a lot by design; chain starts stretched).
		CHECK(sim.system().maxStrain() < std::max(Real(3), initialStrain));
	}
}

TEST(Scenarios, ResolutionControlsParticleCount) {
	ScenarioOptions o;
	o.resolution = 12;
	CHECK_EQ(buildScenario("classic", o).system().particleCount(), std::size_t(144));
	CHECK_EQ(buildScenario("drape", o).system().particleCount(), std::size_t(144));
	o.resolution = 4;
	CHECK_EQ(buildScenario("jelly", o).system().particleCount(), std::size_t(64));
	// Finer meshes get a smaller default step to stay stable.
	ScenarioOptions fine;
	fine.resolution = 50;
	CHECK(buildScenario("drape", fine).settings().timeStep < buildScenario("drape").settings().timeStep);
}

TEST(Scenarios, ClassicPinStyles) {
	const int n = 15;
	const int expected[5] = {2, 4 * n - 4, 2 * n - 1, 4, 1};
	for (int style = 0; style < 5; ++style) {
		ScenarioOptions o;
		o.variant = style;
		o.resolution = n;
		Simulation sim = buildScenario("classic", o);
		int pinned = 0;
		for (std::size_t i = 0; i < sim.system().particleCount(); ++i) pinned += sim.system().isPinned(int(i));
		CHECK_EQ(pinned, expected[style]);
	}
	ScenarioOptions wrap;
	wrap.variant = 5; // wraps around, like the 't' key
	CHECK_EQ(buildScenario("classic", wrap).hints().variantName, std::string("two corners"));
}

// Invariant check (holds by construction after the projection pass, but guards later passes
// such as self-collision or tearing from pushing particles back inside).
TEST(Scenarios, ClothIsOutsideTheBallAfterEveryStep) {
	Simulation sim = buildScenario("classic");
	const auto& ball = std::get<SphereCollider>(sim.colliders().front());
	for (int i = 0; i < 300; ++i) {
		sim.step();
		for (const Vec3& x : sim.system().state().x)
			CHECK(distance(x, ball.center) >= ball.radius + sim.settings().collision.margin - 1e-9);
	}
}

TEST(Scenarios, Lookup) {
	REQUIRE(findScenario("classic") != nullptr);
	CHECK_EQ(findScenario("FLAG")->key, std::string("flag"));
	CHECK_EQ(findScenario("1")->key, std::string("classic"));
	CHECK_EQ(findScenario("10")->key, std::string("pendulum"));
	CHECK_EQ(findScenario("fabric")->key, std::string("classic"));
	CHECK(findScenario("0") == nullptr);
	CHECK(findScenario("99") == nullptr);
	CHECK(findScenario("nope") == nullptr);
	CHECK(findScenario("99999999999") == nullptr); // regression: used to throw out_of_range
	bool threw = false;
	try {
		buildScenario("nope");
	} catch (const std::invalid_argument&) {
		threw = true;
	}
	CHECK(threw);
}

TEST(Options, PositionalShorthand) {
	const Options o = parseOptions(std::vector<std::string>{".04", "15", "RungeKutta4"});
	CHECK(o.error.empty());
	CHECK_NEAR(o.timeStep, 0.04, 1e-12);
	CHECK_EQ(o.resolution, 15);
	CHECK_EQ(o.integrator, std::string("RungeKutta4"));
}

TEST(Options, NamedFlags) {
	const Options o = parseOptions(std::vector<std::string>{"--scenario", "flag", "-i", "implicit", "--dt=0.01",
	                                                         "--size", "30", "--wind", "--tear", "--seed", "42",
	                                                         "--steps", "10", "--export", "out.obj", "--variant=1"});
	CHECK(o.error.empty());
	CHECK_EQ(o.scenario, std::string("flag"));
	CHECK_EQ(o.integrator, std::string("implicit"));
	CHECK_NEAR(o.timeStep, 0.01, 1e-12);
	CHECK_EQ(o.resolution, 30);
	CHECK(o.wind);
	CHECK(o.tearing);
	CHECK_EQ(o.seed, 42u);
	CHECK_EQ(o.steps, 10);
	CHECK_EQ(o.exportPath, std::string("out.obj"));
	CHECK_EQ(o.variant, 1);
}

TEST(Options, Errors) {
	CHECK(!parseOptions(std::vector<std::string>{"--bogus"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--dt", "abc"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--dt", "-1"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--size"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"0.04", "15x"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"0.04", "15", "RK4", "extra"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--dt", "inf"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--dt", "nan"}).error.empty());
	CHECK(!parseOptions(std::vector<std::string>{"--export-every", "5"}).error.empty());
	CHECK(parseOptions(std::vector<std::string>{"-h"}).help);
	CHECK(!parseOptions(std::vector<std::string>{}).stepsGiven);
	CHECK(parseOptions(std::vector<std::string>{"--steps", "500"}).stepsGiven);
}

TEST(Options, MakeSimulationAppliesSettings) {
	Options o = parseOptions(std::vector<std::string>{"--scenario", "curtain", "-i", "verlet", "--dt", "0.001",
	                                                   "--wind", "--self-collision", "--driver", "-n", "9"});
	Simulation sim;
	std::string error;
	REQUIRE(makeSimulation(o, sim, error));
	CHECK_EQ(std::string(sim.integrator().name()), std::string("Verlet"));
	CHECK_NEAR(sim.settings().timeStep, 0.001, 1e-15);
	CHECK(sim.system().forces().wind.enabled);
	CHECK(sim.settings().selfCollision);
	CHECK(sim.settings().driver.enabled);
	CHECK_EQ(sim.system().particleCount(), std::size_t(81));

	o.scenario = "nope";
	CHECK(!makeSimulation(o, sim, error));
	CHECK(error.find("nope") != std::string::npos);
	o.scenario = "classic";
	o.integrator = "warp-drive";
	CHECK(!makeSimulation(o, sim, error));
}

TEST(MeshIO, WritesClothAsTriangles) {
	ScenarioOptions o;
	o.resolution = 5;
	Simulation sim = buildScenario("drape", o);
	std::ostringstream out;
	writeObj(out, sim.system(), "drape");
	const std::string text = out.str();
	CHECK_EQ(countLines(text, "v "), 25);
	CHECK_EQ(countLines(text, "vn "), 25);
	CHECK_EQ(countLines(text, "f "), 32);
	CHECK(text.find("o drape") != std::string::npos);

	sim.system().breakSpring(0); // tears the triangles sharing that edge
	std::ostringstream torn;
	writeObj(torn, sim.system());
	CHECK(countLines(torn.str(), "f ") < 32);
}

TEST(MeshIO, WritesRopesAsLines) {
	ScenarioOptions o;
	o.resolution = 6;
	Simulation sim = buildScenario("rope", o);
	std::ostringstream out;
	writeObj(out, sim.system());
	CHECK_EQ(countLines(out.str(), "l "), 5);
	CHECK_EQ(countLines(out.str(), "f "), 0);
}

TEST(MeshIO, SequencePaths) {
	CHECK_EQ(sequencePath("out.obj", 7), std::string("out_0007.obj"));
	CHECK_EQ(sequencePath("dir.v2/frame", 12), std::string("dir.v2/frame_0012"));
	CHECK_EQ(sequencePath("a/b/c.obj", 123), std::string("a/b/c_0123.obj"));
}
