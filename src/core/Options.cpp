#include "Options.h"

#include "Scenarios.h"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace fabric {

namespace {

bool parseDouble(const std::string& s, double& out) {
	if (s.empty()) return false;
	char* end = nullptr;
	errno = 0;
	out = std::strtod(s.c_str(), &end);
	return errno == 0 && end && *end == '\0' && std::isfinite(out);
}

bool parseInt(const std::string& s, long long& out) {
	if (s.empty()) return false;
	char* end = nullptr;
	errno = 0;
	out = std::strtoll(s.c_str(), &end, 10);
	return errno == 0 && end && *end == '\0';
}

} // namespace

Options parseOptions(int argc, char* argv[]) {
	std::vector<std::string> args;
	for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
	return parseOptions(args);
}

Options parseOptions(const std::vector<std::string>& args) {
	Options o;
	int positional = 0;

	auto fail = [&o](const std::string& message) {
		if (o.error.empty()) o.error = message;
	};

	for (std::size_t i = 0; i < args.size(); ++i) {
		std::string arg = args[i];
		std::string value;
		bool hasInlineValue = false;
		if (arg.size() > 2 && arg.compare(0, 2, "--") == 0) {
			const std::size_t eq = arg.find('=');
			if (eq != std::string::npos) {
				value = arg.substr(eq + 1);
				arg = arg.substr(0, eq);
				hasInlineValue = true;
			}
		}
		auto next = [&](const char* name) -> std::string {
			if (hasInlineValue) return value;
			if (i + 1 >= args.size()) {
				fail(std::string("missing value for ") + name);
				return "";
			}
			return args[++i];
		};
		auto nextInt = [&](const char* name, long long lo, long long hi) -> long long {
			long long v = 0;
			const std::string s = next(name);
			if (!parseInt(s, v) || v < lo || v > hi) fail(std::string("invalid value for ") + name + ": '" + s + "'");
			return v;
		};
		auto nextDouble = [&](const char* name) -> double {
			double v = 0;
			const std::string s = next(name);
			if (!parseDouble(s, v) || !(v > 0)) fail(std::string("invalid value for ") + name + ": '" + s + "'");
			return v;
		};

		if (arg == "-h" || arg == "--help") o.help = true;
		else if (arg == "-s" || arg == "--scenario") o.scenario = next("--scenario");
		else if (arg == "-i" || arg == "--integrator") o.integrator = next("--integrator");
		else if (arg == "-n" || arg == "--size") o.resolution = int(nextInt("--size", 1, 400));
		else if (arg == "--variant") o.variant = int(nextInt("--variant", 0, 1000));
		else if (arg == "--dt") o.timeStep = nextDouble("--dt");
		else if (arg == "--seed") o.seed = std::uint32_t(nextInt("--seed", 0, 4294967295LL));
		else if (arg == "--wind") o.wind = true;
		else if (arg == "--tear") o.tearing = true;
		else if (arg == "--self-collision") o.selfCollision = true;
		else if (arg == "--driver") o.driver = true;
		else if (arg == "--steps") {
			o.steps = int(nextInt("--steps", 0, 100000000));
			o.stepsGiven = true;
		}
		else if (arg == "--export") o.exportPath = next("--export");
		else if (arg == "--export-every") o.exportEvery = int(nextInt("--export-every", 1, 100000000));
		else if (arg == "--csv") o.csvPath = next("--csv");
		else if (arg == "--benchmark") o.benchmark = true;
		else if (arg == "--list") o.listScenarios = true;
		else if (arg == "-q" || arg == "--quiet") o.quiet = true;
		else if (arg == "--screenshot") o.screenshotPath = next("--screenshot");
		else if (arg == "--view") o.view = next("--view");
		else if (arg == "--smooth") o.smoothing = int(nextInt("--smooth", 0, 3));
		else if (!arg.empty() && arg[0] == '-' && arg != "-" && !std::isdigit(static_cast<unsigned char>(arg[1])) && arg[1] != '.')
			fail("unknown option: " + arg);
		else {
			// Positional shorthand: [Step Size] [System Size] [Integrator]
			switch (positional++) {
			case 0: {
				double dt = 0;
				if (!parseDouble(arg, dt) || !(dt > 0)) fail("invalid step size: '" + arg + "'");
				o.timeStep = dt;
				break;
			}
			case 1: {
				long long n = 0;
				if (!parseInt(arg, n) || n < 1 || n > 400) fail("invalid system size: '" + arg + "'");
				o.resolution = int(n);
				break;
			}
			case 2: o.integrator = arg; break;
			default: fail("too many arguments: '" + arg + "'");
			}
		}
	}
	if (o.exportEvery > 0 && o.exportPath.empty()) fail("--export-every needs --export FILE.obj");
	return o;
}

std::string usage(const std::string& program, bool headless) {
	std::ostringstream u;
	u << "Usage:\n"
	  << "  " << program << " [options]\n"
	  << "  " << program << " [Step Size] [System Size] [Integrator]     (shorthand)\n\n"
	  << "Examples:\n"
	  << "  " << program << " .04 15 RungeKutta4\n"
	  << "  " << program << " --scenario flag --integrator implicit --dt 0.01\n";
	if (headless)
		u << "  " << program << " --scenario drape --steps 900 --export drape.obj --export-every 10\n"
		  << "  " << program << " --benchmark\n";
	u << "\nOptions:\n"
	  << "  -s, --scenario NAME   scene to simulate (see --list); default classic\n"
	  << "  -i, --integrator NAME RungeKutta4, SymplecticEuler, Verlet, Trapezoidal,\n"
	  << "                        ForwardEuler, RK45, Implicit (prefixes work: F, T, R, I...)\n"
	  << "  -n, --size N          particles per side (scenario default if omitted)\n"
	  << "      --variant K       scenario variant, e.g. classic pin style 0-4\n"
	  << "      --dt SECONDS      fixed time step (scenario default if omitted)\n"
	  << "      --seed N          random seed (wind gusts, random chain)\n"
	  << "      --wind            start with wind enabled\n"
	  << "      --tear            enable tearing\n"
	  << "      --self-collision  enable particle self-collision\n"
	  << "      --driver          start with the sinusoidal driver on\n";
	if (headless)
		u << "      --steps N         number of steps to simulate (default 500)\n"
		  << "      --export FILE.obj write the final frame as OBJ\n"
		  << "      --export-every K  with --export, write every K-th step as FILE_0000.obj...\n"
		  << "      --csv FILE        per-step diagnostics (energy, strain, timing); '-' = stdout\n"
		  << "      --benchmark       time every integrator on several cloth sizes\n"
		  << "      --list            list scenarios and exit\n"
		  << "  -q, --quiet           only print errors\n";
	else
		u << "      --view MODE       start in shaded, springs, particles or strain view\n"
		  << "      --smooth N        surface smoothing levels 0-3 (default 2)\n"
		  << "      --screenshot F.bmp simulate --steps N steps, save one frame and exit\n"
		  << "      --steps N         steps before the screenshot (default 500)\n";
	u << "  -h, --help            show this help\n";
	return u.str();
}

bool makeSimulation(const Options& options, Simulation& out, std::string& error) {
	const ScenarioInfo* info = findScenario(options.scenario);
	if (!info) {
		error = "unknown scenario '" + options.scenario + "' (try --list)";
		return false;
	}
	auto integrator = makeIntegrator(options.integrator);
	if (!integrator) {
		error = "unknown integrator '" + options.integrator + "'";
		return false;
	}
	ScenarioOptions so;
	so.resolution = options.resolution;
	so.seed = options.seed;
	so.variant = options.variant;
	out = info->build(so);
	out.setIntegrator(std::move(integrator));
	if (options.timeStep > 0) out.settings().timeStep = options.timeStep;
	if (options.wind) out.system().forces().wind.enabled = true;
	if (options.tearing) out.settings().tearing = true;
	if (options.selfCollision) out.settings().selfCollision = true;
	if (options.driver && !out.settings().driver.enabled) out.toggleDriver();
	return true;
}

} // namespace fabric
