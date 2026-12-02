/**
 * FabricSimulator: interactive OpenGL/GLUT front end for the physics core.
 *
 * Author: Scott Wiedemann. See README.md for controls and docs/ for the
 * physics and architecture notes.
 */
#include "Camera.h"
#include "GLIncludes.h"
#include "Renderer.h"
#ifdef __APPLE__
#include "MacInput.h"
#endif

#include "core/MeshIO.h"
#include "core/Options.h"
#include "core/Scenarios.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace fabric;

namespace {

using Clock = std::chrono::steady_clock;
constexpr float kPi = 3.14159265358979f;

struct App {
	Options options;
	Simulation sim;
	Camera camera;
	Renderer renderer;
	RenderOptions render;

	int width = 1024;
	int height = 720;

	bool paused = false;
	bool showHud = true;
	bool showHelp = false;
	double speedMultiplier = 1;  ///< User adjustment on top of the scenario's playback speed.

	// Mouse state
	bool mouseDown = false;
	int activeButton = -1; ///< Button that started the current drag (others are ignored until it is released).
	bool grabbing = false;
	Vec3 grabPlanePoint;
	Vec3 grabPlaneNormal;

	// Timing
	Clock::time_point lastFrame = Clock::now();
	double fps = 0;
	double simMsPerFrame = 0;
	int stepsLastFrame = 0;
	double realtimeRatio = 1;

	std::string flash; ///< Transient status message
	double flashUntil = 0;
	double wallTime = 0;
};

App* app = nullptr;


void say(const char* fmt, ...) {
	char buffer[256];
	va_list args;
	va_start(args, fmt);
	std::vsnprintf(buffer, sizeof buffer, fmt, args);
	va_end(args);
	std::printf("%s\n", buffer);
	app->flash = buffer;
	app->flashUntil = app->wallTime + 2.5;
}

const ScenarioInfo& currentScenario() {
	const ScenarioInfo* info = findScenario(app->options.scenario);
	return info ? *info : scenarios().front();
}

int currentResolution() {
	return app->options.resolution > 0 ? app->options.resolution : currentScenario().defaultResolution;
}

void resetCamera() {
	const Mat4 eye = Mat4::rotationX(kPi / 12) * Mat4::rotationY(-kPi / 4);
	app->camera.SetDistance(float(app->sim.hints().cameraDistance));
	app->camera.SetRotation(eye);
	app->camera.SetCenter(app->sim.hints().cameraCenter);
}

/// (Re)builds the current scenario. keepToggles preserves wind/tearing/self-collision/driver across rebuilds.
void rebuild(bool keepToggles, bool moveCamera) {
	const bool wind = app->sim.system().forces().wind.enabled;
	const bool tearing = app->sim.settings().tearing;
	const bool selfCollision = app->sim.settings().selfCollision;
	const bool driver = app->sim.settings().driver.enabled;

	Options o = app->options;
	if (keepToggles) {
		o.wind = wind;
		o.tearing = tearing;
		o.selfCollision = selfCollision;
	}
	Simulation next;
	std::string error;
	if (!makeSimulation(o, next, error)) {
		say("error: %s", error.c_str());
		return;
	}
	if (keepToggles) {
		next.system().forces().wind.enabled = wind;
		next.settings().tearing = tearing;
		next.settings().selfCollision = selfCollision;
		if (next.settings().driver.enabled != driver) next.toggleDriver();
	}
	app->sim = std::move(next);
	if (moveCamera) resetCamera();
	app->grabbing = false;
}

void switchScenario(const std::string& key) {
	app->options.scenario = key;
	app->options.resolution = 0;
	app->options.variant = 0;
	app->options.timeStep = 0;
	app->options.wind = app->options.tearing = app->options.selfCollision = app->options.driver = false;
	app->speedMultiplier = 1;
	rebuild(false, true);
	const ScenarioInfo& s = currentScenario();
	say("Scenario: %s - %s", s.title.c_str(), s.description.c_str());
}

void cycleIntegrator(int direction) {
	const auto& names = integratorNames();
	const std::string current = app->sim.integrator().name();
	int index = 0;
	for (int i = 0; i < int(names.size()); ++i)
		if (names[i] == current) index = i;
	index = (index + direction + int(names.size())) % int(names.size());
	app->options.integrator = names[index];
	app->sim.setIntegrator(makeIntegrator(names[index]));
	say("Integrator: %s (%s)", app->sim.integrator().name(), app->sim.integrator().description());
}

void printHelp() {
	std::printf(
	    "\nControls\n"
	    "========\n"
	    "Mouse\n"
	    "  left drag on cloth       grab and pull particles\n"
	    "  left drag elsewhere      rotate camera\n"
	    "  shift+left / middle drag pan camera\n"
	    "  right / alt+left drag    zoom camera (also scroll wheel, trackpad scroll/pinch, + and -)\n"
	    "Scenes\n"
	    "  1-9, 0                   choose scenario (c = random chain, f = classic)\n"
	    "  r                        reset scenario\n"
	    "  t                        next variant (classic: fixed-point style)\n"
	    "  up / down                increase / decrease resolution\n"
	    "Simulation\n"
	    "  p                        pause / resume;  n = single step while paused\n"
	    "  i / I                    next / previous integrator\n"
	    "  [ / ]                    halve / double the time step\n"
	    "  left / right             slower / faster playback\n"
	    "  w                        toggle wind\n"
	    "  s                        toggle sinusoidal movement of pinned points\n"
	    "  x                        toggle tearing\n"
	    "  k                        toggle self-collision\n"
	    "View\n"
	    "  m                        render mode (shaded / springs / particles)\n"
	    "  v                        strain colouring\n"
	    "  o                        surface smoothing (0-3 subdivision levels)\n"
	    "  g                        floor shadows\n"
	    "  space                    reset camera\n"
	    "  h                        help overlay;  ` toggles the HUD\n"
	    "  e                        export current frame as OBJ\n"
	    "  esc / q                  quit\n\n");
}

// ---- HUD -----------------------------------------------------------------------------

void drawText(int x, int y, const std::string& text, void* font = GLUT_BITMAP_9_BY_15) {
	glRasterPos2i(x, y);
	for (char c : text) glutBitmapCharacter(font, c);
}

void drawHud() {
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	gluOrtho2D(0, app->width, app->height, 0);
	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();
	glDisable(GL_LIGHTING);
	glDisable(GL_DEPTH_TEST);

	const Simulation& sim = app->sim;
	const ParticleSystem& sys = sim.system();
	const ScenarioInfo& scenario = currentScenario();
	int scenarioIndex = 1;
	for (const ScenarioInfo& s : scenarios()) {
		if (&s == &scenario) break;
		++scenarioIndex;
	}
	auto onOff = [](bool b) { return b ? "ON " : "off"; };
	char line[256];
	std::vector<std::string> lines;
	std::snprintf(line, sizeof line, "[%d] %s - %s", scenarioIndex, scenario.title.c_str(), sim.hints().variantName.c_str());
	lines.push_back(line);
	std::snprintf(line, sizeof line, "%s  dt=%.4gs  speed %.2gx  t=%.1fs", sim.integrator().name(),
	              double(sim.settings().timeStep), app->speedMultiplier, sim.time());
	lines.push_back(line);
	std::snprintf(line, sizeof line, "%zu particles  %zu springs  %zu triangles  (size %d)  smoothing %d%s",
	              sys.particleCount(), sys.springs().size(), sys.triangles().size(), currentResolution(),
	              app->renderer.effectiveSmoothing() < 0 ? 0 : app->renderer.effectiveSmoothing(),
	              app->renderer.perPixelLighting() ? "" : " (basic lighting)");
	lines.push_back(line);
	std::snprintf(line, sizeof line, "wind %s  driver %s  tear %s  self-collide %s  broken %d",
	              onOff(sys.forces().wind.enabled), onOff(sim.settings().driver.enabled), onOff(sim.settings().tearing),
	              onOff(sim.settings().selfCollision), sys.brokenSpringCount());
	lines.push_back(line);
	std::snprintf(line, sizeof line, "%.0f fps  %d steps/frame  physics %.2f ms/frame  %.0f%% real-time  max strain %.0f%%",
	              app->fps, app->stepsLastFrame, app->simMsPerFrame, 100 * app->realtimeRatio, 100 * double(sys.maxStrain()));
	lines.push_back(line);

	glColor4f(0.f, 0.f, 0.f, 0.f);
	int y = 20;
	glColor3f(0.92f, 0.92f, 0.95f);
	for (const std::string& l : lines) {
		drawText(12, y, l);
		y += 18;
	}
	glColor3f(0.6f, 0.62f, 0.7f);
	drawText(12, y, "h: help   1-0: scenes   i: integrator   m: render mode   p: pause");
	y += 24;

	if (sim.exploded()) {
		glColor3f(1.f, 0.35f, 0.3f);
		drawText(12, y, "UNSTABLE: the integrator blew up. Press r to reset; try i (Implicit/RK4) or [ for a smaller dt.");
		y += 18;
	} else if (app->paused) {
		glColor3f(1.f, 0.85f, 0.3f);
		drawText(12, y, "PAUSED  (p resume, n step)");
		y += 18;
	}
	if (!app->flash.empty() && app->wallTime < app->flashUntil) {
		glColor3f(0.55f, 0.85f, 1.f);
		drawText(12, app->height - 16, app->flash);
	}

	if (app->showHelp) {
		static const char* help[] = {
		    "MOUSE  left-drag cloth: grab | left-drag empty: rotate | shift+left/middle: pan | right/alt+left/wheel/pinch/+-: zoom",
		    "SCENES 1-9,0 pick | c chain | f classic | r reset | t variant | up/down resolution",
		    "SIM    p pause | n step | i/I integrator | [ ] time step | left/right playback speed",
		    "FORCES w wind | s sinusoidal driver | x tearing | k self-collision",
		    "VIEW   m mode | v strain | o smoothing | g shadows | space camera | ` HUD | e export OBJ | q quit",
		};
		int hy = app->height - 30 - 18 * 5;
		glColor3f(0.85f, 0.9f, 0.75f);
		for (const char* h : help) {
			drawText(12, hy, h);
			hy += 18;
		}
	}

	glEnable(GL_DEPTH_TEST);
	glEnable(GL_LIGHTING);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();
	glMatrixMode(GL_MODELVIEW);
}

// ---- GLUT callbacks ------------------------------------------------------------------

bool saveScreenshot(const std::string& path);

void display() {
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
	glMatrixMode(GL_PROJECTION);
	glLoadMatrixf(app->camera.projectionMatrix().toFloats().data());
	glMatrixMode(GL_MODELVIEW);
	glLoadMatrixf(app->camera.viewMatrix().toFloats().data());

	app->renderer.draw(app->sim, app->render);

	if (app->mouseDown && !app->grabbing) {
		// Axes at the rotation centre while dragging.
		glPushMatrix();
		const Vec3 c = app->camera.GetCenter();
		glTranslatef(float(c.x), float(c.y), float(c.z));
		glDisable(GL_LIGHTING);
		glLineWidth(2);
		glBegin(GL_LINES);
		glColor3f(1.0f, 0.5f, 0.5f); glVertex3f(0, 0, 0); glVertex3f(1, 0, 0);
		glColor3f(0.5f, 1.0f, 0.5f); glVertex3f(0, 0, 0); glVertex3f(0, 1, 0);
		glColor3f(0.5f, 0.5f, 1.0f); glVertex3f(0, 0, 0); glVertex3f(0, 0, 1);
		glEnd();
		glEnable(GL_LIGHTING);
		glPopMatrix();
	}

	if (app->showHud) drawHud();

	if (!app->options.screenshotPath.empty()) {
		glFinish();
		const bool ok = saveScreenshot(app->options.screenshotPath);
		std::printf("%s %s\n", ok ? "Saved" : "Could not write", app->options.screenshotPath.c_str());
		std::exit(ok ? 0 : 1);
	}
	glutSwapBuffers();
}

void reshape(int w, int h) {
	app->width = std::max(1, w);
	app->height = std::max(1, h);
	app->camera.SetDimensions(app->width, app->height);
	app->camera.SetViewport(0, 0, app->width, app->height);
	app->camera.ApplyViewport();
	app->camera.SetPerspective(50);
}

/// Saves the current back buffer as a 24-bit BMP (no image library needed).
bool saveScreenshot(const std::string& path) {
	const int w = app->width, h = app->height;
	const int rowBytes = (3 * w + 3) & ~3;
	std::vector<unsigned char> pixels(std::size_t(rowBytes) * h);
	glPixelStorei(GL_PACK_ALIGNMENT, 4);
	glReadBuffer(GL_BACK);
	glReadPixels(0, 0, w, h, GL_BGR, GL_UNSIGNED_BYTE, pixels.data()); // bottom-up, as BMP expects
	FILE* f = std::fopen(path.c_str(), "wb");
	if (!f) return false;
	auto u16 = [f](unsigned v) { std::fputc(int(v & 0xFF), f); std::fputc(int((v >> 8) & 0xFF), f); };
	auto u32 = [&u16](unsigned v) { u16(v & 0xFFFF); u16(v >> 16); };
	const unsigned dataSize = unsigned(pixels.size());
	std::fputc('B', f);
	std::fputc('M', f);
	u32(54 + dataSize); u32(0); u32(54);                     // file header
	u32(40); u32(unsigned(w)); u32(unsigned(h)); u16(1); u16(24); // info header
	u32(0); u32(dataSize); u32(2835); u32(2835); u32(0); u32(0);
	const bool ok = std::fwrite(pixels.data(), 1, pixels.size(), f) == pixels.size();
	return std::fclose(f) == 0 && ok;
}

void exportFrame() {
	char path[128];
	std::snprintf(path, sizeof path, "%s_%06llu.obj", currentScenario().key.c_str(),
	              static_cast<unsigned long long>(app->sim.stepCount()));
	if (writeObjFile(path, app->sim.system(), currentScenario().key)) say("Exported %s", path);
	else say("Could not write %s", path);
}

void keyboard(unsigned char key, int, int) {
	Simulation& sim = app->sim;
	switch (key) {
	case 27:
	case 'q': std::exit(0);
	case '1': case '2': case '3': case '4': case '5': case '6': case '7': case '8': case '9':
		switchScenario(std::to_string(key - '0'));
		break;
	case '0': switchScenario("10"); break;
	case 'c': switchScenario("chain"); break;
	case 'f': switchScenario("classic"); break;
	case 'r':
		rebuild(true, false);
		say("Reset");
		break;
	case 't':
		app->options.variant = (app->options.variant + 1) % int(currentScenario().variants.size());
		rebuild(true, false);
		say("Variant: %s", app->sim.hints().variantName.c_str());
		break;
	case 'i': cycleIntegrator(+1); break;
	case 'I': cycleIntegrator(-1); break;
	case '[':
	case ']': {
		const double dt = std::clamp(double(sim.settings().timeStep) * (key == ']' ? 2.0 : 0.5), 1e-5, 0.2);
		sim.settings().timeStep = dt;
		app->options.timeStep = dt;
		say("Time step: %.5g s", dt);
		break;
	}
	case 'p':
		app->paused = !app->paused;
		say(app->paused ? "Paused" : "Running");
		break;
	case 'n':
		if (app->paused) sim.step();
		break;
	case 'w':
		sim.system().forces().wind.enabled = !sim.system().forces().wind.enabled;
		say("Wind %s", sim.system().forces().wind.enabled ? "on" : "off");
		break;
	case 's':
		sim.toggleDriver();
		say("Sinusoidal movement %s", sim.settings().driver.enabled ? "on" : "off");
		break;
	case 'x':
		sim.settings().tearing = !sim.settings().tearing;
		say("Tearing %s (strain > %.0f%%)", sim.settings().tearing ? "on" : "off", 100 * double(sim.settings().tearStrain));
		break;
	case 'k':
		sim.settings().selfCollision = !sim.settings().selfCollision;
		say("Self-collision %s", sim.settings().selfCollision ? "on" : "off");
		break;
	case 'm':
		app->render.mode = RenderMode((int(app->render.mode) + 1) % int(RenderMode::Count));
		say("Render mode: %s", toString(app->render.mode));
		break;
	case 'v':
		app->render.strainColors = !app->render.strainColors;
		say("Strain colours %s", app->render.strainColors ? "on" : "off");
		break;
	case 'o':
		app->render.smoothing = (app->render.smoothing + 1) % 4;
		say("Surface smoothing: %d level%s", app->render.smoothing, app->render.smoothing == 1 ? "" : "s");
		break;
	case 'g':
		app->render.shadows = !app->render.shadows;
		say("Shadows %s", app->render.shadows ? "on" : "off");
		break;
	case '+':
	case '=':
		app->camera.Zoom(0.85f);
		break;
	case '-':
	case '_':
		app->camera.Zoom(1 / 0.85f);
		break;
	case 'h': app->showHelp = !app->showHelp; break;
	case '`': app->showHud = !app->showHud; break;
	case 'e': exportFrame(); break;
	case ' ': resetCamera(); break;
	default: break;
	}
	glutPostRedisplay();
}

void special(int key, int, int) {
	switch (key) {
	case GLUT_KEY_UP:
	case GLUT_KEY_DOWN: {
		const int step = currentResolution() >= 30 ? 5 : (currentResolution() >= 10 ? 2 : 1);
		const int next = std::clamp(currentResolution() + (key == GLUT_KEY_UP ? step : -step), 2, 200);
		app->options.resolution = next;
		app->options.timeStep = 0; // let the scenario pick a stable step for the new resolution
		rebuild(true, false);
		say("Resolution: %d (dt %.4g s)", next, double(app->sim.settings().timeStep));
		break;
	}
	case GLUT_KEY_LEFT:
	case GLUT_KEY_RIGHT:
		app->speedMultiplier = std::clamp(app->speedMultiplier * (key == GLUT_KEY_RIGHT ? 1.25 : 0.8), 0.05, 8.0);
		say("Playback speed: %.2gx", app->speedMultiplier);
		break;
	default: break;
	}
	glutPostRedisplay();
}

bool tryGrab(int x, int y) {
	Vec3 origin, direction;
	app->camera.ScreenRay(x, y, origin, direction);
	const int particle = app->sim.pickParticle(origin, direction, 0.03);
	if (particle < 0) return false;
	const Vec3 p = app->sim.system().state().x[particle];
	app->grabPlanePoint = p;
	app->grabPlaneNormal = app->camera.Forward();
	app->sim.grab(particle, p);
	app->grabbing = true;
	return true;
}

void dragGrab(int x, int y) {
	Vec3 origin, dir;
	app->camera.ScreenRay(x, y, origin, dir);
	const Real denom = dot(dir, app->grabPlaneNormal);
	if (std::abs(denom) < 1e-6) return;
	const Real t = dot(app->grabPlanePoint - origin, app->grabPlaneNormal) / denom;
	if (t > 0) app->sim.moveGrab(origin + dir * t);
}

void mouse(int button, int state, int x, int y) {
	// Scroll wheel (freeglut reports it as press+release of buttons 3 and 4); never ends a drag.
	if (button == 3 || button == 4) {
		if (state == GLUT_DOWN) app->camera.Zoom(button == 3 ? 0.9f : 1.0f / 0.9f);
		glutPostRedisplay();
		return;
	}
	if (state == GLUT_DOWN) {
		if (app->activeButton != -1) return; // a drag with another button is already in progress
		app->activeButton = button;
		app->mouseDown = true;
		const int mods = glutGetModifiers();
		if (button == GLUT_LEFT_BUTTON && (mods & GLUT_ACTIVE_SHIFT)) {
			app->camera.MouseClick(Camera::MIDDLE, x, y);
		} else if (button == GLUT_LEFT_BUTTON && (mods & GLUT_ACTIVE_ALT)) {
			app->camera.MouseClick(Camera::RIGHT, x, y);
		} else if (button == GLUT_LEFT_BUTTON) {
			if (!tryGrab(x, y)) app->camera.MouseClick(Camera::LEFT, x, y);
		} else if (button == GLUT_MIDDLE_BUTTON) {
			app->camera.MouseClick(Camera::MIDDLE, x, y);
		} else if (button == GLUT_RIGHT_BUTTON) {
			app->camera.MouseClick(Camera::RIGHT, x, y);
		}
	} else {
		if (button != app->activeButton) return; // only the button that started the drag ends it
		app->activeButton = -1;
		if (app->grabbing) {
			app->sim.releaseGrab();
			app->grabbing = false;
		}
		app->camera.MouseRelease(x, y);
		app->mouseDown = false;
	}
	glutPostRedisplay();
}

void motion(int x, int y) {
	if (app->grabbing) dragGrab(x, y);
	else app->camera.MouseDrag(x, y);
	glutPostRedisplay();
}

void timer(int) {
	const Clock::time_point now = Clock::now();
	const double elapsed = std::min(std::chrono::duration<double>(now - app->lastFrame).count(), 0.1);
	app->lastFrame = now;
	app->wallTime += elapsed;
	if (elapsed > 0) app->fps = 0.9 * app->fps + 0.1 / elapsed;

	Simulation& sim = app->sim;
	if (!app->paused && !sim.exploded()) {
		const double simTime = sim.time();
		const auto start = Clock::now();
		const double requested = elapsed * app->speedMultiplier;
		app->stepsLastFrame = sim.advance(requested, 64);
		const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
		app->simMsPerFrame = 0.9 * app->simMsPerFrame + 0.1 * ms;
		if (requested > 0) app->realtimeRatio = 0.95 * app->realtimeRatio + 0.05 * std::min(1.0, (sim.time() - simTime) / requested);
		if (sim.exploded()) say("Simulation became unstable at t=%.2f s", sim.time());
	} else {
		app->stepsLastFrame = 0;
	}
	glutPostRedisplay();
	glutTimerFunc(16, timer, 0);
}

} // namespace

int main(int argc, char* argv[]) {
	glutInit(&argc, argv);

	static App instance;
	app = &instance;
	app->options = parseOptions(argc, argv);
	if (app->options.help) {
		std::printf("%s", usage(argv[0], false).c_str());
		return 0;
	}
	if (!app->options.error.empty()) {
		std::fprintf(stderr, "error: %s (see --help)\n", app->options.error.c_str());
		return 1;
	}
	std::string error;
	if (!makeSimulation(app->options, app->sim, error)) {
		std::fprintf(stderr, "error: %s\n", error.c_str());
		return 1;
	}
	std::printf("Inputs\n======\n");
	std::printf("Scenario: %s\n", currentScenario().title.c_str());
	std::printf("Step size: %g\n", double(app->sim.settings().timeStep));
	std::printf("System size: %d\n", currentResolution());
	std::printf("Integrator: %s\n", app->sim.integrator().name());
	app->render.smoothing = app->options.smoothing;
	if (app->options.view == "springs") app->render.mode = RenderMode::Wireframe;
	else if (app->options.view == "particles") app->render.mode = RenderMode::Particles;
	else if (app->options.view == "strain") app->render.strainColors = true;
	else if (!app->options.view.empty() && app->options.view != "shaded") {
		std::fprintf(stderr, "error: unknown view '%s'\n", app->options.view.c_str());
		return 1;
	}

	if (!app->options.screenshotPath.empty()) {
		// Offline mode: advance the simulation, then render a single frame in display().
		for (int i = 0; i < app->options.steps && !app->sim.exploded(); ++i) app->sim.step();
		app->paused = true;
		app->showHud = false;
	} else {
		printHelp();
	}

	// Multisample anti-aliasing for smooth edges: ask for 4+ samples, then fall back gracefully.
	glutInitDisplayString("rgb double depth stencil samples>=4");
	if (!glutGet(GLUT_DISPLAY_MODE_POSSIBLE)) {
		glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH | GLUT_STENCIL | GLUT_MULTISAMPLE);
		if (!glutGet(GLUT_DISPLAY_MODE_POSSIBLE)) glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH | GLUT_STENCIL);
	}
	glutInitWindowPosition(60, 60);
	glutInitWindowSize(app->width, app->height);
	glutCreateWindow("Fabric Simulation");

	app->renderer.init();
#ifdef __APPLE__
	// Apple's GLUT never reports the scroll wheel; get scroll and pinch gestures from AppKit instead.
	installMacZoomHandler([](float factor) {
		app->camera.Zoom(factor);
		glutPostRedisplay();
	});
#endif
	reshape(app->width, app->height);
	resetCamera();

	glutKeyboardFunc(keyboard);
	glutSpecialFunc(special);
	glutMouseFunc(mouse);
	glutMotionFunc(motion);
	glutReshapeFunc(reshape);
	glutDisplayFunc(display);
	glutTimerFunc(16, timer, 0);

	glutMainLoop(); // never returns
	return 0;
}
