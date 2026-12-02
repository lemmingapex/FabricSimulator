#include "Renderer.h"

#include "GLIncludes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <variant>

using namespace fabric;

const char* toString(RenderMode mode) {
	switch (mode) {
	case RenderMode::Shaded: return "shaded";
	case RenderMode::Wireframe: return "springs";
	case RenderMode::Particles: return "particles";
	default: return "?";
	}
}

namespace {

const GLfloat kFront[4] = {0.51f, 0.48f, 0.71f, 1.f}; // lavender front
const GLfloat kBack[4] = {0.86f, 0.74f, 0.46f, 1.f};
const GLfloat kBall[4] = {0.79f, 0.62f, 0.29f, 1.f}; // gold
const GLfloat kWood[4] = {0.55f, 0.38f, 0.24f, 1.f};

void material(GLenum face, const GLfloat* color, float specular = 0.15f) {
	const GLfloat spec[4] = {specular, specular, specular, 1.f};
	glMaterialfv(face, GL_AMBIENT_AND_DIFFUSE, color);
	glMaterialfv(face, GL_SPECULAR, spec);
	glMaterialf(face, GL_SHININESS, 24.f);
}

/// Blue -> cyan -> green -> yellow -> red for t in [0, 1].
void heat(float t, float* rgb) {
	t = std::clamp(t, 0.f, 1.f);
	const float r = std::clamp(1.5f - std::abs(4.f * t - 3.f), 0.f, 1.f);
	const float g = std::clamp(1.5f - std::abs(4.f * t - 2.f), 0.f, 1.f);
	const float b = std::clamp(1.5f - std::abs(4.f * t - 1.f), 0.f, 1.f);
	rgb[0] = 0.15f + 0.85f * r;
	rgb[1] = 0.15f + 0.85f * g;
	rgb[2] = 0.15f + 0.85f * b;
}

// Per-pixel lighting for cloth (GLSL 1.20, works with the legacy GL 2.1 context).
// Wrapped diffuse plus a faint grazing-angle sheen reads as fabric rather than plastic.
const char* kVertexShader = R"(
#version 120
varying vec3 vPosition;
varying vec3 vNormal;
varying vec3 vColor;
void main() {
	vec4 eye = gl_ModelViewMatrix * gl_Vertex;
	vPosition = eye.xyz;
	vNormal = gl_NormalMatrix * gl_Normal;
	vColor = gl_Color.rgb;
	gl_Position = gl_ProjectionMatrix * eye;
}
)";

const char* kFragmentShader = R"(
#version 120
uniform vec3 frontColor;
uniform vec3 backColor;
uniform bool useVertexColor;
varying vec3 vPosition;
varying vec3 vNormal;
varying vec3 vColor;
void main() {
	vec3 n = normalize(vNormal);
	if (!gl_FrontFacing) n = -n;
	vec3 base = useVertexColor ? vColor : (gl_FrontFacing ? frontColor : backColor);
	vec3 l = normalize(gl_LightSource[0].position.xyz - vPosition);
	vec3 v = normalize(-vPosition);
	vec3 h = normalize(l + v);
	float wrap = max((dot(n, l) + 0.35) / 1.35, 0.0);
	float spec = pow(max(dot(n, h), 0.0), 28.0) * 0.10;
	float sheen = pow(1.0 - max(dot(n, v), 0.0), 3.0) * 0.18;
	vec3 color = base * (0.24 + 0.80 * wrap) + vec3(spec) + base * sheen;
	gl_FragColor = vec4(color, 1.0);
}
)";

#ifndef FABRIC_NO_SHADERS
GLuint compileShader(GLenum type, const char* source) {
	const GLuint shader = glCreateShader(type);
	glShaderSource(shader, 1, &source, nullptr);
	glCompileShader(shader);
	GLint ok = 0;
	glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
	if (!ok) {
		char log[1024];
		glGetShaderInfoLog(shader, sizeof log, nullptr, log);
		std::fprintf(stderr, "shader compile failed (using fixed-function lighting): %s\n", log);
		glDeleteShader(shader);
		return 0;
	}
	return shader;
}
#endif

/// FNV-1a over the intact triangles: detects topology changes (tearing, scene switches).
std::uint64_t hashTriangles(const std::vector<Tri>& tris, std::size_t vertexCount) {
	std::uint64_t h = 1469598103934665603ull ^ vertexCount;
	for (const Tri& t : tris)
		for (int i : t) h = (h ^ std::uint64_t(std::uint32_t(i))) * 1099511628211ull;
	return h;
}

float strainReference(const Simulation& sim) {
	return sim.settings().tearing ? float(sim.settings().tearStrain) : 0.25f;
}

float particleRadius(const ParticleSystem& sys) {
	Real shortest = 1;
	for (const Spring& s : sys.springs())
		if (s.kind == SpringKind::Structural) shortest = std::min(shortest, s.restLength);
	return std::clamp(float(shortest) * 0.35f, 0.01f, 0.07f);
}

bool floorHeight(const Simulation& sim, float& height) {
	for (const Collider& c : sim.colliders()) {
		if (auto* p = std::get_if<PlaneCollider>(&c)) {
			const Vec3 n = p->normal.normalized();
			if (n.y > 0.99) {
				height = float(p->offset / n.y);
				return true;
			}
		}
	}
	return false;
}

void drawBox(const BoxCollider& b) {
	glPushMatrix();
	const Vec3 c = (b.min + b.max) * 0.5;
	const Vec3 s = b.max - b.min;
	glTranslatef(float(c.x), float(c.y), float(c.z));
	glScalef(float(s.x), float(s.y), float(s.z));
	glutSolidCube(1.0);
	glPopMatrix();
}

} // namespace

void Renderer::init() {
	glEnable(GL_DEPTH_TEST);
	glEnable(GL_LIGHTING);
	glEnable(GL_LIGHT0);
	glEnable(GL_NORMALIZE);
	glShadeModel(GL_SMOOTH);
	glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
	glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE); // cloth has two visible sides
	const GLfloat ambient[4] = {0.22f, 0.22f, 0.25f, 1.f};
	glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
	const GLfloat diffuse[4] = {0.95f, 0.95f, 0.92f, 1.f};
	const GLfloat specular[4] = {1.f, 1.f, 1.f, 1.f};
	glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse);
	glLightfv(GL_LIGHT0, GL_SPECULAR, specular);
	glEnable(GL_POINT_SMOOTH);
	glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);
	glClearColor(0.10f, 0.11f, 0.14f, 1.f);
	glClearStencil(0);
#ifdef GL_MULTISAMPLE
	glEnable(GL_MULTISAMPLE); // no-op if the window has no multisample buffer
#endif
	initShader();
}

void Renderer::initShader() {
#ifndef FABRIC_NO_SHADERS
	const GLubyte* glsl = glGetString(GL_SHADING_LANGUAGE_VERSION);
	if (!glsl) return; // pre-GL 2.0 driver
	const GLuint vs = compileShader(GL_VERTEX_SHADER, kVertexShader);
	const GLuint fs = compileShader(GL_FRAGMENT_SHADER, kFragmentShader);
	if (!vs || !fs) return;
	const GLuint program = glCreateProgram();
	glAttachShader(program, vs);
	glAttachShader(program, fs);
	glLinkProgram(program);
	glDeleteShader(vs);
	glDeleteShader(fs);
	GLint ok = 0;
	glGetProgramiv(program, GL_LINK_STATUS, &ok);
	if (!ok) {
		std::fprintf(stderr, "shader link failed; using fixed-function lighting\n");
		glDeleteProgram(program);
		return;
	}
	program_ = program;
	uFront_ = glGetUniformLocation(program, "frontColor");
	uBack_ = glGetUniformLocation(program, "backColor");
	uVertexColor_ = glGetUniformLocation(program, "useVertexColor");
#endif
}

void Renderer::updateBuffers(const Simulation& sim, const RenderOptions& options) {
	const ParticleSystem& sys = sim.system();
	const State& s = sys.state();
	const std::size_t n = s.size();

	positions_.resize(3 * n);
	for (std::size_t i = 0; i < n; ++i) {
		positions_[3 * i] = float(s.x[i].x);
		positions_[3 * i + 1] = float(s.x[i].y);
		positions_[3 * i + 2] = float(s.x[i].z);
	}

	if (!sys.triangles().empty()) updateSurface(sim, options);
}

void Renderer::updateSurface(const Simulation& sim, const RenderOptions& options) {
	const ParticleSystem& sys = sim.system();
	const std::size_t n = sys.particleCount();

	coarseTriangles_.clear();
	for (const Triangle& t : sys.triangles())
		if (!t.torn) coarseTriangles_.push_back({t.a, t.b, t.c});

	// Each level multiplies the triangle count by 4: cap the refined mesh at ~400k triangles.
	int levels = std::clamp(options.smoothing, 0, 3);
	while (levels > 0 && coarseTriangles_.size() * (std::size_t(1) << (2 * levels)) > 400000) --levels;

	const std::uint64_t hash = hashTriangles(coarseTriangles_, n);
	if (hash != meshHash_ || levels != meshLevels_) {
		subdivision_.build(n, coarseTriangles_, levels);
		meshHash_ = hash;
		meshLevels_ = levels;
		surfaceIndices_.clear();
		surfaceIndices_.reserve(subdivision_.triangles().size() * 3);
		for (const Tri& t : subdivision_.triangles())
			for (int i : t) surfaceIndices_.push_back(unsigned(i));
	}

	subdivision_.apply(sys.state().x, refined_);
	computeNormals(refined_, subdivision_.triangles(), refinedNormals_);
	const std::size_t m = refined_.size();
	surfacePositions_.resize(3 * m);
	surfaceNormals_.resize(3 * m);
	for (std::size_t i = 0; i < m; ++i) {
		for (int c = 0; c < 3; ++c) {
			surfacePositions_[3 * i + c] = float(refined_[i][c]);
			surfaceNormals_[3 * i + c] = float(refinedNormals_[i][c]);
		}
	}

	if (options.strainColors) {
		// Per-particle colour from the most-stretched in-plane spring touching it, then smoothed with the surface.
		strainScratch_.assign(n, 0.f);
		for (const Spring& sp : sys.springs()) {
			if (sp.broken || sp.kind == SpringKind::Bend) continue;
			const float e = float(sys.strain(sp));
			strainScratch_[sp.a] = std::max(strainScratch_[sp.a], e);
			strainScratch_[sp.b] = std::max(strainScratch_[sp.b], e);
		}
		const float ref = strainReference(sim);
		coarseColors_.resize(n);
		for (std::size_t i = 0; i < n; ++i) {
			float rgb[3];
			heat(strainScratch_[i] / ref, rgb);
			coarseColors_[i] = Vec3{rgb[0], rgb[1], rgb[2]};
		}
		subdivision_.apply(coarseColors_, refinedColors_);
		surfaceColors_.resize(3 * m);
		for (std::size_t i = 0; i < m; ++i)
			for (int c = 0; c < 3; ++c) surfaceColors_[3 * i + c] = float(refinedColors_[i][c]);
	}
}

void Renderer::draw(const Simulation& sim, const RenderOptions& options) {
	glLightfv(GL_LIGHT0, GL_POSITION, kLight); // world-space light (view matrix already loaded)
	updateBuffers(sim, options);

	const SceneHints& hints = sim.hints();
	float floorY = 0;
	const bool hasFloor = floorHeight(sim, floorY);
	if (hasFloor) {
		drawFloor(floorY, hints.cameraCenter);
		if (options.shadows) drawShadows(sim, floorY);
	}

	drawColliders(sim);

	const ParticleSystem& sys = sim.system();
	const bool surface = !sys.triangles().empty();
	if (surface && options.mode == RenderMode::Shaded) {
		drawSurface(options);
	} else if (options.mode == RenderMode::Particles) {
		drawSprings(sim, options);
		drawParticles(sim, false);
	} else {
		drawSprings(sim, options);
		if (!surface) drawParticles(sim, true);
	}

	// Pinned and grabbed particles as small markers.
	const float r = particleRadius(sys);
	const GLfloat pinColor[4] = {0.25f, 0.25f, 0.28f, 1.f};
	const GLfloat grabColor[4] = {0.95f, 0.25f, 0.2f, 1.f};
	int pinnedDrawn = 0;
	for (std::size_t i = 0; i < sys.particleCount() && pinnedDrawn < 400; ++i) {
		const bool grabbed = int(i) == sim.grabbedParticle();
		if (!grabbed && !sys.isPinned(int(i))) continue;
		++pinnedDrawn;
		material(GL_FRONT_AND_BACK, grabbed ? grabColor : pinColor, 0.3f);
		glPushMatrix();
		const Vec3& p = sys.state().x[i];
		glTranslatef(float(p.x), float(p.y), float(p.z));
		glutSolidSphere(grabbed ? r * 1.6 : r * 0.8, 10, 10);
		glPopMatrix();
	}
}

void Renderer::drawSurface(const RenderOptions& options) {
	glDisable(GL_CULL_FACE);
	glEnableClientState(GL_VERTEX_ARRAY);
	glEnableClientState(GL_NORMAL_ARRAY);
	glVertexPointer(3, GL_FLOAT, 0, surfacePositions_.data());
	glNormalPointer(GL_FLOAT, 0, surfaceNormals_.data());
	if (options.strainColors) {
		glEnable(GL_COLOR_MATERIAL);
		glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
		glEnableClientState(GL_COLOR_ARRAY);
		glColorPointer(3, GL_FLOAT, 0, surfaceColors_.data());
	} else {
		material(GL_FRONT, kFront);
		material(GL_BACK, kBack);
	}
#ifndef FABRIC_NO_SHADERS
	if (program_) {
		glUseProgram(program_);
		glUniform3f(uFront_, kFront[0], kFront[1], kFront[2]);
		glUniform3f(uBack_, kBack[0], kBack[1], kBack[2]);
		glUniform1i(uVertexColor_, options.strainColors ? 1 : 0);
	}
#endif
	glDrawElements(GL_TRIANGLES, GLsizei(surfaceIndices_.size()), GL_UNSIGNED_INT, surfaceIndices_.data());
#ifndef FABRIC_NO_SHADERS
	if (program_) glUseProgram(0);
#endif
	if (options.strainColors) {
		glDisableClientState(GL_COLOR_ARRAY);
		glDisable(GL_COLOR_MATERIAL);
	}
	glDisableClientState(GL_NORMAL_ARRAY);
	glDisableClientState(GL_VERTEX_ARRAY);
}

void Renderer::drawSprings(const Simulation& sim, const RenderOptions& options) {
	const ParticleSystem& sys = sim.system();
	const float ref = strainReference(sim);
	glDisable(GL_LIGHTING);
	glLineWidth(sys.triangles().empty() ? 2.f : 1.f);
	glBegin(GL_LINES);
	for (const Spring& sp : sys.springs()) {
		if (sp.broken) continue;
		float rgb[3];
		if (options.strainColors) {
			heat(float(sys.strain(sp)) / ref, rgb);
		} else if (sp.kind == SpringKind::Structural) {
			rgb[0] = rgb[1] = rgb[2] = 0.95f;
		} else if (sp.kind == SpringKind::Shear) {
			rgb[0] = 0.4f; rgb[1] = 0.6f; rgb[2] = 1.0f;
		} else {
			rgb[0] = 1.0f; rgb[1] = 0.75f; rgb[2] = 0.3f;
		}
		glColor3fv(rgb);
		glVertex3fv(&positions_[3 * sp.a]);
		glVertex3fv(&positions_[3 * sp.b]);
	}
	glEnd();
	glEnable(GL_LIGHTING);
}

void Renderer::drawParticles(const Simulation& sim, bool spheres) {
	const ParticleSystem& sys = sim.system();
	if (spheres && sys.particleCount() <= 500) {
		const float r = particleRadius(sys);
		material(GL_FRONT_AND_BACK, kFront, 0.3f);
		for (std::size_t i = 0; i < sys.particleCount(); ++i) {
			glPushMatrix();
			glTranslatef(positions_[3 * i], positions_[3 * i + 1], positions_[3 * i + 2]);
			glutSolidSphere(r, 10, 10);
			glPopMatrix();
		}
		return;
	}
	glDisable(GL_LIGHTING);
	glPointSize(4.f);
	glColor3f(0.85f, 0.82f, 1.f);
	glEnableClientState(GL_VERTEX_ARRAY);
	glVertexPointer(3, GL_FLOAT, 0, positions_.data());
	glDrawArrays(GL_POINTS, 0, GLsizei(sys.particleCount()));
	glDisableClientState(GL_VERTEX_ARRAY);
	glEnable(GL_LIGHTING);
}

void Renderer::drawColliders(const Simulation& sim) {
	for (const Collider& c : sim.colliders()) {
		if (auto* s = std::get_if<SphereCollider>(&c)) {
			material(GL_FRONT_AND_BACK, kBall, 0.4f);
			glPushMatrix();
			glTranslatef(float(s->center.x), float(s->center.y), float(s->center.z));
			glutSolidSphere(s->radius, 40, 40);
			glPopMatrix();
		} else if (auto* b = std::get_if<BoxCollider>(&c)) {
			material(GL_FRONT_AND_BACK, kWood, 0.1f);
			drawBox(*b);
		}
	}
}

void Renderer::drawFloor(float height, const Vec3& center) {
	const int extent = 12;
	const float tile = 1.f;
	const float cx = std::round(float(center.x)), cz = std::round(float(center.z));
	glNormal3f(0, 1, 0);
	glBegin(GL_QUADS);
	for (int i = -extent; i < extent; ++i) {
		for (int j = -extent; j < extent; ++j) {
			const bool dark = ((i + j) & 1) != 0;
			const GLfloat color[4] = {dark ? 0.30f : 0.38f, dark ? 0.31f : 0.39f, dark ? 0.35f : 0.43f, 1.f};
			glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, color);
			const float x0 = cx + i * tile, z0 = cz + j * tile;
			glVertex3f(x0, height, z0);
			glVertex3f(x0, height, z0 + tile);
			glVertex3f(x0 + tile, height, z0 + tile);
			glVertex3f(x0 + tile, height, z0);
		}
	}
	glEnd();
}

void Renderer::drawShadows(const Simulation& sim, float floorY) {
	// Planar projection of everything onto the floor from the point light.
	const float plane[4] = {0.f, 1.f, 0.f, -(floorY + 0.003f)};
	const float* L = kLight;
	const float d = plane[0] * L[0] + plane[1] * L[1] + plane[2] * L[2] + plane[3] * L[3];
	GLfloat m[16];
	for (int row = 0; row < 4; ++row)
		for (int col = 0; col < 4; ++col) m[col * 4 + row] = (row == col ? d : 0.f) - L[row] * plane[col];

	glEnable(GL_STENCIL_TEST);
	glStencilFunc(GL_EQUAL, 0, 0xFF);
	glStencilOp(GL_KEEP, GL_KEEP, GL_INCR); // each pixel darkened once
	glDisable(GL_LIGHTING);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDepthMask(GL_FALSE);
	glColor4f(0.f, 0.f, 0.f, 0.38f);

	glPushMatrix();
	glMultMatrixf(m);
	const ParticleSystem& sys = sim.system();
	if (!sys.triangles().empty()) {
		glEnableClientState(GL_VERTEX_ARRAY);
		glVertexPointer(3, GL_FLOAT, 0, surfacePositions_.data());
		glDrawElements(GL_TRIANGLES, GLsizei(surfaceIndices_.size()), GL_UNSIGNED_INT, surfaceIndices_.data());
		glDisableClientState(GL_VERTEX_ARRAY);
	} else {
		glLineWidth(3.f);
		glBegin(GL_LINES);
		for (const Spring& sp : sys.springs()) {
			if (sp.broken || sp.kind != SpringKind::Structural) continue;
			glVertex3fv(&positions_[3 * sp.a]);
			glVertex3fv(&positions_[3 * sp.b]);
		}
		glEnd();
	}
	for (const Collider& c : sim.colliders()) {
		if (auto* s = std::get_if<SphereCollider>(&c)) {
			glPushMatrix();
			glTranslatef(float(s->center.x), float(s->center.y), float(s->center.z));
			glutSolidSphere(s->radius, 24, 24);
			glPopMatrix();
		} else if (auto* b = std::get_if<BoxCollider>(&c)) {
			drawBox(*b);
		}
	}
	glPopMatrix();

	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
	glEnable(GL_LIGHTING);
	glDisable(GL_STENCIL_TEST);
}
