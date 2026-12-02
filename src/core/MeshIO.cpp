#include "MeshIO.h"

#include <cstdio>
#include <fstream>
#include <ostream>
#include <vector>

namespace fabric {

void writeObj(std::ostream& out, const ParticleSystem& sys, const std::string& objectName) {
	const State& s = sys.state();
	out << "# FabricSimulator export: " << s.size() << " particles\n";
	out << "o " << objectName << "\n";
	char line[128];
	for (const Vec3& p : s.x) {
		std::snprintf(line, sizeof line, "v %.6f %.6f %.6f\n", p.x, p.y, p.z);
		out << line;
	}
	if (!sys.triangles().empty()) {
		std::vector<Vec3> normals;
		sys.computeVertexNormals(normals);
		for (const Vec3& n : normals) {
			std::snprintf(line, sizeof line, "vn %.5f %.5f %.5f\n", n.x, n.y, n.z);
			out << line;
		}
		for (const Triangle& t : sys.triangles()) {
			if (t.torn) continue;
			// OBJ indices are 1-based.
			out << "f " << t.a + 1 << "//" << t.a + 1 << ' ' << t.b + 1 << "//" << t.b + 1 << ' ' << t.c + 1 << "//"
			    << t.c + 1 << '\n';
		}
	} else {
		for (const Spring& sp : sys.springs()) {
			if (sp.broken || sp.kind != SpringKind::Structural) continue;
			out << "l " << sp.a + 1 << ' ' << sp.b + 1 << '\n';
		}
	}
}

bool writeObjFile(const std::string& path, const ParticleSystem& sys, const std::string& objectName) {
	std::ofstream file(path);
	if (!file) return false;
	writeObj(file, sys, objectName);
	return bool(file);
}

std::string sequencePath(const std::string& path, int frame) {
	char number[16];
	std::snprintf(number, sizeof number, "_%04d", frame);
	const std::size_t dot = path.rfind('.');
	const std::size_t slash = path.find_last_of("/\\");
	if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) return path + number;
	return path.substr(0, dot) + number + path.substr(dot);
}

} // namespace fabric
