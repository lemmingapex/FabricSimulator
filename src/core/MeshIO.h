/**
 * @file MeshIO.h
 * Export of the current simulation state as Wavefront OBJ, so frames can be
 * rendered or inspected in Blender, MeshLab, etc.
 */
#ifndef FABRIC_MESH_IO_H
#define FABRIC_MESH_IO_H

#include "ParticleSystem.h"

#include <iosfwd>
#include <string>

namespace fabric {

/**
 * Writes vertices, vertex normals and intact triangles. Systems without
 * triangles (ropes, chains) are written as polylines of their structural springs.
 */
void writeObj(std::ostream& out, const ParticleSystem& sys, const std::string& objectName = "fabric");

/// Writes an OBJ file. Returns false (and leaves errno set) if the file cannot be written.
bool writeObjFile(const std::string& path, const ParticleSystem& sys, const std::string& objectName = "fabric");

/// "out.obj" + 7 -> "out_0007.obj" (frame numbering for sequences).
std::string sequencePath(const std::string& path, int frame);

} // namespace fabric

#endif
