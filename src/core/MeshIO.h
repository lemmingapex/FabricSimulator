/**
 * @file MeshIO.h
 * Export of the current simulation state as Wavefront OBJ, so frames can be
 * rendered or inspected in Blender, MeshLab, etc. (the web app offers it as a download).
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

/// The OBJ text as a string.
std::string toObj(const ParticleSystem& sys, const std::string& objectName = "fabric");

} // namespace fabric

#endif
