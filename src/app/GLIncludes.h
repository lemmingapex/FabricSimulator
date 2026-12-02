/**
 * @file GLIncludes.h
 * Platform-specific OpenGL / GLUT headers (legacy fixed-function pipeline).
 */
#ifndef GL_INCLUDES_H
#define GL_INCLUDES_H

#ifdef __APPLE__
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION // Apple deprecated OpenGL/GLUT in 10.14 but they still work.
#endif
#include <GLUT/glut.h>
#include <OpenGL/gl.h>
#include <OpenGL/glu.h>
#else
#ifdef _WIN32
#include <windows.h>
// opengl32.lib only exports GL 1.1; shaders would need an extension loader.
#define FABRIC_NO_SHADERS
#else
#define GL_GLEXT_PROTOTYPES // GL 2.0 shader entry points (exported by Mesa / vendor drivers)
#endif
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glu.h>
#include <GL/glut.h>
#endif

#endif
