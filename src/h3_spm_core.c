/* WHY: SwiftPM rejects .unsafeFlags(["-fvisibility=hidden"]) for SemVer-pinned consumers (ADR-005 Gate 8);
 * pragma push(hidden) enforces identical hidden symbol visibility on vendored H3 without modifying vendor/h3. */
#include <math.h>
#pragma GCC visibility push(hidden)
#include "algos.c"
#include "baseCells.c"
#include "bbox.c"
#include "coordijk.c"
#include "directedEdge.c"
#include "faceijk.c"
#include "h3Assert.c"
#include "h3Index.c"
#include "iterators.c"
#include "latLng.c"
#include "linkedGeo.c"
#include "localij.c"
#include "mathExtensions.c"
#include "polyfill.c"
#include "polygon.c"
#include "vec2d.c"
#include "vec3d.c"
#include "vertexGraph.c"
#pragma GCC visibility pop
