///|/ SlipperSlopper: walls around round holes.
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_HoleWalls_hpp_
#define slic3r_HoleWalls_hpp_

// A hole gets N walls by a parameter modifier: a tube around the hole, with "perimeters" set.
// PrusaSlicer gives the tube its own loops and the part its own loops around the tube,
// so the tube is made (N - part walls) wall spacings wider than the hole. Together that is N loops.
// Measured 2026-12-22 on a 5 mm hole: 6 loops for N = 6 with 2 or 3 part walls, Arachne and classic.
// The tube's size depends on the print settings, so refit() sizes it again when they change.

#include <optional>
#include <string>
#include <vector>

#include "libslic3r/Point.hpp"
#include "libslic3r/TriangleMesh.hpp"

namespace Slic3r {

class DynamicPrintConfig;
class ModelObject;
class ModelVolume;

namespace HoleWalls {

struct Hole
{
    Vec3d  bottom { Vec3d::Zero() }; // centre of the end where the axis starts
    Vec3d  axis   { Vec3d::UnitZ() }; // unit vector from bottom to top
    double length { 0. };
    double radius { 0. };
    bool   open_bottom { true };      // false for the floor of a blind hole
    bool   open_top    { true };
};

// Round holes in a mesh, in the mesh's coordinates.
std::vector<Hole> find_round_holes(const indexed_triangle_set &its);
// Round holes of all model parts of an object, in object coordinates.
std::vector<Hole> find_object_holes(const ModelObject &object);

// The modifiers this tool makes are named "Hole walls Ø<diameter> mm", with the diameter in object coordinates.
bool                  is_hole_walls(const ModelVolume &volume);
std::optional<double> hole_diameter(const ModelVolume &volume);
std::string           make_name(double diameter);
// The wanted number of walls: the modifier's "perimeters".
std::optional<int>    wanted_walls(const ModelVolume &volume);

struct WallParams
{
    double spacing         { 0.45 }; // distance between two perimeter loops, mm
    int    base_perimeters { 2 };    // the part's own walls
};
WallParams wall_params(const DynamicPrintConfig &full_config, const ModelObject &object);

// Outer radius of the tube in object coordinates.
double tube_radius(double hole_radius, int walls, const WallParams &params, double xy_scale);
// The tube mesh: a cylinder of radius 1 from z = 0 to z = 1, placed by tube_transform().
indexed_triangle_set unit_tube();
Transform3d          tube_transform(const Hole &hole, double outer_radius, double end_margin);

// Add a hole-walls modifier with this many walls to the hole (object coordinates).
ModelVolume *add_walls(ModelObject &object, const Hole &hole, int walls, const DynamicPrintConfig &full_config);
// True if the hole's axis is vertical when the object is printed with this instance's rotation.
bool is_vertical(const Hole &hole, const Transform3d &instance_matrix);

// The hole-walls modifier of an object that sits on this hole, if any.
ModelVolume *find_walls(const ModelObject &object, const Hole &hole);

// Size all hole-walls modifiers of the object for these settings. True if any changed.
bool refit(ModelObject &object, const DynamicPrintConfig &full_config);

} // namespace HoleWalls
} // namespace Slic3r

#endif // slic3r_HoleWalls_hpp_
