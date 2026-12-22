///|/ SlipperSlopper: walls around round holes. See HoleWalls.hpp.
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "HoleWalls.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "libslic3r/AABBMesh.hpp"
#include "libslic3r/Flow.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Measure.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

namespace Slic3r {
namespace HoleWalls {

// "Hole walls Ø" in UTF-8.
static const std::string NAME_PREFIX = "Hole walls \xC3\x98";

namespace {

struct Circle
{
    Vec3d  centre;
    double radius;
    Vec3d  normal; // outward normal of the flat face the circle lies on
};

Vec3d any_perpendicular(const Vec3d &v)
{
    Vec3d p = std::abs(v.x()) < 0.9 ? Vec3d::UnitX() : Vec3d::UnitY();
    return (p - v * p.dot(v)).normalized();
}

// Walls of a hole face the axis; walls of a peg face away from it.
bool walls_face_axis(const indexed_triangle_set &its, const Hole &h)
{
    const double tol_r = std::max(0.1, 0.1 * h.radius);
    double       vote  = 0.;
    for (size_t f = 0; f < its.indices.size(); ++f) {
        const Vec3i &tri = its.indices[f];
        const Vec3d  a   = its.vertices[tri[0]].cast<double>();
        const Vec3d  b   = its.vertices[tri[1]].cast<double>();
        const Vec3d  c   = its.vertices[tri[2]].cast<double>();
        const Vec3d  p   = (a + b + c) / 3.;
        const Vec3d  v   = p - h.bottom;
        const double t   = v.dot(h.axis);
        if (t < 0.02 * h.length || t > 0.98 * h.length)
            continue;
        const Vec3d  radial = v - t * h.axis;
        const double d      = radial.norm();
        if (d < EPSILON || std::abs(d - h.radius) > tol_r)
            continue;
        Vec3d        n    = (b - a).cross(c - a);
        const double area = 0.5 * n.norm();
        if (area < EPSILON)
            continue;
        n.normalize();
        if (std::abs(n.dot(h.axis)) > 0.5)
            continue;
        vote += n.dot(radial / d) * area;
    }
    return vote < 0.;
}

} // namespace

std::vector<Hole> find_round_holes(const indexed_triangle_set &its)
{
    std::vector<Hole> holes;
    if (its.indices.empty())
        return holes;

    std::vector<Circle> circles;
    {
        Measure::Measuring measuring(its);
        for (int p = 0; p < measuring.get_num_of_planes(); ++p) {
            const std::vector<int> &tris = measuring.get_plane_triangle_indices(p);
            if (tris.empty())
                continue;
            const Vec3d plane_normal = its_face_normal(its, tris.front()).cast<double>().normalized();
            for (const Measure::SurfaceFeature &f : measuring.get_plane_features(p))
                if (f.get_type() == Measure::SurfaceFeatureType::Circle) {
                    const auto [centre, radius, normal] = f.get_circle();
                    circles.push_back({ centre, radius, plane_normal });
                }
        }
    }

    const BoundingBoxf3 bb   = bounding_box(its);
    const double        diag = bb.size().norm();
    std::unique_ptr<AABBMesh> aabb;

    std::vector<bool> used(circles.size(), false);
    for (size_t i = 0; i < circles.size(); ++i) {
        if (used[i])
            continue;
        used[i] = true;
        const Circle &c0     = circles[i];
        const Vec3d   a      = c0.normal;
        const double  tol_r  = std::max(0.02, 0.01 * c0.radius);
        const double  tol_ax = std::max(0.05, 0.02 * c0.radius);
        // The circles of one hole: parallel faces, same radius, centres on one axis.
        std::vector<size_t> group { i };
        for (size_t j = i + 1; j < circles.size(); ++j) {
            if (used[j])
                continue;
            const Circle &cj = circles[j];
            if (std::abs(std::abs(cj.normal.dot(a)) - 1.) > 1e-4 || std::abs(cj.radius - c0.radius) > tol_r)
                continue;
            const Vec3d v = cj.centre - c0.centre;
            if ((v - a * v.dot(a)).norm() > tol_ax)
                continue;
            used[j] = true;
            group.push_back(j);
        }

        size_t lo = i, hi = i;
        double tmin = 0., tmax = 0.;
        for (size_t k : group) {
            const double t = (circles[k].centre - c0.centre).dot(a);
            if (t < tmin) { tmin = t; lo = k; }
            if (t > tmax) { tmax = t; hi = k; }
        }

        Hole h;
        h.axis   = a;
        h.radius = c0.radius;
        if (tmax - tmin > 1e-3) {
            h.bottom      = c0.centre + a * tmin;
            h.length      = tmax - tmin;
            // An open end is a face around the hole, with its normal pointing away from the hole.
            h.open_bottom = circles[lo].normal.dot(a) < 0.;
            h.open_top    = circles[hi].normal.dot(a) > 0.;
        } else {
            // One circle only: find the depth by looking down the hole.
            if (! aabb)
                aabb = std::make_unique<AABBMesh>(its);
            const Vec3d                  start = c0.centre - a * 0.01;
            const AABBMesh::hit_result   hit   = aabb->query_ray_hit(start, -a);
            const bool                   floor = hit.is_hit() && hit.normal().dot(-a) < 0.;
            const double                 depth = hit.is_hit() ? hit.distance() + 0.01 : diag;
            h.bottom      = c0.centre - a * depth;
            h.length      = depth;
            h.open_top    = true;
            h.open_bottom = ! floor;
        }
        if (h.length > EPSILON && walls_face_axis(its, h))
            holes.push_back(h);
    }
    return holes;
}

std::vector<Hole> find_object_holes(const ModelObject &object)
{
    std::vector<Hole> out;
    for (const ModelVolume *v : object.volumes) {
        if (! v->is_model_part())
            continue;
        const Transform3d m = v->get_matrix();
        for (Hole h : find_round_holes(v->mesh().its)) {
            const Vec3d axis = m.linear() * h.axis;
            h.bottom  = m * h.bottom;
            h.length *= axis.norm();
            h.radius *= (m.linear() * any_perpendicular(h.axis)).norm();
            h.axis    = axis.normalized();
            out.push_back(h);
        }
    }
    return out;
}

bool is_hole_walls(const ModelVolume &volume)
{
    return volume.is_modifier() && volume.name.rfind(NAME_PREFIX, 0) == 0;
}

std::optional<double> hole_diameter(const ModelVolume &volume)
{
    if (! is_hole_walls(volume))
        return std::nullopt;
    const char *s   = volume.name.c_str() + NAME_PREFIX.size();
    char       *end = nullptr;
    const double d  = std::strtod(s, &end);
    if (end == s || ! (d > 0.))
        return std::nullopt;
    return d;
}

std::string make_name(double diameter)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.2f mm", diameter);
    return NAME_PREFIX + buf;
}

std::optional<int> wanted_walls(const ModelVolume &volume)
{
    const ConfigOption *opt = volume.config.option("perimeters");
    if (opt == nullptr)
        return std::nullopt;
    return opt->getInt();
}

WallParams wall_params(const DynamicPrintConfig &full_config, const ModelObject &object)
{
    WallParams         p;
    DynamicPrintConfig cfg = full_config;
    cfg.apply(object.config.get(), true);
    if (const ConfigOptionInt *per = cfg.option<ConfigOptionInt>("perimeters"))
        p.base_perimeters = per->value;
    try {
        const ConfigOptionFloatOrPercent *w  = cfg.option<ConfigOptionFloatOrPercent>("perimeter_extrusion_width");
        const ConfigOptionFloatOrPercent *w0 = cfg.option<ConfigOptionFloatOrPercent>("extrusion_width");
        const ConfigOptionFloats         *nd = cfg.option<ConfigOptionFloats>("nozzle_diameter");
        const ConfigOptionFloat          *lh = cfg.option<ConfigOptionFloat>("layer_height");
        const ConfigOptionInt            *ex = cfg.option<ConfigOptionInt>("perimeter_extruder");
        if (w && w0 && nd && lh && ! nd->values.empty()) {
            ConfigOptionFloatOrPercent width  = (w->value == 0.) ? *w0 : *w;
            const int                  extr   = ex ? std::max(ex->value, 1) - 1 : 0;
            const float                nozzle = float(nd->get_at(std::min<size_t>(extr, nd->values.size() - 1)));
            p.spacing = Flow::new_from_config_width(frPerimeter, width, nozzle, float(lh->value)).spacing();
        }
    } catch (...) {
        // Keep the default spacing.
    }
    return p;
}

double tube_radius(double hole_radius, int walls, const WallParams &params, double xy_scale)
{
    const int extra = walls - params.base_perimeters;
    if (extra <= 0)
        // The part already has that many walls: the tube does nothing.
        return hole_radius + 0.001;
    return hole_radius + extra * params.spacing / std::max(xy_scale, EPSILON);
}

indexed_triangle_set unit_tube()
{
    return its_make_cylinder(1., 1., 2. * PI / 128.);
}

Transform3d tube_transform(const Hole &hole, double outer_radius, double end_margin)
{
    const double below = hole.open_bottom ? end_margin : 0.;
    const double above = hole.open_top ? end_margin : 0.;
    const Vec3d  start = hole.bottom - hole.axis * below;
    Transform3d  m     = Transform3d::Identity();
    m.translate(start);
    m.rotate(Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(), hole.axis));
    m.scale(Vec3d(outer_radius, outer_radius, hole.length + below + above));
    return m;
}

ModelVolume *find_walls(const ModelObject &object, const Hole &hole)
{
    for (ModelVolume *v : object.volumes) {
        const std::optional<double> d = hole_diameter(*v);
        if (! d || std::abs(*d - 2. * hole.radius) > 0.02)
            continue;
        const Transform3d m    = v->get_matrix();
        const Vec3d       axis = m.linear().col(2).normalized();
        if (std::abs(std::abs(axis.dot(hole.axis)) - 1.) > 1e-3)
            continue;
        const Vec3d off = hole.bottom - m.translation();
        if ((off - axis * off.dot(axis)).norm() > 0.05)
            continue;
        return v;
    }
    return nullptr;
}

static double instance_xy_scale(const ModelObject &object)
{
    if (object.instances.empty())
        return 1.;
    const Vec3d s = object.instances.front()->get_scaling_factor();
    return 0.5 * (s.x() + s.y());
}

ModelVolume *add_walls(ModelObject &object, const Hole &hole, int walls, const DynamicPrintConfig &full_config)
{
    const double xy_scale = instance_xy_scale(object);
    const double R        = tube_radius(hole.radius, walls, wall_params(full_config, object), xy_scale);
    // add_volume() centres the mesh it gets, so give it a placeholder and set the tube after (as Emboss does).
    ModelVolume *v = object.add_volume(TriangleMesh(its_make_cube(1., 1., 1.)), ModelVolumeType::PARAMETER_MODIFIER);
    v->set_mesh(TriangleMesh(unit_tube()));
    v->calculate_convex_hull();
    v->name = make_name(2. * hole.radius);
    v->config.set_key_value("extruder", new ConfigOptionInt(0));
    v->config.set_key_value("perimeters", new ConfigOptionInt(walls));
    v->source.is_from_builtin_objects = true;
    // Run the tube 1 mm past the open ends, so the whole depth is covered.
    v->set_transformation(Geometry::Transformation(tube_transform(hole, R, 1. / std::max(xy_scale, EPSILON))));
    object.invalidate_bounding_box();
    return v;
}

bool is_vertical(const Hole &hole, const Transform3d &instance_matrix)
{
    const Vec3d a = (instance_matrix.linear() * hole.axis).normalized();
    return std::abs(a.z()) > std::cos(2. * PI / 180.);
}

bool refit(ModelObject &object, const DynamicPrintConfig &full_config)
{
    const WallParams params   = wall_params(full_config, object);
    const double     xy_scale = instance_xy_scale(object);
    bool changed = false;
    for (ModelVolume *v : object.volumes) {
        const std::optional<double> d = hole_diameter(*v);
        const std::optional<int>    n = wanted_walls(*v);
        if (! d || ! n)
            continue;
        const double R  = tube_radius(0.5 * *d, *n, params, xy_scale);
        Transform3d  m  = v->get_matrix();
        const Vec3d  c0 = m.linear().col(0);
        const Vec3d  c1 = m.linear().col(1);
        if (std::abs(c0.norm() - R) < 1e-4 && std::abs(c1.norm() - R) < 1e-4)
            continue;
        m.linear().col(0) = c0.normalized() * R;
        m.linear().col(1) = c1.normalized() * R;
        v->set_transformation(Geometry::Transformation(m));
        changed = true;
    }
    if (changed)
        object.invalidate_bounding_box();
    return changed;
}

} // namespace HoleWalls
} // namespace Slic3r
