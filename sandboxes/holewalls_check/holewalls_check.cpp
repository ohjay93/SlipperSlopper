// SlipperSlopper: check the hole-walls code without the GUI.
//   holewalls_check find <model>                         list the round holes of each object
//   holewalls_check add <model> <out.3mf> <walls> [ini]  add walls to every vertical hole, save a 3MF
//   holewalls_check refit <in.3mf> <out.3mf> [ini]       refit all hole walls for the settings, save
// The ini files are print, printer and filament settings, as for the CLI.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "libslic3r/FileReader.hpp"
#include "libslic3r/Format/3mf.hpp"
#include "libslic3r/HoleWalls.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

using namespace Slic3r;

static DynamicPrintConfig load_config(int argc, char **argv, int first)
{
    DynamicPrintConfig cfg = DynamicPrintConfig::full_print_config();
    for (int i = first; i < argc; ++i) {
        DynamicPrintConfig c;
        c.load(argv[i], ForwardCompatibilitySubstitutionRule::Enable);
        cfg.apply(c, true);
    }
    return cfg;
}

static void print_holes(const ModelObject &obj)
{
    const std::vector<HoleWalls::Hole> holes = HoleWalls::find_object_holes(obj);
    const Transform3d inst = obj.instances.empty() ? Transform3d::Identity() : obj.instances.front()->get_matrix();
    std::printf("object \"%s\": %d round hole(s)\n", obj.name.c_str(), int(holes.size()));
    for (const HoleWalls::Hole &h : holes)
        std::printf("  d %.3f  bottom (%.3f %.3f %.3f)  axis (%.3f %.3f %.3f)  length %.3f  ends %s/%s  %s%s\n",
                    2. * h.radius, h.bottom.x(), h.bottom.y(), h.bottom.z(), h.axis.x(), h.axis.y(), h.axis.z(), h.length,
                    h.open_bottom ? "open" : "floor", h.open_top ? "open" : "floor",
                    HoleWalls::is_vertical(h, inst) ? "vertical" : "not vertical",
                    HoleWalls::find_walls(obj, h) ? ", has walls" : "");
    for (const ModelVolume *v : obj.volumes)
        if (HoleWalls::is_hole_walls(*v)) {
            const Transform3d m = v->get_matrix();
            std::printf("  modifier \"%s\" walls %d  tube radius %.4f\n", v->name.c_str(), HoleWalls::wanted_walls(*v).value_or(-1),
                        m.linear().col(0).norm());
        }
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        std::fprintf(stderr, "usage: holewalls_check find|add|refit ...\n");
        return 1;
    }
    const std::string cmd = argv[1];
    try {
        if (cmd == "find") {
            Model model = FileReader::load_model(argv[2]);
            for (const ModelObject *o : model.objects)
                print_holes(*o);
            return 0;
        }
        if (cmd == "add" && argc >= 5) {
            Model                    model = FileReader::load_model(argv[2]);
            const int                walls = std::atoi(argv[4]);
            const DynamicPrintConfig cfg   = load_config(argc, argv, 5);
            for (ModelObject *o : model.objects) {
                const Transform3d inst = o->instances.front()->get_matrix();
                for (const HoleWalls::Hole &h : HoleWalls::find_object_holes(*o))
                    if (HoleWalls::is_vertical(h, inst))
                        HoleWalls::add_walls(*o, h, walls, cfg);
                print_holes(*o);
            }
            if (! store_3mf(argv[3], &model, nullptr, false)) {
                std::fprintf(stderr, "could not write %s\n", argv[3]);
                return 2;
            }
            return 0;
        }
        if (cmd == "refit" && argc >= 4) {
            Model                    model = FileReader::load_model(argv[2]);
            const DynamicPrintConfig cfg   = load_config(argc, argv, 4);
            for (ModelObject *o : model.objects) {
                std::printf("refit: %s\n", HoleWalls::refit(*o, cfg) ? "changed" : "unchanged");
                print_holes(*o);
            }
            if (! store_3mf(argv[3], &model, nullptr, false))
                return 2;
            return 0;
        }
    } catch (const std::exception &e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 3;
    }
    std::fprintf(stderr, "bad arguments\n");
    return 1;
}
