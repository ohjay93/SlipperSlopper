///|/ SlipperSlopper: a tool to give round holes their own number of walls.
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_GLGizmoHoleWalls_hpp_
#define slic3r_GLGizmoHoleWalls_hpp_

#include <memory>
#include <vector>

#include "GLGizmoBase.hpp"
#include "slic3r/GUI/GLModel.hpp"
#include "slic3r/GUI/MeshUtils.hpp"
#include "libslic3r/HoleWalls.hpp"

namespace Slic3r {

class ModelObject;

namespace GUI {

// Shows the round holes of the selected object. A click on a hole adds a hole-walls
// modifier with the chosen number of walls; a second click removes it.
class GLGizmoHoleWalls : public GLGizmoBase
{
    struct HoleData
    {
        HoleWalls::Hole hole;
        bool            vertical { true };
        PickingModel    disk_bottom; // a disk across each open end, to hover and click
        PickingModel    disk_top;
    };

    std::vector<HoleData>                            m_holes;
    std::vector<std::shared_ptr<SceneRaycasterItem>> m_casters;

    // What m_holes was found from.
    const ModelObject       *m_object { nullptr };
    std::vector<Transform3d> m_part_matrices;
    Transform3d              m_instance_matrix { Transform3d::Identity() };

    int m_walls { 6 };

    void update_holes();
    bool holes_out_of_date() const;
    void toggle(size_t hole_idx);
    void add_walls(const std::vector<size_t> &hole_idxs);
    void remove_walls(const std::vector<size_t> &hole_idxs);
    int  base_perimeters() const;

public:
    GLGizmoHoleWalls(GLCanvas3D &parent, const std::string &icon_filename, unsigned int sprite_id);

    bool on_mouse(const wxMouseEvent &mouse_event) override;
    void data_changed(bool is_serializing) override;
    std::string get_tooltip() const override;

protected:
    bool               on_init() override;
    std::string        on_get_name() const override;
    bool               on_is_activable() const override;
    void               on_set_state() override;
    void               on_render() override;
    void               on_render_input_window(float x, float y, float bottom_limit) override;
    void               on_register_raycasters_for_picking() override;
    void               on_unregister_raycasters_for_picking() override;
    CommonGizmosDataID on_get_requirements() const override;
};

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GLGizmoHoleWalls_hpp_
