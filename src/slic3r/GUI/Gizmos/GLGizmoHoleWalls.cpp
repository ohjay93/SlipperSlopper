///|/ SlipperSlopper: a tool to give round holes their own number of walls. See GLGizmoHoleWalls.hpp.
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#include "GLGizmoHoleWalls.hpp"

#include <algorithm>
#include <string>

#include <GL/glew.h>
#include <imgui/imgui.h>

#include "slic3r/GUI/GLCanvas3D.hpp"
#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/GUI_ObjectList.hpp"
#include "slic3r/GUI/ImGuiPureWrap.hpp"
#include "slic3r/GUI/ImGuiWrapper.hpp"
#include "slic3r/GUI/Plater.hpp"
#include "slic3r/GUI/Gizmos/GLGizmosCommon.hpp"

#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PresetBundle.hpp"

namespace Slic3r {
namespace GUI {

static const ColorRGBA HOLE_COLOR             = { 0.9f, 0.9f, 0.9f, 0.5f };
static const ColorRGBA HOLE_HOVER_COLOR       = { 0.92f, 0.5f, 0.26f, 0.85f };
static const ColorRGBA HOLE_WALLS_COLOR       = { 0.25f, 0.8f, 0.35f, 0.75f };
static const ColorRGBA HOLE_WALLS_HOVER_COLOR = { 0.55f, 0.95f, 0.6f, 0.9f };

GLGizmoHoleWalls::GLGizmoHoleWalls(GLCanvas3D &parent, const std::string &icon_filename, unsigned int sprite_id)
    : GLGizmoBase(parent, icon_filename, sprite_id)
{}

bool GLGizmoHoleWalls::on_init()
{
    return true;
}

std::string GLGizmoHoleWalls::on_get_name() const
{
    return "Hole walls";
}

CommonGizmosDataID GLGizmoHoleWalls::on_get_requirements() const
{
    return CommonGizmosDataID::SelectionInfo;
}

bool GLGizmoHoleWalls::on_is_activable() const
{
    return wxGetApp().plater()->printer_technology() == ptFFF && m_parent.get_selection().is_single_full_instance();
}

int GLGizmoHoleWalls::base_perimeters() const
{
    const ModelObject *mo = m_c->selection_info() ? m_c->selection_info()->model_object() : nullptr;
    if (mo == nullptr)
        return 2;
    return HoleWalls::wall_params(wxGetApp().preset_bundle->full_config(), *mo).base_perimeters;
}

void GLGizmoHoleWalls::on_set_state()
{
    if (m_state == On) {
        // The print settings may have changed since the walls were made: size them for the current ones.
        const int obj_idx = m_parent.get_selection().get_object_idx();
        ModelObjectPtrs &objects = wxGetApp().model().objects;
        if (obj_idx >= 0 && obj_idx < int(objects.size()) &&
            HoleWalls::refit(*objects[obj_idx], wxGetApp().preset_bundle->full_config()))
            wxGetApp().plater()->changed_object(obj_idx);
    } else if (m_state == Off) {
        on_unregister_raycasters_for_picking();
        m_holes.clear();
        m_object = nullptr;
    }
}

void GLGizmoHoleWalls::data_changed(bool is_serializing)
{
    const Selection   &selection = m_parent.get_selection();
    const ModelObject *mo        = nullptr;
    if (selection.is_single_full_instance() || selection.is_from_single_object())
        mo = selection.get_model()->objects[selection.get_object_idx()];
    if (mo != m_object) {
        on_unregister_raycasters_for_picking();
        m_holes.clear();
        m_object = nullptr;
    }
}

bool GLGizmoHoleWalls::holes_out_of_date() const
{
    const ModelObject *mo = m_c->selection_info()->model_object();
    if (m_state != On || mo == nullptr || mo->instances.empty())
        return false;
    if (mo != m_object)
        return true;
    std::vector<Transform3d> parts;
    for (const ModelVolume *v : mo->volumes)
        if (v->is_model_part())
            parts.push_back(v->get_matrix());
    if (parts.size() != m_part_matrices.size())
        return true;
    for (size_t i = 0; i < parts.size(); ++i)
        if (! parts[i].isApprox(m_part_matrices[i]))
            return true;
    const int inst = std::max(m_c->selection_info()->get_active_instance(), 0);
    return ! mo->instances[inst]->get_matrix_no_offset().isApprox(m_instance_matrix);
}

static void init_disk(PickingModel &pm, const Vec3d &centre, const Vec3d &axis, double radius)
{
    // A thin coin across the opening, so it can be seen and picked from both sides.
    const double         thickness = 0.04;
    indexed_triangle_set its       = its_make_cylinder(radius, thickness, 2. * PI / 64.);
    Transform3d          m         = Transform3d::Identity();
    m.translate(centre - axis * (0.5 * thickness));
    m.rotate(Eigen::Quaterniond::FromTwoVectors(Vec3d::UnitZ(), axis));
    its_transform(its, m);
    pm.model.init_from(its);
    pm.mesh_raycaster = std::make_unique<MeshRaycaster>(std::make_shared<const TriangleMesh>(std::move(its)));
}

void GLGizmoHoleWalls::update_holes()
{
    on_unregister_raycasters_for_picking();
    m_holes.clear();
    const ModelObject *mo = m_c->selection_info()->model_object();
    if (mo == nullptr || mo->instances.empty())
        return;

    const int inst = std::max(m_c->selection_info()->get_active_instance(), 0);
    m_object          = mo;
    m_instance_matrix = mo->instances[inst]->get_matrix_no_offset();
    m_part_matrices.clear();
    for (const ModelVolume *v : mo->volumes)
        if (v->is_model_part())
            m_part_matrices.push_back(v->get_matrix());

    for (const HoleWalls::Hole &h : HoleWalls::find_object_holes(*mo)) {
        HoleData &d = m_holes.emplace_back();
        d.hole      = h;
        d.vertical  = HoleWalls::is_vertical(h, m_instance_matrix);
        if (! d.vertical)
            continue;
        // Just outside the ends, so the coin isn't hidden by the face around the hole.
        const double r = 0.98 * h.radius;
        if (h.open_bottom)
            init_disk(d.disk_bottom, h.bottom - h.axis * 0.03, h.axis, r);
        if (h.open_top)
            init_disk(d.disk_top, h.bottom + h.axis * (h.length + 0.03), h.axis, r);
    }
    on_register_raycasters_for_picking();
}

void GLGizmoHoleWalls::on_register_raycasters_for_picking()
{
    m_parent.set_raycaster_gizmos_on_top(true);
    if (m_holes.empty() || ! m_casters.empty())
        return;
    const Selection   &selection = m_parent.get_selection();
    const Transform3d  matrix    = Geometry::translation_transform(selection.get_first_volume()->get_sla_shift_z() * Vec3d::UnitZ()) *
                                   selection.get_first_volume()->get_instance_transformation().get_matrix();
    for (size_t i = 0; i < m_holes.size(); ++i) {
        for (PickingModel *pm : { &m_holes[i].disk_bottom, &m_holes[i].disk_top })
            if (pm->mesh_raycaster)
                m_casters.emplace_back(m_parent.add_raycaster_for_picking(SceneRaycaster::EType::Gizmo, int(i), *pm->mesh_raycaster, matrix));
    }
}

void GLGizmoHoleWalls::on_unregister_raycasters_for_picking()
{
    m_parent.remove_raycasters_for_picking(SceneRaycaster::EType::Gizmo);
    m_parent.set_raycaster_gizmos_on_top(false);
    m_casters.clear();
}

void GLGizmoHoleWalls::on_render()
{
    const Selection &selection = m_parent.get_selection();
    if (! selection.is_single_full_instance())
        return;
    if (holes_out_of_date())
        update_holes();
    const ModelObject *mo = m_c->selection_info()->model_object();
    if (mo == nullptr || m_holes.empty())
        return;

    GLShaderProgram *shader = wxGetApp().get_shader("flat");
    if (shader == nullptr)
        return;
    shader->start_using();
    glsafe(::glClear(GL_DEPTH_BUFFER_BIT));
    glsafe(::glEnable(GL_DEPTH_TEST));
    glsafe(::glEnable(GL_BLEND));
    glsafe(::glDisable(GL_CULL_FACE));

    const Camera     &camera       = wxGetApp().plater()->get_camera();
    const Transform3d model_matrix = Geometry::translation_transform(selection.get_first_volume()->get_sla_shift_z() * Vec3d::UnitZ()) *
                                     selection.get_first_volume()->get_instance_transformation().get_matrix();
    shader->set_uniform("view_model_matrix", camera.get_view_matrix() * model_matrix);
    shader->set_uniform("projection_matrix", camera.get_projection_matrix());

    for (size_t i = 0; i < m_holes.size(); ++i) {
        HoleData &d = m_holes[i];
        if (! d.vertical)
            continue;
        const bool has_walls = HoleWalls::find_walls(*mo, d.hole) != nullptr;
        const bool hovered   = int(i) == m_hover_id;
        const ColorRGBA &c   = has_walls ? (hovered ? HOLE_WALLS_HOVER_COLOR : HOLE_WALLS_COLOR) : (hovered ? HOLE_HOVER_COLOR : HOLE_COLOR);
        for (PickingModel *pm : { &d.disk_bottom, &d.disk_top })
            if (pm->model.is_initialized()) {
                pm->model.set_color(c);
                pm->model.render();
            }
    }

    glsafe(::glEnable(GL_CULL_FACE));
    glsafe(::glDisable(GL_BLEND));
    shader->stop_using();
}

std::string GLGizmoHoleWalls::get_tooltip() const
{
    const ModelObject *mo = m_c->selection_info() ? m_c->selection_info()->model_object() : nullptr;
    if (mo == nullptr || m_hover_id < 0 || m_hover_id >= int(m_holes.size()))
        return "";
    const HoleWalls::Hole &h = m_holes[m_hover_id].hole;
    char d[32];
    std::snprintf(d, sizeof(d), "%.2f", 2. * h.radius);
    if (const ModelVolume *v = HoleWalls::find_walls(*mo, h))
        return std::string("Hole \xC3\x98") + d + " mm, " + std::to_string(HoleWalls::wanted_walls(*v).value_or(0)) +
               " walls. Click to remove them.";
    return std::string("Hole \xC3\x98") + d + " mm. Click to give it " + std::to_string(m_walls) + " walls.";
}

bool GLGizmoHoleWalls::on_mouse(const wxMouseEvent &mouse_event)
{
    if (mouse_event.LeftDown()) {
        if (m_hover_id >= 0 && m_hover_id < int(m_holes.size())) {
            toggle(size_t(m_hover_id));
            return true;
        }
    } else if (mouse_event.LeftUp())
        return m_hover_id != -1;
    return false;
}

void GLGizmoHoleWalls::toggle(size_t hole_idx)
{
    const ModelObject *mo = m_c->selection_info()->model_object();
    if (mo == nullptr)
        return;
    if (HoleWalls::find_walls(*mo, m_holes[hole_idx].hole))
        remove_walls({ hole_idx });
    else
        add_walls({ hole_idx });
}

void GLGizmoHoleWalls::add_walls(const std::vector<size_t> &hole_idxs)
{
    ModelObject *mo      = m_c->selection_info()->model_object();
    const int    obj_idx = m_parent.get_selection().get_object_idx();
    if (mo == nullptr || obj_idx < 0 || m_walls <= base_perimeters())
        return;
    std::vector<size_t> todo;
    for (size_t i : hole_idxs)
        if (m_holes[i].vertical && HoleWalls::find_walls(*mo, m_holes[i].hole) == nullptr)
            todo.push_back(i);
    if (todo.empty())
        return;
    wxGetApp().plater()->take_snapshot(std::string(todo.size() == 1 ? "Add hole walls" : "Add walls to all holes"));
    const DynamicPrintConfig cfg = wxGetApp().preset_bundle->full_config();
    for (size_t i : todo)
        HoleWalls::add_walls(*mo, m_holes[i].hole, m_walls, cfg);
    // Refresh the list on the right (the new modifiers show there with their Perimeters) and the 3D scene.
    wxGetApp().obj_list()->reorder_volumes_and_get_selection(size_t(obj_idx));
}

void GLGizmoHoleWalls::remove_walls(const std::vector<size_t> &hole_idxs)
{
    ModelObject *mo      = m_c->selection_info()->model_object();
    const int    obj_idx = m_parent.get_selection().get_object_idx();
    if (mo == nullptr || obj_idx < 0)
        return;
    std::vector<size_t> vol_idxs;
    for (size_t i : hole_idxs)
        if (const ModelVolume *v = HoleWalls::find_walls(*mo, m_holes[i].hole))
            for (size_t k = 0; k < mo->volumes.size(); ++k)
                if (mo->volumes[k] == v)
                    vol_idxs.push_back(k);
    if (vol_idxs.empty())
        return;
    std::sort(vol_idxs.rbegin(), vol_idxs.rend());
    vol_idxs.erase(std::unique(vol_idxs.begin(), vol_idxs.end()), vol_idxs.end());
    wxGetApp().plater()->take_snapshot(std::string(vol_idxs.size() == 1 ? "Remove hole walls" : "Remove all hole walls"));
    for (size_t k : vol_idxs)
        mo->delete_volume(k);
    wxGetApp().obj_list()->reorder_volumes_and_get_selection(size_t(obj_idx));
}

void GLGizmoHoleWalls::on_render_input_window(float x, float y, float bottom_limit)
{
    const ModelObject *mo = m_c->selection_info()->model_object();
    if (mo == nullptr)
        return;

    ImGuiPureWrap::begin(get_name(), ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    const float win_h = ImGui::GetWindowHeight();
    y = std::min(y, bottom_limit - win_h);
    ImGui::SetWindowPos(ImVec2(x, y), ImGuiCond_Always);

    const float wrap = ImGui::GetFontSize() * 18.f;
    ImGuiPureWrap::text_wrapped("Click a round hole to give it its own number of walls. Click it again to remove them.", wrap);
    ImGui::Separator();

    ImGuiPureWrap::text("Walls around the hole");
    ImGui::SameLine();
    ImGui::PushItemWidth(ImGui::GetFontSize() * 6.f);
    if (ImGui::InputInt("##hole_walls", &m_walls, 1, 1))
        m_walls = std::clamp(m_walls, 1, 50);
    ImGui::PopItemWidth();

    const int  base     = base_perimeters();
    const bool too_few  = m_walls <= base;
    if (too_few)
        ImGuiPureWrap::text_colored(ImGuiPureWrap::COL_ORANGE_LIGHT, "The part already has " + std::to_string(base) + " walls. Choose more than that.");
    else
        ImGuiPureWrap::text("The part has " + std::to_string(base) + " walls. The holes get " + std::to_string(m_walls) + ".");

    size_t vertical = 0, with_walls = 0;
    for (const HoleData &d : m_holes)
        if (d.vertical) {
            ++vertical;
            if (HoleWalls::find_walls(*mo, d.hole))
                ++with_walls;
        }

    ImGui::Separator();
    if (ImGuiPureWrap::button("All holes") && ! too_few) {
        std::vector<size_t> all;
        for (size_t i = 0; i < m_holes.size(); ++i)
            all.push_back(i);
        add_walls(all);
    }
    ImGui::SameLine();
    if (ImGuiPureWrap::button("Remove all")) {
        std::vector<size_t> all;
        for (size_t i = 0; i < m_holes.size(); ++i)
            all.push_back(i);
        remove_walls(all);
    }

    if (vertical == 0)
        ImGuiPureWrap::text("No round holes found in this object.");
    else
        ImGuiPureWrap::text(std::to_string(vertical) + (vertical == 1 ? " round hole, " : " round holes, ") + std::to_string(with_walls) + " with walls.");
    if (m_holes.size() > vertical)
        ImGuiPureWrap::text_wrapped(std::to_string(m_holes.size() - vertical) +
                                    " round hole(s) lie on their side and are left out: walls are loops in each layer, so they only work around holes that go straight up.",
                                    wrap);
    ImGuiPureWrap::text_wrapped("To change one hole's walls later, edit Perimeters under that hole in the list on the right.", wrap);

    ImGuiPureWrap::end();
}

} // namespace GUI
} // namespace Slic3r
