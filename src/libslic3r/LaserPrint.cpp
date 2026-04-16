#include "LaserPrint.hpp"
#include "ClipperUtils.hpp"
#include "Model.hpp"
#include "TriangleMesh.hpp"
#include "TriangleMeshSlicer.hpp"
#include "libslic3r.h"

#include <boost/filesystem.hpp>
#include <boost/log/trivial.hpp>
#include <fstream>
#include <sstream>
#include <cmath>

namespace Slic3r {

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

void LaserPrint::clear()
{
    m_objects_slices.clear();
    m_gcode.clear();
    m_finished = false;
    m_model.clear_objects();
}

// ---------------------------------------------------------------------------
// apply() — absorb a new Model + config snapshot
// ---------------------------------------------------------------------------

PrintBase::ApplyStatus LaserPrint::apply(const Model &model, DynamicPrintConfig config)
{
    // Replace config and model unconditionally.
    // Model has no operator==, so we always invalidate when apply() is called
    // with a new snapshot — the background process ensures this is not called
    // more often than necessary.
    m_full_print_config = std::move(config);
    m_model             = model;
    m_finished          = false;
    m_objects_slices.clear();
    m_gcode.clear();
    return APPLY_STATUS_INVALIDATED;
}

// ---------------------------------------------------------------------------
// process() — project geometry then emit G-code
// ---------------------------------------------------------------------------

void LaserPrint::process(long long * /*time_cost_with_cache*/, bool /*use_cache*/)
{
    m_objects_slices.clear();
    m_gcode.clear();
    m_finished = false;

    // Slice each object at a plane just above Z = 0 to get the 2-D footprint.
    const std::vector<float> z_heights = { 0.01f };

    set_status(10, "Projecting model to laser plane");

    for (const ModelObject *obj : m_model.objects) {
        if (canceled()) return;

        ExPolygons obj_polys;
        for (const ModelVolume *vol : obj->volumes) {
            if (!vol->is_model_part()) continue;

            const TriangleMesh &base_mesh = vol->mesh();

            for (const ModelInstance *inst : obj->instances) {
                if (canceled()) return;

                // Apply the instance transform (position, rotation, scale) to the mesh.
                TriangleMesh inst_mesh = base_mesh;
                inst_mesh.transform(inst->get_matrix());

                // Slice and accumulate all resulting ExPolygons.
                auto cancel_cb = [this]() {
                    if (this->canceled())
                        throw CanceledException();
                };

                std::vector<ExPolygons> slices =
                    slice_mesh_ex(inst_mesh.its, z_heights, cancel_cb);

                if (!slices.empty())
                    append(obj_polys, slices[0]);
            }
        }
        m_objects_slices.push_back(std::move(obj_polys));
    }

    set_status(60, "Generating laser G-code");
    generate_gcode();

    set_status(100, "Laser job ready");
    m_finished = true;
}

// ---------------------------------------------------------------------------
// scan_line_fill() — generate parallel scan lines clipped to an ExPolygon
//
// angle_deg: rotation of scan lines in degrees (0 = horizontal stripes).
// spacing:   distance between adjacent lines in mm.
//
// Returns a list of line segments as pairs of Points, in scaled coordinates.
// ---------------------------------------------------------------------------

static std::vector<std::pair<Point, Point>> scan_line_fill(
    const ExPolygon &poly,
    double           angle_deg,
    double           spacing_mm)
{
    // Compute a bounding box in unscaled coordinates for the rotated polygon.
    const double angle_rad = angle_deg * M_PI / 180.0;
    const double cos_a = std::cos(-angle_rad);
    const double sin_a = std::sin(-angle_rad);

    // Collect all vertices rotated into the scan frame.
    double min_v = std::numeric_limits<double>::max();
    double max_v = std::numeric_limits<double>::lowest();
    double min_u = std::numeric_limits<double>::max();
    double max_u = std::numeric_limits<double>::lowest();

    auto rotate_pt = [&](double x, double y) -> std::pair<double, double> {
        return { cos_a * x - sin_a * y, sin_a * x + cos_a * y };
    };

    auto visit_pts = [&](const Polygon &p) {
        for (const Point &pt : p.points) {
            double x = unscale<double>(pt.x());
            double y = unscale<double>(pt.y());
            auto [u, v] = rotate_pt(x, y);
            min_u = std::min(min_u, u);
            max_u = std::max(max_u, u);
            min_v = std::min(min_v, v);
            max_v = std::max(max_v, v);
        }
    };
    visit_pts(poly.contour);
    for (const Polygon &hole : poly.holes) visit_pts(hole);

    // Build Clipper polygon from the ExPolygon for intersection testing.
    // We clip horizontal lines in the rotated frame against the polygon.
    // Use ClipperUtils: rotate the polygon, clip, rotate back.
    //
    // Simpler approach: step through V values, build a horizontal segment
    // spanning [min_u, max_u], then intersect with each edge of the polygon.

    const double cos_b = std::cos(angle_rad);
    const double sin_b = std::sin(angle_rad);

    auto unrotate_pt = [&](double u, double v) -> std::pair<double, double> {
        return { cos_b * u - sin_b * v, sin_b * u + cos_b * v };
    };

    // Collect polygon edges as (x1,y1)-(x2,y2) unscaled.
    std::vector<std::array<double, 4>> edges;
    auto collect_edges = [&](const Polygon &p) {
        const Points &pts = p.points;
        for (size_t i = 0; i < pts.size(); ++i) {
            size_t j = (i + 1) % pts.size();
            edges.push_back({
                unscale<double>(pts[i].x()), unscale<double>(pts[i].y()),
                unscale<double>(pts[j].x()), unscale<double>(pts[j].y())
            });
        }
    };
    collect_edges(poly.contour);
    for (const Polygon &hole : poly.holes) collect_edges(hole);

    std::vector<std::pair<Point, Point>> result;

    for (double v = min_v + spacing_mm * 0.5; v <= max_v; v += spacing_mm) {
        // Find all intersections of the scan line (constant v in rotated frame) with polygon edges.
        std::vector<double> xs;
        for (const auto &e : edges) {
            // Transform edge endpoints into rotated frame.
            auto [u0, v0] = rotate_pt(e[0], e[1]);
            auto [u1, v1] = rotate_pt(e[2], e[3]);
            if ((v0 <= v && v < v1) || (v1 <= v && v < v0)) {
                double t = (v - v0) / (v1 - v0);
                xs.push_back(u0 + t * (u1 - u0));
            }
        }
        if (xs.size() < 2) continue;
        std::sort(xs.begin(), xs.end());

        // Emit pairs of segments (inside the polygon by even-odd fill rule).
        for (size_t i = 0; i + 1 < xs.size(); i += 2) {
            auto [x0, y0] = unrotate_pt(xs[i],     v);
            auto [x1, y1] = unrotate_pt(xs[i + 1], v);
            result.push_back({
                Point(scaled<coord_t>(x0), scaled<coord_t>(y0)),
                Point(scaled<coord_t>(x1), scaled<coord_t>(y1))
            });
        }
    }

    return result;
}

// ---------------------------------------------------------------------------
// generate_gcode() — convert projected outlines to GRBL-style G-code
// ---------------------------------------------------------------------------

void LaserPrint::generate_gcode()
{
    // Pull parameters from the merged config.
    const double laser_power    = m_full_print_config.opt_float("laser_power");        // 0–100 %
    const double laser_speed    = m_full_print_config.opt_float("laser_speed");        // mm/min
    const double travel_speed   = m_full_print_config.opt_float("laser_travel_speed"); // mm/min
    const int    passes         = m_full_print_config.opt_int("laser_passes");
    const bool   air_assist     = m_full_print_config.opt_bool("air_assist");
    const double kerf_mm        = m_full_print_config.opt_float("kerf_width");         // mm
    const auto   fill_type      = m_full_print_config.opt_enum<LaserFillType>("laser_fill_type");
    const double fill_spacing   = m_full_print_config.opt_float("laser_fill_spacing"); // mm
    const double fill_angle     = m_full_print_config.opt_float("laser_fill_angle");   // degrees

    // Map power percentage to GRBL S range (0–1000).
    const int s_value = static_cast<int>(laser_power / 100.0 * 1000.0);

    // Kerf offset: shrink contours inward by half the kerf so the cut edge
    // ends up on the intended line.
    const float kerf_offset = static_cast<float>(scale_(kerf_mm / 2.0));

    std::ostringstream gc;
    gc << std::fixed;
    gc.precision(3);

    // --- Start G-code ---
    {
        const std::string &start = m_full_print_config.opt_string("laser_start_gcode");
        if (!start.empty()) {
            gc << start;
            if (start.back() != '\n') gc << '\n';
        }
    }

    if (air_assist)
        gc << "M8 ; Air assist on\n";

    // Helper: rapid travel to a point.
    auto travel_to = [&](double x, double y) {
        gc << "G0 F" << static_cast<int>(travel_speed)
           << " X" << x << " Y" << y << "\n";
    };

    // Helper: trace a closed polygon with the laser on.
    auto trace_polygon = [&](const Polygon &polygon) {
        const Points &pts = polygon.points;
        if (pts.size() < 2) return;

        travel_to(unscale<double>(pts.front().x()), unscale<double>(pts.front().y()));

        gc << "M3 S" << s_value << "\n";
        gc << "G1 F" << static_cast<int>(laser_speed) << "\n";
        for (size_t i = 1; i < pts.size(); ++i)
            gc << "G1 X" << unscale<double>(pts[i].x())
               << " Y" << unscale<double>(pts[i].y()) << "\n";
        // Close.
        gc << "G1 X" << unscale<double>(pts.front().x())
           << " Y" << unscale<double>(pts.front().y()) << "\n";
        gc << "M5\n";
    };

    // Helper: trace a single scan-line segment.
    auto trace_segment = [&](const Point &a, const Point &b) {
        travel_to(unscale<double>(a.x()), unscale<double>(a.y()));
        gc << "M3 S" << s_value << "\n";
        gc << "G1 F" << static_cast<int>(laser_speed)
           << " X" << unscale<double>(b.x())
           << " Y" << unscale<double>(b.y()) << "\n";
        gc << "M5\n";
    };

    // --- Paths ---
    for (const ExPolygons &obj_polys : m_objects_slices) {
        for (const ExPolygon &raw_poly : obj_polys) {
            for (int pass = 0; pass < passes; ++pass) {

                // Apply kerf offset: shrink the polygon inward.
                ExPolygons work_polys;
                if (kerf_offset > 0.f)
                    work_polys = offset_ex(ExPolygons{ raw_poly }, -kerf_offset);
                else
                    work_polys = { raw_poly };

                for (const ExPolygon &poly : work_polys) {

                    // Always trace the outline.
                    trace_polygon(poly.contour);
                    for (const Polygon &hole : poly.holes)
                        trace_polygon(hole);

                    // Fill interior if requested.
                    if (fill_type == lftScanlines || fill_type == lftCrosshatch) {
                        auto segs = scan_line_fill(poly, fill_angle, fill_spacing);
                        for (const auto &[a, b] : segs)
                            trace_segment(a, b);
                    }
                    if (fill_type == lftCrosshatch) {
                        // Second pass at 90° to the first.
                        auto segs = scan_line_fill(poly, fill_angle + 90.0, fill_spacing);
                        for (const auto &[a, b] : segs)
                            trace_segment(a, b);
                    }
                }
            }
        }
    }

    // --- End G-code ---
    {
        const std::string &end = m_full_print_config.opt_string("laser_end_gcode");
        if (!end.empty()) {
            gc << end;
            if (end.back() != '\n') gc << '\n';
        }
    }

    m_gcode = gc.str();
}

// ---------------------------------------------------------------------------
// export_gcode() — write GCode to a file
// ---------------------------------------------------------------------------

void LaserPrint::export_gcode(const std::string &path) const
{
    std::ofstream out(path);
    if (!out)
        throw std::runtime_error("LaserPrint: cannot open output file: " + path);
    out << m_gcode;
    BOOST_LOG_TRIVIAL(info) << "LaserPrint: exported G-code to " << path;
}

// ---------------------------------------------------------------------------
// output_filename()
// ---------------------------------------------------------------------------

std::string LaserPrint::output_filename(const std::string &filename_base) const
{
    return this->PrintBase::output_filename("%i.gcode", "gcode", filename_base, nullptr);
}

} // namespace Slic3r
