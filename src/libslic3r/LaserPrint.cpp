#include "LaserPrint.hpp"
#include "ClipperUtils.hpp"
#include "Model.hpp"
#include "NSVGUtils.hpp"
#include "TriangleMesh.hpp"
#include "TriangleMeshSlicer.hpp"
#include "libslic3r.h"

#include <boost/algorithm/string/predicate.hpp>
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
    m_finished    = false;
    m_from_svg    = false;
    m_svg_source_path.clear();
    m_model.clear_objects();
}

// ---------------------------------------------------------------------------
// validate() — check config and geometry before slicing
// ---------------------------------------------------------------------------

StringObjectException LaserPrint::validate(StringObjectException * /*warning*/,
                                           Polygons * /*collision_polygons*/,
                                           std::vector<std::pair<Polygon, float>> * /*height_polygons*/) const
{
    // --- Config sanity checks ---
    const double laser_power  = m_full_print_config.opt_float("laser_power");
    const double laser_speed  = m_full_print_config.opt_float("laser_speed");
    const double travel_speed = m_full_print_config.opt_float("laser_travel_speed");
    const int    passes       = m_full_print_config.opt_int("laser_passes");
    const double kerf_mm      = m_full_print_config.opt_float("kerf_width");

    if (laser_power < 0.0 || laser_power > 100.0)
        return { "Laser power must be between 0 and 100 %.", nullptr, "", STRING_EXCEPT_NOT_DEFINED };

    if (laser_speed < 1.0)
        return { "Laser speed must be at least 1 mm/min.", nullptr, "", STRING_EXCEPT_NOT_DEFINED };

    if (travel_speed < 1.0)
        return { "Laser travel speed must be at least 1 mm/min.", nullptr, "", STRING_EXCEPT_NOT_DEFINED };

    if (passes < 1)
        return { "Laser passes must be at least 1.", nullptr, "", STRING_EXCEPT_NOT_DEFINED };

    if (kerf_mm < 0.0)
        return { "Kerf width must be >= 0 mm.", nullptr, "", STRING_EXCEPT_NOT_DEFINED };

    // --- Geometry bounds check vs printable_area ---
    const ConfigOptionPoints *bed_opt = m_full_print_config.opt<ConfigOptionPoints>("printable_area");
    if (bed_opt && !bed_opt->values.empty()) {
        // Build a bounding box from the bed polygon vertices.
        BoundingBoxf bed_bb(bed_opt->values);

        for (const ModelObject *obj : m_model.objects) {
            for (const ModelInstance *inst : obj->instances) {
                const BoundingBoxf3 bb3 = obj->bounding_box_exact().transformed(inst->get_matrix());
                const Vec2d lo(bb3.min.x(), bb3.min.y());
                const Vec2d hi(bb3.max.x(), bb3.max.y());
                if (!bed_bb.contains(lo) || !bed_bb.contains(hi)) {
                    return { "Object '" + obj->name + "' extends outside the printable area.",
                             obj, "", STRING_EXCEPT_NOT_DEFINED };
                }
            }
        }
    }

    return {};
}

// ---------------------------------------------------------------------------
// apply() — absorb a new Model + config snapshot
// ---------------------------------------------------------------------------

PrintBase::ApplyStatus LaserPrint::apply(const Model &model, DynamicPrintConfig config)
{
    // Replace config and model unconditionally.
    m_full_print_config = std::move(config);
    m_model             = model;
    m_finished          = false;
    m_objects_slices.clear();
    m_gcode.clear();

    // Detect whether any object was loaded from an SVG file so that process()
    // can use the direct NanoSVG path instead of TriangleMeshSlicer.
    m_from_svg = false;
    m_svg_source_path.clear();
    for (const ModelObject *obj : m_model.objects) {
        // Direct CLI path (set when loading .svg from command line).
        if (!obj->input_file.empty() &&
            boost::algorithm::iends_with(obj->input_file, ".svg")) {
            m_svg_source_path = obj->input_file;
            m_from_svg        = true;
            break;
        }
        // 3MF round-trip path: the SVG path was persisted in the placeholder
        // volume's source.input_file by the CLI loader.
        for (const ModelVolume *vol : obj->volumes) {
            if (!vol->source.input_file.empty() &&
                boost::algorithm::iends_with(vol->source.input_file, ".svg")) {
                m_svg_source_path = vol->source.input_file;
                m_from_svg        = true;
                break;
            }
        }
        if (m_from_svg) break;
    }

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

    if (m_from_svg) {
        // ----------------------------------------------------------------
        // Fast path: parse the SVG vector paths directly with NanoSVG/
        // NSVGUtils — no TriangleMeshSlicer needed.  This preserves curve
        // fidelity and is significantly faster than the mesh-projection
        // path for 2-D artwork.
        // ----------------------------------------------------------------
        set_status(10, "Parsing SVG for laser");
        load_svg_geometry();
    } else {
        // ----------------------------------------------------------------
        // Mesh-projection path: slice each model object at Z = 0.01 to
        // obtain its 2-D footprint, then generate G-code from the result.
        // ----------------------------------------------------------------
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

                    TriangleMesh inst_mesh = base_mesh;
                    inst_mesh.transform(inst->get_matrix());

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
            LaserObjectSlice slice;
            slice.polys = std::move(obj_polys);
            slice.config_overrides.apply(obj->config.get(), true);
            m_objects_slices.push_back(std::move(slice));
        }
    }

    if (canceled()) return;

    set_status(60, "Generating laser G-code");
    generate_gcode();

    set_status(100, "Laser job ready");
    m_finished = true;
}

// ---------------------------------------------------------------------------
// load_svg_geometry() — parse an SVG file directly into m_objects_slices
//
// Uses NSVGUtils::create_shape_with_ids() to convert every visible SVG shape
// (fills and strokes) into ExPolygons in Slic3r internal coordinates.  This
// bypasses the OCCT-based load_svg() / TriangleMeshSlicer path entirely and
// faithfully preserves curve geometry at a configurable tolerance.
//
// Each top-level SVG <g> layer or shape becomes one entry in
// m_objects_slices so that per-object laser settings can be applied later.
// For now all shapes are merged into a single logical object to keep the
// generate_gcode() path unchanged.
// ---------------------------------------------------------------------------

void LaserPrint::load_svg_geometry()
{
    NSVGimage_ptr img = nsvgParseFromFile(m_svg_source_path, "mm", 96.0f);
    if (!img || img->shapes == nullptr) {
        BOOST_LOG_TRIVIAL(error) << "LaserPrint: failed to parse SVG: " << m_svg_source_path;
        return;
    }

    // tesselation_tolerance is in SVG image-space units (mm when parsed with
    // units="mm").  0.1 gives smooth curves; the default of 10 is too coarse
    // for laser cutting.
    NSVGLineParams params(0.1);

    // create_shape_with_ids returns ExPolygonsWithIds — each entry carries
    // the ExPolygons for one fill or stroke sub-shape and a unique id.
    // We collect all ExPolygons from every shape and union them so that
    // overlapping fills merge correctly.
    ExPolygonsWithIds shape_list = create_shape_with_ids(*img, params);

    ExPolygons all_polys;
    all_polys.reserve(shape_list.size() * 2);
    for (const ExPolygonsWithId &swi : shape_list) {
        if (canceled()) return;
        append(all_polys, swi.expoly);
    }

    // Union removes duplicates introduced when fill and stroke shapes
    // overlap on the same element.
    ExPolygons merged = union_ex(all_polys);
    if (!merged.empty()) {
        LaserObjectSlice slice;
        slice.polys = std::move(merged);
        // SVG sources have no ModelObject config — config_overrides stays empty.
        m_objects_slices.push_back(std::move(slice));
    }

    BOOST_LOG_TRIVIAL(info) << "LaserPrint: loaded " << shape_list.size()
                            << " SVG shapes from " << m_svg_source_path;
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
    std::ostringstream gc;
    gc << std::fixed;
    gc.precision(3);

    // Global travel speed doesn't change per-object, so read it once.
    const double travel_speed = m_full_print_config.opt_float("laser_travel_speed");
    const bool   air_assist   = m_full_print_config.opt_bool("air_assist");

    // --- Start G-code (uses global config) ---
    {
        const std::string &start = m_full_print_config.opt_string("laser_start_gcode");
        if (!start.empty()) {
            std::string expanded = this->placeholder_parser().process(start, 0);
            gc << expanded;
            if (expanded.back() != '\n') gc << '\n';
        }
    }

    if (air_assist)
        gc << "M8 ; Air assist on\n";

    // Helper: rapid travel to a point.
    auto travel_to = [&](double x, double y) {
        gc << "G0 F" << static_cast<int>(travel_speed)
           << " X" << x << " Y" << y << "\n";
    };

    // --- Per-object paths ---
    for (const LaserObjectSlice &obj_slice : m_objects_slices) {

        // Build the effective config for this object: start from global,
        // then apply any per-object overrides (e.g. different power or speed).
        DynamicPrintConfig obj_cfg = m_full_print_config;
        if (!obj_slice.config_overrides.empty())
            obj_cfg.apply(obj_slice.config_overrides, true);

        const double laser_power  = obj_cfg.opt_float("laser_power");
        const double laser_speed  = obj_cfg.opt_float("laser_speed");
        const int    passes       = obj_cfg.opt_int("laser_passes");
        const double kerf_mm      = obj_cfg.opt_float("kerf_width");
        const auto   fill_type    = obj_cfg.opt_enum<LaserFillType>("laser_fill_type");
        const double fill_spacing = obj_cfg.opt_float("laser_fill_spacing");
        const double fill_angle   = obj_cfg.opt_float("laser_fill_angle");

        // Map power percentage to GRBL S range (0–1000).
        const int   s_value    = static_cast<int>(laser_power / 100.0 * 1000.0);
        const float kerf_offset = static_cast<float>(scale_(kerf_mm / 2.0));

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

        for (const ExPolygon &raw_poly : obj_slice.polys) {
            for (int pass = 0; pass < passes; ++pass) {

                ExPolygons work_polys;
                if (kerf_offset > 0.f)
                    work_polys = offset_ex(ExPolygons{ raw_poly }, -kerf_offset);
                else
                    work_polys = { raw_poly };

                for (const ExPolygon &poly : work_polys) {
                    trace_polygon(poly.contour);
                    for (const Polygon &hole : poly.holes)
                        trace_polygon(hole);

                    if (fill_type == lftScanlines || fill_type == lftCrosshatch) {
                        auto segs = scan_line_fill(poly, fill_angle, fill_spacing);
                        for (const auto &[a, b] : segs)
                            trace_segment(a, b);
                    }
                    if (fill_type == lftCrosshatch) {
                        auto segs = scan_line_fill(poly, fill_angle + 90.0, fill_spacing);
                        for (const auto &[a, b] : segs)
                            trace_segment(a, b);
                    }
                }
            }
        }
    }

    // --- End G-code (uses global config) ---
    {
        const std::string &end = m_full_print_config.opt_string("laser_end_gcode");
        if (!end.empty()) {
            std::string expanded = this->placeholder_parser().process(end, 0);
            gc << expanded;
            if (expanded.back() != '\n') gc << '\n';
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
