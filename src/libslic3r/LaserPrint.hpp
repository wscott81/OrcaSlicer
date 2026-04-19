#pragma once

#include "PrintBase.hpp"
#include "ExPolygon.hpp"
#include "PrintConfig.hpp"

namespace Slic3r {

enum LaserPrintStep : unsigned int {
    lpsProjectSlice,   // Project model geometry onto the laser plane (Z=0)
    lpsGCode,          // Generate laser G-code from projected outlines
    lpsCount,
};

// LaserPrint is the slicing/GCode pipeline for laser engraving and cutting.
// It replaces the FFF extrusion pipeline: instead of extruding material along
// Z-layered paths, it projects each model object's footprint onto Z=0 and
// emits GRBL-compatible G-code (M3/M5 spindle commands, S for power).
class LaserPrint : public PrintBase
{
public:
    LaserPrint()  = default;
    ~LaserPrint() override = default;

    PrinterTechnology technology() const noexcept override { return ptLaser; }

    void                   clear() override;
    bool                   empty() const override { return m_model.objects.empty(); }
    std::vector<ObjectID>  print_object_ids() const override { return {}; }

    ApplyStatus  apply(const Model &model, DynamicPrintConfig config) override;
    void         process(long long *time_cost_with_cache = nullptr, bool use_cache = false) override;
    bool         finished() const override { return m_finished; }

    StringObjectException validate(StringObjectException *warning = nullptr,
                                   Polygons *collision_polygons = nullptr,
                                   std::vector<std::pair<Polygon, float>> *height_polygons = nullptr) const override;

    std::string  output_filename(const std::string &filename_base = {}) const override;

    // Write generated G-code to a file. Call after process().
    void         export_gcode(const std::string &path) const;

    const std::string& gcode() const { return m_gcode; }

private:
    void generate_gcode();

    struct LaserObjectSlice {
        ExPolygons         polys;
        // Keys present here override m_full_print_config for this object.
        DynamicPrintConfig config_overrides;
    };

    // Per-object projected 2D outlines and optional per-object config overrides.
    std::vector<LaserObjectSlice> m_objects_slices;

    // Generated G-code string — populated by generate_gcode().
    std::string  m_gcode;
    bool         m_finished = false;

    // SVG direct-import path: when any model object was loaded from an .svg
    // file we skip TriangleMeshSlicer and parse the vector paths directly with
    // NanoSVG/NSVGUtils, which is faster and preserves curve fidelity.
    bool         m_from_svg = false;
    std::string  m_svg_source_path;  // path of the first SVG file found

    void load_svg_geometry();        // called from process() when m_from_svg
};

} // namespace Slic3r
