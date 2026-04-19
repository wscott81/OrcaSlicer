#include <catch2/catch_all.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "libslic3r/LaserPrint.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;
using namespace Catch::Matchers;

// ---------------------------------------------------------------------------
// Helper: build a minimal DynamicPrintConfig with valid laser parameters.
// ---------------------------------------------------------------------------
static DynamicPrintConfig make_laser_config(
    double power       = 50.0,
    double speed       = 3000.0,
    double trav_speed  = 10000.0,
    int    passes      = 1,
    double kerf        = 0.0,
    bool   air         = false,
    int    fill_type   = 0,   // lftOutline
    double fill_spacing = 0.2,
    double fill_angle  = 0.0)
{
    DynamicPrintConfig cfg;
    cfg.set_deserialize_strict({
        { "printer_technology",  "Laser"                      },
        { "printable_area",      "0x0,1000x0,1000x1000,0x1000" },
        { "printable_height",    "100"                         },
        { "laser_power",         std::to_string(power)         },
        { "laser_speed",         std::to_string(speed)         },
        { "laser_travel_speed",  std::to_string(trav_speed)    },
        { "laser_passes",        std::to_string(passes)        },
        { "kerf_width",          std::to_string(kerf)          },
        { "air_assist",          air ? "1" : "0"               },
        { "laser_start_gcode",   ""                            },
        { "laser_end_gcode",     ""                            },
        { "laser_fill_type",     std::to_string(fill_type)     },
        { "laser_fill_spacing",  std::to_string(fill_spacing)  },
        { "laser_fill_angle",    std::to_string(fill_angle)    },
        { "laser_focus_height",  "0"                           },
    });
    return cfg;
}

// ---------------------------------------------------------------------------
// Helper: build a Model with a 20x20x20 cube at the given XY offset.
// ---------------------------------------------------------------------------
static Model make_cube_model(double x_offset = 10.0, double y_offset = 10.0)
{
    Model model;
    ModelObject *obj = model.add_object();
    obj->name = "cube";
    TriangleMesh mesh = make_cube(20.0, 20.0, 20.0);
    obj->add_volume(mesh);
    ModelInstance *inst = obj->add_instance();
    inst->set_offset(Vec3d(x_offset, y_offset, 0.0));
    return model;
}

// ---------------------------------------------------------------------------
// validate()
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint validate: valid config passes", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    auto result = lp.validate();
    REQUIRE(result.string.empty());
}

TEST_CASE("LaserPrint validate: laser_power out of range fails", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(150.0));  // > 100
    auto result = lp.validate();
    REQUIRE_FALSE(result.string.empty());
}

TEST_CASE("LaserPrint validate: laser_speed zero fails", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 0.0));
    auto result = lp.validate();
    REQUIRE_FALSE(result.string.empty());
}

TEST_CASE("LaserPrint validate: negative passes fails", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 0));
    auto result = lp.validate();
    REQUIRE_FALSE(result.string.empty());
}

TEST_CASE("LaserPrint validate: negative kerf fails", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, -0.1));
    auto result = lp.validate();
    REQUIRE_FALSE(result.string.empty());
}

// ---------------------------------------------------------------------------
// G-code output
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint gcode: contains M3 and M5 for laser on/off", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    lp.process();
    const std::string &gc = lp.gcode();

    REQUIRE_THAT(gc, ContainsSubstring("M3"));
    REQUIRE_THAT(gc, ContainsSubstring("M5"));
}

TEST_CASE("LaserPrint gcode: contains G0 travel moves", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    lp.process();
    REQUIRE_THAT(lp.gcode(), ContainsSubstring("G0"));
}

TEST_CASE("LaserPrint gcode: contains G1 cut moves", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    lp.process();
    REQUIRE_THAT(lp.gcode(), ContainsSubstring("G1"));
}

TEST_CASE("LaserPrint gcode: S value reflects laser power", "[LaserPrint]")
{
    // power=50% → S500 (out of 1000 GRBL range)
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0));
    lp.process();
    REQUIRE_THAT(lp.gcode(), ContainsSubstring("M3 S500"));
}

TEST_CASE("LaserPrint gcode: S value at 100% is S1000", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(100.0));
    lp.process();
    REQUIRE_THAT(lp.gcode(), ContainsSubstring("M3 S1000"));
}

TEST_CASE("LaserPrint gcode: air assist emits M8", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, true));
    lp.process();
    REQUIRE_THAT(lp.gcode(), ContainsSubstring("M8"));
}

TEST_CASE("LaserPrint gcode: no M8 when air assist is off", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, false));
    lp.process();
    REQUIRE_THAT(lp.gcode(), !ContainsSubstring("M8"));
}

TEST_CASE("LaserPrint gcode: custom start gcode appears at top", "[LaserPrint]")
{
    DynamicPrintConfig cfg = make_laser_config();
    cfg.set_deserialize_strict("laser_start_gcode", "; TEST_START_MARKER\n");
    LaserPrint lp;
    lp.apply(make_cube_model(), cfg);
    lp.process();
    const std::string &gc = lp.gcode();
    REQUIRE_THAT(gc, ContainsSubstring("; TEST_START_MARKER"));
    // Start gcode should appear before any M3
    auto start_pos = gc.find("; TEST_START_MARKER");
    auto m3_pos    = gc.find("M3");
    REQUIRE(start_pos < m3_pos);
}

TEST_CASE("LaserPrint gcode: custom end gcode appears at bottom", "[LaserPrint]")
{
    DynamicPrintConfig cfg = make_laser_config();
    cfg.set_deserialize_strict("laser_end_gcode", "; TEST_END_MARKER\n");
    LaserPrint lp;
    lp.apply(make_cube_model(), cfg);
    lp.process();
    const std::string &gc = lp.gcode();
    REQUIRE_THAT(gc, ContainsSubstring("; TEST_END_MARKER"));
    // End marker should appear after the last M5
    auto end_pos    = gc.rfind("; TEST_END_MARKER");
    auto last_m5    = gc.rfind("M5");
    REQUIRE(last_m5 < end_pos);
}

TEST_CASE("LaserPrint gcode: multiple passes emits multiple M3/M5 pairs", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 3));
    lp.process();
    const std::string &gc = lp.gcode();

    // Count M5 occurrences — at least 3 (one per pass per polygon edge set).
    size_t count = 0;
    size_t pos   = 0;
    while ((pos = gc.find("M5", pos)) != std::string::npos) {
        ++count;
        ++pos;
    }
    REQUIRE(count >= 3);
}

// ---------------------------------------------------------------------------
// Scanline fill
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint gcode: scanline fill emits more G1 moves than outline only", "[LaserPrint]")
{
    auto count_g1 = [](const std::string &gc) {
        size_t count = 0, pos = 0;
        while ((pos = gc.find("\nG1", pos)) != std::string::npos) { ++count; ++pos; }
        return count;
    };

    LaserPrint lp_outline;
    lp_outline.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, false, 0));
    lp_outline.process();

    LaserPrint lp_scanline;
    lp_scanline.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, false, 1));
    lp_scanline.process();

    REQUIRE(count_g1(lp_scanline.gcode()) > count_g1(lp_outline.gcode()));
}

TEST_CASE("LaserPrint gcode: crosshatch fill emits more moves than scanline", "[LaserPrint]")
{
    auto count_m3 = [](const std::string &gc) {
        size_t count = 0, pos = 0;
        while ((pos = gc.find("M3", pos)) != std::string::npos) { ++count; ++pos; }
        return count;
    };

    LaserPrint lp_scan;
    lp_scan.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, false, 1, 0.5));
    lp_scan.process();

    LaserPrint lp_cross;
    lp_cross.apply(make_cube_model(), make_laser_config(50.0, 3000.0, 10000.0, 1, 0.0, false, 2, 0.5));
    lp_cross.process();

    REQUIRE(count_m3(lp_cross.gcode()) > count_m3(lp_scan.gcode()));
}

// ---------------------------------------------------------------------------
// Per-object config overrides
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint gcode: per-object power override is applied", "[LaserPrint]")
{
    // Build a model with two objects, then override one object's laser_power.
    Model model;

    // Object A — no overrides, uses global power=50% → S500
    {
        ModelObject *obj = model.add_object();
        obj->name = "obj_a";
        obj->add_volume(make_cube(20.0, 20.0, 20.0));
        ModelInstance *inst = obj->add_instance();
        inst->set_offset(Vec3d(10.0, 10.0, 0.0));
    }

    // Object B — override power to 10% → S100
    {
        ModelObject *obj = model.add_object();
        obj->name = "obj_b";
        obj->add_volume(make_cube(20.0, 20.0, 20.0));
        ModelInstance *inst = obj->add_instance();
        inst->set_offset(Vec3d(100.0, 100.0, 0.0));
        ConfigSubstitutionContext ctx(ForwardCompatibilitySubstitutionRule::Disable);
        obj->config.set_deserialize("laser_power", "10", ctx);
    }

    LaserPrint lp;
    lp.apply(model, make_laser_config(50.0));
    lp.process();
    const std::string &gc = lp.gcode();

    // Global power produces S500; per-object override produces S100.
    REQUIRE_THAT(gc, ContainsSubstring("M3 S500"));
    REQUIRE_THAT(gc, ContainsSubstring("M3 S100"));
}

// ---------------------------------------------------------------------------
// output_filename()
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint output_filename: returns .gcode extension", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    const std::string fname = lp.output_filename("my_job");
    REQUIRE_THAT(fname, EndsWith(".gcode"));
}

// ---------------------------------------------------------------------------
// finished() state
// ---------------------------------------------------------------------------

TEST_CASE("LaserPrint finished: false before process, true after", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    REQUIRE_FALSE(lp.finished());
    lp.process();
    REQUIRE(lp.finished());
}

TEST_CASE("LaserPrint finished: clear() resets finished state", "[LaserPrint]")
{
    LaserPrint lp;
    lp.apply(make_cube_model(), make_laser_config());
    lp.process();
    REQUIRE(lp.finished());
    lp.clear();
    REQUIRE_FALSE(lp.finished());
}
