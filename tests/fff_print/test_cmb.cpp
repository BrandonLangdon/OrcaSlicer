#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cfloat>
#include <cstddef>
#include <set>
#include <string>
#include <vector>

#include "libslic3r/Config.hpp"
#include "libslic3r/Format/CMB.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include "test_helpers.hpp"

using namespace Slic3r;
using Catch::Matchers::WithinAbs;

namespace {

// The config the app slices with when `printer`, `process` and `filaments`, one per head, are selected: the shipped
// Stratasys presets, loaded over the filament library they inherit from and composed by the preset bundle, so every
// per-head and per-filament setting is as long as the app makes it.
DynamicPrintConfig stratasys_config(const std::string &printer, const std::string &process, const std::vector<std::string> &filaments)
{
    PresetBundle library;
    library.load_vendor_configs_from_json(PROFILES_DIR, PresetBundle::ORCA_FILAMENT_LIBRARY, PresetBundle::LoadSystem,
                                          ForwardCompatibilitySubstitutionRule::EnableSilent, nullptr, /*allow_cache=*/false);
    PresetBundle bundle;
    bundle.load_vendor_configs_from_json(PROFILES_DIR, "Stratasys", PresetBundle::LoadSystem, ForwardCompatibilitySubstitutionRule::EnableSilent,
                                         &library, /*allow_cache=*/false);
    REQUIRE(bundle.printers.select_preset_by_name(printer, true));
    REQUIRE(bundle.prints.select_preset_by_name(process, true));
    bundle.set_num_filaments(unsigned(filaments.size()));
    REQUIRE(bundle.filament_presets.size() == filaments.size());
    for (size_t i = 0; i < filaments.size(); ++i) {
        REQUIRE(bundle.filaments.find_preset(filaments[i]) != nullptr);
        bundle.set_filament_preset(i, filaments[i]);
    }
    // As the app slices: without applying the extruders, which Print::apply does, so each filament keeps its own index.
    DynamicPrintConfig config = bundle.full_config(/*apply_extruder=*/false);
    // The purge tower is left out: these jobs check the part and its support, and a cube needs no purge.
    config.set_deserialize_strict({ { "enable_prime_tower", "0" } });
    return config;
}

// The F170 with T14 tips, as shipped, with ABS on head 1 and QSR on head 2.
DynamicPrintConfig f170_config()
{
    return stratasys_config("Stratasys F170 T14 model T14 support", "0.254mm Standard @Stratasys F170 T14-T14",
                            { "Stratasys ABS @F170", "Stratasys QSR Support @F170" });
}

} // namespace

TEST_CASE("A cube sliced for the F170 exports as a CMB job laid out like GrabCAD Print's", "[CMB]")
{
    const DynamicPrintConfig config = f170_config();
    // A 20 mm cube overhanging the bed by nothing, in the middle of the F170's 254 mm tray.
    TriangleMesh cube(its_make_cube(20., 20., 20.));
    cube.translate(117.f, 117.f, 0.f);
    Print print;
    Model model;
    std::vector<TriangleMesh> meshes { cube };
    Test::init_print(std::move(meshes), print, model, config, nullptr, /*arrange=*/false);
    // The default bridge width, 100% of the 0.356 mm tip, computes as a hair over the tip and must still be accepted.
    CHECK(print.validate().string == "");
    GCodeProcessorResult toolpaths;
    Test::gcode(print, &toolpaths);

    const CmbJob job  = cmb_job_from_toolpaths(toolpaths, cmb_export_settings(print.full_print_config(), "cube", 0));
    const CmbJob back = parse_cmb(serialize_cmb(job));
    REQUIRE(back.opaque.writable);
    CHECK(back.header.part_material == "ABS");
    CHECK(back.header.support_material == "QSR");
    CHECK(back.header.part_tip == "T14");
    CHECK(back.header.packs == std::vector<std::string> { "cube" });

    // The two-layer support base starts at 0.014 in; the part above it is about 20 mm, 0.79 in, at 0.010 in a layer,
    // plus the shrinkage compensation.
    REQUIRE(back.layers.size() > 80);
    CHECK_THAT(back.layers.front().min.z(), WithinAbs(0.014, 1e-3));
    std::set<uint8_t> first_layer, all;
    for (const CmbMove &move : back.layers.front().moves)
        first_layer.insert(move.mode);
    for (const CmbLayer &layer : back.layers)
        for (const CmbMove &move : layer.moves)
            all.insert(move.mode);
    // Only support material on the sheet, and the F170's modes throughout: base, support and part surface.
    for (uint8_t mode : first_layer)
        CHECK(cmb_mode_is_support(mode));
    CHECK(first_layer.count(0xC9) == 1);
    CHECK(all.count(0x66) == 1);
    CHECK(all.count(0xC8) == 1);

    // As in GrabCAD Print's jobs, the toolpaths are scaled by the model material's shrink factors: the part surface of
    // a middle layer runs 20 mm times 1.0059, less one 0.51 mm bead, from side to side.
    const CmbLayer &middle = back.layers[back.layers.size() / 2];
    float           x_min = FLT_MAX, x_max = -FLT_MAX;
    for (const CmbMove &move : middle.moves)
        if (move.mode == 0x66 && move.kind == CmbMove::Kind::Line)
            x_min = std::min(x_min, move.position.x()), x_max = std::max(x_max, move.position.x());
    CHECK_THAT((x_max - x_min) * 25.4, WithinAbs(20. * 100. / 99.41 - 0.51, 0.02));
    // From the first layer to the last one's lift: the second base layer, the part, and the 0.06 in lift.
    CHECK_THAT(back.header.bounding_box.size().z() * 25.4, WithinAbs(0.254 + 20. * 100. / 99.51 + 25.4 * 0.06, 0.3));
}

TEST_CASE("A cube sliced with each F170 and F370 process exports as a CMB job at its slice height", "[CMB]")
{
    const auto [series, printer, process, machine, layer_height] = GENERATE(table<const char *, const char *, const char *, const char *, double>({
        { "F170", "Stratasys F170 T14 model T14 support", "0.178mm Standard @Stratasys F170 T14-T14", "dorado1", 0.1778 },
        { "F170", "Stratasys F170 T14 model T14 support", "0.330mm Standard @Stratasys F170 T14-T14", "dorado1", 0.3302 },
        { "F370", "Stratasys F370 T14 model T14 support", "0.178mm Standard @Stratasys F370 T14-T14", "dorado3", 0.1778 },
        { "F370", "Stratasys F370 T14 model T14 support", "0.254mm Standard @Stratasys F370 T14-T14", "dorado3", 0.254 },
        { "F370", "Stratasys F370 T14 model T14 support", "0.330mm Standard @Stratasys F370 T14-T14", "dorado3", 0.3302 },
    }));
    CAPTURE(process);
    const DynamicPrintConfig config = stratasys_config(printer, process, { std::string("Stratasys ABS @") + series, std::string("Stratasys QSR Support @") + series });
    // A 20 mm cube near the middle of both printers' trays: the F170's 254 x 254 mm and the F370's 355 x 254 mm.
    TriangleMesh cube(its_make_cube(20., 20., 20.));
    cube.translate(117.f, 117.f, 0.f);
    Print print;
    Model model;
    std::vector<TriangleMesh> meshes { cube };
    Test::init_print(std::move(meshes), print, model, config, nullptr, /*arrange=*/false);
    GCodeProcessorResult toolpaths;
    Test::gcode(print, &toolpaths);

    const CmbJob back = parse_cmb(serialize_cmb(cmb_job_from_toolpaths(toolpaths, cmb_export_settings(print.full_print_config(), "cube", 0))));
    REQUIRE(back.opaque.writable);
    CHECK(back.header.machine == machine);
    REQUIRE(back.layers.size() > 2);
    // Every job starts at 0.014 in; the layers above are a slice height apart, the support base first.
    CHECK_THAT(back.layers.front().min.z(), WithinAbs(0.014, 1e-3));
    CHECK_THAT((back.layers[2].min.z() - back.layers[1].min.z()) * 25.4, WithinAbs(layer_height, 0.01));
    std::set<uint8_t> first_layer;
    for (const CmbMove &move : back.layers.front().moves)
        first_layer.insert(move.mode);
    CHECK(first_layer.count(0xC9) == 1);
}
