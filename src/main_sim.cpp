/*******************************************************************************************
 *
 * DroneEngage IR Camera Module - simulation entry point
 *
 * This file compiles into the de_ir_camera_sim target only. The entry point
 * exists in a sim build only; main.cpp provides moduleMain().
 *
 * */

#include "./de_common/de_platform/de_sim_gate.hpp"

#if DE_SIM_BUILD
#include "ir_camera/ir_camera_sim.hpp"
#endif

extern int moduleMain (int argc, char *argv[]);

DE_EXPECT_SIM(true);
int main (int argc, char *argv[])
{
#if DE_SIM_BUILD
    // GL-0387: the sim thermal source, driven by the Studio
    // thermal_spots feed - registered beside main.cpp's "mi48"; the
    // config key camera.thermal_driver picks the active one.
    de::ir_camera::CThermalSourceFactory::add(
        "ir_camera_sim", &de::ir_camera::createIRCameraSimSource);
#endif
    return moduleMain(argc, argv);
}
