#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <unistd.h>

#include "../src/ir_camera/ir_camera.hpp"
#include "../src/ir_camera/ir_camera_andruav_message_parser.hpp"

using de::ir_camera::CIRCamera;
using de::ir_camera::CIRCameraAndruavMessageParser;

static int failures = 0;

static void check(bool condition, const char* text)
{
    if (condition)
    {
        std::cout << "PASS " << text << std::endl;
    }
    else
    {
        std::cout << "FAIL " << text << std::endl;
        ++failures;
    }
}

static bool near(double a, double b)
{
    return std::fabs(a - b) < 0.0001;
}

int main()
{
    const std::string base = "/tmp/test_ir_fusion_" + std::to_string(::getpid());

    {
        CIRCamera camera(nullptr);
        std::string err;
        const nlohmann::json set = {
            {"sx", 9.0}, {"sy", 0.01}, {"ox", 2.0}, {"oy", -2.0},
            {"rot", 200.0}, {"al", -1.0}, {"mode", 3},
            {"grid", true}, {"edge", true}
        };
        check(camera.applyFusionSet(set, err), "fusion set payload is accepted");
        const nlohmann::json state = camera.fusionState();
        check(near(state["sx"].get<double>(), 5.0), "scale x clamps at 5");
        check(near(state["sy"].get<double>(), 0.1), "scale y clamps at 0.1");
        check(near(state["ox"].get<double>(), 1.0), "offset x clamps at +1 fraction");
        check(near(state["oy"].get<double>(), -1.0), "offset y clamps at -1 fraction");
        check(near(state["rot"].get<double>(), 180.0), "rotation clamps at 180");
        check(near(state["al"].get<double>(), 0.0), "alpha clamps at 0");
        check(state["grid"].get<bool>() && state["edge"].get<bool>(), "grid and edge states are kept");
        check(state["dirty"].get<bool>(), "a changed calibration is dirty");
    }

    {
        CIRCamera camera(nullptr);
        auto& parser = CIRCameraAndruavMessageParser::getInstance();
        parser.setFusionCameraForTesting(&camera);
        Json_de message;
        message[ANDRUAV_PROTOCOL_MESSAGE_CMD] = {
            {"a", IR_ACTION_FUSION_SET}, {"id", 91},
            {"sx", 9.0}, {"sy", 0.01}, {"ox", 2.0}, {"oy", -2.0},
            {"rot", 200.0}, {"al", -1.0}, {"mode", 3}
        };
        parser.clearFusionTestEvents();
        parser.parseCommandForTest(message, TYPE_AndruavMessage_IR_CAMERA_MI48_ACTION);
        const nlohmann::json state = camera.fusionState();
        check(near(state["sx"].get<double>(), 5.0), "parser fusion set clamps scale x");
        check(near(state["sy"].get<double>(), 0.1), "parser fusion set clamps scale y");
        check(near(state["ox"].get<double>(), 1.0), "parser fusion set clamps offset x");
        check(near(state["oy"].get<double>(), -1.0), "parser fusion set clamps offset y");
        check(near(state["rot"].get<double>(), 180.0), "parser fusion set clamps rotation");
        check(near(state["al"].get<double>(), 0.0), "parser fusion set clamps alpha");
        const nlohmann::json result = parser.lastFusionResultForTest();
        check(result.value("e", -1) == IR_EVENT_RESULT, "parser fusion set sends result");
        check(result.value("ok", false), "parser fusion set result stays accepted");
        check(result.value("err", "").find("clamped") != std::string::npos, "parser fusion result reports clamping");
        check(result.value("id", -1) == 91, "parser fusion result echoes the request id");
        const nlohmann::json status = parser.lastFusionStatusForTest();
        check(status.value("e", -1) == IR_EVENT_FUSION, "parser fusion set sends fusion state");
        check(near(status.value("sx", 0.0), 5.0), "parser fusion state reports the clamped scale");
    }

    {
        CIRCamera camera(nullptr);
        const std::string path = base + "_old.json";
        {
            std::ofstream output(path);
            output << R"({"sx":1.2,"sy":1.1,"px":64,"py":-48,"rot":5,"al":0.7})";
        }
        camera.setCalibrationFile(path);
        check(camera.loadCalibrationFile(), "old pixel calibration file loads");
        const nlohmann::json state = camera.fusionState();
        check(near(state["ox"].get<double>(), 0.1), "old pixel x converts with the 640 wide fused frame");
        check(near(state["oy"].get<double>(), -0.1), "old pixel y converts with the 480 high fused frame");
    }

    {
        CIRCamera camera(nullptr);
        const std::string path = base + "_save.json";
        camera.setCalibrationFile(path);
        std::string err;
        check(camera.applyFusionSet(nlohmann::json{{"ox", 0.25}, {"oy", -0.2}, {"al", 0.8}}, err),
              "fusion values before save are accepted");
        check(camera.saveCalibration(), "save calibration succeeds");
        std::ifstream input(path);
        nlohmann::json saved;
        input >> saved;
        check(near(saved["ox"].get<double>(), 0.25), "save file stores fractional ox");
        check(near(saved["oy"].get<double>(), -0.2), "save file stores fractional oy");

        CIRCamera loaded(nullptr);
        loaded.setCalibrationFile(path);
        check(loaded.loadCalibrationFile(), "saved calibration loads after restart");
        const nlohmann::json loaded_state = loaded.fusionState();
        check(near(loaded_state["ox"].get<double>(), 0.25), "reload keeps ox");
        check(near(loaded_state["oy"].get<double>(), -0.2), "reload keeps oy");
        check(!loaded_state["dirty"].get<bool>(), "reloaded calibration is clean");
    }

    {
        CIRCamera camera(nullptr);
        const std::string path = base + "_revert.json";
        camera.setCalibrationFile(path);
        std::string err;
        camera.applyFusionSet(nlohmann::json{{"ox", 0.2}}, err);
        camera.saveCalibration();
        camera.applyFusionSet(nlohmann::json{{"ox", 0.4}}, err);
        check(near(camera.fusionState()["ox"].get<double>(), 0.4), "unsaved change is active before revert");
        check(camera.revertCalibration(), "revert succeeds");
        check(near(camera.fusionState()["ox"].get<double>(), 0.2), "revert returns to the saved value");
        check(!camera.fusionState()["dirty"].get<bool>(), "reverted calibration is clean");
        camera.resetCalibration();
        const nlohmann::json state = camera.fusionState();
        check(near(state["ox"].get<double>(), 0.0) && near(state["sx"].get<double>(), 1.0),
              "reset returns to the defaults");
        check(state["dirty"].get<bool>(), "reset is dirty against the saved value");
    }

    {
        CIRCamera camera(nullptr);
        check(camera.handleFusionKey('d') == CIRCamera::FusionKeyResult::HANDLED, "local scale x key is handled");
        check(near(camera.fusionState()["sx"].get<double>(), 1.02), "local scale x key uses calibration control");
        for (int i = 0; i < 300; ++i) camera.handleFusionKey('d');
        check(near(camera.fusionState()["sx"].get<double>(), 5.0), "local scale x key is clamped");
        check(camera.handleFusionKey(83) == CIRCamera::FusionKeyResult::HANDLED, "local right-arrow key is handled");
        check(camera.fusionState()["ox"].get<double>() > 0.0, "local right-arrow key moves offset");
        check(camera.handleFusionKey('1') == CIRCamera::FusionKeyResult::HANDLED, "local mode key is handled");
        check(camera.fusionState()["mode"].get<int>() == 1, "local mode key uses fusion mode control");
        check(camera.handleFusionKey('2') == CIRCamera::FusionKeyResult::HANDLED, "local video-only key is handled");
        check(camera.fusionState()["mode"].get<int>() == 2, "local video-only key uses fusion mode control");
    }

    {
        CIRCamera camera(nullptr);
        const cv::Mat rgb_frame(480, 640, CV_8UC3, cv::Scalar(200, 10, 10));
        const cv::Mat thermal_frame(80, 80, CV_8UC3, cv::Scalar(10, 10, 200));

        const cv::Mat ir_only = camera.combineOutputFrameForTest(rgb_frame, thermal_frame, true, 640, 480, 1);
        check(ir_only.cols == 640 && ir_only.rows == 480, "IR-only output keeps the fixed stream size");
        const cv::Vec3b ir_pixel = ir_only.at<cv::Vec3b>(240, 320);
        check(ir_pixel[2] > 100 && ir_pixel[0] < 100, "IR-only output shows the thermal image");

        const cv::Mat video_only = camera.combineOutputFrameForTest(rgb_frame, thermal_frame, true, 640, 480, 2);
        check(video_only.cols == 640 && video_only.rows == 480, "video-only output keeps the fixed stream size");
        const cv::Vec3b video_pixel = video_only.at<cv::Vec3b>(240, 320);
        check(video_pixel[0] > 100 && video_pixel[2] < 100, "video-only output shows the RGB image");

        const cv::Mat missing_video = camera.combineOutputFrameForTest(cv::Mat(), thermal_frame, true, 640, 480, 2);
        check(missing_video.cols == 640 && missing_video.rows == 480, "missing RGB still keeps the fixed stream size");
        const cv::Vec3b missing_pixel = missing_video.at<cv::Vec3b>(240, 320);
        check(missing_pixel[0] == 0 && missing_pixel[1] == 0 && missing_pixel[2] == 0,
              "missing RGB in video-only mode gives a black frame");
    }

    {
        CIRCamera camera(nullptr);
        std::string err;
        check(camera.applyFusionSet(nlohmann::json{{"mode", 1}}, err), "IR-only fusion mode is accepted");
        check(camera.applyFusionSet(nlohmann::json{{"mode", 2}}, err), "video-only fusion mode is accepted");
        check(!camera.applyFusionSet(nlohmann::json{{"mode", 5}}, err), "invalid fusion mode is rejected");
        check(!err.empty(), "invalid fusion mode returns an error text");
    }

    if (failures == 0)
    {
        std::cout << "ALL PASS" << std::endl;
        return 0;
    }
    std::cout << failures << " FAILURES" << std::endl;
    return 1;
}
