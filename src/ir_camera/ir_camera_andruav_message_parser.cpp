#include <iostream>
#include "../de_common/de_databus/messages.hpp"
#include "ir_camera_andruav_message_parser.hpp"
#include "ir_camera_facade.hpp"

using namespace de::ir_camera;

#ifdef UNIT_TEST
namespace {
CIRCamera* g_fusion_test_camera = nullptr;
Json_de g_last_fusion_result;
Json_de g_last_fusion_status;
}

void CIRCameraAndruavMessageParser::setFusionCameraForTesting(CIRCamera* camera) {
    g_fusion_test_camera = camera;
}

void CIRCameraAndruavMessageParser::clearFusionTestEvents() {
    g_last_fusion_result.clear();
    g_last_fusion_status.clear();
}

const Json_de& CIRCameraAndruavMessageParser::lastFusionResultForTest() const {
    return g_last_fusion_result;
}

const Json_de& CIRCameraAndruavMessageParser::lastFusionStatusForTest() const {
    return g_last_fusion_status;
}
#endif




void CIRCameraAndruavMessageParser::parseCommand(Json_de &andruav_message, const char *full_message, const int &full_message_length, int messageType, uint32_t permission)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];
    const std::string sender =
        andruav_message.contains(ANDRUAV_PROTOCOL_SENDER)
        && andruav_message[ANDRUAV_PROTOCOL_SENDER].is_string()
            ? andruav_message[ANDRUAV_PROTOCOL_SENDER].get<std::string>() : "";

    switch (messageType)
    {

    case TYPE_AndruavMessage_IR_CAMERA_MI48_ACTION:
    {

        if (!cmd.contains("a") || !cmd["a"].is_number_integer())
            return;

        const int action = cmd["a"].get<int>();
        const int request_id = cmd.contains("id") && cmd["id"].is_number()
            ? cmd["id"].get<int>() : -1;
#ifndef UNIT_TEST
        CIRCameraMain& camera_main = CIRCameraMain::getInstance();
        CIRCamera_Facade& facade = CIRCamera_Facade::getInstance();
#endif

        switch (action)
        {

#ifndef UNIT_TEST
        case TrackingTarget_ACTION_TRACKING_ENABLE:
            camera_main.enableDetection();
            break;

        case TrackingTarget_ACTION_TRACKING_STOP:
            camera_main.stopDetection();
            break;

        case TrackingTarget_ACTION_TRACKING_PAUSE:
            camera_main.pauseDetection();
            break;
#endif

        case IR_ACTION_FUSION_SET:
        case IR_ACTION_FUSION_SAVE:
        case IR_ACTION_FUSION_REVERT:
        case IR_ACTION_FUSION_RESET:
        case IR_ACTION_FUSION_QUERY:
        {
            bool ok = true;
            std::string err;
#ifdef UNIT_TEST
            CIRCamera* camera = g_fusion_test_camera;
#else
            CIRCamera* camera = camera_main.getCamera();
#endif
            if (camera == nullptr)
            {
                ok = false;
                err = "IR camera is not initialized";
            }
            else if (action == IR_ACTION_FUSION_SET)
            {
                ok = camera->applyFusionSet(cmd, err);
            }
            else if (action == IR_ACTION_FUSION_SAVE)
            {
                ok = camera->saveCalibration();
                if (!ok) err = "calibration save failed";
            }
            else if (action == IR_ACTION_FUSION_REVERT)
            {
                ok = camera->revertCalibration();
            }
            else if (action == IR_ACTION_FUSION_RESET)
            {
                camera->resetCalibration();
            }

#ifdef UNIT_TEST
            g_last_fusion_result = {
                {"e", IR_EVENT_RESULT},
                {"ok", ok}
            };
            if (request_id >= 0) g_last_fusion_result["id"] = request_id;
            if (!err.empty()) g_last_fusion_result["err"] = err;
            if (camera != nullptr)
            {
                g_last_fusion_status = camera->fusionState();
                g_last_fusion_status["e"] = IR_EVENT_FUSION;
                if (request_id >= 0) g_last_fusion_status["id"] = request_id;
            }
#else
            facade.sendFusionResult(sender, request_id, ok, err);
            if (camera != nullptr)
            {
                facade.sendFusionStatus(sender, camera->fusionState(), request_id);
                camera_main.publishFusionState();
            }
#endif
            break;
        }

        default:
            break;
        }
    }
    break;

    case TYPE_AndruavMessage_IR_CAMERA_MI48_STATUS:
    {
        //TODO: LATER
    }
    break;
    }
}

/**
 * @brief part of parseMessage that is responsible only for
 * parsing remote execute command.
 *
 * @param andruav_message
 */
void CIRCameraAndruavMessageParser::parseRemoteExecute(Json_de &andruav_message)
{
    const Json_de cmd = andruav_message[ANDRUAV_PROTOCOL_MESSAGE_CMD];

    if (!validateField(cmd, "C", Json_de::value_t::number_unsigned))
        return;

    const int remoteCommand = cmd["C"].get<int>();
    std::cout << "cmd: " << remoteCommand << std::endl;
}
