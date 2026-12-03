#ifndef IR_CameraMAIN_MODULE_H
#define IR_CameraMAIN_MODULE_H

#include <thread>
#include <mutex>
#include <memory>
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
#include "ir_camera.hpp"
#include "ir_camera_facade.hpp"
#include "../de_common/de_libs/track_manager.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace ir_camera
{
    class CIRCameraMain: public CCallBack_IRCamera
    {
    public:
        static CIRCameraMain& getInstance()
            {
                static CIRCameraMain instance;

                return instance;
            }

            CIRCameraMain(CIRCameraMain const&)             = delete;
            void operator=(CIRCameraMain const&)            = delete;

        
            // Note: Scott Meyers mentions in his Effective Modern
            //       C++ book, that deleted functions should generally
            //       be public as it results in better error messages
            //       due to the compilers behavior to check accessibility
            //       before deleted status

        private:

            CIRCameraMain()
            {
            }
       
            ~CIRCameraMain()
            {
                if (m_exit_thread == false)
                {
                    uninit();
                }
            };

        public:
            bool init();
            bool uninit();
            void setupCapabilities();
            
            void loopScheduler();

        public:
            void enableDetection();
            void stopDetection();
            void pauseDetection();
            void publishFusionState();
            CIRCamera* getCamera() const { return m_camera.get(); }

        public:
            inline bool getCameraFlipped() const
            {
                return m_camera_flipped;
            }

            inline uint8_t getCameraDirection() const
            {
                return m_camera_direction;
            }

            // resolved at config load (CA-0026): the CAMERA_OVERLAY_ACTION
            // target `t`; "" = legacy draw-on-all-cameras
            inline const std::string& getOverlayTarget() const
            {
                return m_overlay_target;
            }

        public:
            //CCommon_Callback
            void OnConnectionStatusChangedWithAndruavServer (const int status) {};
        
            // Callback from CIRCamera
            void onObservations(const de::ai::ObservationFrame& frame) override;

            void onIRStatusChanged(const int& status) override;
            void onCameraOverlayHotCold(const float& hot_x, const float& hot_y,
                        const float& cold_x, const float& cold_y,
                        const float& marker_arm) override;
            void onCameraOverlayRemove() override;

        private:
            bool readConfigParameters();
            void reloadParametersIfConfigChanged();

        private:
            bool m_exit_thread = true;
            std::thread m_scheduler_thread;
            u_int64_t m_counter = 0;
            
            int m_ir_status = TrackingTarget_STATUS_TRACKING_STOPPED;
            
            // confirmed hotspot tracks (the single temporal filter of this module)
            de::ai::TrackManager m_track_manager;
            // serializes m_track_manager.update()/reset() and the enabled gate
            // (onObservations runs on the frames thread, commands on the parser thread)
            std::mutex m_track_mutex;
            bool m_detection_enabled = true;   // guarded by m_track_mutex
            // THREADING: enableDetection()/stopDetection()/pauseDetection() must all be
            // called from ONE thread (the command thread). m_detection_stopped is
            // intentionally NOT guarded by m_track_mutex: stopDetection() calls
            // CIRCamera::stop(), which joins the frames thread, and that thread takes
            // m_track_mutex in onObservations() - holding the mutex across stop() would deadlock.
            bool m_detection_stopped = false;  // frames thread joined by stopDetection()

            std::unique_ptr<de::ir_camera::CIRCamera> m_camera;
            de::ir_camera::CIRCamera_Facade& m_ir_camera_facade = de::ir_camera::CIRCamera_Facade::getInstance();

            // Parsed configuration values
            uint16_t m_camera_orientation = DEF_CAMERA_ORIENTATION_DEG_0;
            bool m_camera_flipped = false;
            bool m_de_camera_draw = false;
            uint8_t m_camera_direction = TRACKING_CAMERA_DIRECTION_NONE;
            
            std::string m_source_ir_port_device;
            std::string m_source_video_device;
            bool m_source_is_frame_bus = false;
            int m_desired_input_width = 0;
            int m_desired_input_height = 0;
            std::string m_output_video_device;
            std::string m_overlay_target;
            
            uint16_t m_frames_to_skip_between_messages = 3;
            
            // Dual camera configuration
            bool m_dual_camera_enabled = false;
            bool m_display_enabled = false;
            int m_display_mode = 3;
            double m_calib_scale_x = 1.0;
            double m_calib_scale_y = 1.0;
            int m_calib_offset_x = 0;
            int m_calib_offset_y = 0;
            double m_calib_rotation = 0.0;
            double m_calib_alpha = 0.5;
            std::string m_calibration_file = "ir_fusion_calibration.json";
    };
}
}

#endif
