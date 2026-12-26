#ifndef K1SIM_MODULE_CAMERA_SHAREDPOSEWRITER_HPP
#define K1SIM_MODULE_CAMERA_SHAREDPOSEWRITER_HPP

#include <boost/interprocess/mapped_region.hpp>
#include <boost/interprocess/shared_memory_object.hpp>
#include <boost/interprocess/sync/interprocess_condition.hpp>
#include <boost/interprocess/sync/interprocess_mutex.hpp>
#include <cstdint>
#include <string>

namespace k1sim::module::camera {

    namespace bip = boost::interprocess;

    // The "NBPO" head-pose segment layout an older NUbots K1Sensors read. Current
    // NUbots takes the head pose over DDS (rt/head_pose, from module::SdkBridge)
    // and never opens this segment; it is written only while camera.yaml's
    // pose_segment is set.
    struct SharedPoseHeader {
        static constexpr uint32_t MAGIC   = 0x4E42504F;  // "NBPO"
        static constexpr uint32_t VERSION = 1;
        uint32_t magic{MAGIC};
        uint32_t version{VERSION};
        bip::interprocess_mutex mutex;
        bip::interprocess_condition has_new_data;
        uint64_t sequence{0};
        double position[3]{0.0, 0.0, 0.0};
        double orientation[4]{0.0, 0.0, 0.0, 1.0};  // xyzw
    };

    // Owns the head-pose shared-memory segment. Same lifecycle rules
    // as SharedImageWriter: stale segments removed on construction, segment
    // removed again on destruction, single-writer only.
    class SharedPoseWriter {
    public:
        explicit SharedPoseWriter(const std::string& segment_name);
        ~SharedPoseWriter();

        SharedPoseWriter(const SharedPoseWriter&)            = delete;
        SharedPoseWriter& operator=(const SharedPoseWriter&) = delete;

        // position: metres; orientation: quaternion xyzw. The frame matches
        // rt/head_pose: head (pitch-link) pose in the yaw-only base footprint frame,
        // i.e. Hrh = (translate(base_x, base_y, 0) * rotz(base_yaw))^-1 * Hwh.
        void publish(const double position[3], const double orientation_xyzw[4]);

    private:
        std::string segment_name_;
        bip::shared_memory_object shm_;
        bip::mapped_region region_;
        SharedPoseHeader* header_ = nullptr;
    };

}  // namespace k1sim::module::camera

#endif  // K1SIM_MODULE_CAMERA_SHAREDPOSEWRITER_HPP
