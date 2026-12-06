#include "wire.hpp"
#include <algorithm>
#include <cerrno>
#include <mutex>
#include <openvr_driver.h>

namespace {
class Tracker final : public vr::ITrackedDeviceServerDriver {
public:
    void setup(const char* role) {
        role_ = role;
        serial_ = "Poyasimu-" + role_;
    }
    const char* serial() const { return serial_.c_str(); }
    vr::EVRInitError Activate(uint32_t index) override {
        std::lock_guard lock(mutex_);
        index_ = index;
        properties_ = vr::VRProperties()->TrackedDeviceToPropertyContainer(index);
        auto* props = vr::VRProperties();
        props->SetStringProperty(properties_, vr::Prop_TrackingSystemName_String, "poyasimu");
        props->SetStringProperty(properties_, vr::Prop_ManufacturerName_String, "Poyasimu");
        props->SetStringProperty(properties_, vr::Prop_ModelNumber_String, serial());
        props->SetStringProperty(properties_, vr::Prop_SerialNumber_String, serial());
        props->SetStringProperty(
            properties_, vr::Prop_RegisteredDeviceType_String, ("poyasimu/" + role_).c_str()
        );
        props->SetStringProperty(
            properties_, vr::Prop_RenderModelName_String, "{htc}vr_tracker_vive_1_0"
        );
        props->SetStringProperty(
            properties_, vr::Prop_ControllerType_String, ("vive_tracker_" + role_).c_str()
        );
        props->SetStringProperty(
            properties_,
            vr::Prop_InputProfilePath_String,
            ("{htc}/input/tracker/vive_tracker_" + role_ + "_profile.json").c_str()
        );
        props->SetInt32Property(
            properties_, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_OptOut
        );
        universe_ = 0;
        return vr::VRInitError_None;
    }
    void Deactivate() override {
        std::lock_guard lock(mutex_);
        index_ = vr::k_unTrackedDeviceIndexInvalid;
    }
    void EnterStandby() override { }
    void* GetComponent(const char*) override { return nullptr; }
    void DebugRequest(const char*, char* out, uint32_t n) override {
        if (n)
            out[0] = 0;
    }
    vr::DriverPose_t GetPose() override {
        std::lock_guard lock(mutex_);
        return pose_;
    }
    void publish(const poya::Frame& frame, size_t slot, bool connected) {
        vr::DriverPose_t next { };
        next.qWorldFromDriverRotation.w = next.qDriverFromHeadRotation.w = 1;
        const auto& p = frame.poses[slot];
        next.qRotation = { p.q.w, p.q.x, p.q.y, p.q.z };
        next.vecPosition[0] = p.p.x;
        next.vecPosition[1] = p.p.y;
        next.vecPosition[2] = p.p.z;
        next.poseIsValid = frame.valid;
        next.deviceIsConnected = connected;
        next.result = frame.valid ? vr::TrackingResult_Running_OK
                                  : (connected ? vr::TrackingResult_Running_OutOfRange
                                               : vr::TrackingResult_Uninitialized);
        uint32_t index;
        {
            std::lock_guard lock(mutex_);
            if (!frame.valid) {
                next.qRotation = pose_.qRotation;
                std::copy_n(pose_.vecPosition, 3, next.vecPosition);
            }
            pose_ = next;
            index = index_;
            if (index != vr::k_unTrackedDeviceIndexInvalid && frame.universe > 1
                && universe_ != frame.universe) {
                vr::VRProperties()->SetUint64Property(
                    properties_, vr::Prop_CurrentUniverseId_Uint64, frame.universe
                );
                universe_ = frame.universe;
            }
        }
        if (index != vr::k_unTrackedDeviceIndexInvalid)
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(index, next, sizeof(next));
    }

private:
    std::mutex mutex_;
    std::string role_, serial_;
    uint32_t index_ = vr::k_unTrackedDeviceIndexInvalid;
    uint64_t universe_ { }, properties_ { };
    vr::DriverPose_t pose_ = [] {
        vr::DriverPose_t p { };
        p.qWorldFromDriverRotation.w = 1;
        p.qDriverFromHeadRotation.w = p.qRotation.w = 1;
        return p;
    }();
};
class Provider final : public vr::IServerTrackedDeviceProvider {
public:
    vr::EVRInitError Init(vr::IVRDriverContext* context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        poya::Endpoint endpoint;
        int yes = 1;
        if (fd_ < 0 || setsockopt(fd_, SOL_SOCKET, SO_PASSCRED, &yes, sizeof(yes))
            || bind(fd_, reinterpret_cast<sockaddr*>(&endpoint.addr), endpoint.length)) {
            Cleanup();
            return vr::VRInitError_Driver_Failed;
        }
        last_ = 0;
        live_ = false;
        for (size_t i = 0; i < trackers_.size(); ++i) {
            trackers_[i].setup(poya::roles[i]);
            if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
                    trackers_[i].serial(), vr::TrackedDeviceClass_GenericTracker, &trackers_[i]
                )) {
                Cleanup();
                return vr::VRInitError_Driver_Failed;
            }
        }
        return vr::VRInitError_None;
    }
    void Cleanup() override {
        if (fd_ >= 0)
            close(fd_);
        fd_ = -1;
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }
    const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }
    void RunFrame() override {
        poya::Frame latest { };
        bool received = false;
        auto now = poya::monotonicNs();
        for (int i = 0; i < 64; ++i) {
            poya::Frame f { };
            iovec io { &f, sizeof(f) };
            alignas(cmsghdr) char control[CMSG_SPACE(sizeof(ucred))] { };
            msghdr msg { };
            msg.msg_iov = &io;
            msg.msg_iovlen = 1;
            msg.msg_control = control;
            msg.msg_controllen = sizeof(control);
            ssize_t n = recvmsg(fd_, &msg, MSG_DONTWAIT);
            if (n < 0)
                break;
            const auto* c = CMSG_FIRSTHDR(&msg);
            if (n != sizeof(f) || (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) || !c
                || c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_CREDENTIALS
                || c->cmsg_len < CMSG_LEN(sizeof(ucred))
                || reinterpret_cast<const ucred*>(CMSG_DATA(c))->uid != getuid())
                continue;
            now = poya::monotonicNs();
            if (!poya::usable(f, now) || f.sampleNs <= last_)
                continue;
            received = true;
            latest = f;
            last_ = f.sampleNs;
        }
        if (!received && !(live_ && now - last_ > 300'000'000))
            return;
        live_ = received;
        for (size_t i = 0; i < trackers_.size(); ++i)
            trackers_[i].publish(latest, i, received);
    }
    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override { }
    void LeaveStandby() override { }

private:
    int fd_ = -1;
    bool live_ { };
    int64_t last_ { };
    std::array<Tracker, 5> trackers_ { };
};
Provider provider;
}
extern "C" __attribute__((visibility("default"))) void*
HmdDriverFactory(const char* name, int* error) {
    if (std::strcmp(name, vr::IServerTrackedDeviceProvider_Version) == 0)
        return &provider;
    if (error)
        *error = vr::VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
