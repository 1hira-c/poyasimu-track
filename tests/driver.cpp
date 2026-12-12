#include "wire.hpp"
#include <iostream>
#include <openvr_driver.h>
#include <stdexcept>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <dlfcn.h>
#endif
using namespace vr;
void expect(bool v, const char* message) {
    if (!v)
        throw std::runtime_error(message);
}

// Actual factory, activation, properties, socket, timeouts and poses. Only vrserver is simulated.
struct Server : IVRDriverContext,
                IVRServerDriverHost,
                IVRProperties,
                IVRDriverLog,
                IVRDriverManager,
                IVRResources,
                IVRSettings {
    std::vector<std::string> serials, types;
    std::array<DriverPose_t, 5> last { };
    unsigned updates { };
    void* GetGenericInterface(const char* version, EVRInitError* err) override {
        if (err)
            *err = VRInitError_None;
        if (!strcmp(version, IVRServerDriverHost_Version))
            return static_cast<IVRServerDriverHost*>(this);
        if (!strcmp(version, IVRProperties_Version))
            return static_cast<IVRProperties*>(this);
        if (!strcmp(version, IVRSettings_Version))
            return static_cast<IVRSettings*>(this);
        if (!strcmp(version, IVRResources_Version))
            return static_cast<IVRResources*>(this);
        if (!strcmp(version, IVRDriverManager_Version))
            return static_cast<IVRDriverManager*>(this);
        if (!strcmp(version, IVRDriverLog_Version))
            return static_cast<IVRDriverLog*>(this);
        if (err)
            *err = VRInitError_Init_InterfaceNotFound;
        return nullptr;
    }
    bool TrackedDeviceAdded(
        const char* serial, ETrackedDeviceClass device, ITrackedDeviceServerDriver* d
    ) override {
        if (device != TrackedDeviceClass_GenericTracker || serials.size() == 5)
            return false;
        serials.emplace_back(serial);
        return d->Activate(uint32_t(serials.size())) == VRInitError_None;
    }
    void TrackedDevicePoseUpdated(uint32_t id, const DriverPose_t& p, uint32_t size) override {
        expect(size == sizeof(p), "pose ABI");
        last.at(id - 1) = p;
        ++updates;
    }
    ETrackedPropertyError
    WritePropertyBatch(PropertyContainerHandle_t, PropertyWrite_t* a, uint32_t n) override {
        for (uint32_t i = 0; i < n; ++i) {
            if (a[i].prop == Prop_ControllerType_String)
                types.emplace_back(static_cast<char*>(a[i].pvBuffer));
            a[i].eError = TrackedProp_Success;
        }
        return TrackedProp_Success;
    }
    ETrackedPropertyError
    ReadPropertyBatch(PropertyContainerHandle_t, PropertyRead_t*, uint32_t) override {
        return TrackedProp_UnknownProperty;
    }
    const char* GetPropErrorNameFromEnum(ETrackedPropertyError) override { return "mock"; }
    PropertyContainerHandle_t TrackedDeviceToPropertyContainer(TrackedDeviceIndex_t d) override {
        return d + 10;
    }
    DriverHandle_t GetDriverHandle() override { return 1; }
    DriverHandle_t GetDriverHandle(const char*) override { return 1; }
    uint32_t GetDriverCount() const override { return 1; }
    uint32_t GetDriverName(DriverId_t, char*, uint32_t) override { return 0; }
    bool IsEnabled(DriverId_t) const override { return true; }
    void Log(const char*) override { }
    uint32_t LoadSharedResource(const char*, char*, uint32_t) override { return 0; }
    uint32_t GetResourceFullPath(const char*, const char*, char*, uint32_t) override { return 0; }
    void VsyncEvent(double) override { }
    void VendorSpecificEvent(uint32_t, EVREventType, const VREvent_Data_t&, double) override { }
    bool IsExiting() override { return false; }
    bool PollNextEvent(VREvent_t*, uint32_t) override { return false; }
    void GetRawTrackedDevicePoses(float, TrackedDevicePose_t*, uint32_t) override { }
    void RequestRestart(const char*, const char*, const char*, const char*) override { }
    uint32_t GetFrameTimings(Compositor_FrameTiming*, uint32_t) override { return 0; }
    void SetDisplayEyeToHead(uint32_t, const HmdMatrix34_t&, const HmdMatrix34_t&) override { }
    void SetDisplayProjectionRaw(uint32_t, const HmdRect2_t&, const HmdRect2_t&) override { }
    void SetRecommendedRenderTargetSize(uint32_t, uint32_t, uint32_t) override { }
    const char* GetSettingsErrorNameFromEnum(EVRSettingsError) override { return "mock"; }
    void SetBool(const char*, const char*, bool, EVRSettingsError*) override { }
    void SetInt32(const char*, const char*, int32_t, EVRSettingsError*) override { }
    void SetFloat(const char*, const char*, float, EVRSettingsError*) override { }
    void SetString(const char*, const char*, const char*, EVRSettingsError*) override { }
    bool GetBool(const char*, const char*, EVRSettingsError*) override { return false; }
    int32_t GetInt32(const char*, const char*, EVRSettingsError*) override { return 0; }
    float GetFloat(const char*, const char*, EVRSettingsError*) override { return 0; }
    void GetString(const char*, const char*, char*, uint32_t, EVRSettingsError*) override { }
    void RemoveSection(const char*, EVRSettingsError*) override { }
    void RemoveKeyInSection(const char*, const char*, EVRSettingsError*) override { }
};
int main(int argc, char** argv) {
    try {
        if (argc != 2)
            return 2;
#ifdef _WIN32
        HMODULE library = LoadLibraryA(argv[1]);
        if (!library)
            throw std::runtime_error("LoadLibraryA failed (" + std::to_string(GetLastError()) + ")");
        auto factory = reinterpret_cast<void* (*)(const char*, int*)>(
            GetProcAddress(library, "HmdDriverFactory")
        );
#else
        void* library = dlopen(argv[1], RTLD_NOW);
        if (!library)
            throw std::runtime_error(dlerror());
        auto factory
            = reinterpret_cast<void* (*)(const char*, int*)>(dlsym(library, "HmdDriverFactory"));
#endif
        int err { };
        expect(
            factory && !factory("missing", &err) && err == VRInitError_Init_InterfaceNotFound,
            "factory lookup"
        );
        auto provider = static_cast<IServerTrackedDeviceProvider*>(
            factory(IServerTrackedDeviceProvider_Version, &err)
        );
        Server host;
        expect(
            provider && provider->Init(&host) == VRInitError_None,
            "driver init or socket already in use"
        );
        expect(host.serials.size() == 5 && host.types.size() == 5, "five tracker registrations");
        poya::Frame f { };
        f.valid = 1;
        f.universe = 42;
        for (size_t i = 0; i < 5; ++i) {
            expect(
                host.serials[i] == std::string("Poyasimu-") + poya::roles[i]
                    && host.types[i] == std::string("vive_tracker_") + poya::roles[i],
                "tracker role"
            );
            f.poses[i].p = { double(i + 1), .1, .5 };
        }
        poya::LocalDatagramClient client;
        expect(client.open(), "open datagram client");
        poya::Endpoint endpoint;
        auto send = [&] {
            const unsigned before = host.updates;
            f.sampleNs = poya::monotonicNs();
            expect(client.sendFrame(endpoint, f), "pose datagram");
            for (int tries = 0; tries < 20 && host.updates == before; ++tries) {
                provider->RunFrame();
                if (host.updates == before)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        };
        send();
        expect(
            host.updates == 5 && host.last[4].vecPosition[0] == 5 && host.last[1].poseIsValid,
            "received poses"
        );
        f.valid = 0;
        send();
        expect(
            !host.last[1].poseIsValid && host.last[1].deviceIsConnected
                && host.last[1].vecPosition[0] == 2,
            "temporary loss keeps identity and contact"
        );
        std::this_thread::sleep_for(std::chrono::milliseconds(325));
        provider->RunFrame();
        expect(!host.last[1].deviceIsConnected, "worker timeout");
        f.valid = 1;
        send();
        expect(host.last[1].deviceIsConnected && host.last[1].poseIsValid, "reconnected driver");
        client.close();
        provider->Cleanup();
#ifdef _WIN32
        FreeLibrary(library);
#else
        dlclose(library);
#endif
        std::cout << "Five real driver devices activated, received poses, lost tracking and "
                     "reconnected.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
