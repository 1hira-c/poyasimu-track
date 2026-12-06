#include "openxr_runtime.hpp"

#ifdef POYASIMU_HAVE_OPENXR

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <time.h>
#include <vector>

#define XR_USE_TIMESPEC
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

namespace poya {

namespace {

std::string xrErr(XrInstance inst, XrResult r, const char* what) {
    char buf[XR_MAX_RESULT_STRING_SIZE] { };
    if (inst != XR_NULL_HANDLE && xrResultToString(inst, r, buf) == XR_SUCCESS)
        return std::string(what) + ": " + buf;
    return std::string(what) + " (XrResult=" + std::to_string(static_cast<int>(r)) + ")";
}

void checkXr(XrInstance inst, XrResult r, const char* what) {
    if (XR_FAILED(r))
        throw std::runtime_error(xrErr(inst, r, what));
}

XrPath toPath(XrInstance inst, const char* s) {
    XrPath p = XR_NULL_PATH;
    checkXr(inst, xrStringToPath(inst, s, &p), s);
    return p;
}

}

struct OpenXrRuntime::Impl {
    XrInstance instance { XR_NULL_HANDLE };
    XrSystemId systemId { XR_NULL_SYSTEM_ID };
    XrSession session { XR_NULL_HANDLE };
    XrSpace refSpace { XR_NULL_HANDLE };
    XrSpace localSpace { XR_NULL_HANDLE };
    XrSpace viewSpace { XR_NULL_HANDLE };
    XrReferenceSpaceType refSpaceType { XR_REFERENCE_SPACE_TYPE_LOCAL };
    bool havePrevLocalInRef { false };
    Vec prevLocalPos { };
    Quat prevLocalRot { 1, 0, 0, 0 };
    std::optional<SpaceShift> eventShift;
    XrActionSet actionSet { XR_NULL_HANDLE };
    XrAction handPoseAction { XR_NULL_HANDLE };
    XrAction triggerValueAction { XR_NULL_HANDLE };
    XrAction triggerTouchAction { XR_NULL_HANDLE };
    XrAction triggerClickAction { XR_NULL_HANDLE };
    std::array<XrPath, 2> handPaths { XR_NULL_PATH, XR_NULL_PATH };
    std::array<XrSpace, 2> handSpaces { XR_NULL_HANDLE, XR_NULL_HANDLE };
    PFN_xrConvertTimespecTimeToTimeKHR convertTimespec { nullptr };

    XrSessionState sessionState { XR_SESSION_STATE_UNKNOWN };
    bool sessionRunning { false };
    bool exitRequested { false };

    void cleanup() {
        for (auto& sp : handSpaces) {
            if (sp != XR_NULL_HANDLE) {
                xrDestroySpace(sp);
                sp = XR_NULL_HANDLE;
            }
        }
        if (viewSpace != XR_NULL_HANDLE) {
            xrDestroySpace(viewSpace);
            viewSpace = XR_NULL_HANDLE;
        }
        if (localSpace != XR_NULL_HANDLE) {
            xrDestroySpace(localSpace);
            localSpace = XR_NULL_HANDLE;
        }
        if (refSpace != XR_NULL_HANDLE) {
            xrDestroySpace(refSpace);
            refSpace = XR_NULL_HANDLE;
        }
        if (actionSet != XR_NULL_HANDLE) {
            xrDestroyActionSet(actionSet);
            actionSet = XR_NULL_HANDLE;
        }
        if (session != XR_NULL_HANDLE) {
            if (sessionRunning)
                xrEndSession(session);
            xrDestroySession(session);
            session = XR_NULL_HANDLE;
        }
        if (instance != XR_NULL_HANDLE) {
            xrDestroyInstance(instance);
            instance = XR_NULL_HANDLE;
        }
    }

    void suggestProfile(const char* profilePath,
                        const std::vector<std::pair<XrAction, const char*>>& bindings) {
        std::vector<XrActionSuggestedBinding> suggested;
        suggested.reserve(bindings.size());
        for (const auto& [act, pathStr] : bindings) {
            XrPath p = XR_NULL_PATH;
            if (xrStringToPath(instance, pathStr, &p) != XR_SUCCESS)
                return;
            suggested.push_back(XrActionSuggestedBinding { act, p });
        }
        XrInteractionProfileSuggestedBinding info { XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING };
        if (xrStringToPath(instance, profilePath, &info.interactionProfile) != XR_SUCCESS)
            return;
        info.countSuggestedBindings = static_cast<uint32_t>(suggested.size());
        info.suggestedBindings = suggested.data();
        // Unsupported profiles on a given runtime are safely ignored.
        (void)xrSuggestInteractionProfileBindings(instance, &info);
    }

    XrTime currentXrTime() const {
        timespec ts { };
        clock_gettime(CLOCK_MONOTONIC, &ts);
        XrTime t = 0;
        if (convertTimespec && convertTimespec(instance, &ts, &t) == XR_SUCCESS && t > 0)
            return t;
        return static_cast<XrTime>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
    }
};

OpenXrRuntime::OpenXrRuntime() : impl_(new Impl()) {
    try {
        uint32_t extCount = 0;
        checkXr(XR_NULL_HANDLE, xrEnumerateInstanceExtensionProperties(nullptr, 0, &extCount, nullptr),
                "xrEnumerateInstanceExtensionProperties(count)");
        std::vector<XrExtensionProperties> exts(extCount, { XR_TYPE_EXTENSION_PROPERTIES });
        if (extCount > 0) {
            checkXr(XR_NULL_HANDLE,
                    xrEnumerateInstanceExtensionProperties(nullptr, extCount, &extCount, exts.data()),
                    "xrEnumerateInstanceExtensionProperties");
        }

        auto hasExt = [&](const char* name) {
            for (const auto& e : exts) {
                if (std::strcmp(e.extensionName, name) == 0)
                    return true;
            }
            return false;
        };

        if (!hasExt(XR_MND_HEADLESS_EXTENSION_NAME)) {
            throw std::runtime_error(
                "Active OpenXR runtime does not support XR_MND_headless (Monado/WiVRn required)");
        }
        if (!hasExt(XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME)) {
            throw std::runtime_error(
                "Active OpenXR runtime does not support XR_KHR_convert_timespec_time");
        }

        std::vector<const char*> enabledExts {
            XR_MND_HEADLESS_EXTENSION_NAME,
            XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME,
        };
        const bool hasLocalFloor = hasExt(XR_EXT_LOCAL_FLOOR_EXTENSION_NAME);
        if (hasLocalFloor)
            enabledExts.push_back(XR_EXT_LOCAL_FLOOR_EXTENSION_NAME);

        XrInstanceCreateInfo createInfo { XR_TYPE_INSTANCE_CREATE_INFO };
        std::strncpy(createInfo.applicationInfo.applicationName, "poyasimu-track",
                     XR_MAX_APPLICATION_NAME_SIZE - 1);
        createInfo.applicationInfo.applicationVersion = 1;
        std::strncpy(createInfo.applicationInfo.engineName, "poyasimu", XR_MAX_ENGINE_NAME_SIZE - 1);
        createInfo.applicationInfo.engineVersion = 1;
        createInfo.applicationInfo.apiVersion = XR_API_VERSION_1_0;
        createInfo.enabledExtensionCount = static_cast<uint32_t>(enabledExts.size());
        createInfo.enabledExtensionNames = enabledExts.data();

        checkXr(XR_NULL_HANDLE, xrCreateInstance(&createInfo, &impl_->instance), "xrCreateInstance");

        XrInstanceProperties instProps { XR_TYPE_INSTANCE_PROPERTIES };
        if (xrGetInstanceProperties(impl_->instance, &instProps) == XR_SUCCESS)
            runtimeName_ = instProps.runtimeName;

        checkXr(impl_->instance,
                xrGetInstanceProcAddr(impl_->instance, "xrConvertTimespecTimeToTimeKHR",
                                      reinterpret_cast<PFN_xrVoidFunction*>(&impl_->convertTimespec)),
                "xrGetInstanceProcAddr(xrConvertTimespecTimeToTimeKHR)");

        XrSystemGetInfo sysInfo { XR_TYPE_SYSTEM_GET_INFO };
        sysInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
        checkXr(impl_->instance, xrGetSystem(impl_->instance, &sysInfo, &impl_->systemId),
                "xrGetSystem");

        XrSessionCreateInfo sessInfo { XR_TYPE_SESSION_CREATE_INFO };
        sessInfo.next = nullptr; // Headless via XR_MND_headless
        sessInfo.systemId = impl_->systemId;
        checkXr(impl_->instance, xrCreateSession(impl_->instance, &sessInfo, &impl_->session),
                "xrCreateSession(headless)");

        uint32_t spaceCount = 0;
        xrEnumerateReferenceSpaces(impl_->session, 0, &spaceCount, nullptr);
        std::vector<XrReferenceSpaceType> spaces(spaceCount);
        if (spaceCount > 0)
            xrEnumerateReferenceSpaces(impl_->session, spaceCount, &spaceCount, spaces.data());

        auto hasSpace = [&](XrReferenceSpaceType t) {
            return std::find(spaces.begin(), spaces.end(), t) != spaces.end();
        };

        XrReferenceSpaceType chosen = XR_REFERENCE_SPACE_TYPE_LOCAL;
        refSpaceName_ = "LOCAL";
        if (hasSpace(XR_REFERENCE_SPACE_TYPE_STAGE)) {
            chosen = XR_REFERENCE_SPACE_TYPE_STAGE;
            refSpaceName_ = "STAGE";
        } else if (hasLocalFloor && hasSpace(XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT)) {
            chosen = XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT;
            refSpaceName_ = "LOCAL_FLOOR";
        }

        impl_->refSpaceType = chosen;

        XrReferenceSpaceCreateInfo refInfo { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
        refInfo.referenceSpaceType = chosen;
        refInfo.poseInReferenceSpace.orientation.w = 1.0f;
        checkXr(impl_->instance, xrCreateReferenceSpace(impl_->session, &refInfo, &impl_->refSpace),
                "xrCreateReferenceSpace(ref)");

        if (chosen != XR_REFERENCE_SPACE_TYPE_LOCAL && hasSpace(XR_REFERENCE_SPACE_TYPE_LOCAL)) {
            XrReferenceSpaceCreateInfo localInfo { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
            localInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
            localInfo.poseInReferenceSpace.orientation.w = 1.0f;
            (void)xrCreateReferenceSpace(impl_->session, &localInfo, &impl_->localSpace);
        }

        XrReferenceSpaceCreateInfo viewInfo { XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
        viewInfo.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
        viewInfo.poseInReferenceSpace.orientation.w = 1.0f;
        checkXr(impl_->instance, xrCreateReferenceSpace(impl_->session, &viewInfo, &impl_->viewSpace),
                "xrCreateReferenceSpace(view)");

        impl_->handPaths[0] = toPath(impl_->instance, "/user/hand/left");
        impl_->handPaths[1] = toPath(impl_->instance, "/user/hand/right");

        XrActionSetCreateInfo setInfo { XR_TYPE_ACTION_SET_CREATE_INFO };
        std::strncpy(setInfo.actionSetName, "poyasimu_track", XR_MAX_ACTION_SET_NAME_SIZE - 1);
        std::strncpy(setInfo.localizedActionSetName, "Poyasimu Track",
                     XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE - 1);
        checkXr(impl_->instance, xrCreateActionSet(impl_->instance, &setInfo, &impl_->actionSet),
                "xrCreateActionSet");

        auto makeAction = [&](XrActionType type, const char* name, const char* locName) {
            XrActionCreateInfo ai { XR_TYPE_ACTION_CREATE_INFO };
            ai.actionType = type;
            std::strncpy(ai.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
            std::strncpy(ai.localizedActionName, locName, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
            ai.countSubactionPaths = 2;
            ai.subactionPaths = impl_->handPaths.data();
            XrAction act = XR_NULL_HANDLE;
            checkXr(impl_->instance, xrCreateAction(impl_->actionSet, &ai, &act), name);
            return act;
        };

        impl_->handPoseAction = makeAction(XR_ACTION_TYPE_POSE_INPUT, "hand_pose", "Hand Pose");
        impl_->triggerValueAction
            = makeAction(XR_ACTION_TYPE_FLOAT_INPUT, "trigger_value", "Trigger Value");
        impl_->triggerTouchAction
            = makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "trigger_touch", "Trigger Touch");
        impl_->triggerClickAction
            = makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "trigger_click", "Trigger Click");

        impl_->suggestProfile("/interaction_profiles/oculus/touch_controller",
                              { { impl_->handPoseAction, "/user/hand/left/input/aim/pose" },
                                { impl_->handPoseAction, "/user/hand/right/input/aim/pose" },
                                { impl_->triggerValueAction, "/user/hand/left/input/trigger/value" },
                                { impl_->triggerValueAction, "/user/hand/right/input/trigger/value" },
                                { impl_->triggerTouchAction, "/user/hand/left/input/trigger/touch" },
                                { impl_->triggerTouchAction, "/user/hand/right/input/trigger/touch" } });

        impl_->suggestProfile("/interaction_profiles/valve/index_controller",
                              { { impl_->handPoseAction, "/user/hand/left/input/aim/pose" },
                                { impl_->handPoseAction, "/user/hand/right/input/aim/pose" },
                                { impl_->triggerValueAction, "/user/hand/left/input/trigger/value" },
                                { impl_->triggerValueAction, "/user/hand/right/input/trigger/value" },
                                { impl_->triggerTouchAction, "/user/hand/left/input/trigger/touch" },
                                { impl_->triggerTouchAction, "/user/hand/right/input/trigger/touch" },
                                { impl_->triggerClickAction, "/user/hand/left/input/trigger/click" },
                                { impl_->triggerClickAction, "/user/hand/right/input/trigger/click" } });

        impl_->suggestProfile("/interaction_profiles/htc/vive_controller",
                              { { impl_->handPoseAction, "/user/hand/left/input/aim/pose" },
                                { impl_->handPoseAction, "/user/hand/right/input/aim/pose" },
                                { impl_->triggerValueAction, "/user/hand/left/input/trigger/value" },
                                { impl_->triggerValueAction, "/user/hand/right/input/trigger/value" },
                                { impl_->triggerClickAction, "/user/hand/left/input/trigger/click" },
                                { impl_->triggerClickAction, "/user/hand/right/input/trigger/click" } });

        impl_->suggestProfile("/interaction_profiles/khr/simple_controller",
                              { { impl_->handPoseAction, "/user/hand/left/input/aim/pose" },
                                { impl_->handPoseAction, "/user/hand/right/input/aim/pose" },
                                { impl_->triggerClickAction, "/user/hand/left/input/select/click" },
                                { impl_->triggerClickAction, "/user/hand/right/input/select/click" } });

        for (size_t i = 0; i < 2; ++i) {
            XrActionSpaceCreateInfo asi { XR_TYPE_ACTION_SPACE_CREATE_INFO };
            asi.action = impl_->handPoseAction;
            asi.subactionPath = impl_->handPaths[i];
            asi.poseInActionSpace.orientation.w = 1.0f;
            checkXr(impl_->instance, xrCreateActionSpace(impl_->session, &asi, &impl_->handSpaces[i]),
                    "xrCreateActionSpace(hand)");
        }

        XrSessionActionSetsAttachInfo attach { XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO };
        attach.countActionSets = 1;
        attach.actionSets = &impl_->actionSet;
        checkXr(impl_->instance, xrAttachSessionActionSets(impl_->session, &attach),
                "xrAttachSessionActionSets");
    } catch (...) {
        impl_->cleanup();
        delete impl_;
        impl_ = nullptr;
        throw;
    }
}

OpenXrRuntime::~OpenXrRuntime() {
    if (impl_) {
        impl_->cleanup();
        delete impl_;
        impl_ = nullptr;
    }
}

bool OpenXrRuntime::active() {
    spaceChanged_ = false;
    while (true) {
        XrEventDataBuffer ev { XR_TYPE_EVENT_DATA_BUFFER };
        XrResult r = xrPollEvent(impl_->instance, &ev);
        if (r == XR_EVENT_UNAVAILABLE)
            break;
        if (XR_FAILED(r)) {
            impl_->exitRequested = true;
            break;
        }
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            const auto& sc = *reinterpret_cast<const XrEventDataSessionStateChanged*>(&ev);
            impl_->sessionState = sc.state;
            if (sc.state == XR_SESSION_STATE_READY && !impl_->sessionRunning) {
                XrSessionBeginInfo bi { XR_TYPE_SESSION_BEGIN_INFO };
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                if (XR_SUCCEEDED(xrBeginSession(impl_->session, &bi)))
                    impl_->sessionRunning = true;
            } else if (sc.state == XR_SESSION_STATE_STOPPING && impl_->sessionRunning) {
                xrEndSession(impl_->session);
                impl_->sessionRunning = false;
            } else if (sc.state == XR_SESSION_STATE_EXITING
                       || sc.state == XR_SESSION_STATE_LOSS_PENDING) {
                impl_->exitRequested = true;
            }
        } else if (ev.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) {
            const auto& rsc
                = *reinterpret_cast<const XrEventDataReferenceSpaceChangePending*>(&ev);
            if (rsc.referenceSpaceType == impl_->refSpaceType && rsc.poseValid == XR_TRUE) {
                Vec prevPos { rsc.poseInPreviousSpace.position.x,
                              rsc.poseInPreviousSpace.position.y,
                              rsc.poseInPreviousSpace.position.z };
                Quat prevRot = normalize({ rsc.poseInPreviousSpace.orientation.w,
                                           rsc.poseInPreviousSpace.orientation.x,
                                           rsc.poseInPreviousSpace.orientation.y,
                                           rsc.poseInPreviousSpace.orientation.z });
                if (finite(prevPos) && finite(prevRot)) {
                    Quat r = conjugate(prevRot);
                    Vec t = rotate(r, prevPos) * -1.0;
                    if (impl_->eventShift) {
                        impl_->eventShift->translation
                            = t + rotate(r, impl_->eventShift->translation);
                        impl_->eventShift->rotation
                            = normalize(multiply(r, impl_->eventShift->rotation));
                    } else {
                        impl_->eventShift = SpaceShift { t, r };
                    }
                }
            }
        } else if (ev.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
            impl_->exitRequested = true;
        }
    }
    return !impl_->exitRequested;
}

std::optional<SpaceShift> OpenXrRuntime::takeSpaceShift() {
    auto out = pendingShift_;
    pendingShift_.reset();
    return out;
}

RuntimeObservation OpenXrRuntime::sample(int handsMask, bool aligning, bool readTriggerHold,
                                         const OscGestureFallback& oscFallback) {
    RuntimeObservation result { };
    if (!impl_->sessionRunning)
        return result;
    result.connected = true;

    const XrTime nowTime = impl_->currentXrTime();

    bool observedLocalShift = false;
    if (impl_->localSpace != XR_NULL_HANDLE) {
        XrSpaceLocation localLoc { XR_TYPE_SPACE_LOCATION };
        if (XR_SUCCEEDED(xrLocateSpace(impl_->localSpace, impl_->refSpace, nowTime, &localLoc))) {
            constexpr XrSpaceLocationFlags kValidBits
                = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
            if ((localLoc.locationFlags & kValidBits) == kValidBits) {
                Vec curPos { localLoc.pose.position.x, localLoc.pose.position.y,
                             localLoc.pose.position.z };
                Quat curRot = normalize({ localLoc.pose.orientation.w, localLoc.pose.orientation.x,
                                          localLoc.pose.orientation.y,
                                          localLoc.pose.orientation.z });
                if (finite(curPos) && finite(curRot)) {
                    if (impl_->havePrevLocalInRef) {
                        Quat r = normalize(multiply(curRot, conjugate(impl_->prevLocalRot)));
                        Vec t = curPos - rotate(r, impl_->prevLocalPos);
                        double posDelta = length(curPos - impl_->prevLocalPos);
                        double rotDelta = std::abs(1.0 - std::abs(r.w));
                        if (posDelta > 0.0005 || rotDelta > 1e-6) {
                            pendingShift_ = SpaceShift { t, r };
                            observedLocalShift = true;
                        }
                    }
                    impl_->prevLocalPos = curPos;
                    impl_->prevLocalRot = curRot;
                    impl_->havePrevLocalInRef = true;
                }
            }
        }
    }
    if (observedLocalShift) {
        impl_->eventShift.reset();
    } else if (impl_->eventShift) {
        pendingShift_ = impl_->eventShift;
        impl_->eventShift.reset();
    }

    XrActiveActionSet activeSet { impl_->actionSet, XR_NULL_PATH };
    XrActionsSyncInfo syncInfo { XR_TYPE_ACTIONS_SYNC_INFO };
    syncInfo.countActiveActionSets = 1;
    syncInfo.activeActionSets = &activeSet;
    XrResult syncRes = xrSyncActions(impl_->session, &syncInfo);
    const bool actionsFocused = (syncRes == XR_SUCCESS);
    result.actionInputFocused = actionsFocused;

    XrSpaceLocation viewLoc { XR_TYPE_SPACE_LOCATION };
    if (XR_SUCCEEDED(xrLocateSpace(impl_->viewSpace, impl_->refSpace, nowTime, &viewLoc))) {
        constexpr XrSpaceLocationFlags kValidBits
            = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        constexpr XrSpaceLocationFlags kTrackedBits
            = XR_SPACE_LOCATION_POSITION_TRACKED_BIT | XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
        if ((viewLoc.locationFlags & (kValidBits | kTrackedBits)) == (kValidBits | kTrackedBits)) {
            const auto& p = viewLoc.pose.position;
            const auto& o = viewLoc.pose.orientation;
            Quat q = normalize({ o.w, o.x, o.y, o.z });
            Vec head { p.x, p.y, p.z };
            Vec headRight = rotate(q, { 1.0, 0.0, 0.0 });
            Vec forward = rotate(q, { 0.0, 0.0, -1.0 });
            if (finite(head) && finite(headRight) && finite(forward)) {
                result.input = { head, headRight, forward, {} };
                result.valid = true;
            }
        }
    }

    if (!result.valid)
        return result;

    if (aligning)
        result.triggers.emplace();

    for (int i = 0; i < 2; ++i) {
        const bool needHandPose = aligning || (handsMask & (1 << i));
        if (needHandPose) {
            XrSpaceLocation handLoc { XR_TYPE_SPACE_LOCATION };
            if (XR_SUCCEEDED(xrLocateSpace(impl_->handSpaces[i], impl_->refSpace, nowTime, &handLoc))) {
                constexpr XrSpaceLocationFlags kHandPosBits
                    = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_POSITION_TRACKED_BIT;
                if ((handLoc.locationFlags & kHandPosBits) == kHandPosBits) {
                    Vec hp { handLoc.pose.position.x, handLoc.pose.position.y,
                             handLoc.pose.position.z };
                    if (finite(hp))
                        result.input.hands[i] = hp;
                }
            }
        }

        if (aligning || readTriggerHold) {
            bool gotOpenXrTrigger = false;
            if (actionsFocused) {
                XrActionStateGetInfo gi { XR_TYPE_ACTION_STATE_GET_INFO };
                gi.subactionPath = impl_->handPaths[i];

                XrActionStateFloat valState { XR_TYPE_ACTION_STATE_FLOAT };
                gi.action = impl_->triggerValueAction;
                bool okVal = XR_SUCCEEDED(xrGetActionStateFloat(impl_->session, &gi, &valState))
                    && valState.isActive == XR_TRUE;

                XrActionStateBoolean touchState { XR_TYPE_ACTION_STATE_BOOLEAN };
                gi.action = impl_->triggerTouchAction;
                bool okTouch
                    = XR_SUCCEEDED(xrGetActionStateBoolean(impl_->session, &gi, &touchState))
                    && touchState.isActive == XR_TRUE;

                XrActionStateBoolean clickState { XR_TYPE_ACTION_STATE_BOOLEAN };
                gi.action = impl_->triggerClickAction;
                bool okClick
                    = XR_SUCCEEDED(xrGetActionStateBoolean(impl_->session, &gi, &clickState))
                    && clickState.isActive == XR_TRUE;

                if (okVal || okTouch || okClick) {
                    gotOpenXrTrigger = true;
                    ControllerTrigger& ct = result.triggerState[i];
                    ct.connected = true;
                    ct.touched = okTouch && touchState.currentState == XR_TRUE;
                    ct.clicked = okClick && clickState.currentState == XR_TRUE;
                    float analog = okVal ? std::clamp(valState.currentState, 0.0f, 1.0f) : 0.0f;
                    ct.value = ct.clicked ? 1.0f : analog;
                }
            }

            if (!gotOpenXrTrigger && oscFallback.active) {
                ControllerTrigger& ct = result.triggerState[i];
                float w = (i == 0) ? oscFallback.leftWeight : oscFallback.rightWeight;
                ct.connected = true;
                ct.value = w;
                ct.touched = w > 0.02f;
                ct.clicked = w >= 0.90f;
            }

            if (result.triggers) {
                if (!result.input.hands[i] || !result.triggerState[i].connected) {
                    result.triggers.reset();
                } else {
                    (*result.triggers)[i] = result.triggerState[i].value;
                }
            }
        }
    }

    return result;
}

}

#endif
