#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winsock2.h>
#include <ws2tcpip.h>

#include <openvr_driver.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#pragma comment(lib, "ws2_32.lib")

using namespace vr;

static constexpr int UDP_PORT     = 8765;
static constexpr int NUM_TRACKERS = 5;

static const char* TRACKER_SERIAL[5] = {
    "VRBT_CHEST_001",
    "VRBT_LHIP_002",
    "VRBT_RHIP_003",
    "VRBT_LANK_004",
    "VRBT_RANK_005"
};

struct TrackerState {
    std::atomic<float> px{0.f}, py{1.f}, pz{0.f};
    std::atomic<float> qw{1.f}, qx{0.f}, qy{0.f}, qz{0.f};
    std::atomic<bool>  connected{false};
};

static TrackerState g_states[NUM_TRACKERS];

class CVRBTTrackerDevice : public ITrackedDeviceServerDriver {
public:
    CVRBTTrackerDevice(int index)
        : m_index(index)
        , m_objectId(k_unTrackedDeviceIndexInvalid)
        , m_propertyContainer(k_ulInvalidPropertyContainer)
    {}

    EVRInitError Activate(uint32_t unObjectId) override {
        m_objectId = unObjectId;
        m_propertyContainer =
            VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);

        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_TrackingSystemName_String, "VRBT_IMU");
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_ModelNumber_String, "VRBT Tracker v1");
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_SerialNumber_String, TRACKER_SERIAL[m_index]);
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_ManufacturerName_String, "VRBT");
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_TrackingFirmwareVersion_String, "1.0.0");
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_HardwareRevision_String, "1.0");
        VRProperties()->SetUint64Property(m_propertyContainer,
            Prop_CurrentUniverseId_Uint64, 2);
        VRProperties()->SetBoolProperty(m_propertyContainer,
            Prop_NeverTracked_Bool, false);
        VRProperties()->SetBoolProperty(m_propertyContainer,
            Prop_WillDriftInYaw_Bool, true);
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_InputProfilePath_String,
            "{vrbt}/input/vrbt_tracker_profile.json");
        VRProperties()->SetStringProperty(m_propertyContainer,
            Prop_ControllerType_String, "vrbt_tracker");
        VRProperties()->SetInt32Property(m_propertyContainer,
            Prop_ControllerRoleHint_Int32,
            ETrackedControllerRole::TrackedControllerRole_Invalid);

        return VRInitError_None;
    }

    void Deactivate() override {
        m_objectId = k_unTrackedDeviceIndexInvalid;
    }

    void EnterStandby() override {}
    void* GetComponent(const char*) override { return nullptr; }
    void DebugRequest(const char*, char* buf, uint32_t sz) override {
        if (sz) buf[0] = 0;
    }

    DriverPose_t GetPose() override {
        DriverPose_t pose{};
        pose.poseTimeOffset = -0.016;

        pose.vecPosition[0] = g_states[m_index].px.load();
        pose.vecPosition[1] = g_states[m_index].py.load();
        pose.vecPosition[2] = g_states[m_index].pz.load();

        pose.qRotation.w = g_states[m_index].qw.load();
        pose.qRotation.x = g_states[m_index].qx.load();
        pose.qRotation.y = g_states[m_index].qy.load();
        pose.qRotation.z = g_states[m_index].qz.load();

        pose.qWorldFromDriverRotation = { 1.0, 0.0, 0.0, 0.0 };
        pose.qDriverFromHeadRotation  = { 1.0, 0.0, 0.0, 0.0 };

        for (int i = 0; i < 3; ++i) {
            pose.vecVelocity[i]     = 0.0;
            pose.vecAcceleration[i] = 0.0;
        }

        if (g_states[m_index].connected.load()) {
            pose.poseIsValid          = true;
            pose.deviceIsConnected    = true;
            pose.result               = TrackingResult_Running_OK;
            pose.willDriftInYaw       = true;
            pose.shouldApplyHeadModel = false;
        } else {
            pose.poseIsValid       = false;
            pose.deviceIsConnected = false;
            pose.result            = TrackingResult_Uninitialized;
        }

        return pose;
    }

    void UpdatePose() {
        if (m_objectId != k_unTrackedDeviceIndexInvalid)
            VRServerDriverHost()->TrackedDevicePoseUpdated(
                m_objectId, GetPose(), sizeof(DriverPose_t));
    }

private:
    int      m_index;
    uint32_t m_objectId;
    PropertyContainerHandle_t m_propertyContainer;
};

class CVRBTServerDriver : public IServerTrackedDeviceProvider {
public:
    EVRInitError Init(IVRDriverContext* pDriverContext) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

        for (int i = 0; i < NUM_TRACKERS; ++i) {
            m_trackers[i] = std::make_unique<CVRBTTrackerDevice>(i);
            VRServerDriverHost()->TrackedDeviceAdded(
                TRACKER_SERIAL[i],
                TrackedDeviceClass_GenericTracker,
                m_trackers[i].get());
        }

        m_udpRunning  = true;
        m_poseRunning = true;
        m_udpThread   = std::thread(&CVRBTServerDriver::UDPLoop,  this);
        m_poseThread  = std::thread(&CVRBTServerDriver::PoseLoop, this);

        return VRInitError_None;
    }

    void Cleanup() override {
        m_udpRunning  = false;
        m_poseRunning = false;
        if (m_udpSocket != INVALID_SOCKET) {
            closesocket(m_udpSocket);
            m_udpSocket = INVALID_SOCKET;
        }
        if (m_udpThread.joinable())  m_udpThread.join();
        if (m_poseThread.joinable()) m_poseThread.join();
        WSACleanup();
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char* const* GetInterfaceVersions() override {
        return k_InterfaceVersions;
    }
    void RunFrame() override {}
    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    void UDPLoop() {
        WSADATA wsa{};
        WSAStartup(MAKEWORD(2, 2), &wsa);

        m_udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (m_udpSocket == INVALID_SOCKET) return;

        DWORD timeout = 200;
        setsockopt(m_udpSocket, SOL_SOCKET, SO_RCVTIMEO,
                   (char*)&timeout, sizeof(timeout));

        sockaddr_in addr{};
        addr.sin_family      = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port        = htons(UDP_PORT);

        if (bind(m_udpSocket, (sockaddr*)&addr, sizeof(addr)) != 0) {
            closesocket(m_udpSocket);
            m_udpSocket = INVALID_SOCKET;
            return;
        }

#pragma pack(push, 1)
        struct Packet {
            uint8_t id;
            float   px, py, pz;
            float   qw, qx, qy, qz;
        };
#pragma pack(pop)
        static_assert(sizeof(Packet) == 29, "Packet size mismatch");

        while (m_udpRunning) {
            Packet pkt{};
            int n = recv(m_udpSocket, (char*)&pkt, sizeof(pkt), 0);
            if (n != sizeof(pkt)) continue;

            int idx = (int)pkt.id - 1;
            if (idx < 0 || idx >= NUM_TRACKERS) continue;

            float mag = sqrtf(pkt.qw*pkt.qw + pkt.qx*pkt.qx +
                              pkt.qy*pkt.qy + pkt.qz*pkt.qz);
            if (mag < 1e-6f) continue;

            g_states[idx].px.store(pkt.px);
            g_states[idx].py.store(pkt.py);
            g_states[idx].pz.store(pkt.pz);
            g_states[idx].qw.store(pkt.qw / mag);
            g_states[idx].qx.store(pkt.qx / mag);
            g_states[idx].qy.store(pkt.qy / mag);
            g_states[idx].qz.store(pkt.qz / mag);
            g_states[idx].connected.store(true);
        }
    }

    void PoseLoop() {
        using namespace std::chrono;
        auto next = steady_clock::now();
        const auto interval = microseconds(11111);

        while (m_poseRunning) {
            for (int i = 0; i < NUM_TRACKERS; ++i)
                m_trackers[i]->UpdatePose();
            next += interval;
            std::this_thread::sleep_until(next);
        }
    }

    std::unique_ptr<CVRBTTrackerDevice> m_trackers[NUM_TRACKERS];
    std::thread  m_udpThread, m_poseThread;
    std::atomic<bool> m_udpRunning{false}, m_poseRunning{false};
    SOCKET m_udpSocket{INVALID_SOCKET};
};

static CVRBTServerDriver g_driverProvider;

extern "C" __declspec(dllexport)
void* HmdDriverFactory(const char* pInterfaceName, int* pReturnCode) {
    if (strcmp(pInterfaceName, IServerTrackedDeviceProvider_Version) == 0)
        return &g_driverProvider;
    if (pReturnCode)
        *pReturnCode = VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
