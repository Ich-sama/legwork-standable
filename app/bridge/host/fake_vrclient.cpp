// Fake OpenVR runtime (vrclient.so) for Standable.exe, so its window runs without SteamVR.
//
// Proton loads <PROTON_VR_RUNTIME>/bin/linux64/vrclient.so (PROTON_VR_RUNTIME comes from
// VR_OVERRIDE) and forwards the app's OpenVR calls to it. Standable.exe uses IVRSystem_023,
// IVROverlay_028 and IVRChaperoneSetup_006; this answers them from standable-host's shared
// memory (lw_shm.h): the headset, controllers and Standable's trackers, in standing space.
// Everything a desktop window doesn't need (overlays, compositor) succeeds and does nothing.
#include "stubs_client.h"
#include "lw_shm.h"

#include <cmath>
#include <cstdarg>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <mutex>
#include <string>

using namespace vr;

#define EXPORT extern "C" __attribute__((visibility("default")))

static FILE *g_log;
static std::mutex g_mtx;

static void logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void logf(const char *fmt, ...) {
	if (!g_log) {
		std::string p = std::string(getenv("HOME") ? getenv("HOME") : "/tmp") + "/.local/state/legwork";
		std::string mk = "mkdir -p '" + p + "'";
		if (system(mk.c_str()) != 0) {}
		g_log = fopen((p + "/fake-vrclient.log").c_str(), "a");
		if (!g_log) return;
	}
	va_list ap;
	va_start(ap, fmt);
	time_t t = time(nullptr);
	char ts[32];
	strftime(ts, sizeof ts, "%F %T", localtime(&t));
	fprintf(g_log, "%s ", ts);
	vfprintf(g_log, fmt, ap);
	fputc('\n', g_log);
	fflush(g_log);
	va_end(ap);
}

void stub_log(const char *what) { logf("unimplemented (default answer): %s", what); }

// ---- shared memory -------------------------------------------------------------------------
static LwShm *g_shm;

static LwShm *shm() {
	if (!g_shm) {
		g_shm = lw_shm_map(false);
		if (g_shm && g_shm->magic != LW_MAGIC) g_shm = nullptr;
	}
	return g_shm;
}

static double now_s() {
	timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static bool host_alive() {
	LwShm *s = shm();
	return s && now_s() - s->host_time < 1.0;
}

// Copy one device consistently (the host may be writing).
static bool read_dev(uint32_t i, LwDevice &out) {
	LwShm *s = shm();
	if (!s || i >= LW_MAX_DEV) return false;
	for (int tries = 0; tries < 50; tries++) {
		uint32_t a = __atomic_load_n(&s->seq, __ATOMIC_ACQUIRE);
		if (a & 1) continue;
		memcpy(&out, (const void *)&s->dev[i], sizeof out);
		__atomic_thread_fence(__ATOMIC_ACQUIRE);
		if (__atomic_load_n(&s->seq, __ATOMIC_ACQUIRE) == a) return out.cls != 0;
	}
	memcpy(&out, (const void *)&s->dev[i], sizeof out);
	return out.cls != 0;
}

static const LwProp *find_prop(const LwDevice &d, uint32_t id) {
	for (uint32_t k = 0; k < d.nprops && k < LW_MAX_PROP; k++)
		if (d.props[k].id == id) return &d.props[k];
	return nullptr;
}

static HmdMatrix34_t identity34() {
	HmdMatrix34_t m{};
	m.m[0][0] = m.m[1][1] = m.m[2][2] = 1;
	return m;
}

template <class T> static T prop_val(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, uint32_t tag, ETrackedPropertyError *err) {
	LwDevice d;
	T v{};
	if (!read_dev(i, d)) { if (err) *err = TrackedProp_InvalidDevice; return v; }
	const LwProp *pr = find_prop(d, p);
	if (!pr) { if (err) *err = TrackedProp_UnknownProperty; return v; }
	if (pr->tag != tag) { if (err) *err = TrackedProp_WrongDataType; return v; }
	memcpy(&v, pr->data, std::min<size_t>(sizeof v, pr->size));
	if (err) *err = TrackedProp_Success;
	return v;
}

// ---- IVRSystem_023 -------------------------------------------------------------------------
struct System : public Stub_IVRSystem {
	void GetRecommendedRenderTargetSize(uint32_t *w, uint32_t *h) override { if (w) *w = 1440; if (h) *h = 1584; }
	HmdMatrix44_t GetProjectionMatrix(EVREye, float n, float f) override {
		HmdMatrix44_t m{};
		m.m[0][0] = 1; m.m[1][1] = 1; m.m[2][2] = -(f + n) / (f - n); m.m[2][3] = -2 * f * n / (f - n); m.m[3][2] = -1;
		return m;
	}
	void GetProjectionRaw(EVREye, float *l, float *r, float *t, float *b) override { *l = -1; *r = 1; *t = -1; *b = 1; }
	bool ComputeDistortion(EVREye, float u, float v, DistortionCoordinates_t *o) override {
		o->rfRed[0] = o->rfGreen[0] = o->rfBlue[0] = u;
		o->rfRed[1] = o->rfGreen[1] = o->rfBlue[1] = v;
		return true;
	}
	HmdMatrix34_t GetEyeToHeadTransform(EVREye) override { return identity34(); }
	bool GetTimeSinceLastVsync(float *s, uint64_t *f) override {
		double t = now_s();
		if (s) *s = (float)fmod(t, 1.0 / 90);
		if (f) *f = (uint64_t)(t * 90);
		return true;
	}
	int32_t GetD3D9AdapterIndex() override { return 0; }
	void GetDXGIOutputInfo(int32_t *i) override { if (i) *i = 0; }
	void GetOutputDevice(uint64_t *d, ETextureType, VkInstance_T *) override { if (d) *d = 0; }
	bool IsDisplayOnDesktop() override { return true; }
	bool SetDisplayVisibility(bool) override { return true; }
	void GetDeviceToAbsoluteTrackingPose(ETrackingUniverseOrigin, float, TrackedDevicePose_t *out, uint32_t n) override {
		bool alive = host_alive();
		for (uint32_t i = 0; i < n; i++) {
			LwDevice d;
			TrackedDevicePose_t p{};
			if (read_dev(i, d)) {
				memcpy(p.mDeviceToAbsoluteTracking.m, d.m, sizeof d.m);
				for (int k = 0; k < 3; k++) { p.vVelocity.v[k] = d.vel[k]; p.vAngularVelocity.v[k] = d.angvel[k]; }
				p.bPoseIsValid = alive && d.pose_valid;
				p.bDeviceIsConnected = alive && d.connected;
				p.eTrackingResult = p.bPoseIsValid ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
			}
			out[i] = p;
		}
	}
	HmdMatrix34_t GetSeatedZeroPoseToStandingAbsoluteTrackingPose() override { return identity34(); }
	HmdMatrix34_t GetRawZeroPoseToStandingAbsoluteTrackingPose() override { return identity34(); }
	uint32_t GetSortedTrackedDeviceIndicesOfClass(ETrackedDeviceClass cls, TrackedDeviceIndex_t *out, uint32_t n, TrackedDeviceIndex_t) override {
		uint32_t c = 0;
		for (uint32_t i = 0; i < LW_MAX_DEV; i++) {
			LwDevice d;
			if (read_dev(i, d) && d.cls == (uint32_t)cls) {
				if (out && c < n) out[c] = i;
				c++;
			}
		}
		return c;
	}
	EDeviceActivityLevel GetTrackedDeviceActivityLevel(TrackedDeviceIndex_t) override { return k_EDeviceActivityLevel_UserInteraction; }
	void ApplyTransform(TrackedDevicePose_t *out, const TrackedDevicePose_t *pose, const HmdMatrix34_t *t) override {
		*out = *pose;
		const auto &a = t->m;
		const auto &b = pose->mDeviceToAbsoluteTracking.m;
		for (int r = 0; r < 3; r++)
			for (int c = 0; c < 4; c++)
				out->mDeviceToAbsoluteTracking.m[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c] + (c == 3 ? a[r][3] : 0);
	}
	TrackedDeviceIndex_t GetTrackedDeviceIndexForControllerRole(ETrackedControllerRole role) override {
		for (uint32_t i = 0; i < LW_MAX_DEV; i++) {
			LwDevice d;
			if (!read_dev(i, d) || d.cls != TrackedDeviceClass_Controller) continue;
			const LwProp *p = find_prop(d, Prop_ControllerRoleHint_Int32);
			if (p && *(const int32_t *)p->data == (int32_t)role) return i;
		}
		return k_unTrackedDeviceIndexInvalid;
	}
	ETrackedControllerRole GetControllerRoleForTrackedDeviceIndex(TrackedDeviceIndex_t i) override {
		LwDevice d;
		if (!read_dev(i, d)) return TrackedControllerRole_Invalid;
		const LwProp *p = find_prop(d, Prop_ControllerRoleHint_Int32);
		return p ? (ETrackedControllerRole) * (const int32_t *)p->data : TrackedControllerRole_Invalid;
	}
	ETrackedDeviceClass GetTrackedDeviceClass(TrackedDeviceIndex_t i) override {
		LwDevice d;
		return read_dev(i, d) ? (ETrackedDeviceClass)d.cls : TrackedDeviceClass_Invalid;
	}
	bool IsTrackedDeviceConnected(TrackedDeviceIndex_t i) override {
		LwDevice d;
		return read_dev(i, d) && d.connected && host_alive();
	}
	bool GetBoolTrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, ETrackedPropertyError *e) override { return prop_val<bool>(i, p, k_unBoolPropertyTag, e); }
	float GetFloatTrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, ETrackedPropertyError *e) override { return prop_val<float>(i, p, k_unFloatPropertyTag, e); }
	int32_t GetInt32TrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, ETrackedPropertyError *e) override { return prop_val<int32_t>(i, p, k_unInt32PropertyTag, e); }
	uint64_t GetUint64TrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, ETrackedPropertyError *e) override { return prop_val<uint64_t>(i, p, k_unUint64PropertyTag, e); }
	HmdMatrix34_t GetMatrix34TrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, ETrackedPropertyError *e) override {
		ETrackedPropertyError err;
		HmdMatrix34_t m = prop_val<HmdMatrix34_t>(i, p, k_unHmdMatrix34PropertyTag, &err);
		if (e) *e = err;
		return err == TrackedProp_Success ? m : identity34();
	}
	uint32_t GetArrayTrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, PropertyTypeTag_t tag, void *buf, uint32_t n, ETrackedPropertyError *e) override {
		LwDevice d;
		if (!read_dev(i, d)) { if (e) *e = TrackedProp_InvalidDevice; return 0; }
		const LwProp *pr = find_prop(d, p);
		if (!pr) { if (e) *e = TrackedProp_UnknownProperty; return 0; }
		if (pr->tag != tag) { if (e) *e = TrackedProp_WrongDataType; return 0; }
		if (!buf || n < pr->size) { if (e) *e = TrackedProp_BufferTooSmall; return pr->size; }
		memcpy(buf, pr->data, pr->size);
		if (e) *e = TrackedProp_Success;
		return pr->size;
	}
	uint32_t GetStringTrackedDeviceProperty(TrackedDeviceIndex_t i, ETrackedDeviceProperty p, char *buf, uint32_t n, ETrackedPropertyError *e) override {
		LwDevice d;
		if (buf && n) buf[0] = 0;
		if (!read_dev(i, d)) { if (e) *e = TrackedProp_InvalidDevice; return 0; }
		const LwProp *pr = find_prop(d, p);
		if (!pr) { if (e) *e = TrackedProp_UnknownProperty; return 0; }
		if (pr->tag != k_unStringPropertyTag) { if (e) *e = TrackedProp_WrongDataType; return 0; }
		uint32_t len = (uint32_t)strnlen((const char *)pr->data, pr->size) + 1;
		if (!buf || n < len) { if (e) *e = TrackedProp_BufferTooSmall; return len; }
		memcpy(buf, pr->data, len - 1);
		buf[len - 1] = 0;
		if (e) *e = TrackedProp_Success;
		return len;
	}
	const char *GetPropErrorNameFromEnum(ETrackedPropertyError e) override { return e ? "TrackedProp_Error" : "TrackedProp_Success"; }
	bool PollNextEvent(VREvent_t *, uint32_t) override { return false; }
	bool PollNextEventWithPose(ETrackingUniverseOrigin, VREvent_t *, uint32_t, TrackedDevicePose_t *) override { return false; }
	const char *GetEventTypeNameFromEnum(EVREventType) override { return "VREvent_Unknown"; }
	HiddenAreaMesh_t GetHiddenAreaMesh(EVREye, EHiddenAreaMeshType) override { return HiddenAreaMesh_t{nullptr, 0}; }
	bool GetControllerState(TrackedDeviceIndex_t, VRControllerState_t *s, uint32_t n) override { if (s) memset(s, 0, n); return false; }
	bool GetControllerStateWithPose(ETrackingUniverseOrigin, TrackedDeviceIndex_t, VRControllerState_t *s, uint32_t n, TrackedDevicePose_t *p) override {
		if (s) memset(s, 0, n);
		if (p) *p = TrackedDevicePose_t{};
		return false;
	}
	void TriggerHapticPulse(TrackedDeviceIndex_t, uint32_t, unsigned short) override {}
	const char *GetButtonIdNameFromEnum(EVRButtonId) override { return "k_EButton_Unknown"; }
	const char *GetControllerAxisTypeNameFromEnum(EVRControllerAxisType) override { return "k_eControllerAxis_None"; }
	bool IsInputAvailable() override { return true; }
	bool IsSteamVRDrawingControllers() override { return false; }
	bool ShouldApplicationPause() override { return false; }
	bool ShouldApplicationReduceRenderingWork() override { return false; }
	EVRFirmwareError PerformFirmwareUpdate(TrackedDeviceIndex_t) override { return VRFirmwareError_None; }
	void AcknowledgeQuit_Exiting() override {}
	uint32_t GetAppContainerFilePaths(char *buf, uint32_t n) override { if (buf && n) buf[0] = 0; return 1; }
	const char *GetRuntimeVersion() override { return "2.12.14 (legwork)"; }
} g_system;

// ---- IVROverlay_028: overlays exist and accept everything, nothing is shown ----------------
struct Overlay : public Stub_IVROverlay {
	std::map<std::string, VROverlayHandle_t> by_key;
	std::map<VROverlayHandle_t, std::string> names;
	VROverlayHandle_t next = 1;
	EVROverlayError make(const char *key, const char *name, VROverlayHandle_t *h) {
		std::lock_guard<std::mutex> g(g_mtx);
		std::string k = key ? key : "";
		if (by_key.count(k)) return VROverlayError_KeyInUse;
		VROverlayHandle_t v = next++;
		by_key[k] = v;
		names[v] = name ? name : "";
		if (h) *h = v;
		return VROverlayError_None;
	}
	EVROverlayError FindOverlay(const char *key, VROverlayHandle_t *h) override {
		std::lock_guard<std::mutex> g(g_mtx);
		auto it = by_key.find(key ? key : "");
		if (it == by_key.end()) return VROverlayError_UnknownOverlay;
		if (h) *h = it->second;
		return VROverlayError_None;
	}
	EVROverlayError CreateOverlay(const char *key, const char *name, VROverlayHandle_t *h) override { return make(key, name, h); }
	EVROverlayError CreateDashboardOverlay(const char *key, const char *name, VROverlayHandle_t *main, VROverlayHandle_t *thumb) override {
		EVROverlayError e = make(key, name, main);
		if (e != VROverlayError_None) return e;
		return make((std::string(key ? key : "") + ".thumbnail").c_str(), name, thumb);
	}
	EVROverlayError DestroyOverlay(VROverlayHandle_t h) override {
		std::lock_guard<std::mutex> g(g_mtx);
		for (auto it = by_key.begin(); it != by_key.end(); ++it)
			if (it->second == h) { by_key.erase(it); break; }
		names.erase(h);
		return VROverlayError_None;
	}
	uint32_t GetOverlayKey(VROverlayHandle_t h, char *buf, uint32_t n, EVROverlayError *e) override {
		std::lock_guard<std::mutex> g(g_mtx);
		std::string k;
		for (auto &kv : by_key)
			if (kv.second == h) k = kv.first;
		if (buf && n) { strncpy(buf, k.c_str(), n - 1); buf[n - 1] = 0; }
		if (e) *e = VROverlayError_None;
		return (uint32_t)k.size() + 1;
	}
	uint32_t GetOverlayName(VROverlayHandle_t h, char *buf, uint32_t n, EVROverlayError *e) override {
		std::lock_guard<std::mutex> g(g_mtx);
		std::string k = names.count(h) ? names[h] : "";
		if (buf && n) { strncpy(buf, k.c_str(), n - 1); buf[n - 1] = 0; }
		if (e) *e = VROverlayError_None;
		return (uint32_t)k.size() + 1;
	}
	EVROverlayError GetOverlayTextureSize(VROverlayHandle_t, uint32_t *w, uint32_t *h) override { if (w) *w = 1; if (h) *h = 1; return VROverlayError_None; }
	const char *GetOverlayErrorNameFromEnum(EVROverlayError) override { return "VROverlayError"; }
	bool PollNextOverlayEvent(VROverlayHandle_t, VREvent_t *, uint32_t) override { return false; }
	bool IsOverlayVisible(VROverlayHandle_t) override { return false; }
	bool IsHoverTargetOverlay(VROverlayHandle_t) override { return false; }
	bool IsDashboardVisible() override { return false; }
	bool IsActiveDashboardOverlay(VROverlayHandle_t) override { return false; }
	TrackedDeviceIndex_t GetPrimaryDashboardDevice() override { return k_unTrackedDeviceIndex_Hmd; }
} g_overlay;

// ---- IVRChaperoneSetup_006 -----------------------------------------------------------------
struct ChaperoneSetup : public Stub_IVRChaperoneSetup {
	HmdMatrix34_t standing = identity34();
	bool CommitWorkingCopy(EChaperoneConfigFile) override { return true; }
	bool GetWorkingPlayAreaSize(float *x, float *z) override { if (x) *x = 2; if (z) *z = 2; return true; }
	bool GetWorkingPlayAreaRect(HmdQuad_t *r) override {
		float c[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
		for (int i = 0; i < 4; i++) r->vCorners[i] = HmdVector3_t{{c[i][0], 0, c[i][1]}};
		return true;
	}
	bool GetWorkingSeatedZeroPoseToRawTrackingPose(HmdMatrix34_t *m) override { *m = identity34(); return true; }
	bool GetWorkingStandingZeroPoseToRawTrackingPose(HmdMatrix34_t *m) override { *m = standing; return true; }
	void SetWorkingStandingZeroPoseToRawTrackingPose(const HmdMatrix34_t *m) override { if (m) standing = *m; }
	bool GetLiveSeatedZeroPoseToRawTrackingPose(HmdMatrix34_t *m) override { *m = identity34(); return true; }
} g_chaperone_setup;

struct Chaperone : public Stub_IVRChaperone {
	ChaperoneCalibrationState GetCalibrationState() override { return ChaperoneCalibrationState_OK; }
	bool GetPlayAreaSize(float *x, float *z) override { if (x) *x = 2; if (z) *z = 2; return true; }
	bool AreBoundsVisible() override { return false; }
} g_chaperone;

// Proton's own startup asks the compositor which Vulkan extensions it needs: none.
struct Compositor : public Stub_IVRCompositor {
	uint32_t GetVulkanInstanceExtensionsRequired(char *buf, uint32_t n) override { if (buf && n) buf[0] = 0; return 1; }
	uint32_t GetVulkanDeviceExtensionsRequired(VkPhysicalDevice_T *, char *buf, uint32_t n) override { if (buf && n) buf[0] = 0; return 1; }
} g_compositor;

// ---- IVRClientCore_003 (from openvr's ivrclientcore.h) -------------------------------------
class IVRClientCore {
public:
	virtual EVRInitError Init(EVRApplicationType eApplicationType, const char *pStartupInfo) = 0;
	virtual void Cleanup() = 0;
	virtual EVRInitError IsInterfaceVersionValid(const char *pchInterfaceVersion) = 0;
	virtual void *GetGenericInterface(const char *pchNameAndVersion, EVRInitError *peError) = 0;
	virtual bool BIsHmdPresent() = 0;
	virtual const char *GetEnglishStringForHmdError(EVRInitError eError) = 0;
	virtual const char *GetIDForVRInitError(EVRInitError eError) = 0;
};

static void *lookup(const std::string &n) {
	if (n == IVRSystem_Version) return (IVRSystem *)&g_system;
	if (n == IVROverlay_Version) return (IVROverlay *)&g_overlay;
	if (n == IVRChaperoneSetup_Version) return (IVRChaperoneSetup *)&g_chaperone_setup;
	if (n == IVRChaperone_Version) return (IVRChaperone *)&g_chaperone;
	if (n == IVRCompositor_Version) return (IVRCompositor *)&g_compositor;
	return nullptr;
}

struct ClientCore : public IVRClientCore {
	EVRInitError Init(EVRApplicationType t, const char *) override {
		logf("Init (application type %d); host %s", (int)t, host_alive() ? "running" : "not running yet");
		return VRInitError_None;
	}
	void Cleanup() override { logf("Cleanup"); }
	EVRInitError IsInterfaceVersionValid(const char *n) override {
		bool ok = n && lookup(n);
		if (!ok) logf("IsInterfaceVersionValid(%s): no", n ? n : "");
		return ok ? VRInitError_None : VRInitError_Init_InterfaceNotFound;
	}
	void *GetGenericInterface(const char *n, EVRInitError *e) override {
		void *r = n ? lookup(n) : nullptr;
		logf("GetGenericInterface(%s): %s", n ? n : "", r ? "ok" : "not provided");
		if (e) *e = r ? VRInitError_None : VRInitError_Init_InterfaceNotFound;
		return r;
	}
	bool BIsHmdPresent() override { return true; }
	const char *GetEnglishStringForHmdError(EVRInitError e) override { return e ? "Legwork fake runtime error" : "No error"; }
	const char *GetIDForVRInitError(EVRInitError e) override { return e ? "VRInitError_Unknown" : "VRInitError_None"; }
} g_core;

EXPORT void *VRClientCoreFactory(const char *name, int *ret) {
	logf("VRClientCoreFactory(%s)", name ? name : "");
	if (name && !strcmp(name, "IVRClientCore_003")) {
		if (ret) *ret = VRInitError_None;
		return (IVRClientCore *)&g_core;
	}
	if (ret) *ret = VRInitError_Init_InterfaceNotFound;
	return nullptr;
}
