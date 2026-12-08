// standable-host: runs Standable's SteamVR driver without SteamVR.
//
// It plays the part of SteamVR's vrserver for one driver: loads driver_standable.so, gives it
// the standard OpenVR driver interfaces (openvr_driver.h), and presents three devices of its
// own: a headset and two controllers whose poses come from WiVRn (sent by the bridge over UDP,
// same format as the legworkbridge driver: "H px py pz qx qy qz qw L v ... R v ...").
//
// Out: one JSON line per frame on stdout with the poses of the driver's trackers (same format
// as standable-reader), and the shared memory file (lw_shm.h) for the fake vrclient.so that
// Standable.exe talks to instead of SteamVR.
//
// usage: standable-host <standable install dir> [hz]
#include "stubs_driver.h"
#include "lw_shm.h"

#include <arpa/inet.h>
#include <cmath>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dlfcn.h>
#include <exception>
#include <fstream>
#include <map>
#include <mutex>
#include <netinet/in.h>
#include <set>
#include <sstream>
#include <string>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <thread>
#include <vector>

using namespace vr;

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }
static std::mutex g_mtx;
static std::string g_root;          // Standable install dir (the driver's root)
static std::string g_settings_file;
static const uint64_t kUniverse = 0x4C656777726BULL;  // same universe as the legworkbridge driver

static double now_s() {
	timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void logf(const char *fmt, ...) {
	va_list ap;
	va_start(ap, fmt);
	fputs("standable-host: ", stderr);
	vfprintf(stderr, fmt, ap);
	fputc('\n', stderr);
	va_end(ap);
}

void stub_log(const char *what) { logf("(unimplemented, ignored) %s", what); }

// ---- devices -------------------------------------------------------------------------------
struct PropVal {
	PropertyTypeTag_t tag = 0;
	std::string bytes;
	ETrackedPropertyError err = TrackedProp_Success;  // for PropertyWrite_SetError
};

struct Device {
	std::string serial;
	ETrackedDeviceClass cls = TrackedDeviceClass_Invalid;
	ITrackedDeviceServerDriver *drv = nullptr;  // null: one of the host's own devices
	bool activated = false;
	std::map<uint32_t, PropVal> props;
	TrackedDevicePose_t pose{};
	double pose_time = 0;
};

static std::vector<Device> g_dev;  // 0 = headset, 1 = left, 2 = right, then the driver's
static bool g_props_dirty = true;

static PropertyContainerHandle_t container_of(uint32_t i) { return (PropertyContainerHandle_t)i + 1; }
static Device *device_of(PropertyContainerHandle_t c) {
	if (c == 0 || c > g_dev.size()) return nullptr;
	return &g_dev[c - 1];
}

static void set_prop(Device &d, ETrackedDeviceProperty p, PropertyTypeTag_t tag, const void *v, size_t n) {
	PropVal pv;
	pv.tag = tag;
	pv.bytes.assign((const char *)v, n);
	d.props[p] = pv;
	g_props_dirty = true;
}
static void set_str(Device &d, ETrackedDeviceProperty p, const std::string &s) {
	set_prop(d, p, k_unStringPropertyTag, s.c_str(), s.size() + 1);
}
template <class T> static void set_val(Device &d, ETrackedDeviceProperty p, PropertyTypeTag_t tag, T v) {
	set_prop(d, p, tag, &v, sizeof v);
}

static std::string get_str(const Device &d, ETrackedDeviceProperty p) {
	auto it = d.props.find(p);
	if (it == d.props.end() || it->second.tag != k_unStringPropertyTag) return "";
	return std::string(it->second.bytes.c_str());
}

static void quat_to_mat(const double q[4] /*w x y z*/, const double t[3], HmdMatrix34_t &m) {
	double w = q[0], x = q[1], y = q[2], z = q[3];
	double n = std::sqrt(w * w + x * x + y * y + z * z);
	if (n < 1e-9) { w = 1; x = y = z = 0; } else { w /= n; x /= n; y /= n; z /= n; }
	m.m[0][0] = 1 - 2 * (y * y + z * z); m.m[0][1] = 2 * (x * y - z * w);     m.m[0][2] = 2 * (x * z + y * w);
	m.m[1][0] = 2 * (x * y + z * w);     m.m[1][1] = 1 - 2 * (x * x + z * z); m.m[1][2] = 2 * (y * z - x * w);
	m.m[2][0] = 2 * (x * z - y * w);     m.m[2][1] = 2 * (y * z + x * w);     m.m[2][2] = 1 - 2 * (x * x + y * y);
	m.m[0][3] = t[0]; m.m[1][3] = t[1]; m.m[2][3] = t[2];
}

static void qmul(const double a[4], const double b[4], double o[4]) {  // w x y z
	double r[4] = {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
	               a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
	               a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
	               a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
	memcpy(o, r, sizeof r);
}
static void qrot(const double q[4], const double v[3], double o[3]) {
	double p[4] = {0, v[0], v[1], v[2]}, qc[4] = {q[0], -q[1], -q[2], -q[3]}, t[4];
	qmul(q, p, t);
	qmul(t, qc, t);
	o[0] = t[1]; o[1] = t[2]; o[2] = t[3];
}

// DriverPose_t (driver space + offsets) -> device-to-world pose, as SteamVR composes it.
static TrackedDevicePose_t to_world(const DriverPose_t &p) {
	double qw[4] = {p.qWorldFromDriverRotation.w, p.qWorldFromDriverRotation.x, p.qWorldFromDriverRotation.y, p.qWorldFromDriverRotation.z};
	double qr[4] = {p.qRotation.w, p.qRotation.x, p.qRotation.y, p.qRotation.z};
	double qh[4] = {p.qDriverFromHeadRotation.w, p.qDriverFromHeadRotation.x, p.qDriverFromHeadRotation.y, p.qDriverFromHeadRotation.z};
	if (qw[0] == 0 && qw[1] == 0 && qw[2] == 0 && qw[3] == 0) qw[0] = 1;
	if (qh[0] == 0 && qh[1] == 0 && qh[2] == 0 && qh[3] == 0) qh[0] = 1;
	double th[3], a[3], pos[3], rot[4];
	qrot(qr, p.vecDriverFromHeadTranslation, th);
	for (int i = 0; i < 3; i++) a[i] = p.vecPosition[i] + th[i];
	qrot(qw, a, pos);
	for (int i = 0; i < 3; i++) pos[i] += p.vecWorldFromDriverTranslation[i];
	qmul(qw, qr, rot);
	qmul(rot, qh, rot);
	TrackedDevicePose_t out{};
	quat_to_mat(rot, pos, out.mDeviceToAbsoluteTracking);
	double v[3], av[3];
	qrot(qw, p.vecVelocity, v);
	qrot(qw, p.vecAngularVelocity, av);
	for (int i = 0; i < 3; i++) { out.vVelocity.v[i] = (float)v[i]; out.vAngularVelocity.v[i] = (float)av[i]; }
	out.eTrackingResult = p.result;
	out.bPoseIsValid = p.poseIsValid;
	out.bDeviceIsConnected = p.deviceIsConnected;
	return out;
}

// ---- input from the bridge (WiVRn poses) ---------------------------------------------------
struct InPose { double p[3]{}, q[4]{0, 0, 0, 1}; bool valid = false; };  // q = x y z w
static InPose g_in[3];
static double g_in_time = 0;

static void udp_thread(int sock) {
	char buf[1024];
	while (!g_stop) {
		ssize_t n = recv(sock, buf, sizeof buf - 1, 0);
		if (n <= 0) continue;
		buf[n] = 0;
		InPose h, l, r;
		int lv = 0, rv = 0;
		int got = sscanf(buf,
		                 "H %lf %lf %lf %lf %lf %lf %lf L %d %lf %lf %lf %lf %lf %lf %lf R %d %lf %lf %lf %lf %lf %lf %lf",
		                 &h.p[0], &h.p[1], &h.p[2], &h.q[0], &h.q[1], &h.q[2], &h.q[3],
		                 &lv, &l.p[0], &l.p[1], &l.p[2], &l.q[0], &l.q[1], &l.q[2], &l.q[3],
		                 &rv, &r.p[0], &r.p[1], &r.p[2], &r.q[0], &r.q[1], &r.q[2], &r.q[3]);
		if (got != 23) continue;
		h.valid = true;
		l.valid = lv != 0;
		r.valid = rv != 0;
		std::lock_guard<std::mutex> g(g_mtx);
		g_in[0] = h; g_in[1] = l; g_in[2] = r;
		g_in_time = now_s();
	}
}

static void update_own_poses() {  // with g_mtx held
	bool fresh = now_s() - g_in_time < 0.5;
	for (int i = 0; i < 3; i++) {
		TrackedDevicePose_t &p = g_dev[i].pose;
		const InPose &in = g_in[i];
		double q[4] = {in.q[3], in.q[0], in.q[1], in.q[2]};
		quat_to_mat(q, in.p, p.mDeviceToAbsoluteTracking);
		p.bPoseIsValid = fresh && in.valid;
		p.bDeviceIsConnected = true;
		p.eTrackingResult = p.bPoseIsValid ? TrackingResult_Running_OK : TrackingResult_Running_OutOfRange;
		g_dev[i].pose_time = g_in_time;
	}
}

// ---- settings (kept in a small file of ours, not SteamVR's) --------------------------------
struct Settings : public Stub_IVRSettings {
	std::map<std::string, std::string> kv;  // "section/key" -> value text
	void load() {
		std::ifstream f(g_settings_file);
		std::string line;
		while (std::getline(f, line)) {
			auto tab = line.find('\t');
			if (tab != std::string::npos) kv[line.substr(0, tab)] = line.substr(tab + 1);
		}
	}
	void save() {
		std::ofstream f(g_settings_file + ".tmp");
		for (auto &e : kv) f << e.first << '\t' << e.second << '\n';
		f.close();
		rename((g_settings_file + ".tmp").c_str(), g_settings_file.c_str());
	}
	static std::string k(const char *s, const char *key) { return std::string(s ? s : "") + "/" + (key ? key : ""); }
	bool find(const char *s, const char *key, std::string &v, EVRSettingsError *e) {
		std::lock_guard<std::mutex> g(g_mtx);
		auto it = kv.find(k(s, key));
		if (it == kv.end()) { if (e) *e = VRSettingsError_UnsetSettingHasNoDefault; return false; }
		v = it->second;
		if (e) *e = VRSettingsError_None;
		return true;
	}
	void put(const char *s, const char *key, const std::string &v, EVRSettingsError *e) {
		std::lock_guard<std::mutex> g(g_mtx);
		kv[k(s, key)] = v;
		save();
		if (e) *e = VRSettingsError_None;
	}
	const char *GetSettingsErrorNameFromEnum(EVRSettingsError e) override { return e ? "VRSettingsError" : "None"; }
	void SetBool(const char *s, const char *key, bool v, EVRSettingsError *e) override { put(s, key, v ? "1" : "0", e); }
	void SetInt32(const char *s, const char *key, int32_t v, EVRSettingsError *e) override { put(s, key, std::to_string(v), e); }
	void SetFloat(const char *s, const char *key, float v, EVRSettingsError *e) override {
		char b[64];
		snprintf(b, sizeof b, "%.9g", v);
		put(s, key, b, e);
	}
	void SetString(const char *s, const char *key, const char *v, EVRSettingsError *e) override { put(s, key, v ? v : "", e); }
	bool GetBool(const char *s, const char *key, EVRSettingsError *e) override {
		std::string v;
		return find(s, key, v, e) && (v == "1" || v == "true");
	}
	int32_t GetInt32(const char *s, const char *key, EVRSettingsError *e) override {
		std::string v;
		return find(s, key, v, e) ? atoi(v.c_str()) : 0;
	}
	float GetFloat(const char *s, const char *key, EVRSettingsError *e) override {
		std::string v;
		return find(s, key, v, e) ? (float)atof(v.c_str()) : 0.f;
	}
	void GetString(const char *s, const char *key, char *out, uint32_t n, EVRSettingsError *e) override {
		std::string v;
		find(s, key, v, e);
		if (out && n) { strncpy(out, v.c_str(), n - 1); out[n - 1] = 0; }
	}
	void RemoveSection(const char *s, EVRSettingsError *e) override {
		std::lock_guard<std::mutex> g(g_mtx);
		std::string p = std::string(s ? s : "") + "/";
		for (auto it = kv.begin(); it != kv.end();) it = it->first.compare(0, p.size(), p) == 0 ? kv.erase(it) : std::next(it);
		save();
		if (e) *e = VRSettingsError_None;
	}
	void RemoveKeyInSection(const char *s, const char *key, EVRSettingsError *e) override {
		std::lock_guard<std::mutex> g(g_mtx);
		kv.erase(k(s, key));
		save();
		if (e) *e = VRSettingsError_None;
	}
} g_settings;

// ---- properties ----------------------------------------------------------------------------
struct Properties : public Stub_IVRProperties {
	ETrackedPropertyError ReadPropertyBatch(PropertyContainerHandle_t c, PropertyRead_t *batch, uint32_t n) override {
		std::lock_guard<std::mutex> g(g_mtx);
		Device *d = device_of(c);
		if (!d) return TrackedProp_InvalidContainer;
		for (uint32_t i = 0; i < n; i++) {
			PropertyRead_t &r = batch[i];
			auto it = d->props.find(r.prop);
			if (it == d->props.end()) { r.eError = TrackedProp_UnknownProperty; r.unTag = 0; r.unRequiredBufferSize = 0; continue; }
			if (it->second.err != TrackedProp_Success) { r.eError = it->second.err; continue; }
			r.unTag = it->second.tag;
			r.unRequiredBufferSize = (uint32_t)it->second.bytes.size();
			if (r.unBufferSize < r.unRequiredBufferSize || !r.pvBuffer) { r.eError = TrackedProp_BufferTooSmall; continue; }
			memcpy(r.pvBuffer, it->second.bytes.data(), it->second.bytes.size());
			r.eError = TrackedProp_Success;
		}
		return TrackedProp_Success;
	}
	ETrackedPropertyError WritePropertyBatch(PropertyContainerHandle_t c, PropertyWrite_t *batch, uint32_t n) override {
		std::lock_guard<std::mutex> g(g_mtx);
		Device *d = device_of(c);
		if (!d) return TrackedProp_InvalidContainer;
		for (uint32_t i = 0; i < n; i++) {
			PropertyWrite_t &w = batch[i];
			if (w.writeType == PropertyWrite_Erase) {
				d->props.erase(w.prop);
			} else if (w.writeType == PropertyWrite_SetError) {
				PropVal pv;
				pv.err = w.eSetError;
				d->props[w.prop] = pv;
			} else {
				set_prop(*d, w.prop, w.unTag, w.pvBuffer, w.pvBuffer ? w.unBufferSize : 0);
			}
			w.eError = TrackedProp_Success;
		}
		g_props_dirty = true;
		return TrackedProp_Success;
	}
	const char *GetPropErrorNameFromEnum(ETrackedPropertyError e) override { return e ? "TrackedProp_Error" : "TrackedProp_Success"; }
	PropertyContainerHandle_t TrackedDeviceToPropertyContainer(TrackedDeviceIndex_t i) override {
		std::lock_guard<std::mutex> g(g_mtx);
		return i < g_dev.size() ? container_of(i) : k_ulInvalidPropertyContainer;
	}
} g_props;

// ---- the rest of the driver context --------------------------------------------------------
struct DriverLog : public Stub_IVRDriverLog {
	void Log(const char *msg) override {
		std::string m = msg ? msg : "";
		while (!m.empty() && (m.back() == '\n' || m.back() == '\r')) m.pop_back();
		// the driver polls its helper twice a second; keep the log readable
		if (m.find("DM_Refresh") != std::string::npos) return;
		fprintf(stderr, "[standable] %s\n", m.c_str());
	}
} g_log;

struct DriverManager : public Stub_IVRDriverManager {
	uint32_t GetDriverCount() const override { return 1; }
	uint32_t GetDriverName(DriverId_t id, char *out, uint32_t n) override {
		const char *name = id == 0 ? "standable" : "";
		uint32_t need = (uint32_t)strlen(name) + 1;
		if (out && n) { strncpy(out, name, n - 1); out[n - 1] = 0; }
		return need;
	}
	DriverHandle_t GetDriverHandle(const char *name) override { return name && !strcmp(name, "standable") ? 1 : 0; }
	bool IsEnabled(DriverId_t id) const override { return id == 0; }
} g_drvmgr;

static std::string resolve(const char *name, const char *dir) {
	std::string n = name ? name : "";
	if (n.rfind("{standable}", 0) == 0) n = g_root + "/resources" + n.substr(11);
	else if (!n.empty() && n[0] != '/') n = g_root + "/resources/" + (dir && *dir ? std::string(dir) + "/" : "") + n;
	return n;
}

struct Resources : public Stub_IVRResources {
	uint32_t LoadSharedResource(const char *name, char *buf, uint32_t n) override {
		std::ifstream f(resolve(name, ""), std::ios::binary);
		if (!f) return 0;
		std::stringstream ss;
		ss << f.rdbuf();
		std::string s = ss.str();
		if (buf && n) { uint32_t c = std::min<uint32_t>(n - 1, (uint32_t)s.size()); memcpy(buf, s.data(), c); buf[c] = 0; }
		return (uint32_t)s.size() + 1;
	}
	uint32_t GetResourceFullPath(const char *name, const char *dir, char *out, uint32_t n) override {
		std::string p = resolve(name, dir);
		if (out && n) { strncpy(out, p.c_str(), n - 1); out[n - 1] = 0; }
		return (uint32_t)p.size() + 1;
	}
} g_res;

struct DriverInput : public Stub_IVRDriverInput {
	uint64_t next = 1;
	EVRInputError give(VRInputComponentHandle_t *h) { if (h) *h = next++; return VRInputError_None; }
	EVRInputError CreateBooleanComponent(PropertyContainerHandle_t, const char *, VRInputComponentHandle_t *h) override { return give(h); }
	EVRInputError UpdateBooleanComponent(VRInputComponentHandle_t, bool, double) override { return VRInputError_None; }
	EVRInputError CreateScalarComponent(PropertyContainerHandle_t, const char *, VRInputComponentHandle_t *h, EVRScalarType, EVRScalarUnits) override { return give(h); }
	EVRInputError UpdateScalarComponent(VRInputComponentHandle_t, float, double) override { return VRInputError_None; }
	EVRInputError CreateHapticComponent(PropertyContainerHandle_t, const char *, VRInputComponentHandle_t *h) override { return give(h); }
	EVRInputError CreateSkeletonComponent(PropertyContainerHandle_t, const char *, const char *, const char *, EVRSkeletalTrackingLevel, const VRBoneTransform_t *, uint32_t, VRInputComponentHandle_t *h) override { return give(h); }
	EVRInputError UpdateSkeletonComponent(VRInputComponentHandle_t, EVRSkeletalMotionRange, const VRBoneTransform_t *, uint32_t) override { return VRInputError_None; }
	EVRInputError CreatePoseComponent(PropertyContainerHandle_t, const char *, VRInputComponentHandle_t *h) override { return give(h); }
	EVRInputError UpdatePoseComponent(VRInputComponentHandle_t, const HmdMatrix34_t *, double) override { return VRInputError_None; }
	EVRInputError CreateEyeTrackingComponent(PropertyContainerHandle_t, const char *, VRInputComponentHandle_t *h) override { return give(h); }
	EVRInputError UpdateEyeTrackingComponent(VRInputComponentHandle_t, const VREyeTrackingData_t *, double) override { return VRInputError_None; }
} g_input;

Stub_IVRIOBuffer g_iobuf;
Stub_IVRDriverSpatialAnchors g_anchors;
Stub_IVRWatchdogHost g_watchdog;

static std::vector<uint32_t> g_pending_activate;
static bool g_exiting = false;

struct ServerDriverHost : public Stub_IVRServerDriverHost {
	bool TrackedDeviceAdded(const char *serial, ETrackedDeviceClass cls, ITrackedDeviceServerDriver *drv) override {
		std::lock_guard<std::mutex> g(g_mtx);
		if (!drv || g_dev.size() >= LW_MAX_DEV) return false;
		for (auto &d : g_dev)
			if (d.serial == (serial ? serial : "")) return false;
		Device d;
		d.serial = serial ? serial : "";
		d.cls = cls;
		d.drv = drv;
		g_dev.push_back(d);
		uint32_t idx = (uint32_t)g_dev.size() - 1;
		set_str(g_dev[idx], Prop_SerialNumber_String, d.serial);
		set_val<int32_t>(g_dev[idx], Prop_DeviceClass_Int32, k_unInt32PropertyTag, (int32_t)cls);
		set_val<uint64_t>(g_dev[idx], Prop_CurrentUniverseId_Uint64, k_unUint64PropertyTag, kUniverse);
		g_pending_activate.push_back(idx);  // SteamVR activates after this call returns
		logf("device added: %s (class %d) as #%u", d.serial.c_str(), (int)cls, idx);
		return true;
	}
	void TrackedDevicePoseUpdated(uint32_t i, const DriverPose_t &p, uint32_t) override {
		std::lock_guard<std::mutex> g(g_mtx);
		if (i < 3 || i >= g_dev.size()) return;
		g_dev[i].pose = to_world(p);
		g_dev[i].pose_time = now_s();
	}
	void VsyncEvent(double) override {}
	void VendorSpecificEvent(uint32_t, EVREventType, const VREvent_Data_t &, double) override {}
	bool IsExiting() override { return g_exiting; }
	bool PollNextEvent(VREvent_t *, uint32_t) override { return false; }
	void GetRawTrackedDevicePoses(float, TrackedDevicePose_t *out, uint32_t n) override {
		std::lock_guard<std::mutex> g(g_mtx);
		for (uint32_t i = 0; i < n; i++) {
			if (i < g_dev.size()) out[i] = g_dev[i].pose;
			else out[i] = TrackedDevicePose_t{};
		}
	}
	void RequestRestart(const char *why, const char *, const char *, const char *) override {
		logf("driver asked for a restart: %s", why ? why : "");
	}
	uint32_t GetFrameTimings(Compositor_FrameTiming *, uint32_t) override { return 0; }
	void SetDisplayEyeToHead(uint32_t, const HmdMatrix34_t &, const HmdMatrix34_t &) override {}
	void SetDisplayProjectionRaw(uint32_t, const HmdRect2_t &, const HmdRect2_t &) override {}
	void SetRecommendedRenderTargetSize(uint32_t, uint32_t, uint32_t) override {}
} g_host;

struct DriverContext : public Stub_IVRDriverContext {
	std::set<std::string> warned;
	void *GetGenericInterface(const char *name, EVRInitError *err) override {
		std::string n = name ? name : "";
		void *r = nullptr;
		auto is = [&](const char *prefix) { return n.rfind(prefix, 0) == 0; };
		if (n == "IVRServerDriverHost_006") r = (IVRServerDriverHost *)&g_host;
		else if (n == "IVRProperties_001") r = (IVRProperties *)&g_props;
		else if (n == "IVRSettings_003") r = (IVRSettings *)&g_settings;
		else if (n == "IVRDriverLog_001") r = (IVRDriverLog *)&g_log;
		else if (n == "IVRDriverManager_001") r = (IVRDriverManager *)&g_drvmgr;
		else if (n == "IVRResources_001") r = (IVRResources *)&g_res;
		else if (n == "IVRDriverInput_004" || n == "IVRDriverInput_003") r = (IVRDriverInput *)&g_input;  // 003 is a prefix of 004
		else if (n == "IVRIOBuffer_002") r = (IVRIOBuffer *)&g_iobuf;
		else if (n == "IVRDriverSpatialAnchors_001") r = (IVRDriverSpatialAnchors *)&g_anchors;
		else if (n == "IVRWatchdogHost_002") r = (IVRWatchdogHost *)&g_watchdog;
		(void)is;
		if (!r && warned.insert(n).second) logf("driver asked for %s, which this host doesn't provide", n.c_str());
		if (err) *err = r ? VRInitError_None : VRInitError_Init_InterfaceNotFound;
		return r;
	}
	DriverHandle_t GetDriverHandle() override { return 1; }
} g_ctx;

// ---- output --------------------------------------------------------------------------------
static void mat_quat(const HmdMatrix34_t &m, double q[4]) {  // -> x y z w
	double tr = m.m[0][0] + m.m[1][1] + m.m[2][2];
	if (tr > 0) {
		double s = std::sqrt(tr + 1.0) * 2;
		q[3] = 0.25 * s; q[0] = (m.m[2][1] - m.m[1][2]) / s; q[1] = (m.m[0][2] - m.m[2][0]) / s; q[2] = (m.m[1][0] - m.m[0][1]) / s;
	} else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
		double s = std::sqrt(1.0 + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2;
		q[3] = (m.m[2][1] - m.m[1][2]) / s; q[0] = 0.25 * s; q[1] = (m.m[0][1] + m.m[1][0]) / s; q[2] = (m.m[0][2] + m.m[2][0]) / s;
	} else if (m.m[1][1] > m.m[2][2]) {
		double s = std::sqrt(1.0 + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2;
		q[3] = (m.m[0][2] - m.m[2][0]) / s; q[0] = (m.m[0][1] + m.m[1][0]) / s; q[1] = 0.25 * s; q[2] = (m.m[1][2] + m.m[2][1]) / s;
	} else {
		double s = std::sqrt(1.0 + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2;
		q[3] = (m.m[1][0] - m.m[0][1]) / s; q[0] = (m.m[0][2] + m.m[2][0]) / s; q[1] = (m.m[1][2] + m.m[2][1]) / s; q[2] = 0.25 * s;
	}
}

static void json_str(std::string &o, const std::string &s) {
	o += '"';
	for (char c : s) {
		if (c == '"' || c == '\\') o += '\\';
		if ((unsigned char)c >= 0x20) o += c;
	}
	o += '"';
}

static void write_outputs(LwShm *shm, bool all) {  // with g_mtx held
	std::string o;
	char b[256];
	snprintf(b, sizeof b, "{\"t\":%.4f,\"trackers\":{", now_s());
	o += b;
	bool first = true;
	for (size_t i = 0; i < g_dev.size(); i++) {
		const Device &d = g_dev[i];
		if (!all && d.cls != TrackedDeviceClass_GenericTracker) continue;
		if (!first) o += ',';
		first = false;
		json_str(o, d.serial);
		snprintf(b, sizeof b, ":{\"class\":%d,\"model\":", (int)d.cls);
		o += b;
		json_str(o, get_str(d, Prop_ModelNumber_String));
		o += ",\"driver\":";
		json_str(o, get_str(d, Prop_TrackingSystemName_String));
		o += ",\"role\":";
		json_str(o, get_str(d, Prop_ControllerType_String));
		o += ",\"pose\":";
		if (d.pose.bPoseIsValid) {
			double q[4];
			mat_quat(d.pose.mDeviceToAbsoluteTracking, q);
			const auto &m = d.pose.mDeviceToAbsoluteTracking.m;
			snprintf(b, sizeof b, "[%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f]", m[0][3], m[1][3], m[2][3], q[0], q[1], q[2], q[3]);
			o += b;
		} else {
			o += "null";
		}
		o += '}';
	}
	o += "}}\n";
	fputs(o.c_str(), stdout);
	fflush(stdout);

	if (!shm) return;
	__atomic_add_fetch(&shm->seq, 1, __ATOMIC_SEQ_CST);  // odd: writing
	shm->ndev = (uint32_t)g_dev.size();
	for (size_t i = 0; i < g_dev.size() && i < LW_MAX_DEV; i++) {
		const Device &d = g_dev[i];
		LwDevice &s = shm->dev[i];
		s.cls = d.cls;
		s.connected = 1;
		s.pose_valid = d.pose.bPoseIsValid;
		memcpy(s.m, d.pose.mDeviceToAbsoluteTracking.m, sizeof s.m);
		for (int k = 0; k < 3; k++) { s.vel[k] = d.pose.vVelocity.v[k]; s.angvel[k] = d.pose.vAngularVelocity.v[k]; }
		if (g_props_dirty) {
			uint32_t n = 0;
			for (auto &e : d.props) {
				if (n >= LW_MAX_PROP || e.second.err != TrackedProp_Success || e.second.bytes.size() > LW_PROP_DATA) continue;
				LwProp &p = s.props[n++];
				p.id = e.first;
				p.tag = e.second.tag;
				p.size = (uint32_t)e.second.bytes.size();
				memcpy(p.data, e.second.bytes.data(), p.size);
			}
			s.nprops = n;
		}
	}
	for (size_t i = g_dev.size(); i < LW_MAX_DEV; i++) shm->dev[i].cls = 0;
	if (g_props_dirty) { shm->props_gen++; g_props_dirty = false; }
	shm->host_time = now_s();
	shm->host_pid = getpid();
	__atomic_add_fetch(&shm->seq, 1, __ATOMIC_SEQ_CST);  // even: done
}

// ---- main ----------------------------------------------------------------------------------
static void add_own_devices() {
	const char *serials[3] = {"legwork_hmd", "legwork_left", "legwork_right"};
	for (int i = 0; i < 3; i++) {
		Device d;
		d.serial = serials[i];
		d.cls = i == 0 ? TrackedDeviceClass_HMD : TrackedDeviceClass_Controller;
		g_dev.push_back(d);
		Device &D = g_dev.back();
		set_str(D, Prop_SerialNumber_String, d.serial);
		set_str(D, Prop_TrackingSystemName_String, "legwork");
		set_str(D, Prop_ManufacturerName_String, "Legwork");
		set_str(D, Prop_ModelNumber_String, i == 0 ? "Legwork HMD" : i == 1 ? "Legwork Left" : "Legwork Right");
		set_str(D, Prop_RenderModelName_String, i == 0 ? "generic_hmd" : "vr_controller_vive_1_5");
		set_val<int32_t>(D, Prop_DeviceClass_Int32, k_unInt32PropertyTag, (int32_t)d.cls);
		set_val<uint64_t>(D, Prop_CurrentUniverseId_Uint64, k_unUint64PropertyTag, kUniverse);
		set_val<bool>(D, Prop_DeviceProvidesBatteryStatus_Bool, k_unBoolPropertyTag, false);
		if (i == 0) {
			set_val<float>(D, Prop_DisplayFrequency_Float, k_unFloatPropertyTag, 90.f);
			set_val<float>(D, Prop_UserIpdMeters_Float, k_unFloatPropertyTag, 0.063f);
			set_val<float>(D, Prop_UserHeadToEyeDepthMeters_Float, k_unFloatPropertyTag, 0.f);
			set_val<float>(D, Prop_SecondsFromVsyncToPhotons_Float, k_unFloatPropertyTag, 0.011f);
		} else {
			set_val<int32_t>(D, Prop_ControllerRoleHint_Int32, k_unInt32PropertyTag,
			                 i == 1 ? TrackedControllerRole_LeftHand : TrackedControllerRole_RightHand);
			set_str(D, Prop_ControllerType_String, "legwork_controller");
		}
	}
}

int main(int argc, char **argv) {
	if (argc < 2) {
		fprintf(stderr, "usage: %s <standable install dir> [hz] [--all]\n", argv[0]);
		return 2;
	}
	prctl(PR_SET_PDEATHSIG, SIGTERM);  // go away with the bridge
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGHUP, on_signal);
	signal(SIGPIPE, SIG_IGN);
	g_root = argv[1];
	int hz = argc > 2 ? atoi(argv[2]) : 90;
	if (hz < 1 || hz > 500) hz = 90;
	bool all = argc > 3 && !strcmp(argv[3], "--all");
	const char *home = getenv("HOME");
	std::string cfg = std::string(getenv("XDG_CONFIG_HOME") ? getenv("XDG_CONFIG_HOME") : (std::string(home ? home : "/tmp") + "/.config")) + "/legwork";
	std::string mk = "mkdir -p '" + cfg + "'";
	if (system(mk.c_str()) != 0) {}
	g_settings_file = cfg + "/standable-host-settings.txt";
	g_settings.load();

	add_own_devices();
	LwShm *shm = lw_shm_map(true);
	if (!shm) logf("cannot create %s; Standable's window won't see the headset", LW_SHM_PATH);
	else {
		shm->magic = LW_MAGIC;
		shm->version = LW_VERSION;
	}

	int sock = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
	sockaddr_in a{};
	a.sin_family = AF_INET;
	a.sin_port = htons(47290);
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (sock < 0 || bind(sock, (sockaddr *)&a, sizeof a) != 0) {
		logf("cannot listen on UDP 127.0.0.1:47290 (is SteamVR with the legworkbridge driver still running?)");
		return 3;
	}
	timeval tv{0, 200000};
	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	std::thread rx(udp_thread, sock);

	std::string so = g_root + "/bin/linux64/driver_standable.so";
	void *lib = dlopen(so.c_str(), RTLD_NOW | RTLD_LOCAL);
	if (!lib) {
		logf("cannot load %s: %s", so.c_str(), dlerror());
		g_stop = 1;
		rx.join();
		return 4;
	}
	using Factory = void *(*)(const char *, int *);
	auto factory = (Factory)dlsym(lib, "HmdDriverFactory");
	int ret = 0;
	auto *provider = factory ? (IServerTrackedDeviceProvider *)factory(IServerTrackedDeviceProvider_Version, &ret) : nullptr;
	if (!provider) {
		logf("driver_standable.so has no device provider (error %d)", ret);
		g_stop = 1;
		rx.join();
		return 4;
	}
	EVRInitError ierr = provider->Init(&g_ctx);
	if (ierr != VRInitError_None) {
		logf("Standable's driver failed to start (error %d)", (int)ierr);
		g_stop = 1;
		rx.join();
		return 5;
	}
	logf("Standable's driver is running (no SteamVR)");

	auto period = std::chrono::microseconds(1000000 / hz);
	auto next = std::chrono::steady_clock::now();
	while (!g_stop) {
		std::vector<uint32_t> act;
		{
			std::lock_guard<std::mutex> g(g_mtx);
			act.swap(g_pending_activate);
			update_own_poses();
		}
		for (uint32_t idx : act) {
			ITrackedDeviceServerDriver *drv;
			{
				std::lock_guard<std::mutex> g(g_mtx);
				drv = g_dev[idx].drv;
			}
			EVRInitError e = drv->Activate(idx);
			std::lock_guard<std::mutex> g(g_mtx);
			g_dev[idx].activated = e == VRInitError_None;
			if (e != VRInitError_None) logf("device #%u failed to activate (%d)", idx, (int)e);
		}
		provider->RunFrame();
		{
			std::lock_guard<std::mutex> g(g_mtx);
			write_outputs(shm, all);
		}
		next += period;
		auto t = std::chrono::steady_clock::now();
		if (next < t) next = t;
		std::this_thread::sleep_until(next);
	}
	logf("stopping");
	g_exiting = true;
	// The driver talks to its Wine helper while shutting down; if the helper is already gone
	// that can hang or throw. Give it a few seconds, then leave regardless.
	std::set_terminate([] { _exit(0); });
	std::thread([] {
		std::this_thread::sleep_for(std::chrono::seconds(5));
		_exit(0);
	}).detach();
	for (auto &d : g_dev)
		if (d.drv && d.activated) d.drv->Deactivate();
	provider->Cleanup();
	g_stop = 1;
	rx.join();
	_exit(0);
}
