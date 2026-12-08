// legwork-xr: reads head and device poses from the running OpenXR runtime
// (WiVRn/Monado) through a headless session, so it runs alongside VRChat
// without rendering anything. Prints one JSON line per sample on stdout:
//   {"t":<sec>,"head":[px,py,pz,qx,qy,qz,qw]|null,
//    "devs":{"<serial>":{"name":"..","pose":[..]|null},...},
//    "stage":[px,py,pz,qx,qy,qz,qw]}   (only when libmonado is available)
// Coordinates are OpenXR stage space: meters, +Y up, -Z forward. "stage" is the
// playspace offset (where a playspace mover like WayVR has put the stage, in the
// runtime's fixed tracking space), read with libmonado if LEGWORK_LIBMONADO names it.
#define _POSIX_C_SOURCE 200809L
#define XR_USE_TIMESPEC
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <dlfcn.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

// ---- XR_MNDX_xdev_space (Monado vendor extension, not in Khronos headers) ----
#define XR_MNDX_XDEV_SPACE_EXTENSION_NAME "XR_MNDX_xdev_space"
XR_DEFINE_HANDLE(XrXDevListMNDX)
typedef uint64_t XrXDevIdMNDX;
#define XR_TYPE_SYSTEM_XDEV_SPACE_PROPERTIES_MNDX ((XrStructureType)1000444001U)
#define XR_TYPE_CREATE_XDEV_LIST_INFO_MNDX ((XrStructureType)1000444002U)
#define XR_TYPE_GET_XDEV_INFO_MNDX ((XrStructureType)1000444003U)
#define XR_TYPE_XDEV_PROPERTIES_MNDX ((XrStructureType)1000444004U)
#define XR_TYPE_CREATE_XDEV_SPACE_INFO_MNDX ((XrStructureType)1000444005U)
typedef struct { XrStructureType type; const void *next; } XrCreateXDevListInfoMNDX;
typedef struct { XrStructureType type; const void *next; XrXDevIdMNDX id; } XrGetXDevInfoMNDX;
typedef struct {
	XrStructureType type; void *next;
	char name[256]; char serial[256]; XrBool32 canCreateSpace;
} XrXDevPropertiesMNDX;
typedef struct {
	XrStructureType type; const void *next;
	XrXDevListMNDX xdevList; XrXDevIdMNDX id; XrPosef offset;
} XrCreateXDevSpaceInfoMNDX;
typedef XrResult(XRAPI_PTR *PFN_xrCreateXDevListMNDX)(XrSession, const XrCreateXDevListInfoMNDX *, XrXDevListMNDX *);
typedef XrResult(XRAPI_PTR *PFN_xrGetXDevListGenerationNumberMNDX)(XrXDevListMNDX, uint64_t *);
typedef XrResult(XRAPI_PTR *PFN_xrEnumerateXDevsMNDX)(XrXDevListMNDX, uint32_t, uint32_t *, XrXDevIdMNDX *);
typedef XrResult(XRAPI_PTR *PFN_xrGetXDevPropertiesMNDX)(XrXDevListMNDX, const XrGetXDevInfoMNDX *, XrXDevPropertiesMNDX *);
typedef XrResult(XRAPI_PTR *PFN_xrDestroyXDevListMNDX)(XrXDevListMNDX);
typedef XrResult(XRAPI_PTR *PFN_xrCreateXDevSpaceMNDX)(XrSession, const XrCreateXDevSpaceInfoMNDX *, XrSpace *);

#define MAX_DEVS 32
static volatile sig_atomic_t running = 1;
static void on_signal(int s) { (void)s; running = 0; }

#define CHECK(call)                                                              \
	do {                                                                         \
		XrResult r_ = (call);                                                    \
		if (XR_FAILED(r_)) {                                                     \
			fprintf(stderr, "legwork-xr: %s failed: %d\n", #call, (int)r_);      \
			return 2;                                                            \
		}                                                                        \
	} while (0)

static XrInstance inst;
static PFN_xrConvertTimespecTimeToTimeKHR to_xr_time;

static XrTime now_xr(void) {
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	XrTime t = 0;
	to_xr_time(inst, &ts, &t);
	return t;
}

static void json_str(const char *s) {
	putchar('"');
	for (; *s; s++) {
		if (*s == '"' || *s == '\\') putchar('\\');
		if ((unsigned char)*s >= 0x20) putchar(*s);
	}
	putchar('"');
}

static void print_pose(XrSpace space, XrSpace base, XrTime t) {
	XrSpaceLocation loc = {XR_TYPE_SPACE_LOCATION};
	const XrSpaceLocationFlags need = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
	if (XR_FAILED(xrLocateSpace(space, base, t, &loc)) || (loc.locationFlags & need) != need) {
		fputs("null", stdout);
		return;
	}
	XrPosef p = loc.pose;
	printf("[%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f]", p.position.x, p.position.y, p.position.z,
	       p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
}

/* ---- optional libmonado: playspace (stage) offset ---- */
typedef struct { float qx, qy, qz, qw, px, py, pz; } mnd_pose_t;  /* orientation, then position */
static void *mnd_lib, *mnd_root;
static int (*mnd_create)(void **);
static int (*mnd_destroy)(void **);
static int (*mnd_get_offset)(void *, int, mnd_pose_t *);
static double mnd_next_try;
#define MND_STAGE 3

static void print_stage(double now) {
	if (!mnd_lib) {
		const char *path = getenv("LEGWORK_LIBMONADO");
		if (!path || !*path || now < mnd_next_try) return;
		mnd_next_try = now + 1e9;  /* only try loading once */
		mnd_lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
		if (!mnd_lib) { fprintf(stderr, "legwork-xr: no libmonado (%s)\n", dlerror()); return; }
		mnd_create = (int (*)(void **))dlsym(mnd_lib, "mnd_root_create");
		mnd_destroy = (int (*)(void **))dlsym(mnd_lib, "mnd_root_destroy");
		mnd_get_offset = (int (*)(void *, int, mnd_pose_t *))dlsym(mnd_lib, "mnd_root_get_reference_space_offset");
		if (!mnd_create || !mnd_destroy || !mnd_get_offset) {
			fprintf(stderr, "legwork-xr: libmonado is missing functions\n");
			dlclose(mnd_lib); mnd_lib = NULL; return;
		}
		mnd_next_try = 0;
	}
	if (!mnd_root) {
		if (now < mnd_next_try) return;
		if (mnd_create(&mnd_root) != 0) { mnd_root = NULL; mnd_next_try = now + 3; return; }
		fprintf(stderr, "legwork-xr: reading playspace offset from libmonado\n");
	}
	mnd_pose_t p;
	if (mnd_get_offset(mnd_root, MND_STAGE, &p) != 0) {
		mnd_destroy(&mnd_root); mnd_root = NULL; mnd_next_try = now + 3; return;
	}
	printf(",\"stage\":[%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f]", p.px, p.py, p.pz, p.qx, p.qy, p.qz, p.qw);
}

int main(int argc, char **argv) {
	int hz = argc > 1 ? atoi(argv[1]) : 90;
	if (hz < 10 || hz > 500) hz = 90;
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	signal(SIGPIPE, on_signal);

	const char *exts[] = {XR_MND_HEADLESS_EXTENSION_NAME, XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME,
	                      XR_MNDX_XDEV_SPACE_EXTENSION_NAME};
	XrInstanceCreateInfo ici = {XR_TYPE_INSTANCE_CREATE_INFO};
	strcpy(ici.applicationInfo.applicationName, "legwork");
	ici.applicationInfo.apiVersion = XR_API_VERSION_1_0;
	ici.enabledExtensionCount = 3;
	ici.enabledExtensionNames = exts;
	CHECK(xrCreateInstance(&ici, &inst));
	CHECK(xrGetInstanceProcAddr(inst, "xrConvertTimespecTimeToTimeKHR", (PFN_xrVoidFunction *)&to_xr_time));

	PFN_xrCreateXDevListMNDX create_list;
	PFN_xrGetXDevListGenerationNumberMNDX list_gen;
	PFN_xrEnumerateXDevsMNDX enum_devs;
	PFN_xrGetXDevPropertiesMNDX dev_props;
	PFN_xrDestroyXDevListMNDX destroy_list;
	PFN_xrCreateXDevSpaceMNDX create_dev_space;
	CHECK(xrGetInstanceProcAddr(inst, "xrCreateXDevListMNDX", (PFN_xrVoidFunction *)&create_list));
	CHECK(xrGetInstanceProcAddr(inst, "xrGetXDevListGenerationNumberMNDX", (PFN_xrVoidFunction *)&list_gen));
	CHECK(xrGetInstanceProcAddr(inst, "xrEnumerateXDevsMNDX", (PFN_xrVoidFunction *)&enum_devs));
	CHECK(xrGetInstanceProcAddr(inst, "xrGetXDevPropertiesMNDX", (PFN_xrVoidFunction *)&dev_props));
	CHECK(xrGetInstanceProcAddr(inst, "xrDestroyXDevListMNDX", (PFN_xrVoidFunction *)&destroy_list));
	CHECK(xrGetInstanceProcAddr(inst, "xrCreateXDevSpaceMNDX", (PFN_xrVoidFunction *)&create_dev_space));

	XrSystemGetInfo sgi = {XR_TYPE_SYSTEM_GET_INFO};
	sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
	XrSystemId sys;
	CHECK(xrGetSystem(inst, &sgi, &sys));

	XrSessionCreateInfo sci = {XR_TYPE_SESSION_CREATE_INFO};  // headless: no graphics binding
	sci.systemId = sys;
	XrSession sess;
	CHECK(xrCreateSession(inst, &sci, &sess));

	XrReferenceSpaceCreateInfo rci = {XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
	rci.poseInReferenceSpace.orientation.w = 1;
	XrSpace stage, view;
	rci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
	CHECK(xrCreateReferenceSpace(sess, &rci, &stage));
	rci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
	CHECK(xrCreateReferenceSpace(sess, &rci, &view));

	XrXDevListMNDX list = XR_NULL_HANDLE;
	uint64_t gen = (uint64_t)-1;
	int ndev = 0;
	XrSpace dev_space[MAX_DEVS];
	char dev_serial[MAX_DEVS][256], dev_name[MAX_DEVS][256];

	int began = 0;
	struct timespec period = {0, 1000000000L / hz};
	fprintf(stderr, "legwork-xr: session created, streaming at %d Hz\n", hz);

	while (running) {
		XrEventDataBuffer ev = {XR_TYPE_EVENT_DATA_BUFFER};
		while (xrPollEvent(inst, &ev) == XR_SUCCESS) {
			if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
				XrSessionState st = ((XrEventDataSessionStateChanged *)&ev)->state;
				if (st == XR_SESSION_STATE_READY && !began) {
					XrSessionBeginInfo bi = {XR_TYPE_SESSION_BEGIN_INFO};
					bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
					if (XR_SUCCEEDED(xrBeginSession(sess, &bi))) began = 1;
				} else if (st == XR_SESSION_STATE_STOPPING) {
					xrEndSession(sess);
					began = 0;
				} else if (st == XR_SESSION_STATE_EXITING || st == XR_SESSION_STATE_LOSS_PENDING) {
					running = 0;
				}
			} else if (ev.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
				running = 0;
			}
			ev.type = XR_TYPE_EVENT_DATA_BUFFER;
		}

		// (Re)build the device list when the runtime's device set changes.
		if (list == XR_NULL_HANDLE) {
			XrCreateXDevListInfoMNDX li = {XR_TYPE_CREATE_XDEV_LIST_INFO_MNDX};
			if (XR_FAILED(create_list(sess, &li, &list))) list = XR_NULL_HANDLE;
		}
		uint64_t g = 0;
		if (list != XR_NULL_HANDLE && XR_SUCCEEDED(list_gen(list, &g)) && g != gen) {
			for (int i = 0; i < ndev; i++) xrDestroySpace(dev_space[i]);
			ndev = 0;
			destroy_list(list);
			XrCreateXDevListInfoMNDX li = {XR_TYPE_CREATE_XDEV_LIST_INFO_MNDX};
			if (XR_SUCCEEDED(create_list(sess, &li, &list))) {
				list_gen(list, &gen);
				XrXDevIdMNDX ids[MAX_DEVS];
				uint32_t n = 0;
				enum_devs(list, MAX_DEVS, &n, ids);
				for (uint32_t i = 0; i < n && ndev < MAX_DEVS; i++) {
					XrGetXDevInfoMNDX gi = {XR_TYPE_GET_XDEV_INFO_MNDX, NULL, ids[i]};
					XrXDevPropertiesMNDX pr = {XR_TYPE_XDEV_PROPERTIES_MNDX};
					if (XR_FAILED(dev_props(list, &gi, &pr)) || !pr.canCreateSpace) continue;
					XrCreateXDevSpaceInfoMNDX si = {XR_TYPE_CREATE_XDEV_SPACE_INFO_MNDX};
					si.xdevList = list;
					si.id = ids[i];
					si.offset.orientation.w = 1;
					if (XR_FAILED(create_dev_space(sess, &si, &dev_space[ndev]))) continue;
					snprintf(dev_serial[ndev], 256, "%s", pr.serial);
					snprintf(dev_name[ndev], 256, "%s", pr.name);
					fprintf(stderr, "legwork-xr: device '%s' (%s)\n", pr.name, pr.serial);
					ndev++;
				}
			} else {
				list = XR_NULL_HANDLE;
			}
		}

		XrTime t = now_xr();
		struct timespec mono;
		clock_gettime(CLOCK_MONOTONIC, &mono);
		printf("{\"t\":%.4f,\"head\":", mono.tv_sec + mono.tv_nsec / 1e9);
		print_pose(view, stage, t);
		fputs(",\"devs\":{", stdout);
		for (int i = 0; i < ndev; i++) {
			if (i) putchar(',');
			json_str(dev_serial[i]);
			fputs(":{\"name\":", stdout);
			json_str(dev_name[i]);
			fputs(",\"pose\":", stdout);
			print_pose(dev_space[i], stage, t);
			putchar('}');
		}
		putchar('}');
		print_stage(mono.tv_sec + mono.tv_nsec / 1e9);
		fputs("}\n", stdout);
		fflush(stdout);
		nanosleep(&period, NULL);
	}

	for (int i = 0; i < ndev; i++) xrDestroySpace(dev_space[i]);
	if (list != XR_NULL_HANDLE) destroy_list(list);
	xrDestroySession(sess);
	xrDestroyInstance(inst);
	return 0;
}
