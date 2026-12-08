#pragma once
// Shared memory between standable-host (writer) and the fake vrclient.so inside Standable.exe
// (reader): the device list, their properties and poses, in the same (standing) space.
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#define LW_SHM_PATH "/dev/shm/legwork-standable-vr"
#define LW_MAGIC 0x4C575652u  // 'LWVR'
#define LW_VERSION 1
#define LW_MAX_DEV 16
#define LW_MAX_PROP 48
#define LW_PROP_DATA 240

struct LwProp {
	uint32_t id;    // ETrackedDeviceProperty
	uint32_t tag;   // PropertyTypeTag_t (1 float, 2 int32, 3 uint64, 4 bool, 5 string, ...)
	uint32_t size;
	uint32_t pad;
	uint8_t data[LW_PROP_DATA];
};

struct LwDevice {
	uint32_t cls;        // ETrackedDeviceClass (0 = none)
	uint32_t connected;
	uint32_t pose_valid;
	uint32_t nprops;
	float m[3][4];       // device to standing space
	float vel[3], angvel[3];
	LwProp props[LW_MAX_PROP];
};

struct LwShm {
	uint32_t magic, version;
	volatile uint32_t seq;   // odd while the host writes poses
	uint32_t ndev;
	volatile uint32_t props_gen;  // bumped when any property changes
	uint32_t host_pid;
	double host_time;        // CLOCK_MONOTONIC seconds of the last write
	LwDevice dev[LW_MAX_DEV];
};

// Map the file (creating it when `create`); the file is never unlinked, so a restarted host
// and an already running Standable.exe keep sharing the same memory.
inline LwShm *lw_shm_map(bool create) {
	int fd = open(LW_SHM_PATH, create ? (O_RDWR | O_CREAT | O_CLOEXEC) : (O_RDONLY | O_CLOEXEC), 0600);
	if (fd < 0) return nullptr;
	if (create && ftruncate(fd, sizeof(LwShm)) != 0) { close(fd); return nullptr; }
	void *p = mmap(nullptr, sizeof(LwShm), create ? (PROT_READ | PROT_WRITE) : PROT_READ, MAP_SHARED, fd, 0);
	close(fd);
	return p == MAP_FAILED ? nullptr : (LwShm *)p;
}
