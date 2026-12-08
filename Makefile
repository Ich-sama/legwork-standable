# Legwork Standable: builds the three native parts.
CC ?= cc
CXX ?= g++
CFLAGS ?= -O2
CXXFLAGS ?= -O2

HOST_DIR = app/bridge/host
BINS = app/xr/legwork-xr $(HOST_DIR)/standable-host app/bridge/fakevr/bin/linux64/vrclient.so

all: $(BINS)

app/xr/legwork-xr: app/xr/legwork-xr.c
	$(CC) $(CFLAGS) -Wall -o $@ $< $$(pkg-config --cflags --libs openxr 2>/dev/null || echo -lopenxr_loader) -ldl

$(HOST_DIR)/standable-host: $(HOST_DIR)/standable_host.cpp $(HOST_DIR)/stubs_driver.h $(HOST_DIR)/lw_shm.h
	$(CXX) $(CXXFLAGS) -std=c++17 -o $@ $< -I$(HOST_DIR)/include -I$(HOST_DIR) -ldl -lpthread

app/bridge/fakevr/bin/linux64/vrclient.so: $(HOST_DIR)/fake_vrclient.cpp $(HOST_DIR)/stubs_client.h $(HOST_DIR)/lw_shm.h
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -std=c++17 -shared -fPIC -fvisibility=hidden -o $@ $< -I$(HOST_DIR)/include -I$(HOST_DIR) -lpthread

# The stubs are generated from the OpenVR headers (shipped pre-generated; this rebuilds them).
stubs:
	cd $(HOST_DIR) && python3 gen_stubs.py include/openvr_driver.h stubs_driver.h IVRServerDriverHost \
		IVRProperties IVRSettings IVRDriverLog IVRDriverManager IVRResources IVRDriverInput \
		IVRDriverContext IVRIOBuffer IVRDriverSpatialAnchors IVRWatchdogHost
	cd $(HOST_DIR) && python3 gen_stubs.py include/openvr.h stubs_client.h IVRSystem IVROverlay \
		IVRChaperoneSetup IVRChaperone IVRCompositor IVRSettings IVRApplications IVRInput IVRRenderModels

clean:
	rm -f $(BINS)

.PHONY: all stubs clean
